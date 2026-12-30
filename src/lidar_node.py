#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import LaserScan
from abstract_node import AbstractNode
from adafruit_rplidar import RPLidar, RPLidarException
import numpy as np
import threading
from std_msgs.msg import Int16MultiArray, String
from std_srvs.srv import Trigger, TriggerResponse

# How the scan is kept: a rolling 360-degree buffer, one range per degree,
# each overwritten when the sensor measures that angle (the head turns about
# 5.5 times a second). The buffer is published at a fixed 100 Hz.
# header.stamp is the time of the newest measurement, so consumers can check
# how current the data is: an old stamp means the LIDAR is not working.
# Nothing is published before the first measurement (no placeholder ranges).
PUBLISH_HZ = 100
RECONNECT_WAIT_S = 1.0
# lidar/status (latched, sent on change): what the node knows about the sensor.
#   connecting    - start-up, no measurement yet
#   ok            - measurements arriving
#   sensor_lost   - connected, but no measurement for SENSOR_LOST_S
#   reconnecting  - the connection failed; retrying every RECONNECT_WAIT_S
# Diagnostic only: safety comes from the scan stamp (LIDAR_STALE_S). The
# longer SENSOR_LOST_S keeps normal USB gaps from flickering the status.
SENSOR_LOST_S = 0.2
CONNECT_GRACE_S = 2.0    # after (re)connecting, wait this long for the first point
# Connected but no measurement for this long: reset the sensor (reset command,
# close and reopen the port), as if the service lidar/reconnect was called.
LOST_RESET_S = 2.0


class ReconnectRequested(Exception):
    pass


class LIDARNode(AbstractNode):
    def __init__(self):
        super().__init__('lidar', 'LIDAR')
        self.__lidar_pub = rospy.Publisher('lidar/scans', LaserScan, queue_size=1, tcp_nodelay=True)
        self.__blocked_pub = rospy.Publisher('lidar/blocked', Int16MultiArray, queue_size=1, tcp_nodelay=True)
        self.__status_pub = rospy.Publisher('lidar/status', String, queue_size=1, latch=True)
        self.__status = None
        self.__connected = False
        self.__connect_t = 0.0

        self.__lidar_offset = rospy.get_param('/LIDAR_OFFSET')
        self.__port = rospy.get_param('/LIDAR_PORT')
        self.__baud = rospy.get_param('/LIDAR_PORT_SPEED')
        safety_distance = rospy.get_param('/SAFETY_DISTANCE')
        self.__safety_distance_vector = safety_distance / np.cos(np.abs(np.arange(-45, 45) * np.pi / 180))

        self.__stop_event = threading.Event()
        self.__reconnect_event = threading.Event()
        self.__lock = threading.Lock()
        self.__ranges = np.full(360, 15000.0)
        self.__last_meas = None         # rospy.Time of the newest measurement
        self.lidar = None
        self.__set_status('connecting')

        self.scan_msg = LaserScan()
        self.scan_msg.header.frame_id = 'lidar'

        # The scan thread connects, reads, and reconnects whenever anything
        # fails (unplugged, serial error, sensor error), for as long as the
        # node runs.
        self._scan_thread = threading.Thread(target=self._scan_loop, daemon=True)
        self._scan_thread.start()

        rospy.Service('lidar/reconnect', Trigger, self.reconnect)
        rospy.on_shutdown(self.__on_shutdown)

    def reconnect(self, _req=None):
        """Service lidar/reconnect: reset the sensor and reopen the port.
        The scan thread does it; status goes reconnecting, then ok."""
        self.logwarn("LIDAR reconnect requested.")
        self.__reconnect_event.set()
        return TriggerResponse(success=True, message="reconnect started; watch lidar/status")

    def __set_status(self, status):
        if status == self.__status:
            return
        self.__status = status
        self.__status_pub.publish(String(status))
        if status == 'ok':
            self.loginfo("LIDAR status: ok")
        else:
            self.logwarn(f"LIDAR status: {status}")

    def __connect(self):
        self.lidar = RPLidar(None, self.__port, baudrate=self.__baud, timeout=3)
        self.lidar.stop()
        rospy.sleep(0.1)
        self.lidar.start()

    def __disconnect(self, reset=False):
        """Close the port. reset=True first sends the sensor its reset
        command, which reboots the LIDAR chip."""
        lidar, self.lidar = self.lidar, None
        if lidar is None:
            return
        steps = (lidar.stop, lidar.reset) if reset else (lidar.stop,)
        for step in steps + (lidar.stop_motor, lidar.disconnect):
            try:
                step()
            except Exception:
                pass

    def _scan_loop(self):
        """Background thread: read measurements into the buffer; on any error
        drop the connection and connect again."""
        failures = 0
        while not rospy.is_shutdown() and not self.__stop_event.is_set():
            try:
                if self.lidar is None:
                    self.__connect()
                    self.__connect_t = rospy.Time.now().to_sec()
                    self.__connected = True
                    if failures:
                        self.loginfo(f"LIDAR reconnected after {failures} attempt(s).")
                    failures = 0
                for _, quality, angle, distance in self.lidar.iter_measurements():
                    if self.__stop_event.is_set():
                        break
                    if self.__reconnect_event.is_set():
                        raise ReconnectRequested("reconnect requested")
                    # Every measurement proves the sensor is alive, also one
                    # with no return (open doorway, glass): the stamp moves on.
                    # Only valid points change the ranges.
                    with self.__lock:
                        if quality > 0 and distance >= 30:
                            idx = 359 - round(angle + self.__lidar_offset) % 360
                            self.__ranges[idx] = distance
                        self.__last_meas = rospy.Time.now()
            except ReconnectRequested:
                self.__reconnect_event.clear()
                self.__connected = False
                self.__set_status('reconnecting')
                self.logwarn("LIDAR: resetting the sensor and reopening the port.")
                self.__disconnect(reset=True)
                self.__stop_event.wait(RECONNECT_WAIT_S)
            except Exception as e:
                self.__reconnect_event.clear()
                failures += 1
                self.__connected = False
                self.__set_status('reconnecting')
                # First failure and then every 10th, so a missing sensor
                # doesn't flood the log.
                if failures == 1 or failures % 10 == 0:
                    self.logerr(f"LIDAR not working ({e}); reconnecting "
                                f"(attempt {failures}). Robot will not translate "
                                f"unless the LIDAR is bypassed.")
                self.__disconnect(reset=True)
                self.__stop_event.wait(RECONNECT_WAIT_S)

    def run(self):
        """Main thread: publish the buffer at 100 Hz, stamped with its newest point."""
        rate = rospy.Rate(PUBLISH_HZ)
        while not rospy.is_shutdown():
            with self.__lock:
                stamp = self.__last_meas
                ranges = self.__ranges.copy()
            if self.__connected:
                now = rospy.Time.now()
                fresh = stamp is not None and (now - stamp).to_sec() <= SENSOR_LOST_S
                if fresh:
                    self.__set_status('ok')
                elif now.to_sec() - self.__connect_t > CONNECT_GRACE_S:
                    self.__set_status('sensor_lost')
                    last = stamp.to_sec() if stamp is not None else self.__connect_t
                    since = now.to_sec() - max(last, self.__connect_t)
                    if since > LOST_RESET_S and not self.__reconnect_event.is_set():
                        self.logwarn(f"LIDAR silent for {since:.1f} s; resetting it.")
                        self.__reconnect_event.set()
            if stamp is not None:
                self.scan_msg.header.stamp = stamp
                self.scan_msg.ranges = ranges
                self.__lidar_pub.publish(self.scan_msg)
                self.publish_blocked(ranges)
            rate.sleep()

    def publish_blocked(self, ranges):
        # Reshape scans into (4, 90) to match safety_vec shape for elementwise comparison
        distance_checks = (ranges.reshape(4, 90) < self.__safety_distance_vector).reshape(-1)
        blocked_array = Int16MultiArray()
        blocked_array.data = np.where(distance_checks)[0].tolist()
        self.__blocked_pub.publish(blocked_array)

    def __on_shutdown(self):
        self.__stop_event.set()
        if self._scan_thread.is_alive():
            # join with timeout to avoid blocking shutdown indefinitely
            self._scan_thread.join(timeout=1.0)
        self.logwarn("LIDARNode: stopping sensor and motor, disconnecting.")
        self.__disconnect()


if __name__ == "__main__":
    rospy.init_node('lidar_node')
    lidar_handler = LIDARNode()
    lidar_handler.run()
