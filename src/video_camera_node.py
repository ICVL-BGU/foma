#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32
from abstract_node import AbstractNode
import numpy as np
import cv2
from picamera2 import Picamera2
from concurrent.futures import TimeoutError

class VideoCameraNode(AbstractNode):
    def __init__(self):
        super().__init__('fish_camera', 'Fish camera')

        self.pub = rospy.Publisher('fish_camera/image', CompressedImage, queue_size=10, tcp_nodelay=True)

        # Rotation (degrees CW) baked into every published/recorded frame so the
        # video written to disk is already room-aligned. Default 90 reproduces
        # the historical np.rot90(k=3) behavior exactly. The GUI adjusts it live
        # via fish_camera/set_rotation = manual mount offset + cumulative
        # commanded body rotation. Only multiples of 90 are applied (lossless
        # np.rot90); other values snap to the nearest 90.
        self._rotation_deg = float(rospy.get_param('/FOMA_VIDEO_ROTATION_DEG', 90.0))
        rospy.Subscriber('fish_camera/set_rotation', Float32,
                         self._on_set_rotation, queue_size=1)

        self.__open()

        self._jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), 80]
        self.msg = CompressedImage()
        self.msg.format = "jpeg"

        rospy.on_shutdown(self._on_shutdown)

    REOPEN_AFTER = 20       # consecutive failed frames -> reopen the camera

    def __open(self):
        self.cam = Picamera2()

        # STILL configuration with a continuous lores stream for preview/publishing.
        # Keep your hi-res square still; drive the ROS topic from lores.
        cfg = self.cam.create_still_configuration(
            main={"size": (2464, 2464), "format": "BGR888"},     # full-res stills when needed
            lores={"size": (640, 640), "format": "BGR888"},      # continuous frames for streaming
            buffer_count=6
        )
        self.cam.configure(cfg)
        self.cam.start()
        try:
            self.cam.wait_for_ready()
        except Exception:
            rospy.sleep(0.2)

    def __reopen(self):
        self.logwarn("Camera not delivering frames; reopening it.")
        self._on_shutdown()
        try:
            self.__open()
            self.loginfo("Camera reopened.")
        except Exception as e:
            self.logerr(f"Camera reopen failed: {e}")
            rospy.sleep(1.0)

    def run(self):
        rate = rospy.Rate(rospy.get_param('/FOMA_CAMERA_FPS'))
        failures = 0
        while not rospy.is_shutdown():
            if failures >= self.REOPEN_AFTER:
                failures = 0
                self.__reopen()
            try:
                # Non-blocking read from the *lores* stream so the loop never deadlocks.
                job = self.cam.capture_array(name="lores", wait=False)
                frame = job.get_result(timeout=1.0)  # RGB888 (H,W,3)

                # Rotate by the GUI-configured angle (nearest 90°, lossless).
                k = int(round(self._rotation_deg / 90.0)) % 4
                if k:
                    frame = np.rot90(frame, k=-k)  # np.rot90 is CCW; negate for CW

                ok, buf = cv2.imencode(".jpg", frame, self._jpeg_params)
                if not ok:
                    self.logwarn("JPEG encode failed; skipping frame.")
                    rate.sleep()
                    continue

                self.msg.header.stamp = rospy.Time.now()
                self.msg.data = buf.tobytes()
                self.pub.publish(self.msg)
                failures = 0

            except TimeoutError:
                failures += 1
                self.logwarn("Camera frame timeout (lores).")
            except Exception as e:
                failures += 1
                self.logerr(f"Error capturing/publishing frame: {e}")

            rate.sleep()

    def _on_set_rotation(self, msg):
        """GUI-driven rotation update (degrees CW). Applied on the next frame."""
        self._rotation_deg = float(msg.data)
        self.loginfo(f"Fish camera rotation set to {self._rotation_deg:.0f} deg CW")

    def _on_shutdown(self):
        self.loginfo("Shutting down camera")
        try:
            self.cam.stop()
        except Exception:
            pass
        try:
            self.cam.close()
        except Exception:
            pass


if __name__ == "__main__":
    rospy.init_node('video_camera_node')
    VideoCameraNode().run()
