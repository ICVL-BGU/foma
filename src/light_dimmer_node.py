#!/usr/bin/env python3

import threading
import time

import rospy
import serial
from abstract_node import AbstractNode
from foma.srv import Float, FloatRequest, FloatResponse
from std_srvs.srv import Trigger, TriggerResponse

# Opening the port reboots the Arduino (DTR line); it ignores input while it
# boots, so wait this long after every (re)open before writing.
ARDUINO_BOOT_S = 2.0


class LightDimmerNode(AbstractNode):
    def __init__(self):
        super().__init__('light_dimmer', 'Light dimmer')
        self.__lock = threading.Lock()
        self.dimmer_service = rospy.Service('light_dimmer/change', Float, self.dim)
        self.reconnect_service = rospy.Service('light_dimmer/reconnect', Trigger, self.reconnect)

        # Use the alias for the serial port
        self.serial_port_alias = rospy.get_param('/DIMMER_PORT')
        self.serial_baud_rate = rospy.get_param('/DIMMER_PORT_SPEED')
        self.serial_timeout = 1

        # Initialize serial port as None
        self.serial_port = None
        self.open_serial_port()
        rospy.on_shutdown(self.__on_shutdown)

    def open_serial_port(self):
        """Attempt to open the serial port."""
        try:
            self.serial_port = serial.Serial(
                self.serial_port_alias,
                self.serial_baud_rate,
                timeout=self.serial_timeout
            )
            self.loginfo(f"Serial port {self.serial_port_alias} opened at {self.serial_baud_rate} baud.")
            time.sleep(ARDUINO_BOOT_S)
        except serial.SerialException as e:
            self.logerr(f"Failed to open serial port {self.serial_port_alias}: {e}")
            self.serial_port = None

    def reopen_serial_port(self):
        """Close and open the port again. This also reboots the Arduino,
        which clears a dimmer that stopped reacting."""
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except Exception:
                pass
        self.serial_port = None
        self.open_serial_port()
        return self.serial_port is not None and self.serial_port.is_open

    def reconnect(self, _req=None):
        """Service light_dimmer/reconnect: reopen the port (reboots the Arduino)."""
        with self.__lock:
            self.logwarn("Reconnect requested: reopening the dimmer port.")
            ok = self.reopen_serial_port()
        msg = "port reopened" if ok else f"cannot open {self.serial_port_alias}: replug the dimmer USB"
        return TriggerResponse(success=ok, message=msg)

    def __write(self, value):
        self.serial_port.write(f"{value}".encode('utf-8'))

    def dim(self, data: FloatRequest):
        """Handle the light dimming request. If the port is closed or a
        write fails, reopen the port once and try again."""
        value = max(0, min(255, int(data.data)))
        with self.__lock:
            if not self.serial_port or not self.serial_port.is_open:
                self.logwarn("Serial port is not open. Attempting to reopen...")
                self.reopen_serial_port()
            if not self.serial_port or not self.serial_port.is_open:
                self.logerr(f"Dimmer port {self.serial_port_alias} not available: replug the dimmer USB.")
                return FloatResponse(result=False)
            try:
                self.__write(value)
            except Exception as e:
                self.logwarn(f"Write to the dimmer failed ({e}); reopening the port and retrying.")
                if not self.reopen_serial_port():
                    self.logerr(f"Dimmer port {self.serial_port_alias} not available: replug the dimmer USB.")
                    return FloatResponse(result=False)
                try:
                    self.__write(value)
                except Exception as e2:
                    self.logerr(f"Write to the dimmer failed again ({e2}): replug the dimmer USB.")
                    return FloatResponse(result=False)
            self.loginfo(f"Sent value {value} to the light dimmer via serial.")
            return FloatResponse(result=True)

    def __on_shutdown(self):
        self.loginfo(f"Turning off the light dimmer.")
        if self.serial_port and self.serial_port.is_open:
            # Send a command to turn off the light dimmer
            self.serial_port.write(f"{0}".encode('utf-8'))
            self.serial_port.close()
        else:
            self.logwarn("Serial port was not open during shutdown.")

if __name__ == "__main__":
    rospy.init_node('light_dimmer_node')
    light_dimmer = LightDimmerNode()
    rospy.spin()