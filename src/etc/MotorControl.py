from time import sleep
from serial import Serial
from etc.PololuQik import *
from etc.ResetPin import *
import numpy as np
from gpiozero import RotaryEncoder


DEFAULT_UART_PORT = "/dev/ttyS0"
DEFAULT_MOTOR_SPEED = 127
# Hardware watchdog: each qik stops its motors by itself if no serial command
# arrives for this long (motor_control_node sends one every 20 ms). Covers a
# killed/crashed node, a frozen Pi or a cut serial line - not just a clean exit.
DEFAULT_SERIAL_TIMEOUT_S = 0.5

"""
TopMotor - M0 on motorTopBottom
BottomMotor - M1 on motorTopBottom
RightMotor - M0 on motorRightLeft
LeftMotor - M1 on motorRightLeft

We'll set the default driving directin to top left
"""

class MotorControl(Serial):
    def __init__(self, resetPins: tuple, encoderChannels:tuple, port = DEFAULT_UART_PORT, speed = DEFAULT_MOTOR_SPEED, accl = 0, brake = 0, baudrate = 115200, timeout = 0.020, serial_timeout = DEFAULT_SERIAL_TIMEOUT_S):
        super().__init__(port = port, baudrate = baudrate, timeout = timeout)
        if not self.is_open:
            self.open()
        #init motor controllers instances
        self.motorTopBottom = PololuQik2s15v9(serial = self, resetPin = ResetPin(resetPins[0]), addr = 0x0C , multi_device = True)
        self.motorRightLeft = PololuQik2s15v9(serial = self, resetPin = ResetPin(resetPins[1]), addr = 0x0A , multi_device = True) # 0x0A

        self.encoderTop = RotaryEncoder(encoderChannels[0][0], encoderChannels[0][1], max_steps = 0)
        self.encoderBottom = RotaryEncoder(encoderChannels[1][0], encoderChannels[1][1], max_steps = 0)
        self.encoderLeft = RotaryEncoder(encoderChannels[2][0], encoderChannels[2][1], max_steps = 0)
        self.encoderRight = RotaryEncoder(encoderChannels[3][0], encoderChannels[3][1], max_steps = 0)
        
        self.speed = speed
        self.punishment_factor = 0.85

        #set controllers to different IDs to avoid collision due to daisy-chain connection
        self.motorTopBottom.turnOn()
        self.motorRightLeft.turnOn()
        sleep(0.05)  # let the controllers boot before talking to them

        self.__ensure_watchdog(serial_timeout)

        self.motorTopBottom.setAccelerations(accl, accl)
        self.motorRightLeft.setAccelerations(accl, accl)
        self.motorTopBottom.setBrakes(brake, brake)
        self.motorRightLeft.setBrakes(brake, brake)

    def __ensure_watchdog(self, seconds):
        changed = False
        for qik in (self.motorTopBottom, self.motorRightLeft):
            name = f"qik 0x{qik._addr:02X}"
            try:
                status = qik.ensureSerialTimeout(seconds)
            except Exception as e:
                print(f"MotorControl: WARNING, motor watchdog not set: {e}")
                continue
            if status == "written":
                print(f"MotorControl: {name}: motor watchdog set to {seconds:.2f}s")
            elif status == "unconfirmed":
                print(f"MotorControl: {name}: motor watchdog sent ({seconds:.2f}s) but the "
                      f"controller never replied - check its TX -> Pi RX wire")
            changed = changed or status != "ok"
        if changed:
            # The guide doesn't say whether new values apply before a reset, so
            # reset to be sure; a reset also leaves the motors stopped.
            print("MotorControl: resetting motor controllers to apply the watchdog")
            for qik in (self.motorTopBottom, self.motorRightLeft):
                qik.turnOff()
            sleep(0.01)
            for qik in (self.motorTopBottom, self.motorRightLeft):
                qik.turnOn()
            sleep(0.05)

    def stop(self):
        self.motorTopBottom.stop()
        self.motorRightLeft.stop()

    def shutdown(self):
        # Every step runs even if an earlier one fails: zero the motors over
        # serial, then hold both controllers in reset (motors off) - a reset
        # qik also comes back up stopped once the GPIO is released.
        for step in (self.stop,
                     self.motorTopBottom.turnOff,
                     self.motorRightLeft.turnOff):
            try:
                step()
            except Exception as e:
                print(f"MotorControl: shutdown step failed: {e}")
        sleep(0.05)
        try:
            self.close()
        except Exception:
            pass

    def move_by_angle(self, angle: int, speed = None):
        if not speed:
            speed = self.speed

        angle = angle % 360

        hSpeed = speed * np.sin(angle * np.pi/180)
        vSpeed = speed * np.cos(angle * np.pi/180)

        self.motorRightLeft.setSpeeds(-hSpeed, hSpeed)
        self.motorTopBottom.setSpeeds(vSpeed, -vSpeed)
        
    def move_by_components(
        self,
        horizontal_component: float,
        vertical_component:   float,
        speed: float = None
    ):
        """
        Simple error‐based slowdown:
        - compute base_top/bottom/left/right
        - if top+bottom>0, top is faster → top = 90% of base_top
          if top+bottom<0, bottom is faster → bottom = 90% of base_bottom
        - same for left/right
        - uses round() instead of int() for speed calculations
        """
        if speed is None:
            speed = self.speed

        top_speed    = vertical_component * speed
        bottom_speed = -vertical_component * speed
        left_speed   = horizontal_component * speed
        right_speed  = -horizontal_component * speed

        if vertical_component > 0: # Moving Right
            if self.encoderTop.steps > 0:
                if abs(self.encoderTop.steps) >  abs(self.encoderBottom.steps):  # top is running faster
                    bottom_speed = bottom_speed * self.punishment_factor
                elif abs(self.encoderTop.steps) <  abs(self.encoderBottom.steps):  # bottom is running faster
                    top_speed = top_speed * self.punishment_factor
            elif self.encoderTop.steps < 0:
                if abs(self.encoderTop.steps) >  abs(self.encoderBottom.steps):  # top is running faster
                    top_speed = top_speed * self.punishment_factor
                elif abs(self.encoderTop.steps) <  abs(self.encoderBottom.steps):  # bottom is running faster
                    bottom_speed = bottom_speed * self.punishment_factor
        elif vertical_component < 0: # Moving Left
            if self.encoderTop.steps > 0:
                if abs(self.encoderTop.steps) >  abs(self.encoderBottom.steps):  # top is running faster
                    top_speed = top_speed * self.punishment_factor
                elif abs(self.encoderTop.steps) <  abs(self.encoderBottom.steps):  # bottom is running faster
                    bottom_speed = bottom_speed * self.punishment_factor
            elif self.encoderTop.steps < 0:
                if abs(self.encoderTop.steps) >  abs(self.encoderBottom.steps):  # top is running faster
                    bottom_speed = bottom_speed * self.punishment_factor
                elif abs(self.encoderTop.steps) <  abs(self.encoderBottom.steps):  # bottom is running faster
                    top_speed = top_speed * self.punishment_factor
        
        if horizontal_component > 0:  # Moving Forward
            if self.encoderRight.steps > 0:
                if abs(self.encoderRight.steps) >  abs(self.encoderLeft.steps):  # top is running faster
                    right_speed = right_speed * self.punishment_factor
                elif abs(self.encoderRight.steps) <  abs(self.encoderLeft.steps):  # bottom is running faster
                    left_speed = left_speed * self.punishment_factor
            elif self.encoderRight.steps < 0:
                if abs(self.encoderRight.steps) >  abs(self.encoderLeft.steps):  # top is running faster
                    left_speed = left_speed * self.punishment_factor
                elif abs(self.encoderRight.steps) <  abs(self.encoderLeft.steps):  # bottom is running faster
                    right_speed = right_speed * self.punishment_factor
        elif horizontal_component < 0: # Moving Backward
            if self.encoderRight.steps > 0:
                if abs(self.encoderRight.steps) >  abs(self.encoderLeft.steps):  # top is running faster
                    left_speed = left_speed * self.punishment_factor
                elif abs(self.encoderRight.steps) <  abs(self.encoderLeft.steps):  # bottom is running faster
                    right_speed = right_speed * self.punishment_factor
            elif self.encoderRight.steps < 0:
                if abs(self.encoderRight.steps) >  abs(self.encoderLeft.steps):  # top is running faster
                    right_speed = right_speed * self.punishment_factor
                elif abs(self.encoderRight.steps) <  abs(self.encoderLeft.steps):  # bottom is running faster
                    left_speed = left_speed * self.punishment_factor

        # Round speeds to nearest integer
        top_speed = int(top_speed)
        bottom_speed = int(bottom_speed)
        left_speed = int(left_speed)
        right_speed = int(right_speed) 

        self.motorRightLeft.setSpeeds(right_speed,  left_speed)
        self.motorTopBottom.setSpeeds(top_speed,   bottom_speed)

    def move(self, horizontal_component: float, vertical_component: float,
             rotation: float, speed: float = None):
        """Translate and rotate at once (same axes as move_by_components and
        rotate). Wheels are scaled down together if any would exceed full
        speed, so the travel direction and the turn ratio are preserved."""
        if speed is None:
            speed = self.speed

        right  = -horizontal_component + rotation
        left   =  horizontal_component + rotation
        top    =  vertical_component + rotation
        bottom = -vertical_component + rotation

        peak = max(abs(right), abs(left), abs(top), abs(bottom), 1.0)
        # round, not int: truncation toward zero swallowed small corrections.
        right, left, top, bottom = (int(round(w * speed / peak))
                                    for w in (right, left, top, bottom))

        self.motorRightLeft.setSpeeds(right, left)
        self.motorTopBottom.setSpeeds(top, bottom)

    def move_by_wheel(self, wheel: str, speed = None):
        if not speed:
            speed = self.speed

        if wheel == 'top':
            self.motorTopBottom.setSpeeds(speed,0)
        elif wheel == 'bottom':
            self.motorTopBottom.setSpeeds(0,speed)
        elif wheel == 'left':
            self.motorRightLeft.setSpeeds(0,speed)
        elif wheel == 'right':
            self.motorRightLeft.setSpeeds(speed,0)
        else:
            raise ValueError("Invalid wheel, received: {}, allowed wheels are: ('top','bottom','left','right'), case sensitive.".format(wheel))
        
    def rotate(self, direction: float):
        speed = int(self.speed * direction / max(1, abs(direction)))
        self.motorRightLeft.setSpeeds(speed, speed)
        self.motorTopBottom.setSpeeds(speed, speed)

    def reset_encoders(self):
        self.encoderTop.steps = 0
        self.encoderBottom.steps = 0
        self.encoderLeft.steps = 0
        self.encoderRight.steps = 0