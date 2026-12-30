from serial import Serial

QIK_GET_FIRMWARE_VERSION =          0x81
QIK_GET_ERROR_BYTE =                0x82
QIK_GET_CONFIGURATION_PARAMETER =   0x83
QIK_SET_CONFIGURATION_PARAMETER =   0x84

QIK_MOTOR_M0_FORWARD =              0x88
QIK_MOTOR_M0_FORWARD_8_BIT =        0x89
QIK_MOTOR_M0_REVERSE =              0x8A
QIK_MOTOR_M0_REVERSE_8_BIT =        0x8B
QIK_MOTOR_M1_FORWARD =              0x8C
QIK_MOTOR_M1_FORWARD_8_BIT =        0x8D
QIK_MOTOR_M1_REVERSE =              0x8E
QIK_MOTOR_M1_REVERSE_8_BIT =        0x8F

# 2s9v1 only
QIK_2S9V1_MOTOR_M0_COAST =          0x86
QIK_2S9V1_MOTOR_M1_COAST =          0x87

# 2s12v10 only
QIK_2S12V10_MOTOR_M0_BRAKE =        0x86
QIK_2S12V10_MOTOR_M1_BRAKE =        0x87
QIK_2S12V10_GET_MOTOR_M0_CURRENT =  0x90
QIK_2S12V10_GET_MOTOR_M1_CURRENT =  0x91
QIK_2S12V10_GET_MOTOR_M0_SPEED =    0x92
QIK_2S12V10_GET_MOTOR_M1_SPEED =    0x93

# Configuration parameters

QIK_CONFIG_DEVICE_ID =                          0
QIK_CONFIG_PWM_PARAMETER =                      1
QIK_CONFIG_SHUT_DOWN_MOTORS_ON_ERROR =          2
QIK_CONFIG_SERIAL_TIMEOUT =                     3
QIK_CONFIG_MOTOR_M0_ACCELERATION =              4
QIK_CONFIG_MOTOR_M1_ACCELERATION =              5
QIK_CONFIG_MOTOR_M0_BRAKE_DURATION =            6
QIK_CONFIG_MOTOR_M1_BRAKE_DURATION =            7
QIK_CONFIG_MOTOR_M0_CURRENT_LIMIT_DIV_2 =       8
QIK_CONFIG_MOTOR_M1_CURRENT_LIMIT_DIV_2 =       9
QIK_CONFIG_MOTOR_M0_CURRENT_LIMIT_RESPONSE =    10
QIK_CONFIG_MOTOR_M1_CURRENT_LIMIT_RESPONSE =    11

# extra params

QIK_POLOLU_PROTOCOL_FIRST_BYTE =    0xAA


class PololuQik:
    def __init__(self, serial: Serial, resetPin, addr = 0x0A, multi_device = False):

        self.serial = serial
        self._resetPin = resetPin
        self._multi_device = multi_device
        self._addr = addr

    def turnOff(self):
        self._resetPin.turnOn()

    def turnOn(self):
        self._resetPin.turnOff()

    def setAddress(self, addr):
        ret_val = self.setConfigurationParameter(QIK_CONFIG_DEVICE_ID, addr)
        self._addr = addr
        return ret_val

    def read(self, size = 1):
        return self.serial.read(size)

    def write(self, data):
        cmd = bytearray()

        if type(data) != tuple:
            data = (data,)

        if self._multi_device:
            cmd.append(QIK_POLOLU_PROTOCOL_FIRST_BYTE)
            cmd.append(self._addr)
            cmd.append(data[0] & 0x7F)
        else:
            cmd.append(data[0])
        cmd += bytearray(data[1:])
        return self.serial.write(cmd)

    def getFirmwareVersion(self):
        self.write(QIK_GET_FIRMWARE_VERSION)
        return self.read()

    def getErrors(self):
        self.write(QIK_GET_ERROR_BYTE)
        return self.read()

    def getConfigurationParameter(self, parameter):
        cmd = QIK_GET_CONFIGURATION_PARAMETER, parameter
        self.write(cmd)
        return self.read()

    def setConfigurationParameter(self, parameter, value):
        cmd = QIK_SET_CONFIGURATION_PARAMETER, parameter, value, 0x55, 0x2A
        self.write(cmd)
        return self.read()

    def setM0Speed(self, speed: int):
        reverse = False

        if (speed < 0):
            speed = -speed; # make speed a positive quantity
            reverse = True; # preserve the direction
        if (speed > 255):
            speed = 255

        if (speed > 127):
            # 8-bit mode: actual speed is (speed + 128)
            cmd = QIK_MOTOR_M0_REVERSE_8_BIT if reverse else QIK_MOTOR_M0_FORWARD_8_BIT, speed - 128
        else:
            cmd = QIK_MOTOR_M0_REVERSE if reverse else QIK_MOTOR_M0_FORWARD, speed

        self.write(cmd)

    def setM1Speed(self, speed: int):
        reverse = False
        
        if (speed < 0):
            speed = -speed; # make speed a positive quantity
            reverse = True; # preserve the direction

        if (speed > 255):
            speed = 255

        if (speed > 127):
            # 8-bit mode: actual speed is (speed + 128)
            cmd = QIK_MOTOR_M1_REVERSE_8_BIT if reverse else QIK_MOTOR_M1_FORWARD_8_BIT, speed - 128
        else:
            cmd = QIK_MOTOR_M1_REVERSE if reverse else QIK_MOTOR_M1_FORWARD, speed
            
        self.write(cmd)

    def setSpeeds(self, m0Speed:int, m1Speed:int):
        self.setM0Speed(m0Speed)
        self.setM1Speed(m1Speed)

    def stop(self):
        self.setSpeeds(0, 0)

    @staticmethod
    def encodeSerialTimeout(seconds):
        """Encode a serial-timeout value (qik 2s15v9 guide, param 3):
        timeout = 0.25 s * L * 2^M, L = low 4 bits, M = next 3 bits.
        Returns the smallest encodable value >= seconds (0 disables it)."""
        if seconds <= 0:
            return 0
        best = None
        for m in range(8):
            for l in range(1, 16):
                t = 0.25 * l * (2 ** m)
                if t >= seconds and (best is None or t < best[0]):
                    best = (t, (m << 4) | l)
        return best[1] if best else 0x7F

    def _query(self, cmd, wait=0.1):
        """Send a command that expects a one-byte reply. Drops stale input
        first and waits up to `wait` s (the normal 20 ms read timeout can be
        too short). Returns the reply byte as an int, or None if none came."""
        ser = self.serial
        if hasattr(ser, "reset_input_buffer"):
            ser.reset_input_buffer()
        old = getattr(ser, "timeout", None)
        try:
            if old is not None:
                ser.timeout = wait
            self.write(cmd)
            reply = self.read()
        finally:
            if old is not None:
                ser.timeout = old
        return reply[0] if reply else None

    def _getParam(self, parameter):
        return self._query((QIK_GET_CONFIGURATION_PARAMETER, parameter))

    def _setParam(self, parameter, value):
        """Returns True if the qik confirmed, False if it sent no reply (the
        value was still sent). Raises if the qik rejected it."""
        ret = self._query((QIK_SET_CONFIGURATION_PARAMETER, parameter, value, 0x55, 0x2A))
        if ret is None:
            return False
        if ret != 0:
            reason = {1: "bad parameter", 2: "bad value"}.get(ret, ret)
            raise IOError(f"qik 0x{self._addr:02X}: parameter {parameter} rejected ({reason})")
        return True

    def ensureSerialTimeout(self, seconds):
        """Hardware watchdog: the qik stops its motors by itself when no valid
        command arrives for `seconds`, even if the Pi loses power. Needs bit 0
        ("stop motors on serial error") of parameter 2 set, default on.
        Parameters live in non-volatile memory, so they are written only if
        they differ - or always, if the qik doesn't answer reads (then they
        can't be compared).

        Returns "ok" (already set), "written" (written and confirmed) or
        "unconfirmed" (sent, but the qik never replied)."""
        value = self.encodeSerialTimeout(seconds)
        targets = []
        cur = self._getParam(QIK_CONFIG_SERIAL_TIMEOUT)
        if cur != value:
            targets.append((QIK_CONFIG_SERIAL_TIMEOUT, value))
        sd = self._getParam(QIK_CONFIG_SHUT_DOWN_MOTORS_ON_ERROR)
        if sd is None or not sd & 0x01:
            # No reply: 1 is the qik's default (stop on serial errors).
            targets.append((QIK_CONFIG_SHUT_DOWN_MOTORS_ON_ERROR, (sd or 0) | 0x01))
        if not targets:
            return "ok"
        confirmed = [self._setParam(p, v) for p, v in targets]
        return "written" if all(confirmed) else "unconfirmed"


class PololuQik2s9v1(PololuQik):
    def __init__(self, serial, resetPin, addr = 0x0A, multi_device = False):
        super().__init__(serial = serial, resetPin = resetPin, addr = addr, multi_device = multi_device)

    def setM0Coast(self):
        self.write(QIK_2S9V1_MOTOR_M0_COAST)

    def setM1Coast(self):
        self.write(QIK_2S9V1_MOTOR_M1_COAST)

    def setCoasts(self):
        self.setM0Coast()
        self.setM1Coast()

class PololuQik2s15v9(PololuQik):
    def __init__(self, serial, resetPin, addr = 0x0A, multi_device = False):
        super().__init__(serial = serial, resetPin = resetPin, addr = addr, multi_device = multi_device)

    def setM0Brake(self, brake):
        if (brake > 127):
            brake = 127
        self.setConfigurationParameter(QIK_2S12V10_MOTOR_M0_BRAKE, brake)

    def setM1Brake(self, brake):
        if (brake > 127):
            brake = 127
        self.setConfigurationParameter(QIK_2S12V10_MOTOR_M1_BRAKE, brake)
    
    def setBrakes(self, m0Brake, m1Brake):
        self.setM0Brake(m0Brake)
        self.setM1Brake(m1Brake)

    def setM0Acceleration(self, acceleration):
        if (acceleration > 127):
            acceleration = 127
        self.setConfigurationParameter(QIK_CONFIG_MOTOR_M0_ACCELERATION, acceleration)

    def setM1Acceleration(self, acceleration):
        if (acceleration > 127):
            acceleration = 127
        self.setConfigurationParameter(QIK_CONFIG_MOTOR_M1_ACCELERATION, acceleration)

    def setAccelerations(self, m0Acceleration, m1Acceleration):
        self.setM0Acceleration(m0Acceleration)
        self.setM1Acceleration(m1Acceleration)

    def getM0Current(self):
        self.write(QIK_2S12V10_GET_MOTOR_M0_CURRENT)
        return self.read()

    def getM1Current(self):
        self.write(QIK_2S12V10_GET_MOTOR_M1_CURRENT)
        return self.read()

    def getM0CurrentMilliamps(self):
        return self.getM0Current() * 150

    def getM1CurrentMilliamps(self):
        return self.getM1Current() * 150

    def getM0Speed(self):
        self.write(QIK_2S12V10_GET_MOTOR_M0_SPEED)
        return self.read()

    def getM1Speed(self):
        self.write(QIK_2S12V10_GET_MOTOR_M1_SPEED)
        return self.read()

PololuQik2s12v10 = PololuQik2s15v9