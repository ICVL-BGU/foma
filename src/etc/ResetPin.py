from gpiozero import LED

class ResetPin:
    def __init__(self, pin_number, set_warning=False, initial_value=False, active_value=False):
        """
        Drives a motor controller's RESET line through a gpiozero LED.

        "On" means the reset is asserted (controller held in reset, motors off);
        "off" means released (controller running).

        :param pin_number: The BCM pin number to control.
        :param set_warning: Unused (kept for compatibility).
        :param initial_value: Initial pin level (False == LOW == reset asserted
                              for an active-low reset line).
        :param active_value: Pin level that asserts reset (False == LOW, the
                             qik's RST is active-low).
        """
        self._pin_number = pin_number
        self._active_value = bool(active_value)
        self.led = LED(pin_number)

        # Set initial state
        if initial_value:
            self.led.on()
        else:
            self.led.off()

    def _drive(self, level):
        if level:
            self.led.on()
        else:
            self.led.off()

    def turnOff(self):
        """Release reset (controller runs)."""
        # Fixed level, no toggling: the old version flipped _active_value on
        # every call, so after start-up "turnOn" drove the pin HIGH and never
        # held the controller in reset - shutdown left the motors running.
        self._drive(not self._active_value)

    def turnOn(self):
        """Assert reset (controller held in reset, motors off)."""
        self._drive(self._active_value)
