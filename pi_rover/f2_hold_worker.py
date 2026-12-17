"""F2 servo worker that keeps both servos powered at their last angle.

Uses the hardware PWM channels when dtoverlay=pwm-2chan (GPIO12 = PWM0,
GPIO13 = PWM1) is enabled, so the pulses do not jitter; otherwise falls back
to lgpio software PWM.

Protocol (stdin): "pin angle" per line, pin 12 (pan) or 13 (tilt), 20-160 deg.
Reply: "held pin angle us".  Pulses stop on EOF/exit.
"""

import glob
import os
import select
import socket
import subprocess
import sys
import time


def ready():
    if subprocess.check_output(["vcgencmd", "get_throttled"]).strip() != b"throttled=0x0":
        raise RuntimeError("Unexpected throttle flags")
    if not os.path.exists("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"):
        raise RuntimeError("F2 USB serial device missing")


class HardwarePWM:
    """GPIO12 -> channel 0, GPIO13 -> channel 1 of the pwm-2chan chip."""

    def __init__(self):
        chips = [c for c in glob.glob("/sys/class/pwm/pwmchip*")
                 if open(f"{c}/npwm").read().strip() == "2"]
        if not chips:
            raise OSError("no 2-channel PWM chip")
        self.chip = chips[0]
        self.used = set()

    def _path(self, ch):
        path = f"{self.chip}/pwm{ch}"
        if not os.path.exists(path):
            with open(f"{self.chip}/export", "w") as f:
                f.write(str(ch))
            for _ in range(50):
                if os.access(f"{path}/period", os.W_OK):
                    break
                time.sleep(0.02)
        return path

    def set(self, pin, us):
        ch = {12: 0, 13: 1}[pin]
        path = self._path(ch)
        if ch not in self.used:
            with open(f"{path}/period", "w") as f:
                f.write("20000000")
        with open(f"{path}/duty_cycle", "w") as f:
            f.write(str(us * 1000))
        if ch not in self.used:
            with open(f"{path}/enable", "w") as f:
                f.write("1")
            self.used.add(ch)

    def close(self):
        for ch in self.used:
            with open(f"{self.chip}/pwm{ch}/enable", "w") as f:
                f.write("0")


class SoftwarePWM:
    def __init__(self):
        import lgpio
        self.g, self.h, self.used = lgpio, lgpio.gpiochip_open(0), set()

    def set(self, pin, us):
        if pin not in self.used:
            self.g.gpio_claim_output(self.h, pin, 0)
            self.used.add(pin)
        self.g.tx_servo(self.h, pin, us, 50)

    def close(self):
        for pin in self.used:
            self.g.tx_servo(self.h, pin, 0)
            self.g.gpio_write(self.h, pin, 0)
            self.g.gpio_free(self.h, pin)
        self.g.gpiochip_close(self.h)


def main():
    if socket.gethostname() != "pi-follower2":
        raise RuntimeError("Unexpected host")
    ready()
    try:
        pwm = HardwarePWM()
    except OSError:
        pwm = SoftwarePWM()
    try:
        print("READY", type(pwm).__name__, flush=True)
        while select.select([sys.stdin], [], [], 120)[0]:
            line = sys.stdin.readline()
            if not line:
                break
            pin, a = int(line.split()[0]), float(line.split()[1])
            if not (pin in (12, 13) and 20 <= a <= 160):
                raise RuntimeError("bad command")
            ready()
            us = int(544 + 1856 * a / 180)
            pwm.set(pin, us)
            print("held", pin, a, us, flush=True)
    finally:
        pwm.close()


if __name__ == "__main__":
    main()
