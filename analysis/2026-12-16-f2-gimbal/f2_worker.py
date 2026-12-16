"""F2 worker for the 2026-12-16 bench test. Reads one GPIO and angle per line."""

import os
import select
import socket
import subprocess
import sys
import time

import lgpio as g


def main():
    if socket.gethostname() != "pi-follower2":
        raise RuntimeError("Unexpected host")

    def ready():
        if subprocess.check_output(["vcgencmd", "get_throttled"]).strip() != b"throttled=0x0":
            raise RuntimeError("Unexpected throttle flags")
        if not os.path.exists("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"):
            raise RuntimeError("F2 USB serial device missing")
        pattern = "[s]ervo_hold.py|[f]ollower2?_formation.py|[l]eader_straight_calibration.py"
        check = subprocess.run(["pgrep", "-f", pattern], stdout=subprocess.DEVNULL)
        if check.returncode != 1:
            raise RuntimeError("Could not rule out a conflicting control process")

    ready()
    h = g.gpiochip_open(0)
    try:
        print('READY', flush=True)
        while select.select([sys.stdin], [], [], 100)[0]:
            line = sys.stdin.readline()
            if not line:
                break
            pin, a = map(int, line.split())
            if not (pin in (12, 13) and 20 <= a <= 160):
                raise RuntimeError('Check failed: pin in (12, 13) and 20 <= a <= 160')
            ready()
            g.gpio_claim_output(h, pin, 0)
            try:
                us = int(544 + 1856 * a / 180)
                g.tx_servo(h, pin, us, 50, 0, 8)
                stop = time.monotonic() + 0.2
                rising = 0
                level = 0
                while time.monotonic() < stop:
                    val = g.gpio_read(h, pin)
                    if val and not level:
                        rising += 1
                    level = val
                    time.sleep(0.00012)
                if g.tx_busy(h, pin, g.TX_PWM):
                    raise RuntimeError('PWM still busy after bounded burst')
            finally:
                g.gpio_write(h, pin, 0)
                g.gpio_free(h, pin)
            ready()
            print('released', pin, a, us, rising, flush=True)
    finally:
        g.gpiochip_close(h)


if __name__ == "__main__":
    main()
