# main.py -- flatbot Pico firmware launcher.
# The Orin talks to the Pico over USB CDC (/dev/ttyACM0), NOT UART0, so we swap
# drivetrain's transport to the USB console and run the stock control loop.
# Auto-runs on boot. Ctrl-C (via mpremote) still breaks in -> REPL for reflashing.
import sys, uselect
import robot_control.flatbot_control.firmware.drivetrain as D


class USBSerial:
    """Adapter so drivetrain.main() speaks over the USB CDC console instead of
    UART0. Implements the .any()/.read()/.write() subset main() uses."""
    def __init__(self, *a, **k):
        self._p = uselect.poll()
        self._p.register(sys.stdin, uselect.POLLIN)

    def any(self):
        return 1 if self._p.poll(0) else 0

    def read(self, n=64):
        out = b''
        while self._p.poll(0):
            c = sys.stdin.read(1)
            if not c:
                break
            out += c.encode()
        return out

    def write(self, s):
        if isinstance(s, (bytes, bytearray)):
            s = s.decode()
        sys.stdout.write(s)


def _all_stop():
    """Zero every motor input so a crash/interrupt never leaves the wheels driven."""
    from machine import Pin, PWM
    for gp in (2, 3, 14, 15):
        try:
            PWM(Pin(gp)).duty_u16(0)
        except Exception:
            pass


# swap the transport, then run the stock control loop
D.UART = lambda *a, **k: USBSerial()
try:
    D.main()
except KeyboardInterrupt:
    _all_stop()
    print('# drivetrain: interrupted -> REPL (motors stopped)')
except Exception as e:
    _all_stop()
    print('# drivetrain: crashed ->', e)
