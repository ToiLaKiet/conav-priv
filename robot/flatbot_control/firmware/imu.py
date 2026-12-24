# imu.py -- MPU-6050 heading for the flatbot drivetrain co-processor.
#
# Integrates gyro-Z (yaw rate) into a relative heading the Orin's straight-drive
# heading-hold uses. Shares I2C0 (GP8/GP9) with the INA226 pack monitor.
# Assumes the chip is mounted ~flat (Z axis vertical) so gyro-Z = yaw rate.
#
# Emits, folded into the drivetrain telemetry:  I <t_ms> <heading_deg> <rate_dps>

from machine import I2C, Pin
import time

ADDR      = 0x68        # AD0=GND (0x69 if AD0 high)
GYRO_LSB  = 131.0       # LSB per deg/s at +/-250 dps (FS_SEL=0)

# registers
_PWR1, _GYRO_CFG, _CONFIG, _WHO = 0x6B, 0x1B, 0x1A, 0x75
_GZ_H = 0x47            # GYRO_ZOUT_H / _L


class IMU:
    def __init__(self, i2c=None, addr=ADDR):
        if i2c is None:
            i2c = I2C(0, sda=Pin(8), scl=Pin(9), freq=400_000)
        self.i2c = i2c
        self.addr = addr
        self.ok = False
        self.heading = 0.0      # deg, integrated yaw (wrapped to +/-180)
        self.rate = 0.0         # deg/s
        self._bias = 0.0        # gyro-Z zero-rate offset (raw LSB)
        try:
            present = i2c.scan()
            if addr not in present and 0x69 in present:
                self.addr = addr = 0x69
            if addr not in present:
                return
            i2c.writeto_mem(addr, _PWR1, b'\x00')     # wake from sleep
            time.sleep_ms(50)
            i2c.writeto_mem(addr, _GYRO_CFG, b'\x00')  # gyro +/-250 dps
            i2c.writeto_mem(addr, _CONFIG, b'\x03')    # DLPF ~44 Hz (less noise)
            time.sleep_ms(10)
            self.ok = True
            self.calibrate()
        except OSError:
            self.ok = False

    def _read_gz(self):
        d = self.i2c.readfrom_mem(self.addr, _GZ_H, 2)
        v = (d[0] << 8) | d[1]
        return v - 65536 if v & 0x8000 else v

    def calibrate(self, n=200):
        """Average the resting gyro-Z to find the zero-rate bias. Robot must be STILL."""
        if not self.ok:
            return
        s = 0
        try:
            for _ in range(n):
                s += self._read_gz()
                time.sleep_ms(3)
            self._bias = s / n
        except OSError:
            pass

    def update(self, dt):
        """Call every control tick with dt in seconds. Non-fatal on I2C errors."""
        if not self.ok:
            return
        try:
            gz = self._read_gz()
        except OSError:
            return
        self.rate = (gz - self._bias) / GYRO_LSB
        self.heading += self.rate * dt
        if self.heading > 180.0:
            self.heading -= 360.0
        elif self.heading < -180.0:
            self.heading += 360.0

    def zero(self):
        self.heading = 0.0

    def sleep(self):
        """Put the MPU-6050 into low-power sleep (PWR1 bit6) — used by the over-discharge guard."""
        try:
            self.i2c.writeto_mem(self.addr, _PWR1, b'\x40')
        except OSError:
            pass

    def telem_line(self, t_ms):
        return "I %d %.2f %.2f" % (t_ms, self.heading, self.rate)


# ---------------- standalone bench demo ----------------
if __name__ == "__main__":
    imu = IMU()
    if not imu.ok:
        print("MPU-6050 not found on I2C0 (SDA=GP8 SCL=GP9). Check wiring/addr.")
    else:
        print("MPU-6050 OK at 0x%02X, bias=%.1f. Rotate the board (Ctrl-C to stop)..." %
              (imu.addr, imu._bias))
        last = time.ticks_ms()
        while True:
            now = time.ticks_ms()
            imu.update(time.ticks_diff(now, last) / 1000.0)
            last = now
            print("heading=%.1f deg  rate=%.1f dps  | %s" %
                  (imu.heading, imu.rate, imu.telem_line(now)))
            time.sleep_ms(100)
