# power.py — INA226 pack telemetry for the RP2040 drivetrain co-processor
#
# High-side battery monitor. Folds pack volts / amps / watts / state-of-charge into
# the same UART telemetry stream the drivetrain firmware sends to the Orin.
#
# Wiring (see TeamSync hardware doc):
#   INA226 IN+ -> battery +, IN- -> load side (shunt in series, high side)
#   INA226 VS  -> Pico 3V3 (NOT the 12V rail), GND -> common ground
#   INA226 SDA -> GP8, SCL -> GP9   (I2C0)   addr 0x40 (A0=A1=GND)
#
# Telemetry line (Pico -> Orin), integer fields for trivial parsing:
#   B <t_ms> <mV> <mA> <mW> <soc_pct> <flags>
#     mV  = bus millivolts       mA = pack milliamps (+discharge / -charge)
#     mW  = milliwatts           soc_pct = 0..100    flags bit0=UV bit1=OC

import machine
from machine import I2C, Pin
import time

# ---------------- CONFIG ----------------
I2C_ID       = 0
SDA_PIN      = 8
SCL_PIN      = 9
INA_ADDR     = None          # None = auto-detect (scans 0x40..0x4F for the INA226 chip ID)

R_SHUNT      = 0.002          # ohms — check the module's "R002" marking
CURRENT_LSB  = 0.001          # 1 mA per LSB (sets resolution + max range)
# CAL = 0.00512 / (CURRENT_LSB * R_SHUNT)
CAL_REG      = int(0.00512 / (CURRENT_LSB * R_SHUNT))   # = 2560 for 2mR / 1mA

# Pack: 3S Li-ion (3x 18650 in series). Full 12.6V (4.2V/cell), nominal ~11.1V, empty ~9.0V.
PACK_CAP_AH  = 3.0           # amp-hours (one 18650's capacity; series doesn't add Ah)
CELLS        = 3
UV_WARN_V    = 10.2          # 3.40 V/cell — start warning
UV_CUT_V     = 9.3           # 3.10 V/cell — near BMS cutoff (Li-ion floor ~3.0V/cell)
OC_WARN_A    = 8.0           # over-current warning threshold (A)
TRUST_CURRENT= False         # INA226 shunt-sense reads bogus idle current -> SOC from voltage only.
                             # Set True once R_SHUNT is calibrated to re-enable coulomb-count + OC flag.
# With no trustworthy current we can't IR-compensate load sag, so SOC is taken from an estimate of the
# RESTED pack voltage: peak-hold toward higher (less-loaded) readings, decay slowly for true discharge.
VREST_DECAY_VPS = 0.0012     # max fall of the rested-V estimate (V/s) ~= a full 3.6V drop over ~50 min
# Over-discharge guard (the Pico is powered from the PACK, so it keeps draining when the Orin is off).
# When the RESTED pack voltage is this low, the Pico hibernates (deep-sleep) to cut its own draw, waking
# periodically to re-check; it resumes normal ops once charged back above the EXIT threshold.
LOWPOWER_ENTER_V   = 9.6     # 3.20 V/cell rested -> hibernate (protects cells; above the 9.3V cutoff)
LOWPOWER_EXIT_V    = 10.8    # 3.60 V/cell -> pack is charging again -> resume normal operation
LOWPOWER_SLEEP_MS  = 60000   # deep-sleep interval between voltage re-checks
LOWPOWER_BOOT_WIN_MS = 3000  # responsive window each (re)boot BEFORE the check, so mpremote can reflash

# 3S Li-ion resting open-circuit voltage -> SOC (piecewise, volts:soc%) = per-cell OCV x3
_OCV = ((12.60,100),(12.30,90),(12.00,80),(11.79,70),(11.61,60),(11.40,50),
        (11.19,40),(11.01,30),(10.80,20),(10.50,10),(10.20,5),(9.00,0))

# INA226 register map
_REG_CFG, _REG_SHV, _REG_BUSV, _REG_PWR, _REG_CUR, _REG_CAL = 0,1,2,3,4,5
_REG_MFR, _REG_DIE = 0xFE, 0xFF


_INA226_MFR = 0x5449         # 'TI'
_INA226_DIE = 0x2260


def find_ina226(i2c):
    """Scan 0x40..0x4F for a chip whose mfr-ID register reads as an INA226. Returns addr or None."""
    present = i2c.scan()
    for a in range(0x40, 0x50):
        if a not in present:
            continue
        try:
            d = i2c.readfrom_mem(a, _REG_MFR, 2)
            if ((d[0] << 8) | d[1]) == _INA226_MFR:
                return a
        except OSError:
            pass
    return None


class INA226:
    def __init__(self, i2c, addr=INA_ADDR):
        self.i2c = i2c
        if addr is None:
            addr = find_ina226(i2c)
        self.addr = addr
        self.ok = False
        if addr is None:
            return
        try:
            # config: avg=16, Vbus/Vshunt conv=1.1ms, mode=shunt+bus continuous
            self._w16(_REG_CFG, 0x4527)
            self._w16(_REG_CAL, CAL_REG)
            self.ok = True
        except OSError:
            self.ok = False

    def _w16(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes(((val >> 8) & 0xFF, val & 0xFF)))

    def _r16(self, reg):
        d = self.i2c.readfrom_mem(self.addr, reg, 2)
        return (d[0] << 8) | d[1]

    @staticmethod
    def _s16(v):
        return v - 65536 if v & 0x8000 else v

    def bus_v(self):
        return self._r16(_REG_BUSV) * 1.25e-3            # 1.25 mV/LSB

    def current_a(self):
        return self._s16(self._r16(_REG_CUR)) * CURRENT_LSB

    def power_w(self):
        return self._r16(_REG_PWR) * 25.0 * CURRENT_LSB  # 25 * current_LSB per LSB


def _soc_from_v(v):
    """Coarse SOC (0..1) from resting pack voltage via piecewise-linear OCV table."""
    if v >= _OCV[0][0]:
        return 1.0
    if v <= _OCV[-1][0]:
        return 0.0
    for i in range(len(_OCV) - 1):
        v_hi, s_hi = _OCV[i]
        v_lo, s_lo = _OCV[i + 1]
        if v_lo <= v <= v_hi:
            f = (v - v_lo) / (v_hi - v_lo)
            return (s_lo + f * (s_hi - s_lo)) / 100.0
    return 0.5


class PackMonitor:
    """INA226 wrapper: coulomb-counting SOC seeded from voltage, plus telem line.

    Sign convention: +current = discharge (battery delivering), -current = charge.
    """
    def __init__(self, i2c=None):
        if i2c is None:
            i2c = I2C(I2C_ID, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN), freq=400_000)
        self.ina = INA226(i2c)
        self.v = 0.0
        self.a = 0.0
        self.w = 0.0
        self.soc = 1.0
        self.flags = 0
        self._seeded = False
        self._v_rest = 0.0                    # peak-hold estimate of the RESTED pack voltage
        self._cap_as = PACK_CAP_AH * 3600.0   # capacity in amp-seconds

    def update(self, dt):
        """Call every control tick with dt in seconds. Non-fatal on I2C errors."""
        if not self.ina.ok:
            return
        try:
            self.v = self.ina.bus_v()
            self.a = self.ina.current_a()
            self.w = self.ina.power_w()
        except OSError:
            return
        if TRUST_CURRENT:
            # coulomb counting seeded from the first (near-resting) voltage reading
            if not self._seeded:
                self.soc = _soc_from_v(self.v)
                self._seeded = True
            self.soc -= (self.a * dt) / self._cap_as        # discharge drains, charge fills
            if -0.15 < self.a < 0.15:                       # re-anchor to OCV when ~idle
                self.soc = 0.9 * self.soc + 0.1 * _soc_from_v(self.v)
        else:
            # No trustworthy current -> SOC from an estimate of the RESTED voltage, so motor-load sag
            # doesn't make the reading swing/under-read. Peak-hold toward any higher (less-loaded)
            # reading; otherwise decay slowly to follow real discharge.
            if not self._seeded:
                self._v_rest = self.v; self._seeded = True
            if self.v > self._v_rest:
                self._v_rest = self.v
            else:
                self._v_rest -= VREST_DECAY_VPS * dt
                if self._v_rest < self.v:
                    self._v_rest = self.v
            self.soc = _soc_from_v(self._v_rest)
            # SAFETY: if the LOADED voltage sags toward cutoff the pack is nearly empty regardless of the
            # rested estimate -> pull SOC down so the fleet low-battery auto-off fires BEFORE a brownout.
            if self.v <= UV_CUT_V + 0.4:          # ~9.7V under load -> imminent cutoff
                self.soc = min(self.soc, 0.03)
            elif self.v <= UV_WARN_V:             # 10.2V under load -> low
                self.soc = min(self.soc, 0.12)
        if self.soc > 1.0:
            self.soc = 1.0
        elif self.soc < 0.0:
            self.soc = 0.0
        # flags (OC only when the current reading is trusted)
        f = 0
        if self.v <= UV_WARN_V:
            f |= 1
        if TRUST_CURRENT and self.a >= OC_WARN_A:
            f |= 2
        self.flags = f

    def undervoltage_cut(self):
        """True when pack is at/below the safety cutoff — caller should stop motors."""
        return self.ina.ok and self.v <= UV_CUT_V

    def telem_line(self, t_ms):
        return "B %d %d %d %d %d %d" % (
            t_ms, int(self.v * 1000), int(self.a * 1000),
            int(self.w * 1000), int(self.soc * 100 + 0.5), self.flags)


# ---------------- standalone bench demo ----------------
if __name__ == "__main__":
    pm = PackMonitor()
    if not pm.ina.ok:
        print("INA226 not found on I2C0 (SDA=GP%d SCL=GP%d). Check wiring/addr." %
              (SDA_PIN, SCL_PIN))
    else:
        print("INA226 OK at 0x%02X. Reading pack every 0.5s (Ctrl-C to stop)..." % pm.ina.addr)
        last = time.ticks_ms()
        while True:
            now = time.ticks_ms()
            dt = time.ticks_diff(now, last) / 1000.0
            last = now
            pm.update(dt)
            print("%.2f V  %+.3f A  %.2f W  SOC=%d%%  flags=%d  | %s" % (
                pm.v, pm.a, pm.w, int(pm.soc * 100 + 0.5), pm.flags,
                pm.telem_line(now)))
            time.sleep(0.5)
