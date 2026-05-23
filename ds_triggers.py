#!/usr/bin/env python3
"""
ds_triggers.py  

Thanks for Nielk1's RE
"""

import hid
import struct
import threading
import time
from typing import Optional

# DualSense USB identifiers
DS_VENDOR_ID  = 0x054C
DS_PRODUCT_ID = 0x0CE6

# Effect type bytes 
_OFF                = 0x05
_FEEDBACK           = 0x21
_WEAPON             = 0x25
_VIBRATION          = 0x26
_BOW                = 0x22
_GALLOPING          = 0x23
_MACHINE            = 0x27
_SIMPLE_FEEDBACK    = 0x01
_SIMPLE_WEAPON      = 0x02
_SIMPLE_VIBRATION   = 0x06
_LIMITED_FEEDBACK   = 0x11
_LIMITED_WEAPON     = 0x12

# USB Output Report 0x02 layout
#
#  Byte  0    : Report ID (0x02)
#  Byte  1    : Feature flags lo  (0xFF = enable everything)
#  Byte  2    : Feature flags hi  (0xF7)
#  Byte  3    : Right rumble motor (legacy, keep 0)
#  Byte  4    : Left  rumble motor (legacy, keep 0)
#  Byte  5    : Headphone volume
#  Byte  6    : Speaker volume
#  Byte  7    : Microphone volume
#  Byte  8    : Audio settings flags
#  Byte  9    : Mute LED
#  Byte 10    : Power-save control
#  Bytes 11-21: RIGHT trigger effect  (11 bytes)
#  Bytes 22-32: LEFT  trigger effect  (11 bytes)
#  Bytes 33-47: LED / misc (we leave at 0)
#
REPORT_LEN = 48   # including report-ID byte at index 0

_FEAT_LO   = 0x0C  # 0x04 (Right Trigger) | 0x08 (Left Trigger)
_FEAT_HI   = 0x00  # Do not modify LEDs, Mic, or Power


class DualSense:
    """Manages the HID connection and report construction for DualSense trigger effects."""

    # Offsets into the 48-byte output report for each trigger's 11-byte block
    R_TRIG = 11
    L_TRIG = 22

    def __init__(self):
        self._dev: Optional[hid.device] = None
        self._lock = threading.Lock()
        self.report = bytearray(REPORT_LEN)
        self._init_report()

    # ── Connection ──────────────────────────────────────────────────────────

    def connect(self) -> bool:
        """Find and open the first DualSense via USB. Returns True on success."""
        devices = hid.enumerate(DS_VENDOR_ID, DS_PRODUCT_ID)
        if not devices:
            print("[DS] No DualSense found.")
            return False

        # Prefer USB over Bluetooth (usage_page 0xFF00 = vendor, path contains 'USB')
        path = devices[0]['path']
        for d in devices:
            if b'USB' in d['path'] or d.get('usage_page', 0) == 0xFF00:
                path = d['path']
                break

        self._dev = hid.device()
        self._dev.open_path(path)
        self._dev.set_nonblocking(1)
        print(f"[DS] Connected: {self._dev.get_manufacturer_string()} "
              f"{self._dev.get_product_string()}")
        return True

    def close(self):
        """Release the HID device and reset triggers."""
        if self._dev:
            TriggerEffect.off(self.report, self.R_TRIG)
            TriggerEffect.off(self.report, self.L_TRIG)
            self.send()
            self._dev.close()
            self._dev = None

    # Helpers

    def _init_report(self):
        self.report[:] = bytearray(REPORT_LEN)
        self.report[0] = 0x02     # USB report ID
        self.report[1] = _FEAT_LO
        self.report[2] = _FEAT_HI
        # Pre-apply Off to both triggers
        TriggerEffect.off(self.report, self.R_TRIG)
        TriggerEffect.off(self.report, self.L_TRIG)

    def send(self) -> bool:
        """Write the current report to the controller. Thread-safe."""
        if not self._dev:
            return False
        with self._lock:
            try:
                self._dev.write(bytes(self.report))
                return True
            except Exception as e:
                print(f"[DS] HID write error: {e}")
                return False


# Effect generators 

class TriggerEffect:
    """Static methods to write various trigger effects into a report buffer."""

    # Official effects

    @staticmethod
    def off(report: bytearray, offset: int) -> bool:
        """Turn the trigger effect off and return the trigger to neutral."""
        report[offset +  0] = _OFF
        for i in range(1, 11):
            report[offset + i] = 0x00
        return True

    @staticmethod
    def feedback(report: bytearray, offset: int,
                 position: int, strength: int) -> bool:
        """
        Constant resistance from *position* (0-9) onwards.
        strength: 0-8  (0 → off)
        """
        if not (0 <= position <= 9):   return False
        if not (0 <= strength <= 8):   return False
        if strength == 0:
            return TriggerEffect.off(report, offset)

        force_value = (strength - 1) & 0x07
        force_zones: int = 0
        active_zones: int = 0
        for i in range(position, 10):
            force_zones  |= force_value << (3 * i)
            active_zones |= 1 << i

        report[offset +  0] = _FEEDBACK
        report[offset +  1] = (active_zones >>  0) & 0xFF
        report[offset +  2] = (active_zones >>  8) & 0xFF
        report[offset +  3] = (force_zones  >>  0) & 0xFF
        report[offset +  4] = (force_zones  >>  8) & 0xFF
        report[offset +  5] = (force_zones  >> 16) & 0xFF
        report[offset +  6] = (force_zones  >> 24) & 0xFF
        report[offset +  7] = 0x00
        report[offset +  8] = 0x00
        report[offset +  9] = 0x00
        report[offset + 10] = 0x00
        return True

    @staticmethod
    def weapon(report: bytearray, offset: int,
               start: int, end: int, strength: int) -> bool:
        """
        Resistance from *start* to *end* then releases 
        start:    2-7
        end:      start+1 to 8
        strength: 0-8
        """
        if not (2 <= start <= 7):   return False
        if end > 8 or end <= start: return False
        if not (0 <= strength <= 8): return False
        if strength == 0:
            return TriggerEffect.off(report, offset)

        zones = (1 << start) | (1 << end)
        report[offset +  0] = _WEAPON
        report[offset +  1] = (zones >> 0) & 0xFF
        report[offset +  2] = (zones >> 8) & 0xFF
        report[offset +  3] = strength - 1          # packed into 3 bits
        for i in range(4, 11):
            report[offset + i] = 0x00
        return True

    @staticmethod
    def vibration(report: bytearray, offset: int,
                  position: int, amplitude: int, frequency: int) -> bool:
        """
        Vibration beyond *position*.
        position:  0-9
        amplitude: 0-8  (0 → off)
        frequency: 0-255 Hz
        """
        if not (0 <= position  <= 9):   return False
        if not (0 <= amplitude <= 8):   return False
        if amplitude == 0 or frequency == 0:
            return TriggerEffect.off(report, offset)

        strength_value = (amplitude - 1) & 0x07
        amp_zones: int  = 0
        active_zones: int = 0
        for i in range(position, 10):
            amp_zones    |= strength_value << (3 * i)
            active_zones |= 1 << i

        report[offset +  0] = _VIBRATION
        report[offset +  1] = (active_zones >>  0) & 0xFF
        report[offset +  2] = (active_zones >>  8) & 0xFF
        report[offset +  3] = (amp_zones    >>  0) & 0xFF
        report[offset +  4] = (amp_zones    >>  8) & 0xFF
        report[offset +  5] = (amp_zones    >> 16) & 0xFF
        report[offset +  6] = (amp_zones    >> 24) & 0xFF
        report[offset +  7] = 0x00
        report[offset +  8] = 0x00
        report[offset +  9] = frequency & 0xFF
        report[offset + 10] = 0x00
        return True

    @staticmethod
    def multiple_position_feedback(report: bytearray, offset: int,
                                   strength: list) -> bool:
        """
        Independent resistance per zone (10 zones, strength[i] in 0-8).
        """
        if len(strength) != 10: return False
        if not any(strength):
            return TriggerEffect.off(report, offset)

        force_zones: int  = 0
        active_zones: int = 0
        for i, s in enumerate(strength):
            if s > 8: return False
            if s > 0:
                force_zones  |= ((s - 1) & 0x07) << (3 * i)
                active_zones |= 1 << i

        report[offset +  0] = _FEEDBACK
        report[offset +  1] = (active_zones >>  0) & 0xFF
        report[offset +  2] = (active_zones >>  8) & 0xFF
        report[offset +  3] = (force_zones  >>  0) & 0xFF
        report[offset +  4] = (force_zones  >>  8) & 0xFF
        report[offset +  5] = (force_zones  >> 16) & 0xFF
        report[offset +  6] = (force_zones  >> 24) & 0xFF
        report[offset +  7] = 0x00
        report[offset +  8] = 0x00
        report[offset +  9] = 0x00
        report[offset + 10] = 0x00
        return True

    @staticmethod
    def slope_feedback(report: bytearray, offset: int,
                       start: int, end: int,
                       start_strength: int, end_strength: int) -> bool:
        """
        Linear ramp of resistance from *start* to *end*.
        start/end:       0-9 (end > start)
        start/end_strength: 1-8
        """
        if not (0 <= start <= 8):           return False
        if end > 9 or end <= start:         return False
        if not (1 <= start_strength <= 8):  return False
        if not (1 <= end_strength   <= 8):  return False

        strength = [0] * 10
        slope = (end_strength - start_strength) / (end - start)
        for i in range(10):
            if start <= i <= end:
                strength[i] = round(start_strength + slope * (i - start))
            elif i > end:
                strength[i] = end_strength
        return TriggerEffect.multiple_position_feedback(report, offset, strength)

    @staticmethod
    def multiple_position_vibration(report: bytearray, offset: int,
                                    frequency: int, amplitude: list) -> bool:
        """
        Per-zone vibration amplitude at one frequency.
        frequency: 0-255 Hz
        amplitude: list of 10 values, each 0-8
        """
        if len(amplitude) != 10: return False
        if frequency == 0 or not any(amplitude):
            return TriggerEffect.off(report, offset)

        strength_zones: int = 0
        active_zones: int   = 0
        for i, a in enumerate(amplitude):
            if a > 8: return False
            if a > 0:
                strength_zones |= ((a - 1) & 0x07) << (3 * i)
                active_zones   |= 1 << i

        report[offset +  0] = _VIBRATION
        report[offset +  1] = (active_zones   >>  0) & 0xFF
        report[offset +  2] = (active_zones   >>  8) & 0xFF
        report[offset +  3] = (strength_zones >>  0) & 0xFF
        report[offset +  4] = (strength_zones >>  8) & 0xFF
        report[offset +  5] = (strength_zones >> 16) & 0xFF
        report[offset +  6] = (strength_zones >> 24) & 0xFF
        report[offset +  7] = 0x00
        report[offset +  8] = 0x00
        report[offset +  9] = frequency & 0xFF
        report[offset + 10] = 0x00
        return True

    # Unofficial effects 

    @staticmethod
    def bow(report: bytearray, offset: int,
            start: int, end: int,
            strength: int, snap_force: int) -> bool:
        """
        Like Weapon but with a snap-back force.
        start/end:   0-8  (end > start)
        strength:    0-8
        snap_force:  0-8
        """
        if not (0 <= start <= 8):              return False
        if end > 8 or end <= start:            return False
        if not (0 <= strength   <= 8):         return False
        if not (0 <= snap_force <= 8):         return False
        if end == 0 or strength == 0 or snap_force == 0:
            return TriggerEffect.off(report, offset)

        zones = (1 << start) | (1 << end)
        force_pair = (((strength  - 1) & 0x07) << 0) | \
                     (((snap_force - 1) & 0x07) << 3)

        report[offset +  0] = _BOW
        report[offset +  1] = (zones      >> 0) & 0xFF
        report[offset +  2] = (zones      >> 8) & 0xFF
        report[offset +  3] = (force_pair >> 0) & 0xFF
        report[offset +  4] = (force_pair >> 8) & 0xFF
        for i in range(5, 11):
            report[offset + i] = 0x00
        return True

    @staticmethod
    def galloping(report: bytearray, offset: int,
                  start: int, end: int,
                  first_foot: int, second_foot: int,
                  frequency: int) -> bool:
        """
        Rhythmic galloping oscillation.
        start/end:    0-9 (end > start)
        first_foot:   0-6
        second_foot:  first_foot+1 to 7
        frequency:    0-255 Hz
        """
        if not (0 <= start <= 8):              return False
        if end > 9 or end <= start:            return False
        if second_foot > 7:                    return False
        if first_foot  > 6:                    return False
        if first_foot >= second_foot:          return False
        if frequency == 0:
            return TriggerEffect.off(report, offset)

        zones = (1 << start) | (1 << end)
        time_ratio = ((second_foot & 0x07) << 0) | ((first_foot & 0x07) << 3)

        report[offset +  0] = _GALLOPING
        report[offset +  1] = (zones      >> 0) & 0xFF
        report[offset +  2] = (zones      >> 8) & 0xFF
        report[offset +  3] = (time_ratio >> 0) & 0xFF
        report[offset +  4] = frequency & 0xFF
        for i in range(5, 11):
            report[offset + i] = 0x00
        return True

    @staticmethod
    def machine(report: bytearray, offset: int,
                start: int, end: int,
                amplitude_a: int, amplitude_b: int,
                frequency: int, period: int) -> bool:
        """
        Vibration oscillating between two amplitudes.
        start/end:     0-9  (end > start)
        amplitude_a/b: 0-7
        frequency:     0-255 Hz
        period:        oscillation period in tenths of a second
        """
        if not (0 <= start <= 8):          return False
        if end > 9 or end <= start:        return False
        if amplitude_a > 7:                return False
        if amplitude_b > 7:                return False
        if frequency == 0:
            return TriggerEffect.off(report, offset)

        zones = (1 << start) | (1 << end)
        strength_pair = ((amplitude_a & 0x07) << 0) | \
                        ((amplitude_b & 0x07) << 3)

        report[offset +  0] = _MACHINE
        report[offset +  1] = (zones         >> 0) & 0xFF
        report[offset +  2] = (zones         >> 8) & 0xFF
        report[offset +  3] = (strength_pair >> 0) & 0xFF
        report[offset +  4] = frequency & 0xFF
        report[offset +  5] = period    & 0xFF
        for i in range(6, 11):
            report[offset + i] = 0x00
        return True

    # Simple effects

    @staticmethod
    def simple_vibration(report: bytearray, offset: int,
                         position: int, amplitude: int, frequency: int) -> bool:
        """
        Simple vibration (opcode 0x06) — present on all known firmware.
        Use this instead of Machine for maximum compatibility.
        position:  0-255
        amplitude: 0-255  (255 = strongest)
        frequency: 0-255 Hz  (0 = off)
        """
        if frequency == 0 or amplitude == 0:
            return TriggerEffect.off(report, offset)
        report[offset +  0] = _SIMPLE_VIBRATION
        report[offset +  1] = frequency & 0xFF
        report[offset +  2] = amplitude & 0xFF
        report[offset +  3] = position  & 0xFF
        for i in range(4, 11):
            report[offset + i] = 0x00
        return True

    @staticmethod
    def simple_feedback(report: bytearray, offset: int,
                        position: int, strength: int) -> bool:
        """Simple feedback (opcode 0x01) — no range validation, good for quick tests."""
        report[offset +  0] = _SIMPLE_FEEDBACK
        report[offset +  1] = position & 0xFF
        report[offset +  2] = strength & 0xFF
        for i in range(3, 11):
            report[offset + i] = 0x00
        return True


# Helpers

def dump_effect(report: bytearray, offset: int, label: str = ""):
    """Print the 11 raw bytes of a trigger effect block for debugging."""
    block = report[offset: offset + 11]
    opcode_names = {
        0x05: 'Off', 0x21: 'Feedback', 0x25: 'Weapon', 0x26: 'Vibration',
        0x22: 'Bow', 0x23: 'Galloping', 0x27: 'Machine',
        0x01: 'Simple_Feedback', 0x02: 'Simple_Weapon', 0x06: 'Simple_Vibration',
        0x11: 'Limited_Feedback', 0x12: 'Limited_Weapon',
    }
    name = opcode_names.get(block[0], f'Unknown(0x{block[0]:02X})')
    hex_str = ' '.join(f'{b:02X}' for b in block)
    tag = f'[{label}] ' if label else ''
    print(f"  {tag}Opcode={name}  bytes=[{hex_str}]")

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def feedback_from_float(report, offset, position_01: float, strength_01: float):
    """Apply Feedback using normalised [0-1] inputs."""
    pos = round(clamp(position_01, 0, 1) * 9)
    str_ = round(clamp(strength_01, 0, 1) * 8)
    TriggerEffect.feedback(report, offset, pos, str_)

def vibration_from_float(report, offset,
                          position_01: float, amplitude_01: float,
                          frequency: int):
    """Apply Vibration using normalised [0-1] position and amplitude."""
    pos = round(clamp(position_01, 0, 1) * 9)
    amp = round(clamp(amplitude_01, 0, 1) * 8)
    TriggerEffect.vibration(report, offset, pos, amp, frequency)


# Test

if __name__ == "__main__":
    import sys

    ds = DualSense()
    if not ds.connect():
        sys.exit(1)

    R = ds.R_TRIG
    L = ds.L_TRIG

    def run(name, ok, dump_offset=None, hold=1.5):
        status = 'OK' if ok else 'FAILED VALIDATION'
        print(f"  > {name}  [{status}]")
        if dump_offset is not None:
            dump_effect(ds.report, dump_offset, name)
        ds.send()
        time.sleep(hold)

    TriggerEffect.off(ds.report, R); TriggerEffect.off(ds.report, L)
    run("Off (baseline)", True)

    run("Feedback R (pos=2, str=7)",
        TriggerEffect.feedback(ds.report, R, 2, 7))

    run("Feedback L (pos=2, str=7)",
        TriggerEffect.feedback(ds.report, L, 2, 7))

    TriggerEffect.off(ds.report, L)
    run("Weapon R (2->7, str=7)",
        TriggerEffect.weapon(ds.report, R, 2, 7, 7))

    run("Vibration R (pos=0, amp=6, 30Hz)",
        TriggerEffect.vibration(ds.report, R, 0, 6, 30), hold=2.0)

    run("Slope Feedback R (0->9, 1->8)",
        TriggerEffect.slope_feedback(ds.report, R, 0, 9, 1, 8))

    ok = TriggerEffect.machine(ds.report, R, 0, 9, 7, 3, 25, 3)
    run("Machine R (0->9, ampA=7, ampB=3, 25Hz, p=3)", ok, dump_offset=R, hold=2.5)

    ok = TriggerEffect.simple_vibration(ds.report, R, 0, 200, 25)
    run("Simple_Vibration R (pos=0, amp=200, 25Hz)", ok, dump_offset=R, hold=2.5)

    TriggerEffect.off(ds.report, R); TriggerEffect.off(ds.report, L)
    run("Both Off", True)

    ds.close()
    print("Done.")
