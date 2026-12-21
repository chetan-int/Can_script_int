from __future__ import annotations

from dataclasses import dataclass, field
import random
from typing import Callable, Optional
from datetime import datetime
from typing import Optional


def _now_ts() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]

#================================================================================
# Utility Functions for Value Clamping and Bit Manipulation
#================================================================================
def _clamp_u8(val: float) -> int:
    return max(0, min(255, int(round(val))))


def _clamp_u16(val: float) -> int:
    return max(0, min(65535, int(round(val))))


def _u8_pair_from_u16(val: int) -> tuple[int, int]:
    v = _clamp_u16(val)
    return (v >> 8) & 0xFF, v & 0xFF


def _u8_pair_from_s16(val: int) -> tuple[int, int]:
    v = max(-32768, min(32767, int(round(val)))) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF


def _step_in_bounds(current: float, delta: float, min_val: float, max_val: float) -> float:
    """Move `current` up or down by `delta` and bounce/clamp within [min_val, max_val]."""
    nxt = current + delta
    if nxt > max_val:
        nxt = max_val - abs(delta) * 0.5
    elif nxt < min_val:
        nxt = min_val + abs(delta) * 0.5
    return max(min_val, min(max_val, nxt))


def _vary(
    base: float,
    spread: float,
    min_val: Optional[float] = None,
    max_val: Optional[float] = None,
) -> float:
    """Apply up/down variance around `base` and clamp to valid bounds."""
    val = base + random.uniform(-spread, spread)
    if min_val is not None:
        val = max(min_val, val)
    if max_val is not None:
        val = min(max_val, val)
    return val


def _bitmap_for_range(start_pid: int, end_pid: int) -> list[int]:
    """Build 4-byte support bitmap for [start_pid .. end_pid]."""
    mask = 0
    for pid in range(start_pid, end_pid + 1):
        if 0x00 <= pid <= 0xC8:
            bit_index = 31 - (pid - start_pid)
            mask |= 1 << bit_index
    return [
        (mask >> 24) & 0xFF,
        (mask >> 16) & 0xFF,
        (mask >> 8) & 0xFF,
        mask & 0xFF,
    ]



#================================================================================
# Vehicle Mode 01 / Mode 02 Data Engine
#================================================================================
@dataclass
class VehicleMode01Engine:
    """
    Encodes OBD-II Mode 01 ($00-$C8) and Mode 02 freeze frame data
    with bidirectional (up/down) changes within bounds on every command and read.
    """
    coolant_c: float = 90.0
    engine_load_pct: float = 34.5
    stft_b1_pct: float = 1.56
    ltft_b1_pct: float = -2.34
    stft_b2_pct: float = 0.78
    ltft_b2_pct: float = -1.56
    fuel_pressure_kpa: float = 276.0
    map_kpa: float = 68.0
    rpm: float = 1500.0
    speed_kmh: float = 60.0
    timing_adv_deg: float = 12.0
    intake_air_c: float = 32.0
    maf_gps: float = 14.25
    throttle_pct: float = 25.1
    runtime_s: int = 1240
    mil_on: bool = False
    dtc_count: int = 0
    cleared_dtc: bool = False
    tick: int = 0

    def step_on_command(self) -> None:
        """Step baselines up or down within valid limits every time a command arrives."""
        self.tick += 1
        self.rpm = _step_in_bounds(self.rpm, random.uniform(-45.0, 45.0), 600.0, 6500.0)
        self.speed_kmh = _step_in_bounds(self.speed_kmh, random.uniform(-2.0, 2.0), 0.0, 220.0)
        self.coolant_c = _step_in_bounds(self.coolant_c, random.uniform(-0.8, 0.8), 50.0, 120.0)
        self.intake_air_c = _step_in_bounds(self.intake_air_c, random.uniform(-0.8, 0.8), 0.0, 80.0)
        self.engine_load_pct = _step_in_bounds(self.engine_load_pct, random.uniform(-2.5, 2.5), 5.0, 95.0)
        self.throttle_pct = _step_in_bounds(self.throttle_pct, random.uniform(-1.5, 1.5), 5.0, 95.0)
        self.maf_gps = _step_in_bounds(self.maf_gps, random.uniform(-0.6, 0.6), 1.0, 120.0)
        self.fuel_pressure_kpa = _step_in_bounds(self.fuel_pressure_kpa, random.uniform(-6.0, 6.0), 150.0, 500.0)
        self.map_kpa = _step_in_bounds(self.map_kpa, random.uniform(-3.0, 3.0), 20.0, 120.0)
        self.timing_adv_deg = _step_in_bounds(self.timing_adv_deg, random.uniform(-1.5, 1.5), -10.0, 45.0)
        self.stft_b1_pct = _step_in_bounds(self.stft_b1_pct, random.uniform(-1.5, 1.5), -25.0, 25.0)
        self.ltft_b1_pct = _step_in_bounds(self.ltft_b1_pct, random.uniform(-0.8, 0.8), -20.0, 20.0)
        self.stft_b2_pct = _step_in_bounds(self.stft_b2_pct, random.uniform(-1.5, 1.5), -25.0, 25.0)
        self.ltft_b2_pct = _step_in_bounds(self.ltft_b2_pct, random.uniform(-0.8, 0.8), -20.0, 20.0)
        self.runtime_s = int(round(_step_in_bounds(float(self.runtime_s), random.uniform(-3.0, 3.0), 100.0, 65000.0)))

    #=============================================================================
    # PID Encoding for Mode 01 (0x00-0xC8) and Mode 02 Freeze Frame
    #=============================================================================
    def encode_mode01_bytes(self, pid_hex: str) -> Optional[str]:
        pid = int(pid_hex, 16)
        if not (0x00 <= pid <= 0xC8):
            return None

        if pid == 0x00:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0x01, 0x20))
        if pid == 0x20:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0x21, 0x40))
        if pid == 0x40:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0x41, 0x60))
        if pid == 0x60:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0x61, 0x80))
        if pid == 0x80:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0x81, 0xA0))
        if pid == 0xA0:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0xA1, 0xC0))
        if pid == 0xC0:
            return " ".join(f"{b:02X}" for b in _bitmap_for_range(0xC1, 0xE0))

        if pid == 0x01:
            cnt = 0 if self.cleared_dtc else min(127, self.dtc_count)
            byte_a = ((0x80 if (self.mil_on and not self.cleared_dtc) else 0x00) | cnt) & 0xFF
            return f"{byte_a:02X} 07 65 04"
        if pid == 0x02:
            return "00 00" if self.cleared_dtc else "01 01"
        if pid == 0x03:
            return "02 00"
        if pid == 0x04:
            load = _vary(self.engine_load_pct, 2.0, 5.0, 95.0)
            return f"{_clamp_u8(load * 255.0 / 100.0):02X}"
        if pid == 0x05:
            ect = _vary(self.coolant_c, 0.8, 50.0, 120.0)
            return f"{_clamp_u8(ect + 40.0):02X}"
        if pid == 0x06:
            stft1 = _vary(self.stft_b1_pct, 1.5, -25.0, 25.0)
            return f"{_clamp_u8((stft1 + 100.0) * 128.0 / 100.0):02X}"
        if pid == 0x07:
            ltft1 = _vary(self.ltft_b1_pct, 0.8, -20.0, 20.0)
            return f"{_clamp_u8((ltft1 + 100.0) * 128.0 / 100.0):02X}"
        if pid == 0x08:
            stft2 = _vary(self.stft_b2_pct, 1.5, -25.0, 25.0)
            return f"{_clamp_u8((stft2 + 100.0) * 128.0 / 100.0):02X}"
        if pid == 0x09:
            ltft2 = _vary(self.ltft_b2_pct, 0.8, -20.0, 20.0)
            return f"{_clamp_u8((ltft2 + 100.0) * 128.0 / 100.0):02X}"
        if pid == 0x0A:
            fp = _vary(self.fuel_pressure_kpa, 6.0, 150.0, 500.0)
            return f"{_clamp_u8(fp / 3.0):02X}"
        if pid == 0x0B:
            mp = _vary(self.map_kpa, 3.0, 20.0, 120.0)
            return f"{_clamp_u8(mp):02X}"
        if pid == 0x0C:
            rpm_val = _vary(self.rpm, 25.0, 600.0, 6500.0)
            a, b = _u8_pair_from_u16(rpm_val * 4.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x0D:
            spd = _vary(self.speed_kmh, 1.5, 0.0, 220.0)
            return f"{_clamp_u8(spd):02X}"
        if pid == 0x0E:
            adv = _vary(self.timing_adv_deg, 1.5, -10.0, 45.0)
            return f"{_clamp_u8((adv + 64.0) * 2.0):02X}"
        if pid == 0x0F:
            iat = _vary(self.intake_air_c, 0.8, 0.0, 80.0)
            return f"{_clamp_u8(iat + 40.0):02X}"
        if pid == 0x10:
            maf = _vary(self.maf_gps, 0.5, 1.0, 120.0)
            a, b = _u8_pair_from_u16(maf * 100.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x11:
            tps = _vary(self.throttle_pct, 1.5, 5.0, 95.0)
            return f"{_clamp_u8(tps * 255.0 / 100.0):02X}"
        if pid == 0x12:
            return f"{_clamp_u8(_vary(1.0, 0.6, 1.0, 4.0)):02X}"
        if pid == 0x13:
            return f"{_clamp_u8(_vary(3.0, 1.0, 1.0, 8.0)):02X}"
        if 0x14 <= pid <= 0x1B:
            o2_v = _vary(0.65, 0.15, 0.05, 1.10)
            o2_t = _vary(0.0, 2.5, -25.0, 25.0)
            volt_byte = _clamp_u8(o2_v * 200.0)
            trim_byte = _clamp_u8((o2_t + 100.0) * 128.0 / 100.0)
            return f"{volt_byte:02X} {trim_byte:02X}"
        if pid == 0x1C:
            return "07"
        if pid == 0x1D:
            return "03"
        if pid == 0x1E:
            return f"{_clamp_u8(_vary(1.0, 1.0, 0.0, 3.0)):02X}"
        if pid == 0x1F:
            rt = int(round(_vary(float(self.runtime_s), 2.0, 100.0, 65000.0)))
            a, b = _u8_pair_from_u16(rt)
            return f"{a:02X} {b:02X}"

        if pid == 0x21:
            dist = 0 if self.cleared_dtc else int(round(_vary(120.0, 5.0, 0.0, 1000.0)))
            a, b = _u8_pair_from_u16(dist)
            return f"{a:02X} {b:02X}"
        if pid == 0x22:
            frp = _vary(350.0, 10.0, 200.0, 600.0)
            a, b = _u8_pair_from_u16(frp / 0.079)
            return f"{a:02X} {b:02X}"
        if pid == 0x23:
            frp_d = _vary(35000.0, 800.0, 20000.0, 80000.0)
            a, b = _u8_pair_from_u16(frp_d / 10.0)
            return f"{a:02X} {b:02X}"
        if 0x24 <= pid <= 0x2B:
            lam = _vary(1.00, 0.025, 0.80, 1.20)
            volts = _vary(3.20, 0.15, 1.50, 4.80)
            la, lb = _u8_pair_from_u16(lam * 32768.0)
            va, vb = _u8_pair_from_u16(volts * 65536.0 / 8.0)
            return f"{la:02X} {lb:02X} {va:02X} {vb:02X}"
        if pid in {0x2C, 0x2E, 0x2F}:
            base_pct = 15.0 if pid == 0x2C else (20.0 if pid == 0x2E else 68.0)
            spread = 1.5 if pid in {0x2C, 0x2E} else 0.5
            pct = _vary(base_pct, spread, 0.0, 100.0)
            return f"{_clamp_u8(pct * 255.0 / 100.0):02X}"
        if pid == 0x2D:
            egr_err = _vary(0.0, 1.5, -25.0, 25.0)
            return f"{_clamp_u8((egr_err + 100.0) * 128.0 / 100.0):02X}"
        if pid == 0x30:
            return f"{_clamp_u8(_vary(5.0, 2.0, 1.0, 15.0)):02X}"
        if pid == 0x31:
            a, b = _u8_pair_from_u16(_vary(450.0, 5.0, 0.0, 65535.0))
            return f"{a:02X} {b:02X}"
        if pid == 0x32:
            evap_pa = _vary(120.0, 20.0, -500.0, 500.0)
            a, b = _u8_pair_from_s16(evap_pa * 4.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x33:
            baro = _vary(101.0, 0.8, 85.0, 106.0)
            return f"{_clamp_u8(baro):02X}"
        if 0x34 <= pid <= 0x3B:
            lam = _vary(1.00, 0.025, 0.80, 1.20)
            curr = _vary(0.0, 0.5, -10.0, 10.0)
            la, lb = _u8_pair_from_u16(lam * 32768.0)
            ca, cb = _u8_pair_from_u16((curr + 128.0) * 256.0)
            return f"{la:02X} {lb:02X} {ca:02X} {cb:02X}"
        if pid in {0x3C, 0x3D, 0x3E, 0x3F}:
            base_t = {0x3C: 480.0, 0x3D: 475.0, 0x3E: 410.0, 0x3F: 405.0}[pid]
            a, b = _u8_pair_from_u16((_vary(base_t, 6.0, 200.0, 800.0) + 40.0) * 10.0)
            return f"{a:02X} {b:02X}"

        if pid == 0x41:
            return "00 07 65 04"
        if pid == 0x42:
            mv = _vary(13.8, 0.15, 11.5, 14.8)
            a, b = _u8_pair_from_u16(mv * 1000.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x43:
            abs_load = _vary(42.0, 2.0, 5.0, 95.0)
            a, b = _u8_pair_from_u16(abs_load * 255.0 / 100.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x44:
            eq = _vary(1.00, 0.02, 0.80, 1.20)
            a, b = _u8_pair_from_u16(eq * 32768.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x45:
            rel_t = _vary(18.0, 1.0, 2.0, 80.0)
            return f"{_clamp_u8(rel_t * 255.0 / 100.0):02X}"
        if pid == 0x46:
            amb = _vary(28.0, 0.8, -10.0, 55.0)
            return f"{_clamp_u8(amb + 40.0):02X}"
        if pid in {0x47, 0x48, 0x49, 0x4A, 0x4B}:
            base_p = self.throttle_pct if pid in {0x47, 0x49} else 16.0
            pct = _vary(base_p, 1.2, 2.0, 95.0)
            return f"{_clamp_u8(pct * 255.0 / 100.0):02X}"
        if pid == 0x4C:
            tac = _vary(24.0, 1.2, 5.0, 90.0)
            return f"{_clamp_u8(tac * 255.0 / 100.0):02X}"
        if pid == 0x4D:
            mins = 0 if self.cleared_dtc else int(round(_vary(45.0, 3.0, 0.0, 500.0)))
            a, b = _u8_pair_from_u16(mins)
            return f"{a:02X} {b:02X}"
        if pid == 0x4E:
            a, b = _u8_pair_from_u16(_vary(320.0, 4.0, 0.0, 65535.0))
            return f"{a:02X} {b:02X}"
        if pid == 0x4F:
            return "01 05 00 C8"
        if pid == 0x50:
            return "19 00 00 00"
        if pid == 0x51:
            return "01"
        if pid == 0x52:
            return f"{_clamp_u8(_vary(10.0, 0.6, 0.0, 85.0) * 255.0 / 100.0):02X}"
        if pid == 0x53:
            a, b = _u8_pair_from_u16(_vary(101.3, 0.8, 80.0, 120.0) * 200.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x54:
            a, b = _u8_pair_from_s16(_vary(50.0, 15.0, -400.0, 400.0))
            return f"{a:02X} {b:02X}"
        if pid in {0x55, 0x56, 0x57, 0x58}:
            t1 = _clamp_u8((_vary(0.0, 1.2, -25.0, 25.0) + 100.0) * 128.0 / 100.0)
            t2 = _clamp_u8((_vary(0.0, 1.2, -25.0, 25.0) + 100.0) * 128.0 / 100.0)
            return f"{t1:02X} {t2:02X}"
        if pid == 0x59:
            a, b = _u8_pair_from_u16(_vary(40000.0, 1000.0, 25000.0, 65000.0) / 10.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x5A:
            return f"{_clamp_u8(_vary(15.0, 1.2, 0.0, 100.0) * 255.0 / 100.0):02X}"
        if pid == 0x5B:
            return f"{_clamp_u8(_vary(88.0, 0.6, 50.0, 100.0) * 255.0 / 100.0):02X}"
        if pid == 0x5C:
            return f"{_clamp_u8(_vary(96.0, 1.0, 60.0, 130.0) + 40.0):02X}"
        if pid == 0x5D:
            a, b = _u8_pair_from_u16((_vary(5.0, 0.8, -10.0, 30.0) + 210.0) * 128.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x5E:
            a, b = _u8_pair_from_u16(_vary(1.45, 0.15, 0.2, 20.0) * 20.0)
            return f"{a:02X} {b:02X}"
        if pid == 0x5F:
            return "01"

        if pid == 0x61:
            return f"{_clamp_u8(_vary(35.0, 2.0, -20.0, 95.0) + 125.0):02X}"
        if pid == 0x62:
            return f"{_clamp_u8(_vary(32.0, 2.0, -20.0, 95.0) + 125.0):02X}"
        if pid == 0x63:
            a, b = _u8_pair_from_u16(_vary(240.0, 8.0, 50.0, 800.0))
            return f"{a:02X} {b:02X}"
        if pid == 0x64:
            return " ".join(f"{_clamp_u8(_vary(v, 2.0, 0.0, 200.0)):02X}" for v in (30, 70, 90, 100, 80))
        if pid == 0x65:
            return f"{_clamp_u8(_vary(1.0, 1.0, 0.0, 3.0)):02X} {_clamp_u8(_vary(1.0, 1.0, 0.0, 3.0)):02X}"
        if pid == 0x66:
            m_hi, m_lo = _u8_pair_from_u16(_vary(self.maf_gps, 0.5, 1.0, 120.0) * 100.0)
            return f"05 {m_hi:02X} {m_lo:02X} {_clamp_u8(_vary(10.0, 3.0, 0.0, 50.0)):02X} 00"
        if pid == 0x67:
            t1 = _clamp_u8(_vary(self.coolant_c, 0.8, 50.0, 120.0) + 40.0)
            t2 = _clamp_u8(_vary(self.coolant_c - 2.0, 0.8, 50.0, 120.0) + 40.0)
            return f"03 {t1:02X} {t2:02X}"
        if pid == 0x68:
            i1 = _clamp_u8(_vary(self.intake_air_c, 0.8, 0.0, 80.0) + 40.0)
            i2 = _clamp_u8(_vary(self.intake_air_c + 1.0, 0.8, 0.0, 80.0) + 40.0)
            return f"03 {i1:02X} {i2:02X}"
        if pid == 0x69:
            return "03 " + " ".join(f"{_clamp_u8(_vary(128.0, 3.0, 60.0, 190.0)):02X}" for _ in range(6))
        if pid == 0x6A:
            return "01 " + " ".join(f"{_clamp_u8(_vary(128.0, 3.0, 60.0, 190.0)):02X}" for _ in range(4))
        if pid == 0x6B:
            return f"01 {_clamp_u8(_vary(140.0, 3.0, 40.0, 250.0)):02X} 8C 8C 8C"
        if pid == 0x6C:
            return "01 " + " ".join(f"{_clamp_u8(_vary(64.0, 2.0, 20.0, 110.0)):02X}" for _ in range(4))
        if pid == 0x6D:
            return f"01 01 {_clamp_u8(_vary(94.0, 3.0, 40.0, 160.0)):02X} 00 00 00 00 00 00 00 00"
        if pid == 0x6E:
            return f"01 01 {_clamp_u8(_vary(94.0, 3.0, 40.0, 160.0)):02X} 00 00 00 00 00 00"
        if pid == 0x6F:
            return f"01 {_clamp_u8(_vary(102.0, 2.5, 50.0, 200.0)):02X} {_clamp_u8(_vary(102.0, 2.5, 50.0, 200.0)):02X}"
        if pid == 0x70:
            return "01 " + " ".join(f"{_clamp_u8(_vary(64.0, 2.0, 20.0, 110.0)):02X}" for _ in range(8))
        if pid == 0x71:
            return "01 " + " ".join(f"{_clamp_u8(_vary(64.0, 2.0, 20.0, 110.0)):02X}" for _ in range(4))
        if pid == 0x72:
            return "01 " + " ".join(f"{_clamp_u8(_vary(64.0, 2.0, 20.0, 110.0)):02X}" for _ in range(4))
        if pid == 0x73:
            b1 = _clamp_u8(_vary(104.0, 3.0, 50.0, 160.0))
            return f"01 00 {b1:02X} 00 {b1:02X}"
        if pid == 0x74:
            t_hi, t_lo = _u8_pair_from_u16(_vary(1500.0, 50.0, 500.0, 8000.0))
            return f"01 {t_hi:02X} {t_lo:02X} 00 00"
        if pid in {0x75, 0x76}:
            return "01 " + " ".join(f"{_clamp_u8(_vary(150.0, 3.0, 80.0, 220.0)):02X}" for _ in range(6))
        if pid == 0x77:
            return "01 " + " ".join(f"{_clamp_u8(_vary(90.0, 2.0, 50.0, 140.0)):02X}" for _ in range(4))
        if pid in {0x78, 0x79}:
            v = _clamp_u8(_vary(132.0, 4.0, 60.0, 200.0))
            return f"01 03 {v:02X} 03 {v:02X} 03 {v:02X} 03 {v:02X}"
        if pid in {0x7A, 0x7B}:
            b = _clamp_u8(_vary(32.0, 3.0, 10.0, 80.0))
            return f"01 00 {b:02X} 00 {b:02X} 00 {b:02X}"
        if pid == 0x7C:
            v = _clamp_u8(_vary(32.0, 3.0, 10.0, 80.0))
            return f"01 03 {v:02X} 03 {v:02X} 03 {v:02X} 03 {v:02X}"
        if pid in {0x7D, 0x7E}:
            return f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0x7F:
            a, b = _u8_pair_from_u16(_vary(1240.0, 5.0, 100.0, 65000.0))
            return f"01 00 00 {a:02X} {b:02X} 00 00 00 00 00 00 00 00"

        if pid in {0x81, 0x82}:
            return f"01 00 00 01 00 00 00 {_clamp_u8(_vary(2.0, 1.0, 0.0, 10.0)):02X} 00"
        if pid == 0x83:
            v = _clamp_u8(_vary(100.0, 3.0, 50.0, 160.0))
            return f"01 00 {v:02X} 00 {v:02X} 00 00 00 00"
        if pid == 0x84:
            return f"{_clamp_u8(_vary(55.0, 1.2, 20.0, 120.0) + 40.0):02X}"
        if pid == 0x85:
            return f"00 {_clamp_u8(_vary(128.0, 4.0, 60.0, 200.0)):02X}"
        if pid == 0x86:
            return f"01 00 {_clamp_u8(_vary(10.0, 2.0, 0.0, 40.0)):02X} 00 00"
        if pid == 0x87:
            v = _clamp_u8(_vary(68.0, 2.0, 30.0, 120.0))
            return f"01 00 {v:02X} 00 {v:02X}"
        if pid in {0x88, 0x89, 0x8A}:
            return f"01 00 00 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X} 00"
        if pid == 0x8B:
            return f"01 00 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0x8C:
            return f"01 {_clamp_u8(_vary(128.0, 3.0, 60.0, 190.0)):02X} 00 00 00 00 00"
        if pid == 0x8D:
            return f"{_clamp_u8(_vary(20.0, 1.0, 0.0, 100.0) * 255.0 / 100.0):02X}"
        if pid == 0x8E:
            return f"{_clamp_u8(_vary(8.0, 1.0, -20.0, 60.0) + 125.0):02X}"
        if pid == 0x8F:
            v = _clamp_u8(_vary(5.0, 2.0, 0.0, 25.0))
            return f"01 00 {v:02X} 00 {v:02X} 00 00"
        if pid in {0x90, 0x93}:
            return f"00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0x91:
            return f"00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0x92:
            return f"01 {_clamp_u8(_vary(64.0, 3.0, 20.0, 120.0)):02X}"
        if pid == 0x94:
            return f"01 {_clamp_u8(_vary(64.0, 3.0, 20.0, 120.0)):02X} 00 00 00 00 00 00 00 00 00 00"
        if pid == 0x98:
            return f"{_clamp_u8(_vary(100.0, 4.0, 10.0, 250.0)):02X} {_clamp_u8(_vary(100.0, 3.0, 20.0, 200.0)):02X}"
        if pid == 0x99:
            return f"01 {_clamp_u8(_vary(2.0, 1.0, 0.0, 10.0)):02X} 00 00 00 00 00 00 00"
        if pid == 0x9A:
            soc = _clamp_u8(_vary(80.0, 0.8, 10.0, 100.0) * 255.0 / 100.0)
            return f"00 00 00 00 00 {soc:02X}"
        if pid in {0x9B, 0x9D}:
            return f"01 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0x9C:
            return "01 " + " ".join(f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}" for _ in range(16))
        if pid in {0x9E, 0x9F}:
            return f"01 00 00 00 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"

        if pid == 0xA1:
            v = _clamp_u8(_vary(80.0, 2.0, 30.0, 140.0))
            return f"01 00 {v:02X} 00 {v:02X} 00 00 00 00"
        if pid == 0xA2:
            a, b = _u8_pair_from_u16(_vary(12.5, 0.8, 1.0, 50.0) * 32.0)
            return f"{a:02X} {b:02X}"
        if pid == 0xA3:
            return f"01 00 00 00 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xA4:
            a, b = _u8_pair_from_u16(_vary(1000.0, 15.0, 100.0, 5000.0))
            return f"00 {a:02X} {b:02X}"
        if pid == 0xA5:
            return f"01 {_clamp_u8(_vary(16.0, 2.0, 2.0, 60.0)):02X} 00 00"
        if pid == 0xA6:
            km_tenths = (12450 + 10) #int(_vary(12450.5, 0.8, 0.0, 999999.0) * 10)
            b0 = (km_tenths >> 24) & 0xFF
            b1 = (km_tenths >> 16) & 0xFF
            b2 = (km_tenths >> 8) & 0xFF
            b3 = km_tenths & 0xFF
            return f"{b0:02X} {b1:02X} {b2:02X} {b3:02X}"
        if pid in {0xA7, 0xA8}:
            base_v = 50 if pid == 0xA7 else 48
            v = _clamp_u8(_vary(float(base_v), 2.0, 10.0, 100.0))
            return f"00 {v:02X} 00 {v:02X}"
        if pid == 0xA9:
            return f"00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xAA:
            return f"{_clamp_u8(_vary(50.0, 0.8, 0.0, 100.0) * 255.0 / 100.0):02X}"
        if pid in {0xAB, 0xAC}:
            v = _clamp_u8(_vary(88.0, 2.0, 30.0, 150.0))
            return f"01 02 {v:02X} 02 {v:02X} 02 {v:02X}"
        if pid == 0xAD:
            return f"00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xAE:
            return f"01 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xAF:
            return f"01 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xB0:
            return "01 " + " ".join(f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}" for _ in range(15))
        if pid in {0xB1, 0xBD, 0xBE}:
            return f"01 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xB2:
            return f"01 00 00 00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid in {0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC, 0xBF}:
            if pid == 0xB3:
                a, b = _u8_pair_from_u16(_vary(3600.0, 40.0, 500.0, 10000.0))
                return f"{a:02X} {b:02X} 00 00"
            if pid == 0xB4:
                return f"{_clamp_u8(_vary(128.0, 3.0, 60.0, 190.0)):02X} 00 00 00"
            if pid == 0xB7:
                c1 = _clamp_u8(_vary(65.0, 2.0, 40.0, 90.0))
                return f"{c1:02X} {c1:02X} 00 00"
            return f"00 00 00 {_clamp_u8(_vary(2.0, 2.0, 0.0, 10.0)):02X}"
        if pid == 0xB8:
            v = _clamp_u8(_vary(116.0, 3.0, 60.0, 180.0))
            return f"01 0E {v:02X} 0E {v:02X} 0E {v:02X}"

        if pid in {0xC1, 0xC2}:
            return f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 15.0)):02X}"
        if pid in {0xC3, 0xC4, 0xC7, 0xC8}:
            return " ".join(f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 15.0)):02X}" for _ in range(8))
        if pid == 0xC5:
            return " ".join(f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 15.0)):02X}" for _ in range(4))
        if pid == 0xC6:
            return " ".join(f"{_clamp_u8(_vary(2.0, 2.0, 0.0, 15.0)):02X}" for _ in range(7))

        return "00"
    
    def encode_mode02_bytes(self, pid_hex: str, frame_hex: str = "00") -> Optional[str]:
        """Encodes Mode 02 (freeze frame) data for any requested PID 0x00..0xC8."""
        pid = int(pid_hex, 16)
        _ = int(frame_hex, 16)
        if not (0x00 <= pid <= 0xC8):
            return None
        if pid == 0x02:
            return "00 00" if self.cleared_dtc else "01 03"
        return self.encode_mode01_bytes(pid_hex)

    # def encode_mode22_bytes(self, pid_hex: str) -> Optional[str]:
    #     pid = int(pid_hex, 16)
    #     if not (0xF400 <= pid <= 0xF4FF):
    #         return None
      
    #     if pid == 0xF40C:
    #         km_tenths = (12450 + 10) 
    #         b0 = (km_tenths >> 24) & 0xFF
    #         b1 = (km_tenths >> 16) & 0xFF
    #         b2 = (km_tenths >> 8) & 0xFF
    #         b3 = km_tenths & 0xFF
    #         return f"{b0:02X} {b1:02X} {b2:02X} {b3:02X}"

    #============================================================================
    #
    #============================================================================

@dataclass
class State:
    version: str = "v1.5"
    echo: bool = True
    linefeeds: bool = False
    headers: bool = False
    memory: bool = True
    low_power: bool = False
    responses: bool = True
    adaptive_timing: int = 1
    can_auto_format: bool = True
    flow_control: bool = True
    silent_monitoring: bool = False
    show_dlc: bool = False
    long_messages: bool = False

    protocol_code: str = "6"
    saved_protocol: str = "6"
    bitrate: int = 500000
    pb_override_bitrate: Optional[int] = None
    header: str = "7DF"
    tester_address: str = "F1"
    cra_filter: Optional[str] = None
    mr_address: Optional[str] = None
    mt_address: Optional[str] = None
    cf_filter: str = "000"
    cm_mask: str = "7FF"
    cea_address: Optional[str] = None
    priority_bits: str = "06"
    timeout_hex: str = "32"
    baud_divisor_hex: str = "1A"
    baud_timeout_hex: str = "FF"
    voltage_raw: float = 12.6
    voltage_cal_offset: float = 0.0
    ignition_on: bool = True
    last_buffer: str = "01 0C"
    last_command: Optional[str] = None
    pid_engine: VehicleMode01Engine = field(default_factory=VehicleMode01Engine)
    handlers: dict[str, Callable[[str], str]] = field(default_factory=dict)

    @property
    def voltage(self) -> float:
        varied = _vary(self.voltage_raw, 0.12, 11.5, 14.8)
        return max(0.0, round(varied + self.voltage_cal_offset, 2))


@dataclass
class ChannelResponderConfig:
    channel: int
    name: str
    std_resp_id: int = 0x7E8
    ext_resp_id: int = 0x18DAF111
    allowed_service_ids: set[int] = field(default_factory=lambda: {0x01, 0x02})
    # Optional: restrict supported PIDs per channel (None = allow all supported PIDs)
    allowed_pids: Optional[set[int]] = None
    state: State = field(default_factory=State)