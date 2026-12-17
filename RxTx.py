from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from datetime import datetime
import logging
import random
import re
import sys
import threading
import time
from typing import Callable, Optional, Tuple

import can
import libusb_package
# from save.RxTx2 import get_ui_setting
# from save.RxTx2 import get_ui_setting
import usb.core
import usb.util


# ===========================================================================
# Enable/Disable Features 
# ===========================================================================
AUTO_RESPOND_ON_RX: bool = True     # True = reply automatically to incoming OBD/CAN commands
ALLOW_TERMINAL_TX: bool = False     # True = read manual TX frames from terminal; False = responder/RX only
SEND_STARTUP_FRAME: bool = False    # True = send one startup frame on connect

USE_ID: bool = True                 # True = use CAN_ID & treat terminal input as data bytes
CAN_ID: int = 0x18DAF111                 # Hardcoded CAN ID (e.g., * 0x7E8 * / 0x7DF for STD or 0x18DAF10E / 0x18DB33F1 / * 0x18DAF111 * for EXT)
ID_EXTENDED: bool = True           # False = Standard (11-bit); True = Extended (29-bit)
DEFAULT_EXTENDED_ID: bool = False   # Used when USE_ID is False and std/ext is omitted

STARTUP_ID: int = 0x18DAF111
STARTUP_EXTENDED: bool = True
STARTUP_DATA: Tuple[int, ...] = (0x01, 0x0C)

MICROCHIP_VID = 0x04D8
USBCAN_PID = 0x0053
CAN1_CHANNEL = 0
DEFAULT_CHANNEL = CAN1_CHANNEL
USB_POLL_INTERVAL_S = 0.5
DEFAULT_BITRATE: int = 500000
USE_ISOTP_PCI: bool = True
PAD_TO_8: bool = True

USB_IO_LOCK = threading.Lock()
# ===========================================================================

PRINT_LOCK = threading.Lock()
RX_LOCK = threading.Lock()

# ---------------------------------------------------------------------------
# Logging Setup (Terminal + File, from RxTx.py)
# ---------------------------------------------------------------------------
logger = logging.getLogger("usb_can_txrx")
logger.setLevel(logging.INFO)
logger.propagate = False

formatter = logging.Formatter(
    "%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)


class LockedStreamHandler(logging.StreamHandler):
    def emit(self, record: logging.LogRecord) -> None:
        with PRINT_LOCK:
            super().emit(record)


console_handler = LockedStreamHandler(sys.stdout)
console_handler.setFormatter(formatter)

file_handler = logging.FileHandler("can_session_RxTx.log", encoding="utf-8")
file_handler.setFormatter(formatter)

logger.addHandler(console_handler)
logger.addHandler(file_handler)


def log(msg: str) -> None:
    with PRINT_LOCK:
        print(msg, flush=True)


# ---------------------------------------------------------------------------
# USB Device Detection & Frame Helpers 
# ---------------------------------------------------------------------------
def detect_waveshare_usb(vid: int = MICROCHIP_VID, pid: int = USBCAN_PID) -> int:
    backend = libusb_package.get_libusb1_backend()
    dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)

    if dev is None:
        logger.error("Microchip USB-CAN device (%04X:%04X) not found.", vid, pid)
        return 0

    try:
        try:
            manufacturer = usb.util.get_string(dev, dev.iManufacturer) or "Microchip Technology Inc."
        except Exception:
            manufacturer = "Microchip Technology Inc."

        try:
            product = usb.util.get_string(dev, dev.iProduct) or "Chuangxin Tech USBCAN/CANalyst-II"
        except Exception:
            product = "Chuangxin Tech USBCAN/CANalyst-II"

        log(
            f"Connected CAN Device -> Bus {dev.bus:03d} Addr {dev.address:03d} | "
            f"VID:PID 0x{dev.idVendor:04X}:0x{dev.idProduct:04X} | "
            f"{manufacturer} - {product}"
        )
        return 1
    finally:
        usb.util.dispose_resources(dev)


def verify_microchip_can_device() -> None:
    """Verify the Microchip/CANalyst-II USB-CAN device is connected and release pyusb handles."""
    if detect_waveshare_usb(MICROCHIP_VID, USBCAN_PID) == 0:
        raise RuntimeError("Microchip USB-CAN device (04D8:0053) not found.")


def format_frame_log(direction: str, arb_id: int, is_extended: bool, data: bytes, extra_flags: str = "") -> str:
    frame_type = "EXT" if is_extended else "STD"
    id_str = f"0x{arb_id:08X}" if is_extended else f"0x{arb_id:03X}"
    data_hex = " ".join(f"{b:02X}" for b in data) if data else ""
    return f"{direction} [{frame_type}{extra_flags}] ID={id_str} DLC={len(data)} Data=[{data_hex}]"


def format_rx_frame(msg: can.Message) -> str: #converts an incoming can.Message object into a readable RX log line
    extra = ""
    if msg.is_remote_frame:
        extra += " RTR"
    if msg.is_error_frame:
        extra += " ERR"
    return format_frame_log("RX", msg.arbitration_id, msg.is_extended_id, bytes(msg.data), extra)


def _validate_id_and_bytes(arb_id: int, is_extended: bool, byte_tokens: list) -> Tuple[int, bool, bytes]:
    if is_extended:
        if not (0 <= arb_id <= 0x1FFFFFFF):
            raise ValueError("Extended (29-bit) ID must be 0x00000000..0x1FFFFFFF.")
    else:
        if not (0 <= arb_id <= 0x7FF):
            raise ValueError("Standard (11-bit) ID must be 0x000..0x7FF.")

    if len(byte_tokens) > 8:
        raise ValueError("Classic CAN supports up to 8 data bytes.")

    data = bytes(int(b, 16) for b in byte_tokens)
    return arb_id, is_extended, data


def parse_terminal_frame(line: str) -> Tuple[int, bool, bytes]:
    parts = line.strip().split()
    if not parts:
        raise ValueError("Empty input.")

    if USE_ID:
        return _validate_id_and_bytes(CAN_ID, ID_EXTENDED, parts)

    arb_id = int(parts[0], 16)

    if len(parts) == 1:
        is_extended = DEFAULT_EXTENDED_ID
        byte_tokens = []
    elif parts[1].lower() in ("std", "s", "11", "standard", "false"):
        is_extended = False
        byte_tokens = parts[2:]
    elif parts[1].lower() in ("ext", "e", "29", "extended", "true"):
        is_extended = True
        byte_tokens = parts[2:]
    else:
        is_extended = DEFAULT_EXTENDED_ID
        byte_tokens = parts[1:]

    return _validate_id_and_bytes(arb_id, is_extended, byte_tokens)

def select_active_channel(bitrate: int = 500000, wait_s: float = 0.25) -> int:
    """Try channel 0 then 1 by sending OBD 01 00; return the channel that replies."""
    for ch in (0, 1):
        bus = None
        try:
            bus = can.interface.Bus(
                interface="canalystii",
                channel=ch,
                bitrate=bitrate,
            )
            req = can.Message(
                arbitration_id=0x18DB33F1 if ID_EXTENDED else 0x7DF,
                is_extended_id=ID_EXTENDED,
                data=build_isotp_single_frame((0x01, 0x00)),
            )
            bus.send(req, timeout=0.2)

            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline:
                msg = bus.recv(timeout=max(0.02, deadline - time.monotonic()))
                if msg is not None and not getattr(msg, "is_tx", False) and len(msg.data) > 0:
                    return ch
        except Exception:
            pass
        finally:
            if bus is not None:
                try:
                    bus.shutdown()
                except Exception:
                    pass

    return DEFAULT_CHANNEL

def TriggerCANMessage(
    bus: can.BusABC,
    arb_id: int,
    is_extended: bool,
    data: bytes | list[int],
    timeout: float = 0.2,
    channel: Optional[int] = None,
) -> None:
    """Transmit a Standard (11-bit) or Extended (29-bit) CAN frame and log it."""
    use_pci = USE_ISOTP_PCI #bool(get_ui_setting("use_isotp_pci", True))
    pad_8 = PAD_TO_8 #bool(get_ui_setting("pad_to_8", True))

    if use_pci:
        raw_list = list(data)
        if len(raw_list) == 8 and raw_list[0] <= 7 and (1 + raw_list[0]) <= 8:
            tx_bytes = bytes(raw_list)
        else:
            trimmed = raw_list[:7]
            frame = [len(trimmed)] + trimmed
            if pad_8 and len(frame) < 8:
                frame.extend([0x00] * (8 - len(frame)))
            tx_bytes = bytes(frame)
    else:
        tx_bytes = bytes(list(data)[:8])
    # iso_tp_data = build_isotp_single_frame(data)
    msg = can.Message(
        arbitration_id= arb_id, #0x18DAF111,
        is_extended_id=is_extended, #True, #
        data=tx_bytes, #iso_tp_data, #raw_bytes,
        channel=channel,
    )
    # bus.send(msg, timeout=timeout)
    # logger.info(format_frame_log("TX", arb_id, is_extended, iso_tp_data)) #raw_bytes
    with RX_LOCK:
        bus.send(msg, timeout=timeout)
    ch_prefix = f"{format_channel(channel)} " if channel is not None else ""
    logger.info("%s%s", ch_prefix, format_frame_log("TX", arb_id, is_extended, tx_bytes))


def format_channel(ch: int | None) -> str:
    if ch == 0:
        return "CAN1 (ch 0)"
    if ch == 1:
        return "CAN2 (ch 1)"
    return f"Ch {ch}" if ch is not None else "Unknown"


def _now_ts() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def listen_all_channels(bitrate: int = 500000) -> None:
    """Continuously print any CAN frame received on any channel."""
    bus = can.interface.Bus(
        interface="canalystii",
        channel=(0, 1),
        bitrate=bitrate,
    )
    try:
        while True:
            msg = bus.recv(timeout=0.5)
            if msg is not None:
                logger.info("%s %s", format_channel(msg.channel), format_rx_frame(msg))
    finally:
        bus.shutdown()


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


class DualChannelCanResponder:
    """Simultaneously receives on CAN1 (ch 0) and CAN2 (ch 1) and replies per channel."""

    def __init__(
        self,
        interface: str = "canalystii",
        bitrate: int = 500000,
        ch0_cfg: Optional[ChannelResponderConfig] = None,
        ch1_cfg: Optional[ChannelResponderConfig] = None,
    ) -> None:
        self.interface = interface
        self.bitrate = bitrate
        self.channels: dict[int, ChannelResponderConfig] = {
            0: ch0_cfg or ChannelResponderConfig(channel=0, name="CAN1"),
            1: ch1_cfg or ChannelResponderConfig(channel=1, name="CAN2"),
        }
        for cfg in self.channels.values():
            cfg.state.bitrate = bitrate

        detect_waveshare_usb(MICROCHIP_VID, USBCAN_PID)
        # Open both channels on the CANalyst-II bus so msg.channel identifies 0 vs 1
        self.bus: can.BusABC = can.interface.Bus(
            interface=self.interface,
            channel=(0, 1),
            bitrate=self.bitrate,
        )

    def _build_service_pid_reply(self, cfg: ChannelResponderConfig, cmd_bytes: list[int]) -> Optional[list[int]]:
        """Build OBD response bytes matching the incoming Service ID and PID for this channel."""
        if len(cmd_bytes) < 2:
            return None

        service_id = cmd_bytes[0]
        pid = cmd_bytes[1]

        if service_id not in cfg.allowed_service_ids:
            return None
        if cfg.allowed_pids is not None and pid not in cfg.allowed_pids:
            return None

        cfg.state.pid_engine.step_on_command()
        pid_hex = f"{pid:02X}"

        if service_id == 0x01:
            data_hex = cfg.state.pid_engine.encode_mode01_bytes(pid_hex)
            if not data_hex:
                return None
            payload_hex = f"41 {pid_hex} {data_hex}"
            return [int(b, 16) for b in payload_hex.split()]

        if service_id == 0x02:
            frame_hex = f"{cmd_bytes[2]:02X}" if len(cmd_bytes) >= 3 else "00"
            ff_hex = cfg.state.pid_engine.encode_mode02_bytes(pid_hex, frame_hex)
            if not ff_hex:
                return None
            payload_hex = f"42 {pid_hex} {frame_hex} {ff_hex}"
            return [int(b, 16) for b in payload_hex.split()]

        return None

    @staticmethod
    def _is_j1939_frame(msg: can.Message, cmd_bytes: list[int]) -> bool:
            """Detect J1939 frames so the responder only listens without transmitting."""
            raw_data = list(msg.data)
            # If more than 3 data/command bytes are present, treat as J1939 data traffic
            if len(raw_data) > 3 or len(cmd_bytes) > 3:
                return True

            # Extended 29-bit frames that are not standard ISO-TP OBD functional/physical IDs
            if msg.is_extended_id:
                pgn = (msg.arbitration_id >> 8) & 0x3FFFF
                # OBD-II 29-bit functional (0xDB00 / PGN 0xDB00) and physical (0xDA00 / PGN 0xDA00)
                if pgn not in {0xDB00, 0xDA00}:
                    return True

            return False

    def handle_frame(self, msg: can.Message) -> None:
        if getattr(msg, "is_tx", False):
            return

        ch = msg.channel if msg.channel in self.channels else 0
        cfg = self.channels[ch]
        logger.info("%s %s", format_channel(ch), format_rx_frame(msg))

        if not AUTO_RESPOND_ON_RX: #bool(get_ui_setting("auto_respond_on_rx", AUTO_RESPOND_ON_RX)):
            return

        cmd_bytes = Simulator._extract_cmd_bytes(msg)
        if not cmd_bytes:
            return

        raw_reply = self._build_service_pid_reply(cfg, cmd_bytes)
        if not raw_reply:
            hex_bytes = " ".join(f"{b:02X}" for b in cmd_bytes)
            if self._is_j1939_frame(msg, cmd_bytes):
                log(f"                       {format_channel(ch)} [J1939 LISTEN ONLY]",)
                # logger.info(
                #     "[%s] %s [J1939 LISTEN ONLY]",
                #     _now_ts(),
                #     format_channel(ch),
                # )
            else:
                logger.info(
                    "[%s] %s [NO TX] Unsupported Service/PID: %s",
                    _now_ts(),
                    format_channel(ch),
                    hex_bytes,
                )
            return

        is_ext = bool(msg.is_extended_id)
        resp_id = cfg.ext_resp_id if is_ext else cfg.std_resp_id
        frame_data = build_isotp_single_frame(raw_reply[:7])

        tx_msg = can.Message(
            channel=ch,  # Critical: routes TX to CAN1 (0) or CAN2 (1)
            arbitration_id=resp_id,
            is_extended_id=is_ext,
            data=frame_data,
        )
        with USB_IO_LOCK:
            self.bus.send(tx_msg, timeout=0.2)
        logger.info("%s %s", format_channel(ch), format_frame_log("TX", resp_id, is_ext, bytes(frame_data)))

    def run(self, poll_timeout: float = 0.1) -> None:
        logger.info("Dual-channel responder active on CAN1 (ch 0) & CAN2 (ch 1) at %d bps (Ctrl+C to stop)...", self.bitrate)
        try:
            while True:
                with USB_IO_LOCK:
                    msg = self.bus.recv(timeout=poll_timeout)
                if msg is not None:
                    self.handle_frame(msg)
        except KeyboardInterrupt:
            logger.info("Stopping dual-channel responder on Ctrl+C...")

    def shutdown(self) -> None:
        with USB_IO_LOCK:
            try:
                self.bus.shutdown()
            finally:
                logger.info("[DualChannel] Bus closed.")

def build_isotp_single_frame(payload: list[int] | bytes | bytearray) -> list[int]:
    data = list(payload)
    if not 1 <= len(data) <= 7:
        raise ValueError(f"ISO-TP single frame payload must be 1..7 bytes, got {len(data)}")
    frame = [len(data)] + data
    frame.extend([0x00] * (8 - len(frame)))
    return frame

class Simulator:
    """Receives commands on CAN1 (ch 0) and CAN2 (ch 1), builds matching responses, and transmits via TriggerCANMessage."""

    def __init__(
        self,
        interface: str = "canalystii",
        channel: int | tuple[int, ...] = (0, 1), #= CAN1_CHANNEL,
        bitrate: int = 500000,
        use_isotp_pci: bool = False,
        pad_to_8: bool = False,
        one_byte_only: bool = False,
    ) -> None:
        self.interface = interface
        self.channel = channel
        self.use_isotp_pci = use_isotp_pci
        self.pad_to_8 = pad_to_8
        self.one_byte_only = one_byte_only
        self.bus: Optional[can.BusABC] = None
        self.state = State(bitrate=bitrate)
        detect_waveshare_usb(MICROCHIP_VID, USBCAN_PID)
        self.apply_protocol_bitrate(self.state.protocol_code, force_reopen=True)
        ch_label = "CAN1 (ch 0) & CAN2 (ch 1)" if isinstance(self.channel, tuple) else format_channel(self.channel)
        logger.info(
            "Listening and responding on %s at %d bps.",
            ch_label, #format_channel(self.channel),
            self.state.bitrate,
        )

    def _target_bitrate_for_protocol(self, proto_code: str) -> Optional[int]:
        if proto_code == "B" and self.state.pb_override_bitrate is not None:
            return self.state.pb_override_bitrate
        return self.state.bitrate

    def apply_protocol_bitrate(self, proto_code: str, force_reopen: bool = False) -> None:
        target_bitrate = self._target_bitrate_for_protocol(proto_code)
        if target_bitrate is None:
            return
        bitrate_changed = target_bitrate != self.state.bitrate
        self.state.bitrate = target_bitrate
        if self.bus is None or force_reopen or bitrate_changed:
            if self.bus is not None:
                self.bus.shutdown()
            self.bus = can.interface.Bus(
                interface=self.interface,
                channel=self.channel,
                bitrate=self.state.bitrate,
            )

    def shutdown(self) -> None:
        if self.bus is not None:
            try:
                self.bus.shutdown()
            finally:
                self.bus = None
        logger.info("[Simulator] Session closed.")

    def _step_on_command(self) -> None:
        """Step all dynamic baselines up or down within valid limits on every command."""
        self.state.pid_engine.step_on_command()
        self.state.voltage_raw = _step_in_bounds(
            self.state.voltage_raw,
            random.uniform(-0.15, 0.15),
            11.5,
            14.8,
        )

    def _format_can_reply(self, can_id: str, payload: str) -> str:
        if self.state.cra_filter and not can_id.upper().startswith(self.state.cra_filter.upper()):
            return "NO DATA"

        byte_count = len(payload.split())
        if not self.state.headers:
            return payload

        if self.state.can_auto_format:
            line = f"{can_id} {byte_count:02X} {payload}"
        else:
            line = f"{can_id} {payload}"

        if self.state.show_dlc:
            line = f"{line} [{byte_count}]"
        return line

    def _handle_obd_request(self, raw_cmd: str) -> tuple[str, list[int]]:
        """Return (formatted_text_response, raw_response_bytes)."""
        cleaned = re.sub(r"\s+", " ", raw_cmd.strip().upper())
        self.state.last_buffer = cleaned
        compact = cleaned.replace(" ", "")

        resp_id = "18DAF111" #if self.state.protocol_code in {"7", "9"} else "7E8"

        if compact.startswith("01") and len(compact) == 4:
            pid_hex = compact[2:4]
            data_bytes = self.state.pid_engine.encode_mode01_bytes(pid_hex)
            if data_bytes is not None:
                payload = f"41 {pid_hex} {data_bytes}"
                raw_bytes = [int(b, 16) for b in payload.split()]
                return self._format_can_reply(resp_id, payload), raw_bytes
            return "NO DATA", []

        if compact.startswith("02") and len(compact) in {4, 6}:
            pid_hex = compact[2:4]
            frame_hex = compact[4:6] if len(compact) == 6 else "00"
            ff_bytes = self.state.pid_engine.encode_mode02_bytes(pid_hex, frame_hex)
            if ff_bytes is not None:
                payload = f"42 {pid_hex} {frame_hex} {ff_bytes}"
                raw_bytes = [int(b, 16) for b in payload.split()]
                return self._format_can_reply(resp_id, payload), raw_bytes
            return "NO DATA", []

        # if compact.startswitch("22") and len(compact) in {4,6}:
        #     pid_hex = compact[2:4]
        #     frame_hex = compact[4:6] if len(compact) == 6 else "00"
        #     data_ff_bytes = self.state.pid_engine.encode_mode22_bytes(pid_hex, frame_hex)
        #     if data_ff_bytes is not None:
        #         payload = f"62 {pid_hex} {frame_hex} {data_ff_bytes}"
        #         raw_bytes = [int (b, 16) for b in payload.split()]
        #         return self._format_can_reply(resp_id, payload), raw_bytes
        #     return "NO DATAA", []

        return "NO DATA", []

    @staticmethod
    def _extract_cmd_bytes(msg: can.Message) -> list[int]:
        """Extract OBD/command bytes from a CAN frame (supports raw or ISO-TP single frame)."""
        data = list(msg.data)
        if not data:
            return []
        pci_len = data[0]
        if 1 <= pci_len <= 7 and (1 + pci_len) <= len(data):
            return data[1 : 1 + pci_len]
        return data

    def _build_can_message(
        self,
        response_bytes: list[int],
        arb_id: int,
        is_extended: bool,
    ) -> Optional[can.Message]:
        """Build CAN response frame for CAN1 (1 byte or full response bytes)."""
        if not response_bytes:
            return None

        payload_bytes = response_bytes[-1:] if self.one_byte_only else response_bytes

        if not self.use_isotp_pci:
            frame_data = payload_bytes[:8]
        else:
            slice_bytes = payload_bytes[:7]
            frame_data = [len(slice_bytes)] + slice_bytes
            if self.pad_to_8 and len(frame_data) < 8:
                frame_data.extend([0x00] * (8 - len(frame_data)))

        return can.Message(
            arbitration_id=arb_id,
            is_extended_id=is_extended,
            data=frame_data,
        )

    def handle_rx_message(self, msg: can.Message) -> None:
        """Print/log RX frame, compute response, and transmit via TriggerCANMessage."""
        # if msg.is_tx:
        #     return
        if getattr(msg, "is_tx", False):
            return  

        default_ch = self.channel[0] if isinstance(self.channel, tuple) else self.channel
        rx_ch = msg.channel if msg.channel is not None else default_ch
        logger.info("%s %s", format_channel(rx_ch), format_rx_frame(msg))
        # rx_ch = msg.channel if msg.channel is not None else self.channel
        # logger.info("%s %s", format_channel(rx_ch), format_rx_frame(msg))

        if not AUTO_RESPOND_ON_RX:
            return

        cmd_bytes = self._extract_cmd_bytes(msg)
        if not cmd_bytes:
            return

        cmd_str = " ".join(f"{b:02X}" for b in cmd_bytes)
        self._step_on_command()
        self.state.last_command = cmd_str

        _, raw_bytes = self._handle_obd_request(cmd_str)
        if not raw_bytes or self.bus is None:
            logger.info("[%s] [NO TX] Unhandled or unsupported command: [%s]", _now_ts(), cmd_str)
            return

        is_ext = bool(msg.is_extended_id) #msg.is_extended_id or (self.state.protocol_code in {"7", "9", "A"}) #True
        resp_id = CAN_ID if is_ext else 0x7E8 #
        tx_msg = self._build_can_message(raw_bytes, arb_id=resp_id, is_extended=is_ext)
        if tx_msg is None:
            return

        TriggerCANMessage(
            self.bus,
            tx_msg.arbitration_id,
            tx_msg.is_extended_id,
            bytes(tx_msg.data),
            timeout=0.2,
            channel=rx_ch,
        )

    def run_can_responder(self, poll_timeout: float = 0.2, stop_event: Optional[threading.Event] = None) -> None:
        """Continuously listen on CAN1 and reply on the same channel."""
        if self.bus is None:
            raise RuntimeError("CAN1 bus is not initialized.")
        ch_label = "CAN1 (ch 0) & CAN2 (ch 1)" if isinstance(self.channel, tuple) else format_channel(self.channel)
        logger.info("Waiting for incoming CAN frames on %s (Ctrl+C to stop)...", ch_label)
        try:
            while True:
                with RX_LOCK:
                    msg = self.bus.recv(timeout=poll_timeout)
                if msg is not None:
                    self.handle_rx_message(msg)
        except KeyboardInterrupt:
            logger.info("Stopping responder on Ctrl+C...")
        # logger.info("Waiting for incoming CAN frames on %s (Ctrl+C to stop)...", format_channel(self.channel))
        # while stop_event is None or not stop_event.is_set():
        #     with RX_LOCK:
        #         msg = self.bus.recv(timeout=poll_timeout)
        #     if msg is not None:
        #         self.handle_rx_message(msg)


def rx_worker(bus: can.BusABC, stop_event: threading.Event, sim: Optional[Simulator] = None) -> None:
    logger.info("RX listener started.")
    while not stop_event.is_set():
        try:
            with RX_LOCK:
                msg = bus.recv(timeout=0.2)
            if msg is not None:
                if sim is not None:
                    sim.handle_rx_message(msg)
                else:
                    logger.info(format_rx_frame(msg))
        except can.CanError as exc:
            if not stop_event.is_set():
                logger.error("CAN RX error: %s", exc)
        except Exception as exc:
            if not stop_event.is_set():
                logger.error("Unexpected RX error: %s", exc)
    logger.info("RX listener stopped.")
    # log("RX listener started.")
    # while not stop_event.is_set():
    #     try:
    #         with RX_LOCK:
    #             msg = bus.recv(timeout=0.2)
    #         if msg is not None:
    #             log(format_rx_frame(msg))
    #     except can.CanError as exc:
    #         if not stop_event.is_set():
    #             log(f"CAN RX error: {exc}")
    #     except Exception as exc:
    #         if not stop_event.is_set():
    #             log(f"Unexpected RX error: {exc}")
    # log("RX listener stopped.")


def terminal_tx_loop(bus: can.BusABC, stop_event: threading.Event) -> None:
    if USE_ID:
        mode_str = "EXT (29-bit)" if ID_EXTENDED else "STD (11-bit)"
        log(f"\n ID: 0x{CAN_ID:X} [{mode_str}]")
        log("Type hex data bytes to send, or 'quit' to exit:\n")
    else:
        log("\nType a CAN frame to send, or 'quit' to exit:")
        log("  STD (11-bit): 123 std 11 22 33 44")
        log("  EXT (29-bit): 18FEF100 ext 01 02 03 04 05 06 07 08\n")

    while not stop_event.is_set():
        try:
            with PRINT_LOCK:
                sys.stdout.write("> ")
                sys.stdout.flush()
            line = sys.stdin.readline()
            if line == "":
                stop_event.set()
                break
            line = line.strip()
        except (EOFError, KeyboardInterrupt):
            stop_event.set()
            break

        if not line:
            continue
        if line.lower() in ("quit", "exit", "q"):
            stop_event.set()
            break

        try:
            arb_id, is_extended, data = parse_terminal_frame(line)
            TriggerCANMessage(bus, arb_id, is_extended, data)
        except ValueError as err:
            logger.warning("Input error: %s", err)
        except can.CanError as err:
            logger.error("TX failed: %s", err)


def main() -> None:
    parser = argparse.ArgumentParser(description="Dual-Channel CAN Responder + USB-CAN TX/RX Logger")
    parser.add_argument("--interface", "-i", default="canalystii", help="python-can interface (default: canalystii)")
    # parser.add_argument("--channel", "-c", default=str(CAN1_CHANNEL), help="CAN channel index (default: 0)")
    parser.add_argument("--bitrate", "-b", type=int, default=DEFAULT_BITRATE, help="CAN bitrate in bps (default: 500000)")
    args = parser.parse_args()

    # bitrate: int = args.bitrate if args.bitrate and args.bitrate > 0 else DEFAULT_BITRATE
    # channel: int = int(args.channel) if args.channel.isdigit() else CAN1_CHANNEL
    stop_event = threading.Event()
    sim: Optional[Simulator] = None

    # 1. Resolve bitrate (from CLI args / existing config) first
    # bitrate = args.bitrate if getattr(args, "bitrate", None) else DEFAULT_BITRATE
    # 2. Pick active CAN channel (0 or 1) via 01 00 probe before opening Simulator
    # channel = select_active_channel(bitrate=bitrate)

    dual: Optional[DualChannelCanResponder] = None
    try:
        dual = DualChannelCanResponder(
            interface=args.interface,
            bitrate=args.bitrate,
            ch0_cfg=ChannelResponderConfig(channel=0, name="CAN1", std_resp_id=0x7E8, ext_resp_id=0x18DAF111),
            ch1_cfg=ChannelResponderConfig(channel=1, name="CAN2", std_resp_id=0x7E9, ext_resp_id=0x18DAF112),
        )
        dual.run(poll_timeout=0.1)
    except KeyboardInterrupt:
        logger.info("Stopping on Ctrl+C...")
    except Exception as exc:
        logger.error("Error running dual-channel CAN responder: %s", exc)
    finally:
        if dual is not None:
            dual.shutdown()
        logger.info("Session finished. Log written to- can_session_RxTx.log")
    # try:
    #     dual.run(poll_timeout=0.1)
    # finally:
    #     dual.shutdown()

    try:
        sim = Simulator(
            interface=args.interface,
            channel=(0, 1) if args.channel.lower() in {"all", "both", "0,1"} else channel, #channel=channel,
            bitrate=args.bitrate,
            use_isotp_pci=False,
            pad_to_8=False,
            one_byte_only=False,
        )
        assert sim.bus is not None

        if SEND_STARTUP_FRAME:
            try:
                TriggerCANMessage(sim.bus, STARTUP_ID, STARTUP_EXTENDED, bytes(STARTUP_DATA))
            except can.CanError as exc:
                logger.error("Startup TX failed: %s", exc)

        if ALLOW_TERMINAL_TX:
            rx_thread = threading.Thread(target=rx_worker, args=(sim.bus, stop_event, sim), daemon=True)
            rx_thread.start()
            terminal_tx_loop(sim.bus, stop_event)
            stop_event.set()
            rx_thread.join(timeout=2.0)
            time.sleep(0.05)
        else:
            sim.run_can_responder(poll_timeout=0.2)
            # sim.run_can_responder(poll_timeout=0.2, stop_event=stop_event)
    except KeyboardInterrupt:
        logger.info("Stopping on Ctrl+C...")
    except Exception as exc:
        logger.error("Error running CAN responder: %s", exc)
    finally:
        stop_event.set()
        if sim is not None:
            sim.shutdown()
        logger.info("Session finished. Log written to can_session_RxTx.log")


if __name__ == "__main__":
    main()
