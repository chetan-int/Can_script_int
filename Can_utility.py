from __future__ import annotations

from typing import Optional
import time
import can
import libusb_package
import usb.core
import usb.util

from config import (
    AUTO_RESPOND_ON_RX,
    MICROCHIP_VID,
    USB_IO_LOCK,
    USBCAN_PID,
)
from config import (
    CAN_ID,
    DEFAULT_CHANNEL,
    DEFAULT_EXTENDED_ID,
    ID_EXTENDED,
    MICROCHIP_VID,
    PAD_TO_8,
    RX_LOCK,
    USBCAN_PID,
    USE_ID,
    USE_ISOTP_PCI,
)
from logger_setup import log, logger
# from simulator import Simulator
from vehicle_engine import ChannelResponderConfig, _now_ts
from logger_setup import log, logger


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

def build_isotp_single_frame(payload: list[int] | bytes | bytearray) -> list[int]:
    data = list(payload)
    if not 1 <= len(data) <= 7:
        raise ValueError(f"ISO-TP single frame payload must be 1..7 bytes, got {len(data)}")
    frame = [len(data)] + data
    frame.extend([0x00] * (8 - len(frame)))
    return frame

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
        from simulator import Simulator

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
