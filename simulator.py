from __future__ import annotations

import random
import re
import threading
from typing import Optional

import can

from Can_utility import (
    TriggerCANMessage,
    detect_waveshare_usb,
    format_channel,
    format_rx_frame,
)
from config import (
    AUTO_RESPOND_ON_RX,
    CAN_ID,
    MICROCHIP_VID,
    RX_LOCK,
    USBCAN_PID,
)
from logger_setup import logger
from vehicle_engine import _now_ts, _step_in_bounds, State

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

