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

 