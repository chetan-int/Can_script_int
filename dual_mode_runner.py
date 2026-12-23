from __future__ import annotations

from dataclasses import replace
import threading
from typing import Dict, Literal, Optional

import can

from Can_utility import (
    DualChannelCanResponder,
    build_isotp_single_frame,
    detect_waveshare_usb,
    format_channel,
    format_frame_log,
    format_rx_frame,
)
from config import AUTO_RESPOND_ON_RX, MICROCHIP_VID, USB_IO_LOCK, USBCAN_PID
from J1939_Utility import DEFAULT_J1939_FRAMES, J1939FrameSpec, J1939Sender
from logger_setup import log, logger
from vehicle_engine import ChannelResponderConfig, _now_ts

ChannelMode = Literal["iso", "j1939"]


class DualChannelModeRunner:
    def __init__(
        self,
        interface: str,
        bitrate: int,
        modes: Dict[int, ChannelMode],
        ch0_cfg: ChannelResponderConfig,
        ch1_cfg: ChannelResponderConfig,
        j1939_frames: tuple[J1939FrameSpec, ...] = DEFAULT_J1939_FRAMES,
    ) -> None:
        self.interface = interface
        self.bitrate = bitrate
        self.modes = modes
        self.configs = {0: ch0_cfg, 1: ch1_cfg}
        self._stop_event = threading.Event()

        detect_waveshare_usb(MICROCHIP_VID, USBCAN_PID)
        self.bus: can.BusABC = can.interface.Bus(
            interface=self.interface,
            channel=(0, 1),
            bitrate=self.bitrate,
        )

        # Reuse DualChannelCanResponder's reply builder without opening a second bus
        self._iso_helper = object.__new__(DualChannelCanResponder)
        self._iso_helper.interface = interface
        self._iso_helper.bitrate = bitrate
        self._iso_helper.channels = {0: ch0_cfg, 1: ch1_cfg}
        self._iso_helper.bus = self.bus

        both_j1939 = self.modes.get(0) == "j1939" and self.modes.get(1) == "j1939"
        per_ch_frames = [
            replace(
                spec,
                channel=ch,
                initial_offset_s=spec.initial_offset_s + (0.0015 if (both_j1939 and ch == 1) else 0.0),
            )
            for ch, mode in self.modes.items()
            if mode == "j1939"
            for spec in j1939_frames
        ]
        self._j1939_sender: Optional[J1939Sender] = None
        if per_ch_frames:
            self._j1939_sender = J1939Sender(
                interface=interface,
                channels=(0, 1),
                bitrate=bitrate,
                frames=per_ch_frames,
                bus=self.bus,
            )

    def _handle_rx(self, msg: can.Message) -> None:
        from simulator import Simulator

        if getattr(msg, "is_tx", False):
            return

        ch = msg.channel if msg.channel in self.modes else 0
        cfg = self.configs[ch]
        logger.info("%s %s", format_channel(ch), format_rx_frame(msg))

        if self.modes.get(ch) != "iso" or not AUTO_RESPOND_ON_RX:
            return

        cmd_bytes = Simulator._extract_cmd_bytes(msg)
        if not cmd_bytes:
            return

        raw_reply = self._iso_helper._build_service_pid_reply(cfg, cmd_bytes)
        if not raw_reply:
            hex_bytes = " ".join(f"{b:02X}" for b in cmd_bytes)
            if self._iso_helper._is_j1939_frame(msg, cmd_bytes):
                log(f"                       {format_channel(ch)} [J1939 LISTEN ONLY]")
            else:
                logger.info("[%s] %s [NO TX] Unsupported Service/PID: %s", _now_ts(), format_channel(ch), hex_bytes)
            return

        is_ext = bool(msg.is_extended_id)
        resp_id = cfg.ext_resp_id if is_ext else cfg.std_resp_id
        frame_data = build_isotp_single_frame(raw_reply[:7])
        tx_msg = can.Message(channel=ch, arbitration_id=resp_id, is_extended_id=is_ext, data=frame_data)

        with USB_IO_LOCK:
            self.bus.send(tx_msg, timeout=0.2)
        logger.info("%s %s", format_channel(ch), format_frame_log("TX", resp_id, is_ext, bytes(frame_data)))

    def run(self, poll_timeout: float = 0.001, idle_sleep_s: float = 0.002) -> None:
        if self._j1939_sender is not None:
            self._j1939_sender.start()
        logger.info(
            "Active modes -> CAN1 (ch 0): %s | CAN2 (ch 1): %s @ %d bps",
            self.modes[0].upper(),
            self.modes[1].upper(),
            self.bitrate,
        )
        has_iso = any(mode == "iso" for mode in self.modes.values())
        try:
            while not self._stop_event.is_set():
                with USB_IO_LOCK:
                    msg = self.bus.recv(timeout=poll_timeout)
                if msg is not None:
                    self._handle_rx(msg)
                else:
                    # Sleep outside USB_IO_LOCK so J1939 TX is never starved
                    sleep_s = idle_sleep_s if has_iso else 0.010
                    self._stop_event.wait(timeout=sleep_s)
        except KeyboardInterrupt:
            logger.info("Stopping on Ctrl+C...")

    def shutdown(self) -> None:
        self._stop_event.set()
        if self._j1939_sender is not None:
            self._j1939_sender.stop()
        with USB_IO_LOCK:
            try:
                self.bus.shutdown()
            finally:
                logger.info("[DualChannel] Bus closed.")