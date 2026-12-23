from __future__ import annotations

import argparse
import threading
import time
from typing import Optional

import can

from Can_utility import TriggerCANMessage
from config import (
    ALLOW_TERMINAL_TX,
    DEFAULT_BITRATE,
    SEND_STARTUP_FRAME,
    STARTUP_DATA,
    STARTUP_EXTENDED,
    STARTUP_ID,
)
from Can_utility import DualChannelCanResponder
from logger_setup import logger
from simulator import Simulator
from terminal_io import rx_worker, terminal_tx_loop
from vehicle_engine import ChannelResponderConfig

from dual_mode_runner import ChannelMode, DualChannelModeRunner


def prompt_channel_mode(label: str) -> ChannelMode:
    while True:
        choice = input(f"{label} mode — [1] ISO Request/Response  [2] J1939 Broadcast: ").strip().lower()
        if choice in {"1", "iso"}:
            return "iso"
        if choice in {"2", "j1939"}:
            return "j1939"
        print("Enter 1 (iso) or 2 (j1939).")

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

    ch0_mode = prompt_channel_mode("CAN1 (ch 0)")
    ch1_mode = prompt_channel_mode("CAN2 (ch 1)")

    runner: Optional[DualChannelModeRunner] = None

    # dual: Optional[DualChannelCanResponder] = None
    try:
        # dual = DualChannelCanResponder(
        #     interface=args.interface,
        #     bitrate=args.bitrate,
        #     ch0_cfg=ChannelResponderConfig(channel=0, name="CAN1", std_resp_id=0x7E8, ext_resp_id=0x18DAF111),
        #     ch1_cfg=ChannelResponderConfig(channel=1, name="CAN2", std_resp_id=0x7E9, ext_resp_id=0x18DAF112),
        # )
        # dual.run(poll_timeout=0.1)
        runner = DualChannelModeRunner(
            interface=args.interface,
            bitrate=args.bitrate,
            modes={0: ch0_mode, 1: ch1_mode},
            ch0_cfg=ChannelResponderConfig(channel=0, name="CAN1", std_resp_id=0x7E8, ext_resp_id=0x18DAF111),
            ch1_cfg=ChannelResponderConfig(channel=1, name="CAN2", std_resp_id=0x7E9, ext_resp_id=0x18DAF112),
        )
        # runner.run(poll_timeout=0.1)
        runner.run(poll_timeout=0.001, idle_sleep_s=0.002)
        
    except KeyboardInterrupt:
        logger.info("Stopping on Ctrl+C...")
    except Exception as exc:
        logger.error("Error running dual-channel CAN responder: %s", exc)
    finally:
        if runner is not None:
            runner.shutdown()
        logger.info("Session finished. Log written to- can_session_RxTx.log")
    # try:
    #     dual.run(poll_timeout=0.1)
    # finally:
    #     dual.shutdown()

    # try:
    #     sim = Simulator(
    #         interface=args.interface,
    #         channel=(0, 1) if args.channel.lower() in {"all", "both", "0,1"} else channel, #channel=channel,
    #         bitrate=args.bitrate,
    #         use_isotp_pci=False,
    #         pad_to_8=False,
    #         one_byte_only=False,
    #     )
    #     assert sim.bus is not None

    #     if SEND_STARTUP_FRAME:
    #         try:
    #             TriggerCANMessage(sim.bus, STARTUP_ID, STARTUP_EXTENDED, bytes(STARTUP_DATA))
    #         except can.CanError as exc:
    #             logger.error("Startup TX failed: %s", exc)

    #     if ALLOW_TERMINAL_TX:
    #         rx_thread = threading.Thread(target=rx_worker, args=(sim.bus, stop_event, sim), daemon=True)
    #         rx_thread.start()
    #         terminal_tx_loop(sim.bus, stop_event)
    #         stop_event.set()
    #         rx_thread.join(timeout=2.0)
    #         time.sleep(0.05)
    #     else:
    #         sim.run_can_responder(poll_timeout=0.2)
    #         # sim.run_can_responder(poll_timeout=0.2, stop_event=stop_event)
    # except KeyboardInterrupt:
    #     logger.info("Stopping on Ctrl+C...")
    # except Exception as exc:
    #     logger.error("Error running CAN responder: %s", exc)
    # finally:
    #     stop_event.set()
    #     if sim is not None:
    #         sim.shutdown()
    #     logger.info("Session finished. Log written to can_session_RxTx.log")


if __name__ == "__main__":
    main()
