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
# from terminal_io import rx_worker, terminal_tx_loop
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

    
    ch0_mode = prompt_channel_mode("CAN1 (ch 0)")
    ch1_mode = prompt_channel_mode("CAN2 (ch 1)")

    runner: Optional[DualChannelModeRunner] = None

    try:
        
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

    

if __name__ == "__main__":
    main()
