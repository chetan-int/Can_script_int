from __future__ import annotations

import sys
import threading
from typing import Optional

import can

from Can_utility import (
    TriggerCANMessage,
    format_rx_frame,
    parse_terminal_frame,
)
from config import (
    CAN_ID,
    ID_EXTENDED,
    PRINT_LOCK,
    RX_LOCK,
    USE_ID,
)
from logger_setup import log, logger
from simulator import Simulator


# def rx_worker(bus: can.BusABC, stop_event: threading.Event, sim: Optional[Simulator] = None) -> None:
#     logger.info("RX listener started.")
#     while not stop_event.is_set():
#         try:
#             with RX_LOCK:
#                 msg = bus.recv(timeout=0.2)
#             if msg is not None:
#                 if sim is not None:
#                     sim.handle_rx_message(msg)
#                 else:
#                     logger.info(format_rx_frame(msg))
#         except can.CanError as exc:
#             if not stop_event.is_set():
#                 logger.error("CAN RX error: %s", exc)
#         except Exception as exc:
#             if not stop_event.is_set():
#                 logger.error("Unexpected RX error: %s", exc)
#     logger.info("RX listener stopped.")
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


# def terminal_tx_loop(bus: can.BusABC, stop_event: threading.Event) -> None:
#     if USE_ID:
#         mode_str = "EXT (29-bit)" if ID_EXTENDED else "STD (11-bit)"
#         log(f"\n ID: 0x{CAN_ID:X} [{mode_str}]")
#         log("Type hex data bytes to send, or 'quit' to exit:\n")
#     else:
#         log("\nType a CAN frame to send, or 'quit' to exit:")
#         log("  STD (11-bit): 123 std 11 22 33 44")
#         log("  EXT (29-bit): 18FEF100 ext 01 02 03 04 05 06 07 08\n")

#     while not stop_event.is_set():
#         try:
#             with PRINT_LOCK:
#                 sys.stdout.write("> ")
#                 sys.stdout.flush()
#             line = sys.stdin.readline()
#             if line == "":
#                 stop_event.set()
#                 break
#             line = line.strip()
#         except (EOFError, KeyboardInterrupt):
#             stop_event.set()
#             break

#         if not line:
#             continue
#         if line.lower() in ("quit", "exit", "q"):
#             stop_event.set()
#             break

#         try:
#             arb_id, is_extended, data = parse_terminal_frame(line)
#             TriggerCANMessage(bus, arb_id, is_extended, data)
#         except ValueError as err:
#             logger.warning("Input error: %s", err)
#         except can.CanError as err:
#             logger.error("TX failed: %s", err)

