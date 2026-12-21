from __future__ import annotations

import logging
import sys

from config import PRINT_LOCK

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

