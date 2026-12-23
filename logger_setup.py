from __future__ import annotations

import atexit
import logging
from logging.handlers import QueueHandler, QueueListener
import queue
import sys

from config import PRINT_LOCK

# ---------------------------------------------------------------------------
# Asynchronous Logging Setup (Terminal + File via Background QueueListener)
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

_log_queue: queue.SimpleQueue = queue.SimpleQueue()
logger.addHandler(QueueHandler(_log_queue))

_log_listener = QueueListener(
    _log_queue,
    console_handler,
    file_handler,
    respect_handler_level=True,
)
_log_listener.start()
atexit.register(_log_listener.stop)


def log(msg: str) -> None:
    with PRINT_LOCK:
        print(msg, flush=True)