from __future__ import annotations

import threading
from typing import Tuple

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
