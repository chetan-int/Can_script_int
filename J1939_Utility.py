from __future__ import annotations

import ctypes
from dataclasses import dataclass
import heapq
import math
import sys
import threading
import time
from typing import Iterable, List, Optional, Tuple

import can
from Can_utility import format_channel, format_frame_log
from config import USB_IO_LOCK
from logger_setup import logger


def _next_due_after_overrun(due_s: float, now_s: float, period_s: float) -> Tuple[float, int]:
    """Advance due_s by period_s; if behind by >= 1 period, jump forward and count skipped ticks."""
    next_due = due_s + period_s
    if next_due > now_s:
        return next_due, 0
    steps = math.floor((now_s - next_due) / period_s) + 1
    return next_due + steps * period_s, steps


@dataclass(frozen=True)
class J1939FrameSpec:
    arb_id: int
    data: bytes
    interval_s: float
    channel: int = 0
    is_extended_id: bool = True
    initial_offset_s: float = 0.0


# @dataclass(frozen=True)
# class J1939BurstSpec:
#     frames: tuple[tuple[int, bytes], ...]
#     interval_s: float
#     inter_frame_delay_s: float = 0.002
#     channel: int = 0
#     is_extended_id: bool = True
#     initial_offset_s: float = 0.0


ScheduleItem = J1939FrameSpec #| J1939BurstSpec


DEFAULT_J1939_SCHEDULE: tuple[ScheduleItem, ...] = (
    # 100 ms frames
    J1939FrameSpec(0x0CF00400, bytes.fromhex("0C 0D B4 10 28 00 F1 B2"), 0.10, initial_offset_s=0.000),
    J1939FrameSpec(0x0CF00300, bytes.fromhex("D1 00 00 FF FF FF FA FF"), 0.10, initial_offset_s=0.003),
    J1939FrameSpec(0x18FE6CEE, bytes.fromhex("A1 0D 00 00 FE 6C 04 00"), 0.10, initial_offset_s=0.006),
    J1939FrameSpec(0x1CFE9200, bytes.fromhex("10 FE 00 00 00 92 FF FF"), 0.10, initial_offset_s=0.009),
    J1939FrameSpec(0x18FEF100, bytes.fromhex("33 00 BE FF FF FF FF FF"), 0.10, initial_offset_s=0.012),
    J1939FrameSpec(0x18FEF200, bytes.fromhex("B9 02 73 03 5D 07 FF FF"), 0.10, initial_offset_s=0.015),
    J1939FrameSpec(0x0CF00A00, bytes.fromhex("73 16 00 10 F0 0A 09 00"), 0.10, initial_offset_s=0.018),

    # 250 ms frames
    
    J1939FrameSpec(0x18FEDF00, bytes.fromhex("10 FE 00 00 00 50 FF 30"), 0.25, initial_offset_s=0.025),
    J1939FrameSpec(0x18F00500, bytes.fromhex("01 01 00 90 00 00 00 00"), 0.25, initial_offset_s=0.028),
    J1939FrameSpec(0x18FEBF0B, bytes.fromhex("00 00 7D 7D 7D 7D FF FF"), 0.25, initial_offset_s=0.031),
    J1939FrameSpec(0x18FEE000, bytes.fromhex("FF FF FF FF FF FF FF FF"), 0.25, initial_offset_s=0.034),
    J1939FrameSpec(0x18FEE017, bytes.fromhex("FF FF FF FF FF FF FF FF"), 0.25, initial_offset_s=0.037),

    # 500 ms frames
    J1939FrameSpec(0x18FEDB01, bytes.fromhex("10 16 32 16 10 16 10 16"), 0.50, initial_offset_s=0.050),
    J1939FrameSpec(0x18FEEF00, bytes.fromhex("10 FE 00 05 00 EF FF FF"), 0.50, initial_offset_s=0.053),
    J1939FrameSpec(0x18FEF600, bytes.fromhex("FF 1E 46 48 FF 20 22 FF"), 0.50, initial_offset_s=0.056),
    J1939FrameSpec(0x18FEFD00, bytes.fromhex("10 FE 00 00 00 FD FF FF"), 0.50, initial_offset_s=0.059),
)

DEFAULT_J1939_FRAMES = DEFAULT_J1939_SCHEDULE


class J1939Sender:
    """
    Single-thread min-heap J1939 scheduler 1 ms timer resolution,
    hybrid sleep/spin waits, accurate drift/TX timing logs, and bus-stall backoff.
    """

    def __init__(
        self,
        interface: str = "canalystii",
        channels: tuple[int, ...] = (0, 1),
        bitrate: int = 250000,
        frames: Iterable[ScheduleItem] = DEFAULT_J1939_SCHEDULE,
        tx_timeout: float = 0.02,
        bus: Optional[can.BusABC] = None,
        io_lock: Optional[threading.Lock] = None,
        align_epoch_s: float = 1.0,
        lock_timeout_s: float = 0.01,
        stall_backoff_s: float = 0.05,
    ) -> None:
        self.interface = interface
        self.channels = channels
        self.bitrate = bitrate
        self.frames: List[ScheduleItem] = list(frames)
        self.tx_timeout = tx_timeout
        self.align_epoch_s = max(0.001, float(align_epoch_s))
        self.lock_timeout_s = max(0.001, float(lock_timeout_s))
        self.stall_backoff_s = max(0.01, float(stall_backoff_s))

        self.bus: Optional[can.BusABC] = bus
        self._owns_bus = bus is None
        self._io_lock = io_lock if io_lock is not None else USB_IO_LOCK
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._last_slow_warn: float = 0.0
        self._last_error_warn: float = 0.0
        self._last_stall_warn: float = 0.0
        self._skipped_stale: int = 0
        self._busy_skips: int = 0
        self._tx_errors: int = 0
        self._consecutive_stalls: int = 0

    def open(self) -> None:
        if self.bus is None:
            with self._io_lock:
                self.bus = can.interface.Bus(
                    interface=self.interface,
                    channel=self.channels,
                    bitrate=self.bitrate,
                )
            self._owns_bus = True

    def close(self) -> None:
        self.stop()
        if self.bus is not None:
            with self._io_lock:
                try:
                    if self._owns_bus:
                        self.bus.shutdown()
                finally:
                    self.bus = None

    def _wait_until(self, target_mono: float, spin_margin_s: float = 0.0015) -> bool:
        """Sleep coarsely, then short-spin the final ~1.5 ms. Returns True if stopped."""
        while not self._stop_event.is_set():
            remaining = target_mono - time.monotonic()
            if remaining <= 0.0:
                return False
            if remaining > spin_margin_s:
                if self._stop_event.wait(timeout=remaining - spin_margin_s):
                    return True
            else:
                while time.monotonic() < target_mono:
                    if self._stop_event.is_set():
                        return True
                return False
        return True

    def _send_packet(
        self,
        arb_id: int,
        data: bytes,
        channel: int,
        is_extended_id: bool,
        drift_ms: float,
    ) -> Tuple[bool, float]:
        """Transmit one frame and return (sent, send_elapsed_ms)."""
        if self.bus is None or self._stop_event.is_set():
            return False, 0.0

        if not self._io_lock.acquire(timeout=self.lock_timeout_s):
            self._busy_skips += 1
            return False, 0.0

        msg = can.Message(
            arbitration_id=arb_id,
            is_extended_id=is_extended_id,
            data=data,
            channel=channel,
        )
        t0 = time.perf_counter()
        try:
            if self.bus is None or self._stop_event.is_set():
                return False, 0.0
            self.bus.send(msg, timeout=self.tx_timeout)
        except Exception as exc:
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            self._tx_errors += 1
            now = time.perf_counter()
            if now - self._last_error_warn >= 1.0:
                self._last_error_warn = now
                # logger.warning(
                #     "[TX ERROR] bus.send failed in %.1f ms on ID=0x%08X ch=%s (err=%d): %s",
                #     elapsed_ms,
                #     arb_id,
                #     channel,
                #     self._tx_errors,
                #     exc,
                # )
            return False, elapsed_ms
        finally:
            self._io_lock.release()

        elapsed_ms = (time.perf_counter() - t0) * 1000.0

        # logger.info(
        #     "%s %s (drift=%+.1fms tx=%.1fms)",
        #     format_channel(channel),
        #     format_frame_log("TX", arb_id, is_extended_id, data),
        #     drift_ms,
        #     elapsed_ms,
        # )

        if elapsed_ms > 100.0:
            self._consecutive_stalls += 1
            now = time.perf_counter()
            if now - self._last_stall_warn >= 2.0:
                self._last_stall_warn = now
                logger.warning(
                    "[BUS STALL] bus.send blocked %.1f ms on ch=%s (stalls=%d, stale=%d, busy=%d). "
                    "No CAN ACK / wrong bitrate / missing termination / wrong channel.",
                    elapsed_ms,
                    channel,
                    self._consecutive_stalls,
                    self._skipped_stale,
                    self._busy_skips,
                )
        elif elapsed_ms > 20.0:
            now = time.perf_counter()
            if now - self._last_slow_warn >= 1.0:
                self._last_slow_warn = now
                logger.warning(
                    "[TX SLOW] bus.send took %.1f ms on ID=0x%08X ch=%s (stale=%d, busy=%d)",
                    elapsed_ms,
                    arb_id,
                    channel,
                    self._skipped_stale,
                    self._busy_skips,
                )

        return True, elapsed_ms

    def _scheduler_loop(self, anchor_mono: float) -> None:
        winmm = None
        if sys.platform == "win32":
            try:
                winmm = ctypes.windll.winmm
                winmm.timeBeginPeriod(1)
            except Exception:
                winmm = None

        # Min-heap entries: [due_mono, idx, period_s, item]
        heap: List[List[object]] = []
        for idx, item in enumerate(self.frames):
            period_s = max(0.001, float(item.interval_s))
            phase_s = float(item.initial_offset_s) % period_s
            due_mono = anchor_mono + phase_s
            heapq.heappush(heap, [due_mono, idx, period_s, item])

        try:
            while not self._stop_event.is_set() and heap:
                due_mono, idx, period_s, item = heapq.heappop(heap)

                if self._wait_until(due_mono):
                    return

                drift_ms = (time.monotonic() - due_mono) * 1000.0
                max_elapsed_ms = 0.0

                if isinstance(item, J1939FrameSpec):
                    sent, max_elapsed_ms = self._send_packet(
                        item.arb_id,
                        item.data,
                        item.channel,
                        item.is_extended_id,
                        drift_ms,
                    )
                else:
                    sent = True
                    for p_idx, (arb_id, data) in enumerate(item.frames):
                        if self._stop_event.is_set():
                            return
                        p_drift_ms = (time.monotonic() - due_mono) * 1000.0
                        ok, elapsed_ms = self._send_packet(
                            arb_id,
                            data,
                            item.channel,
                            item.is_extended_id,
                            p_drift_ms,
                        )
                        max_elapsed_ms = max(max_elapsed_ms, elapsed_ms)
                        if not ok:
                            sent = False
                            break
                        if p_idx < len(item.frames) - 1 and item.inter_frame_delay_s > 0:
                            if self._wait_until(time.monotonic() + item.inter_frame_delay_s):
                                return

                now_after = time.monotonic()
                if sent:
                    next_due, skipped = _next_due_after_overrun(due_mono, now_after, period_s)
                    self._skipped_stale += skipped
                else:
                    retry_due = now_after + 0.005
                    if retry_due >= due_mono + period_s:
                        next_due, skipped = _next_due_after_overrun(due_mono, retry_due, period_s)
                        self._skipped_stale += skipped
                    else:
                        next_due = retry_due

                heapq.heappush(heap, [next_due, idx, period_s, item])

                # Yield USB_IO_LOCK briefly during repeated hardware TX stalls so CAN1 ISO stays responsive
                if max_elapsed_ms > 100.0 and self._consecutive_stalls >= 2:
                    if self._stop_event.wait(timeout=self.stall_backoff_s):
                        return
        finally:
            if winmm is not None:
                try:
                    winmm.timeEndPeriod(1)
                except Exception:
                    pass

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self.open()
        self._stop_event.clear()

        if not self.frames:
            return

        now_rtc = time.time()
        anchor_rtc = math.ceil(now_rtc / self.align_epoch_s) * self.align_epoch_s
        anchor_mono = time.monotonic() + (anchor_rtc - now_rtc)

        t = threading.Thread(
            target=self._scheduler_loop,
            args=(anchor_mono,),
            name="j1939-scheduler",
            daemon=True,
        )
        t.start()
        self._thread = t

    def stop(self, join_timeout: float = 2.0) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=join_timeout)
            self._thread = None


if __name__ == "__main__":
    sender = J1939Sender(channels=(0,), bitrate=250000, frames=DEFAULT_J1939_SCHEDULE)
    print("Broadcasting J1939 schedule on CAN1 (ch 0) @ 250000 bps... Press Ctrl+C to stop.")
    try:
        sender.start()
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        sender.close()