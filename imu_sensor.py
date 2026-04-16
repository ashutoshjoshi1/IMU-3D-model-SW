from __future__ import annotations

import csv
import threading
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

import serial


class IMUSensor:
    """Streaming parser for WitMotion JY901 / JY901S TTL-UART output.

    The JY901 continuously emits 11-byte frames at its configured rate.
    Frame layout:
        byte 0: 0x55 (start)
        byte 1: packet type (0x50 time, 0x51 acc, 0x52 gyro, 0x53 angle, 0x54 mag, ...)
        bytes 2..9: little-endian signed 16-bit data pairs (and optional temperature)
        byte 10: checksum = sum(bytes 0..9) & 0xFF
    """

    DATA_KEYS = [
        "AccX", "AccY", "AccZ",
        "AsX", "AsY", "AsZ",
        "HX", "HY", "HZ",
        "AngX", "AngY", "AngZ",
        "Temp",
    ]

    FRAME_START = 0x55
    FRAME_LEN = 11

    def __init__(self, logger=None) -> None:
        self.logger = logger

        self._serial: Optional[serial.Serial] = None
        self._reader_thread: Optional[threading.Thread] = None
        self._stop_flag = threading.Event()
        self._buf = bytearray()

        self._latest: dict = {}
        self._state_lock = threading.Lock()

        self._csv_lock = threading.Lock()
        self._csv_handle = None
        self._csv_writer = None
        self._csv_path: Optional[Path] = None
        self._sample_count = 0

        self._update_callback: Optional[Callable[[dict], None]] = None

        self._raw_byte_count = 0
        self._frame_count = 0
        self._last_raw_hex = ""

    @property
    def connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    @property
    def recording(self) -> bool:
        return self._csv_writer is not None

    @property
    def csv_path(self) -> Optional[Path]:
        return self._csv_path

    @property
    def sample_count(self) -> int:
        return self._sample_count

    @property
    def raw_byte_count(self) -> int:
        return self._raw_byte_count

    @property
    def frame_count(self) -> int:
        return self._frame_count

    @property
    def last_raw_hex(self) -> str:
        return self._last_raw_hex

    def set_update_callback(self, callback: Optional[Callable[[dict], None]]) -> None:
        self._update_callback = callback

    def open(self, port: str, baud: int) -> None:
        self.close()
        self._stop_flag.clear()
        self._raw_byte_count = 0
        self._frame_count = 0
        self._last_raw_hex = ""
        self._buf.clear()
        self._latest = {}
        self._serial = serial.Serial(port, baud, timeout=0.1)
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

    def close(self) -> None:
        self.stop_recording()
        self._stop_flag.set()
        thread = self._reader_thread
        self._reader_thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        ser = self._serial
        self._serial = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def get_latest(self) -> dict:
        with self._state_lock:
            return dict(self._latest)

    def start_recording(self, output_dir: Path) -> Path:
        self.stop_recording()
        output_dir.mkdir(parents=True, exist_ok=True)
        path = output_dir / f"imu_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with self._csv_lock:
            self._csv_handle = path.open("w", newline="", encoding="utf-8")
            self._csv_writer = csv.writer(self._csv_handle)
            self._csv_writer.writerow(["timestamp"] + self.DATA_KEYS)
            self._csv_handle.flush()
            self._csv_path = path
            self._sample_count = 0
        return path

    def stop_recording(self) -> Optional[Path]:
        with self._csv_lock:
            handle = self._csv_handle
            path = self._csv_path
            self._csv_writer = None
            self._csv_handle = None
            self._csv_path = None
        if handle is not None:
            try:
                handle.flush()
                handle.close()
            except Exception:
                pass
        return path

    def _reader_loop(self) -> None:
        while not self._stop_flag.is_set():
            ser = self._serial
            if ser is None or not ser.is_open:
                break
            try:
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
            except Exception as exc:
                if self.logger is not None:
                    self.logger.error("IMU", f"Serial read error: {exc}")
                break
            if not data:
                continue
            self._raw_byte_count += len(data)
            self._last_raw_hex = data.hex()
            self._buf.extend(data)
            self._parse_buffer()

    def _parse_buffer(self) -> None:
        updated = False
        while len(self._buf) >= self.FRAME_LEN:
            if self._buf[0] != self.FRAME_START:
                del self._buf[0]
                continue
            frame = bytes(self._buf[: self.FRAME_LEN])
            checksum = sum(frame[:10]) & 0xFF
            if checksum != frame[10]:
                del self._buf[0]
                continue
            if self._handle_frame(frame):
                updated = True
            del self._buf[: self.FRAME_LEN]
            self._frame_count += 1

        if updated:
            self._emit_snapshot(self._snapshot())

    def _handle_frame(self, frame: bytes) -> bool:
        def short(lo_idx: int) -> int:
            value = (frame[lo_idx + 1] << 8) | frame[lo_idx]
            if value >= 0x8000:
                value -= 0x10000
            return value

        frame_type = frame[1]
        new_values: dict[str, float] = {}
        if frame_type == 0x51:
            new_values["AccX"] = short(2) / 32768 * 16
            new_values["AccY"] = short(4) / 32768 * 16
            new_values["AccZ"] = short(6) / 32768 * 16
            new_values["Temp"] = short(8) / 100
        elif frame_type == 0x52:
            new_values["AsX"] = short(2) / 32768 * 2000
            new_values["AsY"] = short(4) / 32768 * 2000
            new_values["AsZ"] = short(6) / 32768 * 2000
            new_values["Temp"] = short(8) / 100
        elif frame_type == 0x53:
            new_values["AngX"] = short(2) / 32768 * 180
            new_values["AngY"] = short(4) / 32768 * 180
            new_values["AngZ"] = short(6) / 32768 * 180
            # new_values["Temp"] = short(8) / 100
        elif frame_type == 0x54:
            new_values["HX"] = float(short(2))
            new_values["HY"] = float(short(4))
            new_values["HZ"] = float(short(6))
        else:
            return False

        rounded = {key: round(value, 3) for key, value in new_values.items()}
        with self._state_lock:
            self._latest.update(rounded)
        return True

    def _snapshot(self) -> dict:
        with self._state_lock:
            return {key: self._latest.get(key) for key in self.DATA_KEYS}

    def _emit_snapshot(self, snapshot: dict) -> None:
        with self._csv_lock:
            if self._csv_writer is not None and self._csv_handle is not None:
                row = [datetime.now().isoformat(timespec="milliseconds")]
                row.extend(
                    "" if snapshot[key] is None else snapshot[key]
                    for key in self.DATA_KEYS
                )
                try:
                    self._csv_writer.writerow(row)
                    self._csv_handle.flush()
                    self._sample_count += 1
                except Exception as exc:
                    if self.logger is not None:
                        self.logger.error("IMU", f"CSV write failed: {exc}")

        callback = self._update_callback
        if callback is not None:
            try:
                callback(snapshot)
            except Exception:
                pass
