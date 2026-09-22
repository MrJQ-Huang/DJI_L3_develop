"""Thread-safe shared logging primitives for the perception workbench.

This module deliberately has no knowledge of pages, devices, SDKs, or the
visual theme.  It provides one small boundary that the Qt shell can use to
collect messages from the GUI thread, QProcess callbacks, worker threads, and
optional standard-library logging handlers.

The Qt-facing contract is:

* ``SharedLogBus.record_added`` emits one :class:`LogRecord` per accepted
  record.
* ``SharedLogBus.cleared`` emits after the in-memory history is cleared.
* Calls made from a non-owner thread are queued to the bus' Qt thread when a
  Qt application is running.
* ``snapshot()`` always returns an immutable tuple captured under a lock.

The module is intentionally usable without creating a QApplication.  In that
case records are still protected by a re-entrant lock, but callers should not
use a GUI widget as a direct subscriber from a worker thread.
"""

from __future__ import annotations

import json
import logging as std_logging
import threading
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime
from enum import Enum, IntEnum
from pathlib import Path
from typing import Any, Callable, Deque, Iterable, Iterator, List, Optional, Union

from PyQt5.QtCore import QCoreApplication, QObject, QThread, Qt, pyqtSignal, pyqtSlot


class LogSource(str, Enum):
    """Stable source identifiers used by the shared log filter."""

    SYSTEM = "SYSTEM"
    CAMERA = "CAMERA"
    RADAR = "RADAR"
    LIDAR = "LIDAR"
    ROS = "ROS"
    SDK = "SDK"
    UNKNOWN = "UNKNOWN"

    @classmethod
    def coerce(cls, value: Union["LogSource", str, None]) -> "LogSource":
        """Convert common user-facing spellings to a known source."""
        if isinstance(value, cls):
            return value
        if value is None:
            return cls.SYSTEM
        text = str(value).strip()
        if not text:
            return cls.SYSTEM
        normalized = text.upper().replace("-", "_").replace(" ", "_")
        aliases = {
            "SYS": cls.SYSTEM,
            "SYSTEM": cls.SYSTEM,
            "CAM": cls.CAMERA,
            "CAMERA": cls.CAMERA,
            "RADAR": cls.RADAR,
            "ARS548": cls.RADAR,
            "LIDAR": cls.LIDAR,
            "LASER": cls.LIDAR,
            "ROS2": cls.ROS,
            "ROS": cls.ROS,
            "MVS": cls.SDK,
            "SDK": cls.SDK,
            "UNKNOWN": cls.UNKNOWN,
        }
        return aliases.get(normalized, cls.UNKNOWN)


class LogLevel(IntEnum):
    """Severity values compatible with the standard ``logging`` module."""

    DEBUG = std_logging.DEBUG
    INFO = std_logging.INFO
    WARNING = std_logging.WARNING
    ERROR = std_logging.ERROR
    CRITICAL = std_logging.CRITICAL

    @classmethod
    def coerce(cls, value: Union["LogLevel", str, int, None]) -> "LogLevel":
        """Convert standard logging values and common aliases."""
        if isinstance(value, cls):
            return value
        if value is None:
            return cls.INFO
        if isinstance(value, str):
            normalized = value.strip().upper()
            aliases = {
                "WARN": cls.WARNING,
                "WARNING": cls.WARNING,
                "ERR": cls.ERROR,
                "ERROR": cls.ERROR,
                "FATAL": cls.CRITICAL,
                "CRITICAL": cls.CRITICAL,
                "DEBUG": cls.DEBUG,
                "INFO": cls.INFO,
            }
            if normalized in aliases:
                return aliases[normalized]
            try:
                value = int(normalized)
            except ValueError:
                return cls.INFO
        try:
            numeric = int(value)
        except (TypeError, ValueError):
            return cls.INFO
        if numeric >= cls.CRITICAL:
            return cls.CRITICAL
        if numeric >= cls.ERROR:
            return cls.ERROR
        if numeric >= cls.WARNING:
            return cls.WARNING
        if numeric >= cls.INFO:
            return cls.INFO
        return cls.DEBUG


def _now() -> datetime:
    """Return an aware local timestamp suitable for operator-facing logs."""
    return datetime.now().astimezone()


def _timestamp_text(value: datetime) -> str:
    """Serialize a timestamp without losing timezone information."""
    if value.tzinfo is None:
        return value.isoformat(timespec="milliseconds")
    return value.isoformat(timespec="milliseconds")


@dataclass(frozen=True)
class LogRecord:
    """An immutable, serializable entry in the shared log history.

    ``sequence`` is assigned by :class:`SharedLogBus` and is useful when two
    worker threads produce records in the same millisecond.  A record created
    by a caller may leave it at zero; the bus will assign the next sequence
    when it accepts the record.
    """

    timestamp: datetime
    source: LogSource
    level: LogLevel
    message: str
    context: str = ""
    thread_name: str = ""
    sequence: int = 0

    @classmethod
    def create(
        cls,
        message: Any,
        source: Union[LogSource, str, None] = LogSource.SYSTEM,
        level: Union[LogLevel, str, int, None] = LogLevel.INFO,
        *,
        context: str = "",
        thread_name: Optional[str] = None,
        timestamp: Optional[datetime] = None,
    ) -> "LogRecord":
        """Build a normalized record for callers that do not need a bus."""
        return cls(
            timestamp=timestamp or _now(),
            source=LogSource.coerce(source),
            level=LogLevel.coerce(level),
            message=str(message),
            context=str(context or ""),
            thread_name=thread_name or threading.current_thread().name,
        )

    @property
    def level_name(self) -> str:
        return self.level.name

    @property
    def timestamp_iso(self) -> str:
        return _timestamp_text(self.timestamp)

    def as_dict(self) -> dict:
        """Return a JSON-compatible representation of the record."""
        return {
            "sequence": self.sequence,
            "timestamp": self.timestamp_iso,
            "source": self.source.value,
            "level": self.level.name,
            "message": self.message,
            "context": self.context,
            "thread": self.thread_name,
        }

    def to_dict(self) -> dict:
        """Alias kept explicit for serializers and external integrations."""
        return self.as_dict()

    @classmethod
    def from_dict(cls, value: dict) -> "LogRecord":
        """Recreate a record from :meth:`as_dict` output."""
        if not isinstance(value, dict):
            raise TypeError("log record data must be a mapping")
        raw_timestamp = value.get("timestamp")
        if raw_timestamp:
            timestamp = datetime.fromisoformat(str(raw_timestamp).replace("Z", "+00:00"))
        else:
            timestamp = _now()
        try:
            sequence = int(value.get("sequence", 0))
        except (TypeError, ValueError):
            sequence = 0
        return cls(
            timestamp=timestamp,
            source=LogSource.coerce(value.get("source")),
            level=LogLevel.coerce(value.get("level")),
            message=str(value.get("message", "")),
            context=str(value.get("context", "") or ""),
            thread_name=str(value.get("thread", "") or ""),
            sequence=sequence,
        )

    def format_text(self, *, include_context: bool = True) -> str:
        """Render a compact line suitable for a human-readable log view."""
        timestamp = self.timestamp.astimezone().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = (
            f"{timestamp} | {self.level.name:<8} | "
            f"{self.source.value:<6} | {self.message}"
        )
        if include_context and self.context:
            line += f" [{self.context}]"
        return line


RecordFilter = Callable[[LogRecord], bool]
Subscriber = Callable[[LogRecord], None]


class LogSubscription:
    """Closable handle returned by :meth:`SharedLogBus.subscribe`."""

    def __init__(self, bus: "SharedLogBus", callback: Subscriber):
        self._bus = bus
        self._callback = callback
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    def unsubscribe(self) -> None:
        if not self._closed:
            self._bus.unsubscribe(self._callback)
            self._closed = True

    close = unsubscribe

    def __enter__(self) -> "LogSubscription":
        return self

    def __exit__(self, _exc_type, _exc_value, _traceback) -> None:
        self.unsubscribe()


class SharedLogBus(QObject):
    """A bounded, Qt-aware log history shared by all application pages.

    The object should normally be constructed in the GUI thread and kept alive
    by the main window.  Worker threads may call :meth:`append` directly.  If
    a Qt application is running, those calls are delivered to the bus owner's
    thread through a queued Qt signal before the history and public signals
    are updated.
    """

    record_added = pyqtSignal(object)
    records_changed = pyqtSignal()
    cleared = pyqtSignal()

    # Qt-style aliases make the boundary convenient for code using camelCase.
    recordAdded = record_added
    recordsChanged = records_changed

    _queued_record = pyqtSignal(object)
    _queued_clear = pyqtSignal(object)

    def __init__(self, parent: Optional[QObject] = None, max_records: int = 2000):
        super().__init__(parent)
        if int(max_records) <= 0:
            raise ValueError("max_records must be greater than zero")
        self._lock = threading.RLock()
        self._records: Deque[LogRecord] = deque()
        self._max_records = int(max_records)
        self._sequence = 0
        self._subscriptions: List[Subscriber] = []
        self._queued_record.connect(self._append_on_owner_thread, Qt.QueuedConnection)
        self._queued_clear.connect(self._clear_on_owner_thread, Qt.QueuedConnection)

    @property
    def max_records(self) -> int:
        with self._lock:
            return self._max_records

    def set_max_records(self, value: int) -> None:
        """Change the history bound and discard only the oldest excess entries."""
        value = int(value)
        if value <= 0:
            raise ValueError("max_records must be greater than zero")
        with self._lock:
            self._max_records = value
            while len(self._records) > value:
                self._records.popleft()
        self.records_changed.emit()

    def _needs_qt_dispatch(self) -> bool:
        app = QCoreApplication.instance()
        if app is None:
            return False
        return QThread.currentThread() != self.thread()

    @staticmethod
    def _normalize_record(record: LogRecord) -> LogRecord:
        if not isinstance(record, LogRecord):
            raise TypeError("record must be a LogRecord")
        if record.timestamp.tzinfo is None:
            # Keep caller-provided wall time intact while making serialization
            # deterministic for consumers that expect an aware datetime.
            timestamp = record.timestamp.astimezone()
            record = replace(record, timestamp=timestamp)
        return record

    def append(
        self,
        message: Any,
        source: Union[LogSource, str, None] = LogSource.SYSTEM,
        level: Union[LogLevel, str, int, None] = LogLevel.INFO,
        *,
        context: str = "",
        thread_name: Optional[str] = None,
        timestamp: Optional[datetime] = None,
    ) -> LogRecord:
        """Create and accept a record.

        The return value is the normalized record.  When called from a worker
        thread while a Qt event loop is running, the return precedes delivery
        to subscribers; the actual history update is queued asynchronously.
        """
        record = LogRecord.create(
            message,
            source=source,
            level=level,
            context=context,
            thread_name=thread_name,
            timestamp=timestamp,
        )
        return self.add(record)

    # Familiar aliases for callers migrating from ``log.emit(message)``.
    log = append
    emit = append

    def add(self, record: LogRecord) -> LogRecord:
        """Accept an existing immutable record."""
        record = self._normalize_record(record)
        if self._needs_qt_dispatch():
            self._queued_record.emit(record)
            return record
        self._append_on_owner_thread(record)
        return record

    append_record = add

    @pyqtSlot(object)
    def _append_on_owner_thread(self, record: LogRecord) -> None:
        with self._lock:
            self._sequence += 1
            accepted = replace(record, sequence=self._sequence)
            self._records.append(accepted)
            while len(self._records) > self._max_records:
                self._records.popleft()
            subscribers = tuple(self._subscriptions)

        self.record_added.emit(accepted)
        self.records_changed.emit()

        # ``record_added`` is the preferred Qt API.  The explicit subscriber
        # list is useful for lightweight Python integrations and makes
        # subscribe/unsubscribe independent from Qt's connection bookkeeping.
        for callback in subscribers:
            try:
                callback(accepted)
            except Exception:
                # A logging observer must never break device or UI work.
                continue

    def subscribe(self, callback: Subscriber, *, replay: bool = False) -> LogSubscription:
        """Subscribe a Python callback and return a closable subscription.

        Qt widgets should generally connect to ``record_added`` directly so
        Qt can choose a queued delivery based on the receiver's thread.  This
        method is intended for lightweight adapters and tests.  If ``replay``
        is true, existing records are sent synchronously to the caller before
        the subscription handle is returned.
        """
        if not callable(callback):
            raise TypeError("callback must be callable")
        with self._lock:
            if callback not in self._subscriptions:
                self._subscriptions.append(callback)
            records = self.snapshot() if replay else ()
        for record in records:
            try:
                callback(record)
            except Exception:
                continue
        return LogSubscription(self, callback)

    def unsubscribe(self, callback: Union[Subscriber, LogSubscription]) -> None:
        """Remove a Python callback if it is currently subscribed."""
        if isinstance(callback, LogSubscription):
            callback = callback._callback
        with self._lock:
            self._subscriptions = [
                item for item in self._subscriptions if item is not callback
            ]

    def snapshot(
        self,
        *,
        source: Union[LogSource, str, None] = None,
        level: Union[LogLevel, str, int, None] = None,
        min_level: Union[LogLevel, str, int, None] = None,
        predicate: Optional[RecordFilter] = None,
    ) -> tuple:
        """Return a stable, immutable snapshot with optional filters."""
        source_filter = LogSource.coerce(source) if source is not None else None
        level_filter = LogLevel.coerce(level) if level is not None else None
        minimum = LogLevel.coerce(min_level) if min_level is not None else None
        with self._lock:
            records = tuple(self._records)
        if source_filter is not None:
            records = tuple(item for item in records if item.source == source_filter)
        if level_filter is not None:
            records = tuple(item for item in records if item.level == level_filter)
        if minimum is not None:
            records = tuple(item for item in records if item.level >= minimum)
        if predicate is not None:
            records = tuple(item for item in records if predicate(item))
        return records

    def __len__(self) -> int:
        with self._lock:
            return len(self._records)

    @property
    def count(self) -> int:
        return len(self)

    @property
    def latest(self) -> Optional[LogRecord]:
        with self._lock:
            return self._records[-1] if self._records else None

    def clear(
        self,
        source: Union[LogSource, str, None] = None,
    ) -> None:
        """Clear history and notify subscribers.

        A call from a worker thread is queued when a Qt event loop is
        available, matching :meth:`add`'s delivery semantics.
        """
        source_filter = LogSource.coerce(source) if source is not None else None
        if self._needs_qt_dispatch():
            self._queued_clear.emit(source_filter)
            return
        self._clear_on_owner_thread(source_filter)

    @pyqtSlot(object)
    def _clear_on_owner_thread(self, source: Optional[LogSource] = None) -> None:
        with self._lock:
            if source is None:
                had_records = bool(self._records)
                self._records.clear()
            else:
                remaining = deque(
                    record for record in self._records if record.source != source)
                had_records = len(remaining) != len(self._records)
                self._records = remaining
        if had_records:
            self.cleared.emit()
            self.records_changed.emit()

    def to_text(
        self,
        records: Optional[Iterable[LogRecord]] = None,
        *,
        include_context: bool = True,
        trailing_newline: bool = False,
    ) -> str:
        """Render records as aligned human-readable lines."""
        selected = tuple(records) if records is not None else self.snapshot()
        text = "\n".join(
            record.format_text(include_context=include_context) for record in selected
        )
        if trailing_newline and text:
            text += "\n"
        return text

    def to_jsonl(self, records: Optional[Iterable[LogRecord]] = None) -> str:
        """Render records as UTF-8 friendly newline-delimited JSON."""
        selected = tuple(records) if records is not None else self.snapshot()
        return "\n".join(
            json.dumps(record.as_dict(), ensure_ascii=False, separators=(",", ":"))
            for record in selected
        )

    def export(
        self,
        path: Union[str, Path],
        *,
        format: Optional[str] = None,
        records: Optional[Iterable[LogRecord]] = None,
        encoding: str = "utf-8",
    ) -> Path:
        """Export the current or supplied records to text or JSONL.

        If ``format`` is omitted, ``.json``, ``.jsonl`` and ``.ndjson`` use
        JSONL; all other suffixes use the aligned text format.
        """
        target = Path(path).expanduser()
        selected_format = (format or target.suffix.lstrip(".") or "txt").lower()
        if selected_format in {"json", "jsonl", "ndjson"}:
            payload = self.to_jsonl(records)
        elif selected_format in {"txt", "text", "log"}:
            payload = self.to_text(records, trailing_newline=True)
        else:
            raise ValueError(
                f"unsupported log export format: {selected_format}; "
                "use text or jsonl"
            )
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(payload, encoding=encoding)
        return target


class BusLoggingHandler(std_logging.Handler):
    """Optional adapter from Python's logging package to ``SharedLogBus``."""

    def __init__(
        self,
        bus: SharedLogBus,
        source: Union[LogSource, str] = LogSource.SYSTEM,
        *,
        context: str = "",
        level: int = std_logging.NOTSET,
    ):
        super().__init__(level=level)
        if not isinstance(bus, SharedLogBus):
            raise TypeError("bus must be a SharedLogBus")
        self.bus = bus
        self.source = LogSource.coerce(source)
        self.context = context

    def emit(self, record: std_logging.LogRecord) -> None:
        try:
            self.bus.append(
                self.format(record),
                source=self.source,
                level=record.levelno,
                context=self.context,
                thread_name=record.threadName,
                timestamp=datetime.fromtimestamp(record.created).astimezone(),
            )
        except Exception:
            # The logging subsystem must not raise into the producer.
            self.handleError(record)


__all__ = [
    "BusLoggingHandler",
    "LogLevel",
    "LogRecord",
    "LogSource",
    "LogSubscription",
    "SharedLogBus",
]
