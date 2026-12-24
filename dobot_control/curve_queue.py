"""Bounded native command lookahead. Only the ROS manager write loop sends.

The reader accepts FIFO command echoes, never interprets ACK as arrival, and
never reconnects or retries an unknown write. ResetRobot remains the physical
queue fence; closing this connection alone is not a confirmed stop.
"""

from collections import deque
import select
import socket
import threading
import time

from . import protocol
from .curved import MAX_SEGMENTS

LOOKAHEAD = 16
ACK_TIMEOUT = 0.4


class CurveQueue:
    def __init__(self, host, commands, *, connection=None):
        if not 2 <= len(commands) <= MAX_SEGMENTS:
            raise ValueError("Expected a bounded, validated native path")
        self.commands = tuple(commands)
        self.payloads = tuple(command.encode("ascii") for command in commands)
        self.socket = connection or socket.create_connection((host, 30003), timeout=0.2)
        if self.socket.family in (socket.AF_INET, socket.AF_INET6):
            self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.socket.setblocking(False)
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.pending = deque()
        self.reply_deadline = None
        self.sent = 0
        self.acknowledged = 0
        self.error = None
        self.receipts = []
        self.worker = threading.Thread(target=self._receive, daemon=True, name="m1-curve-ack")
        self.worker.start()

    def write(self, measured_segment, *, guard, send_before):
        """Fill finite lookahead, without waiting for an endpoint or ACK.

        measured_segment is feedback-derived, not an elapsed-time estimate.
        All operations on a possibly partial write are terminal: its bytes
        may already be executing. Each command has its own final guard.
        """
        if type(measured_segment) is not int or not 0 <= measured_segment < len(self.commands):
            raise ValueError("Invalid measured native segment")
        with self.lock:
            if self.closed.is_set() or self.error:
                raise RuntimeError(self.error or "Native curve queue closed")
            stop = min(len(self.commands), measured_segment + LOOKAHEAD)
            while self.sent < stop:
                guard()
                now = time.monotonic()
                if now >= send_before:
                    raise TimeoutError("Native curve dispatch expired")
                index = self.sent
                try:
                    count = self.socket.send(self.payloads[index])
                    if count != len(self.payloads[index]):
                        raise ConnectionError("Partial native curve write; outcome unknown")
                except OSError as exc:
                    self.error = str(exc)
                    raise
                self.sent += 1
                if not self.pending:
                    self.reply_deadline = now + ACK_TIMEOUT
                self.pending.append(index)
                self.receipts.append(dict(segment=index, sent_monotonic=now, ack_monotonic=None))

    def _receive(self):
        buffer = b""
        try:
            while not self.closed.is_set():
                ready, _, _ = select.select([self.socket], [], [], 0.02)
                if ready:
                    data = self.socket.recv(16384)
                    if not data:
                        raise ConnectionError("Native curve socket closed")
                    buffer += data
                with self.lock:
                    while b";" in buffer:
                        reply, buffer = buffer.split(b";", 1)
                        if not self.pending:
                            raise RuntimeError("Unsolicited native curve reply")
                        index = self.pending[0]
                        now = time.monotonic()
                        if now >= self.reply_deadline:
                            raise TimeoutError("Native curve ACK late; outcome unknown")
                        protocol.parse_reply(reply + b";", self.commands[index])
                        self.pending.popleft()
                        # Firmware serializes command acceptance. Only the
                        # FIFO head can reply next; queued commands must not
                        # all expire relative to the first batch send. A
                        # missing next reply remains terminal, with no retry.
                        self.reply_deadline = now + ACK_TIMEOUT if self.pending else None
                        self.acknowledged += 1
                        self.receipts[index]["ack_monotonic"] = now
                    if len(buffer) > 65536:
                        raise ValueError("Oversized native curve reply")
                    if self.pending and time.monotonic() >= self.reply_deadline:
                        raise TimeoutError("Native curve ACK timed out; outcome unknown")
        except (OSError, ValueError, RuntimeError) as exc:
            with self.lock:
                if not self.closed.is_set():
                    self.error = str(exc)
        finally:
            self.socket.close()

    def snapshot(self):
        with self.lock:
            return dict(sent=self.sent, acknowledged=self.acknowledged, error=self.error)

    def cancel(self):
        # Serialize against the write loop. No byte may be sent after this
        # returns; the caller must still issue and verify the existing stop.
        with self.lock:
            self.closed.set()
            try:
                self.socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
