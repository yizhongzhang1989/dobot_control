"""Exercise the native feedback thread using local sockets only."""

from contextlib import closing
import ctypes
import socket
import struct
import time

import pytest

from dobot_control import _native, protocol
from loopback import packet, wait


def sample(stamp, z=0.12):
    raw = packet([-0.4, 0.8, z, 1.2], 5)
    struct.pack_into("<Q", raw, 32, stamp)
    return raw


def test_native_matches_independent_decoder():
    raw = sample(12345)
    raw[1008], raw[1019], raw[1021] = 1, 7, 3
    struct.pack_into("<QQ", raw, 8, 0x123456789, 0x100000000000001)
    struct.pack_into("<4d", raw, 480, 2.0, -3.0, 4.0, 5.0)
    struct.pack_into("<4d", raw, 1120, 4.0, 5.0, 6.0, 7.0)
    struct.pack_into("<4d", raw, 1168, 1.0, 2.0, 3.0, 4.0)
    for mode in range(1, 12):
        struct.pack_into("<Q", raw, 24, mode)
        assert _native.decode(bytes(raw)) == protocol.decode(raw)
    for offset in (1200, 1248):
        changed = raw.copy()
        struct.pack_into("<d", changed, offset, 1.0)
        assert _native.decode(bytes(changed)) == protocol.decode(changed)


@pytest.mark.parametrize("offset,value", [(0, 0), (48, 0), (1031, 7), (1027, 4), (32, 0)])
def test_bad_feedback_cannot_become_valid(offset, value):
    raw = sample(1)
    raw[offset] = value
    with pytest.raises(ValueError):
        _native.decode(bytes(raw))


def test_native_receiver_runs_while_interpreter_holds_gil():
    a, b = socket.socketpair()
    with a, b, closing(_native.Receiver(a.fileno())) as rx:
        raw = sample(1000)
        b.sendall(raw[:21])
        b.sendall(raw[21:])
        s, _, _, fresh = rx.next()
        assert fresh
        rx.start_meter(_native.SpeedWindow(1000, s["positions"], 50, 50))
        payload = b"".join(sample(1000 + i * 8, 0.12 + i * 0.00008) for i in range(1, 8))
        b.sendall(payload)
        # PyDLL deliberately does not release the GIL. No Python dequeue or
        # socket calls occur while the native worker records these samples.
        ctypes.PyDLL(None).usleep(40000)
        now = time.monotonic()
        window, duplicate = rx.finish_meter()
        report = window.snapshot(duplicate)
        assert report["samples"] == 7 and not duplicate
        assert report["robust_peak_si"][2] == pytest.approx(0.01)
        rows = [rx.next() for _ in range(7)]
        assert [s["timestamp_ms"] for s, _, _, _ in rows] == list(range(1008, 1057, 8))
        assert rows[-1][1] < now


def test_duplicate_does_not_retimestamp_and_change_is_rejected():
    a, b = socket.socketpair()
    with a, b, closing(_native.Receiver(a.fileno())) as rx:
        first = sample(10)
        b.sendall(first + first)
        _, _, clock, ok = rx.next()
        assert ok and clock.stats["duplicates"] == 0
        _, _, clock, ok = rx.next()
        assert not ok and clock.issue is None and clock.stats["duplicates"] == 1
        b.sendall(sample(10, 0.13))
        with pytest.raises(ValueError, match="without advancing"):
            rx.next()
        assert not rx.healthy


def test_no_silent_drop_when_consumer_stalls():
    a, b = socket.socketpair()
    with a, b, closing(_native.Receiver(a.fileno())) as rx:
        b.sendall(b"".join(sample(1000 + 8 * i) for i in range(12)))
        wait(lambda: not rx.healthy)
        with pytest.raises(ValueError, match="overrun"):
            rx.next()


def test_freeze_fault_starts_strictly_after_500ms():
    clock = _native.FeedbackClock()
    assert clock.accept(1000, 1.0)
    for i in range(1, 63):
        assert not clock.accept(1000, 1 + i * 0.008)
    assert not clock.accept(1000, 1.5)
    assert not clock.stats["freeze_over_500ms"] and clock.issue is None
    with pytest.raises(ValueError, match="source_timestamp_frozen"):
        clock.accept(1000, 1.501)
    assert clock.issue["max_freeze_ms"] == pytest.approx(501)
    assert clock.accept(1512, 1.512)
    assert clock.stats["freeze_faults"] == 1


@pytest.mark.parametrize("gap", [204, 500, 501])
def test_repeated_burst_counts_final_interval(gap):
    c = _native.FeedbackClock()
    assert c.accept(1000, 1.0)
    for ms in range(8, gap, 8):
        assert not c.accept(1000, 1.0 + ms * 0.001)
    if gap <= 500:
        assert c.accept(1000 + gap, 1.0 + gap * 0.001)
        assert c.stats["freeze_resumes"] == 1 and c.issue is None
        assert c.stats["device_delta_ms"] == gap
    else:
        with pytest.raises(ValueError, match="source_timestamp_frozen"):
            c.accept(1000 + gap, 1.0 + gap * 0.001)


def test_repeat_allowance_cannot_mask_a_gap_without_repeats_or_a_time_jump():
    for repeat in [False, True]:
        c = _native.FeedbackClock()
        assert c.accept(1000, 1.0)
        if repeat:
            assert not c.accept(1000, 1.008)
        with pytest.raises(ValueError, match="source_timestamp_gap" if repeat else "arrival_gap"):
            c.accept(1204, 1.016 if repeat else 1.204)


@pytest.mark.parametrize("read_only,mode", [(True, 4), (True, 5), (False, 4), (False, 5)])
def test_native_socket_tolerates_short_freeze_in_all_modes(read_only, mode):
    a, b = socket.socketpair()
    with a, b, closing(_native.Receiver(a.fileno(), read_only=read_only)) as rx:
        raw = sample(1000)
        if mode == 4:
            struct.pack_into("<Q", raw, 24, 4)
            raw[1014] = raw[1026] = 0
        b.sendall(raw)
        _, start, _, _ = rx.next()
        for _ in range(24):
            time.sleep(0.008)
            b.sendall(raw)
            _, _, _, fresh = rx.next()
            assert not fresh
        elapsed = round((time.monotonic() - start) * 1000)
        assert 120 < elapsed < 500
        struct.pack_into("<Q", raw, 32, 1000 + elapsed)
        b.sendall(raw)
        _, _, clock, fresh = rx.next()
        assert fresh and clock.stats["freeze_resumes"] == 1
        assert clock.issue is None
