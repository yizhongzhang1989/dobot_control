"""One-shot admission for an entire native curve, using the existing launch key and fence.

The payload parameter is data, never permission. Old drivers reject the batch;
only a driver advertising the native-curve protocol may consume its signed start.
"""

import hashlib
import hmac
import math
import struct
import time

from . import admission, curved, model

PAYLOAD = "firmware.curve_path"
START = 9


def parameter_schema():
    return {
        PAYLOAD: dict(
            value=[],
            unit="native curve v1",
            minimum=-100.0,
            maximum=100.0,
            max_length=4 + curved.MAX_SEGMENTS * curved.ROW_SIZE,
        )
    }


def key_for(key, payload):
    # Include length and every coordinate, via point, ratio and CP tag. The
    # legacy MAC still binds the nonce, driver epoch, deadline and stop fence.
    curved.unpack(payload)
    encoded = struct.pack("!I", len(payload)) + struct.pack(f"!{len(payload)}d", *payload)
    return hmac.digest(key, b"m1-native-curve-v1:" + encoded, hashlib.sha256)


def signed(key, epoch, start, segments, valid_until=None, *, cancel_epoch=None):
    payload = curved.pack(start, segments)
    scoped = key_for(key, payload)
    identifier, parameters = admission._signed_parameters(
        scoped, epoch, START, segments[0]["positions"], valid_until, cancel_epoch=cancel_epoch
    )
    parameters[PAYLOAD] = payload
    return identifier, parameters


def verify(changes, key, epoch):
    if set(changes) != {admission.TARGET, admission.TICKET, admission.MAC, PAYLOAD}:
        raise ValueError("Incomplete native curve ticket")
    payload = changes[PAYLOAD]
    scoped = key_for(key, payload)
    target = model.checked(changes[admission.TARGET])
    ticket = model.vector(changes[admission.TICKET])
    mac = model.vector(changes[admission.MAC])
    op, identifier, challenge, expires = ticket
    generation = admission.cancel_generation()
    if (
        op != START
        or identifier != int(identifier)
        or not 0 < identifier <= 2**48
        or challenge != epoch
        or not math.isfinite(expires)
        or not 0 < expires - time.monotonic() <= admission.TICKET_LIFE
        or any(v != int(v) or not 0 <= v < 2**32 for v in mac)
        or not hmac.compare_digest(
            struct.pack("!4I", *map(int, mac)),
            admission._signature(scoped, ticket, target, generation),
        )
    ):
        raise RuntimeError("Invalid or expired native curve authorization")
    start, segments = curved.unpack(payload)
    if target != segments[0]["positions"]:
        raise ValueError("Native curve ticket and first endpoint differ")
    return int(identifier), expires, generation, start, segments


def authorize(transport, start, segments, *, valid_until, cancel_epoch):
    began = time.monotonic()
    while True:
        state = transport.read()
        if state.get("driver_monotonic", 0) >= began and state.get("firmware_input") == "idle":
            break
        if time.monotonic() - began >= 0.6:
            raise RuntimeError("Fresh native curve driver challenge unavailable")
        time.sleep(0.005)
    if (
        state.get("native_curve_path") is not True
        or state.get("backend") != "hardware"
        or not state.get("connected")
        or state.get("read_only", True)
        or not model.near(state["positions"], start, model.REST_RANGE)
    ):
        raise RuntimeError("Loaded native curve driver or start changed")
    identifier, changes = signed(
        admission.load_key(),
        state["firmware_epoch"],
        start,
        segments,
        valid_until,
        cancel_epoch=cancel_epoch,
    )
    admission._send(transport, changes)
    return identifier
