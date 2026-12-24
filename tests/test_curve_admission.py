"""The complete curve is data bound to existing one-use launch authorization."""

import copy

import pytest

from dobot_control import admission, curve_admission


@pytest.fixture
def ticket(tmp_path, monkeypatch):
    fence = tmp_path / "cancel"
    fence.touch()
    monkeypatch.setenv(admission.CANCEL_ENV, str(fence))
    start = [0.1, 0.9, 0.14, 0.2]
    segments = [
        dict(positions=[0.1, 0.9, 0.15, 0.2], speed=50, acceleration=30, cp=100),
        dict(
            positions=[0.2, 0.8, 0.15, 0.2],
            via=[0.15, 0.85, 0.16, 0.2],
            speed=60,
            acceleration=35,
            cp=0,
        ),
    ]
    key = b"x" * 32
    identifier, changes = curve_admission.signed(key, 123, start, segments)
    return key, identifier, changes, fence, start, segments


def test_signed_payload_preserves_geometry_and_rates(ticket):
    key, identifier, changes, _, start, segments = ticket
    result = curve_admission.verify(changes, key, 123)
    assert result[0] == identifier and result[2] == 0
    assert result[3:] == (start, segments)
    # No fallback to the old stop-at-each-line command protocol.
    with pytest.raises(ValueError, match="incomplete"):
        admission.verify(changes, key, 123)


@pytest.mark.parametrize("index", range(28))
def test_every_payload_number_is_authenticated(ticket, index):
    key, _, changes, _, _, _ = ticket
    altered = copy.deepcopy(changes)
    altered[curve_admission.PAYLOAD][index] += 0.01
    with pytest.raises((RuntimeError, ValueError)):
        curve_admission.verify(altered, key, 123)


def test_cancellation_epoch_expiry_and_driver_identity_reject(ticket, monkeypatch):
    key, _, changes, fence, _, _ = ticket
    with pytest.raises(RuntimeError):
        curve_admission.verify(changes, key, 124)
    with pytest.raises(RuntimeError):
        curve_admission.verify(changes, b"y" * 32, 123)
    fence.write_bytes(b"x")
    with pytest.raises(RuntimeError):
        curve_admission.verify(changes, key, 123)
    fence.write_bytes(b"")
    monkeypatch.setattr(curve_admission.time, "monotonic", lambda: changes[admission.TICKET][3] + 1)
    with pytest.raises(RuntimeError):
        curve_admission.verify(changes, key, 123)


def test_plain_payload_and_partial_ticket_cannot_authorize(ticket):
    key, _, changes, _, _, _ = ticket
    for name in list(changes):
        altered = copy.deepcopy(changes)
        del altered[name]
        with pytest.raises(ValueError):
            curve_admission.verify(altered, key, 123)
    altered = copy.deepcopy(changes)
    altered[admission.TARGET][0] += 0.001
    with pytest.raises(RuntimeError):
        curve_admission.verify(altered, key, 123)
