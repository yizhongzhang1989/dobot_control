"""Long reviewed paths share one capacity across geometry, payload and queue."""

import socket

import pytest

from dobot_control import curve_admission, curve_path, curved, model, wide
from dobot_control.curve_queue import CurveQueue, LOOKAHEAD
from dobot_control.curve_feedback import CurveFeedback, FEEDBACK_WINDOW
from test_curved import path


def vertical_segments(count):
    start, _ = path()
    return start, [
        dict(
            positions=[*start[:2], start[2] + (0.01 if i % 2 == 0 else 0), start[3]],
            speed=100,
            acceleration=100,
            cp=0,
        )
        for i in range(count)
    ]


def circular_segments(count):
    start, _ = path()
    end = model.ik(model.pose(0.27, 0.02, 0.10, 1), start)
    via = model.ik(model.pose(0.26, 0.02, 0.11, 1), start)
    return start, [
        dict(positions=end if i % 2 == 0 else start, via=via, speed=100, acceleration=100, cp=0)
        for i in range(count)
    ]


@pytest.mark.parametrize("count", [512, 513, 601, curved.MAX_SEGMENTS])
def test_geometry_signed_payload_and_queue_cover_the_advertised_capacity(count, paired_env):
    start, segments = vertical_segments(count)
    moves = curved.plan(start, segments, wide.MODEL_WORKSPACE)
    assert len(moves) == count
    key = b"capacity-test-key" * 2
    identifier, parameters = curve_admission.signed(key, 123, start, segments)
    verified = curve_admission.verify(parameters, key, 123)
    assert verified[0] == identifier and verified[3:] == (start, segments)
    assert curve_path.limits()["max_legs"] == curved.MAX_SEGMENTS
    assert (
        len(parameters[curve_admission.PAYLOAD])
        <= curve_admission.parameter_schema()[curve_admission.PAYLOAD]["max_length"]
        <= 65536
    )
    client, server = socket.socketpair()
    queue = CurveQueue("unused", [x.command() for x in moves], connection=client)
    try:
        assert len(queue.commands) == count and queue.sent == 0
        assert LOOKAHEAD == 16  # Path capacity does not enlarge firmware lookahead.
    finally:
        queue.cancel()
        queue.worker.join(1)
        server.close()


def test_oversize_rejected_in_all_layers_before_any_connection(paired_env, monkeypatch):
    start, segments = vertical_segments(curved.MAX_SEGMENTS + 1)
    with pytest.raises(ValueError, match=f"received {len(segments)}"):
        curved.plan(start, segments, wide.MODEL_WORKSPACE)
    with pytest.raises(ValueError, match="payload"):
        curve_admission.signed(b"test" * 8, 123, start, segments)
    monkeypatch.setattr(socket, "create_connection", lambda *_a, **_kw: pytest.fail("connected"))
    with pytest.raises(ValueError, match="bounded"):
        CurveQueue("unused", ["MovL(0)"] * len(segments))


def test_driver_telemetry_is_bounded_and_preserves_absolute_record_identity():
    start, segments = vertical_segments(601)
    feedback = CurveFeedback(curved.plan(start, segments, wide.MODEL_WORKSPACE), (1, 0))
    feedback.segment = 530
    assert feedback.current_segment() == 530
    snapshot = feedback.snapshot(window=FEEDBACK_WINDOW)
    assert snapshot["record_offset"] == 466
    assert len(snapshot["records"]) == FEEDBACK_WINDOW + 2
    assert snapshot["records"][0]["segment"] == 466
    snapshot["records"][0]["segment"] = -1
    assert feedback.records[466]["segment"] == 466
    assert len(feedback.snapshot()["records"]) == 601


def test_application_accumulates_windows_and_rejects_missing_records():
    app = curve_path.CurvePath()
    app._lines = [None] * 601
    app._line_records = [{}] * 466
    app.active = {}
    records = [dict(segment=i, endpoint=None, measured_speeds=None) for i in range(466, 532)]
    fw = dict(
        curve=True,
        status="running",
        curve_feedback=dict(segment=530, fraction=0.5, record_offset=466, records=records),
    )
    app._advance_curves({}, 0, fw)
    assert len(app._line_records) == 529
    assert app._line_records[-1]["segment"] == 528
    assert app._line_records[-1]["positions"] is None
    fw["curve_feedback"]["record_offset"] = 531
    fw["curve_feedback"]["segment"] = 540
    with pytest.raises(RuntimeError, match="missed segments"):
        app._advance_curves({}, 0, fw)


def test_capability_is_bounded_by_the_actually_loaded_manager():
    assert curve_path.loaded_capacity({}) == 512
    assert (
        curve_path.loaded_capacity(dict(native_curve_max_segments=curved.MAX_SEGMENTS))
        == curved.MAX_SEGMENTS
    )
    assert curve_path.loaded_capacity(dict(native_curve_max_segments=4096)) == curved.MAX_SEGMENTS
    for bad in (True, 0, 1, 2.5, "2048"):
        with pytest.raises(ValueError, match="capacity"):
            curve_path.loaded_capacity(dict(native_curve_max_segments=bad))


def test_new_application_rejects_long_preview_for_an_old_manager_before_reading_state():
    import threading

    app = curve_path.CurvePath()
    app._lock = threading.Lock()
    app.point_allowed = app._curves_supported = True
    app._curve_max_segments = curve_path.loaded_capacity({})
    with pytest.raises(ValueError, match="512.*601"):
        app._preview_curves([{}] * 601)
