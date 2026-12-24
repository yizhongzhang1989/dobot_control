"""Real local sockets verify queue ordering and cancellation, not robot motion."""

import socket
import time

import pytest

from dobot_control.curve_queue import CurveQueue, LOOKAHEAD


def wait_for(predicate):
    end = time.monotonic() + 1
    while not predicate():
        assert time.monotonic() < end
        time.sleep(0.002)


def queue(count=40):
    client, server = socket.socketpair()
    server.settimeout(0.5)
    commands = [f"MovL({i},20,100,0,SpeedL=100,AccL=30,CP=100)" for i in range(count)]
    return CurveQueue("unused", commands, connection=client), server


def receive(server, expected):
    data = b""
    while len(data) < len(expected):
        data += server.recv(65536)
    assert data == expected


def test_prefills_before_ack_without_waiting_for_endpoint_and_reads_joined_split_replies():
    q, server = queue()
    try:
        calls = []
        q.write(0, guard=lambda: calls.append(True), send_before=time.monotonic() + 1)
        assert len(calls) == q.sent == LOOKAHEAD
        assert q.acknowledged == 0
        receive(server, b"".join(q.payloads[:LOOKAHEAD]))
        # One TCP read can contain several echoes or half an echo.
        replies = b"".join(f"0,{{}},{c};\n".encode() for c in q.commands[:LOOKAHEAD])
        server.sendall(replies[:13])
        server.sendall(replies[13:])
        wait_for(lambda: q.acknowledged == LOOKAHEAD)
        q.write(0, guard=lambda: None, send_before=time.monotonic() + 1)
        assert q.sent == LOOKAHEAD  # no host-time-based advance
        q.write(4, guard=lambda: None, send_before=time.monotonic() + 1)
        receive(server, b"".join(q.payloads[LOOKAHEAD : LOOKAHEAD + 4]))
        server.sendall(
            b"".join(f"0,{{}},{c};".encode() for c in q.commands[LOOKAHEAD : LOOKAHEAD + 4])
        )
        wait_for(lambda: q.acknowledged == LOOKAHEAD + 4)
        assert not q.error
    finally:
        q.cancel()
        q.worker.join(1)
        server.close()
    assert not q.worker.is_alive()


@pytest.mark.parametrize("reply", [b"-1,{},MovL(0);", b"0,{},Other();"])
def test_rejected_or_wrong_echo_is_terminal_and_not_retried(reply):
    q, server = queue(2)
    try:
        q.write(0, guard=lambda: None, send_before=time.monotonic() + 1)
        receive(server, b"".join(q.payloads))
        server.sendall(reply)
        wait_for(lambda: q.error)
        with pytest.raises(RuntimeError):
            q.write(1, guard=lambda: None, send_before=time.monotonic() + 1)
        assert q.sent == 2 and not q.acknowledged
    finally:
        q.cancel()
        q.worker.join(1)
        server.close()


def test_guard_withdrawal_between_commands_prevents_all_following_writes():
    q, server = queue()
    try:

        def guard():
            if q.sent:
                raise RuntimeError("cancel generation changed")

        with pytest.raises(RuntimeError, match="generation"):
            q.write(0, guard=guard, send_before=time.monotonic() + 1)
        q.cancel()
        q.worker.join(1)
        receive(server, q.payloads[0])
        assert server.recv(65536) == b""
        assert q.sent == 1
        with pytest.raises(RuntimeError, match="closed"):
            q.write(1, guard=lambda: None, send_before=time.monotonic() + 1)
    finally:
        q.cancel()
        server.close()


def test_expiration_never_sends_and_missing_ack_is_unknown_not_success():
    q, server = queue(2)
    try:
        with pytest.raises(TimeoutError, match="expired"):
            q.write(0, guard=lambda: None, send_before=time.monotonic() - 1)
        assert q.sent == 0
        q.write(0, guard=lambda: None, send_before=time.monotonic() + 1)
        receive(server, b"".join(q.payloads))
        wait_for(lambda: q.error)
        assert "unknown" in q.error
        assert q.acknowledged == 0
    finally:
        q.cancel()
        q.worker.join(1)
        server.close()


def test_serial_firmware_replies_keep_the_next_reply_deadline_not_the_batch_deadline(monkeypatch):
    monkeypatch.setattr("dobot_control.curve_queue.ACK_TIMEOUT", 0.15)
    q, server = queue(4)
    try:
        q.write(0, guard=lambda: None, send_before=time.monotonic() + 1)
        receive(server, b"".join(q.payloads))
        for index, command in enumerate(q.commands):
            time.sleep(0.075)
            server.sendall(f"0,{{}},{command};".encode())
            wait_for(lambda: q.acknowledged == index + 1 or q.error)
            assert not q.error
        assert q.acknowledged == 4
    finally:
        q.cancel()
        q.worker.join(1)
        server.close()
