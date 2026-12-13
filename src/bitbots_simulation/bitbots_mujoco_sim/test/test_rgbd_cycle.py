import socket
import struct

import pytest
from bitbots_mujoco_sim.rcssservermj_protocol import _RGBD_HEADER, ProtocolError, receive_rgbd_cycle


def image(t=1.0, fid=1):
    name = b"rgbd"
    return (
        _RGBD_HEADER.pack(
            b"RGBD", 1, 3, _RGBD_HEADER.size + len(name), t, fid, 2, 2, 2.0, 2.0, 0.5, 0.5, 0.001, 12, 8, len(name)
        )
        + name
        + bytes(20)
    )


def exchange(payload, prior=None):
    a, b = socket.socketpair()
    try:
        a.sendall(struct.pack("!I", len(payload)) + payload)
        return receive_rgbd_cycle(b, "(RGBD (n rgbd)(f 1))", 2_000_000_000, prior, "rgbd")
    finally:
        a.close()
        b.close()


def test_delayed_capture_keeps_its_time_and_is_drained_before_return():
    frames, last = exchange(image())
    assert len(frames) == 1 and frames[0].time_ns == last == 1_000_000_000


@pytest.mark.parametrize(
    "payload,prior,reason",
    [
        (image(), 1_000_000_000, "increase"),
        (image(0.5), 1_000_000_000, "increase"),
        (image(3.0), None, "newer"),
        (image(fid=2), None, "announcements"),
        (b"(time (now 2))", None, "header"),
    ],
)
def test_wrong_or_repeated_images_fail_closed(payload, prior, reason):
    with pytest.raises(ProtocolError, match=reason):
        exchange(payload, prior)
