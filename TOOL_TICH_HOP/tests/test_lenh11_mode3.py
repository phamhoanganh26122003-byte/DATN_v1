"""Loopback byte trong RAM, không sử dụng serial."""
import pytest
from tich_hop import stm32_link as link


@pytest.mark.parametrize("apply", [0, 1])
def test_mode3_loopback(apply):
    if apply:
        with pytest.raises(ValueError):
            link.ctrl_mode_v461_frame(3, 1)
    tx = link.ctrl_mode_v461_frame(3, apply, 42, cho_phep_ap_dung=bool(apply))
    frames = link.protocol.Decoder().feed(tx, final=True)
    assert frames == [(0x30, 42, bytes([3, apply]))]
    mode, active = frames[0][2]
    reply = link.ctrl_status_reply_v461_frame(mode, active, 100, 2345, [0.]*6, [0]*6,
                                               [0.]*6, seq=43, ext86=True, flags=16*active)
    assert link.protocol.Decoder().feed(reply, final=True)[0][0] == 0x96
    status = link.decode_ctrl_status_v461_frame(reply)
    assert (status["mode"], status["mode_name"], status["apply"], status["wire_seq"]) == (
        3, "LQG_GHEP", apply, 43)
