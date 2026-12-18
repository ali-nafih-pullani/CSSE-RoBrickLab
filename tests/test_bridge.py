"""Full bridge simulation and interactive replay controls without a display."""

from itertools import combinations

import glfw
import numpy as np
import pytest

from csse_robricklab.structure import supports
from visualization.bridge import Build, pickup_layout, plan
from visualization.window import Window


def test_bridge_replay():
    parts = plan()
    build = Build(parts)
    pickups = pickup_layout(parts)
    assert len(build.clips) == 9
    for i, start in enumerate(build.starts):
        build.seek(start)
        assert build.index == i and build.clip.stage == "start"
        assert build.clip.result.outcome == "assembled"
        clip = build.clip
        np.testing.assert_allclose(clip.data.body("piece").xpos, pickups[i][1])
        for j, (_, center) in enumerate(pickups[i+1:], start=i):
            np.testing.assert_allclose(clip.data.body(f"fixed_{j}").xpos, center)
        clip.seek("pickup")
        assert clip.data.eq_active[clip.model.equality("grip").id]
        np.testing.assert_allclose(clip.data.site("tool").xpos[:2], pickups[i][1][:2],
                                   atol=.0005)
        clip.seek("finish")
        assert clip.data.body("piece").xpos[0] > 0
        clip.seek("start")
        if i:
            previous = build.clips[i-1][1]
            assert "return" in previous.stages
            np.testing.assert_allclose(previous.seek("finish").data.qpos[:6],
                                       build.clip.data.qpos[:6], atol=1e-5)

    ui = Window(build)

    def press(key):
        ui.key(None, key, 0, glfw.PRESS, 0)

    press(glfw.KEY_END)
    assert build.clip.stage == "finish" and build.index == 8
    assert build.clip.data.eq_active[build.clip.model.equality("snap").id]
    press(glfw.KEY_SPACE)
    assert not ui.paused and build.time == 0
    press(glfw.KEY_UP)
    assert ui.paused and build.index == 1
    press(glfw.KEY_LEFT)
    assert build.index == 0 and build.clip.stage == "return"
    press(glfw.KEY_HOME)
    assert build.index == 0 and build.time == 0


def test_practice_crosspieces():
    parts = plan([1, 4, 7, 9])
    assert len(parts) == 11
    for i in range(5, len(parts)):
        assert [n for _, n in supports(parts[:i], parts[i])] == [4, 4]
    blocked = plan([1, 2])
    with pytest.raises(ValueError, match="blocked"):
        supports(blocked[:-1], blocked[-1])


@pytest.mark.parametrize("ties", [(1, 5, 9), (1, 4, 7, 9), (0, 2, 4, 6, 8, 10)])
def test_pickup_layout(ties):
    parts = plan(ties)
    pickups = pickup_layout(parts)
    assert [brick for brick, _ in pickups] == [part.brick for part in parts[1:]]
    for brick, center in pickups:
        assert center[0] + brick.half_size[0] < 0
        assert center[2] == brick.half_size[2]
    for (a, pos_a), (b, pos_b) in combinations(pickups, 2):
        assert any(abs(pos_a[k] - pos_b[k]) > a.half_size[k] + b.half_size[k]
                   for k in (0, 1))
