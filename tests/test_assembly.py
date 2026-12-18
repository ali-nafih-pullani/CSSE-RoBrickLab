import mujoco as mj
import numpy as np
import pytest

from csse_robricklab.assembly import Error, Experiment, Strategy, measure
from csse_robricklab.bricks import Brick, HEIGHT, PITCH, Stack
from csse_robricklab.robot import solve_ik


@pytest.fixture(scope="module")
def demo():
    return Experiment()


def test_grid():
    small = Brick(2, 2, "1 1 0 1")
    assert len(list(small.studs())) == 4
    np.testing.assert_allclose(Stack(piece=small, column=1).offset, 0)
    assert Stack(column=-1).overlap == 6
    assert Stack(column=3, row=1).overlap == 1
    assert Stack(column=4).overlap == 0
    assert Stack(column=1).offset[0] == PITCH
    with pytest.raises(ValueError):
        Stack(column=.25)
    with pytest.raises(ValueError):
        Brick(0, 1, "1 1 0 1")


def test_lift_handoff_and_retraction(demo):
    states = {}

    def inspect(stage, model, data):
        states[stage] = (data.body("piece").xpos.copy(), tuple(data.eq_active))
        assert not data.warning.number.any()
        if stage == "transfer":
            assert measure(data, "tool", "pickup").fits()
        if stage == "finish":
            assert data.site("tool").xpos[2] > .09

    result = demo.run(checkpoint=inspect)
    assert result.outcome == "assembled"
    assert states["start"][1] == (0, 0)
    assert states["lift"][1] == (1, 0)
    assert states["lift"][0][2] > .075
    assert states["transfer"][0][0] - states["pickup"][0][0] > .17
    assert states["finish"][1] == (0, 1)
    assert states["finish"][0][2] == pytest.approx(1.5 * HEIGHT, abs=.00002)


@pytest.mark.parametrize("strategy, expected", [
    (Strategy(pick_mm=2), "missed grip"),
    (Strategy(place_mm=.3), "assembled"),
    (Strategy(place_mm=-1), "missed snap"),
    (Strategy(yaw_deg=6), "missed snap"),
    (Strategy(gap_mm=4), "missed snap"),
])
def test_strategy_and_reset(demo, strategy, expected):
    result = demo.run(strategy)
    assert result.outcome == expected
    assert bool(demo.data.eq_active[1]) == (expected == "assembled")
    if strategy.place_mm:
        assert result.placement.lateral_mm == pytest.approx(abs(strategy.place_mm), abs=.02)
    if strategy.gap_mm:
        assert result.placement.height_mm > 3


def test_tolerance_includes_angles_and_penetration():
    assert Error(.5, .35, 2).fits()
    assert not Error(.1, -.4, 0).fits()
    assert not Error(0, 0, 3).fits()


def test_ik_does_not_change_live_state(demo):
    original = demo.data.qpos.copy()
    with pytest.raises(ValueError):
        solve_ik(demo.model, demo.data.ctrl, [5, 0, 0])
    np.testing.assert_array_equal(original, demo.data.qpos)


def test_overhang_tips_without_weld():
    exp = Experiment(Stack(column=3))
    assert exp.run().outcome == "assembled"
    exp.data.eq_active[exp.model.equality("snap").id] = False
    mj.mj_step(exp.model, exp.data, nstep=500)
    mj.mj_forward(exp.model, exp.data)
    assert measure(exp.data, "bottom", "target").angle_deg > 10


def test_inventory_and_zero_overlap():
    small = Brick(2, 2, "1 .68 0 1")
    assert Experiment(Stack(piece=small, column=1)).run().outcome == "assembled"
    assert Experiment(Stack(column=4)).run().outcome == "no overlap"
