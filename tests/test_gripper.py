"""Integration checks for physical jaw contact and software snap criteria."""

import numpy as np
import pytest

from csse_robricklab.bricks import Brick, Stack
from csse_robricklab.gripper import command, opening, pad_forces
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.robot import move
from csse_robricklab.scene import reset


@pytest.fixture(scope="module")
def jaws():
    return JawExperiment()


def test_gap_and_arm_controls_are_independent(jaws):
    m = jaws.model
    d = reset(m, jaws.data)
    assert m.nu == 8
    assert m.neq == 1 and m.equality(0).name == "snap"
    assert opening(d) == pytest.approx(36)
    arm = d.ctrl[:6].copy()
    jaws.set_gap(20)
    assert opening(d) == pytest.approx(20, abs=.01)
    np.testing.assert_array_equal(d.ctrl[:6], arm)
    move(m, d, d.site("pickup").xpos + [0, 0, .08], 1.2)
    assert opening(d) == pytest.approx(20, abs=.01)
    for gap, force in [(37, 1), (0, 1), (16, 0), (16, 3)]:
        with pytest.raises(ValueError):
            command(m, d, gap, force)
    with pytest.raises(ValueError, match="too wide"):
        JawExperiment(Stack(piece=Brick(4, 5, "1 0 0 1")))


@pytest.mark.parametrize("column,row,pairs", [(0, 0, 8), (2, 0, 4), (3, 1, 1)])
def test_frictional_transfer_and_snap(column, row, pairs):
    experiment = JawExperiment(Stack(column=column, row=row))

    def check(stage, model, data):
        assert not data.warning.number.any()
        assert bool(data.eq_active[0]) == (stage in ("release", "finish"))
        if stage in ("grasp", "lift", "transfer"):
            assert min(pad_forces(model, data)) > .9
            assert opening(data) == pytest.approx(15.8, abs=.05)
        if stage == "transfer":
            assert data.body("piece").xpos[0] > .085
            assert data.body("piece").xpos[2] > .08

    result = experiment.run(checkpoint=check)
    assert experiment.stack.overlap == pairs
    assert result.outcome == "assembled"
    assert result.lift_mm == pytest.approx(80, abs=.1)
    assert .2 < result.load_n < .7
    assert result.placement.fits() and result.final.fits()
    assert opening(experiment.data) == pytest.approx(36, abs=.01)


def test_weak_grasp_has_contact_but_no_lift(jaws):
    result = jaws.run(JawStrategy(grip_n=.004))
    assert result.outcome == "lost grip"
    assert result.pad_n == pytest.approx((.004, .004), abs=.0001)
    assert abs(result.lift_mm) < .1
    assert result.load_n is None and result.placement is None
    assert not jaws.data.eq_active.any()


def test_press_changes_load_while_pose_stays_valid(jaws):
    results = [jaws.run(JawStrategy(press_mm=x)) for x in (0, .2, .45)]
    assert [r.outcome for r in results] == ["underload", "assembled", "overload"]
    assert all(r.placement.fits() for r in results)
    assert results[0].load_n < .2 < results[1].load_n < .7 < results[2].load_n
    assert not jaws.data.eq_active.any()


@pytest.mark.parametrize("strategy", [JawStrategy(place_mm=1.5), JawStrategy(yaw_deg=8)])
def test_pose_errors_do_not_snap(jaws, strategy):
    result = jaws.run(strategy)
    assert result.outcome == "pose error"
    assert not result.placement.fits()
    assert not jaws.data.eq_active.any()


def test_zero_overlap_drops_to_bench():
    trial = JawExperiment(Stack(column=4))
    result = trial.run()
    assert result.outcome == "no overlap"
    assert result.load_n == 0
    assert result.final.height_mm < -9
    assert not trial.data.eq_active.any()


@pytest.mark.parametrize("seconds", [0, -1, .0001, float("nan"), float("inf")])
def test_invalid_duration_leaves_controls_unchanged(jaws, seconds):
    before = jaws.data.ctrl.copy()
    with pytest.raises(ValueError, match="Duration"):
        jaws.set_gap(12, seconds=seconds)
    with pytest.raises(ValueError, match="Duration"):
        move(jaws.model, jaws.data, jaws.data.site("pickup").xpos, seconds)
    np.testing.assert_array_equal(jaws.data.ctrl, before)


def test_missing_force_measurement_cannot_enable_snap():
    from csse_robricklab.assembly import Error
    from csse_robricklab.jaw_assembly import seating_check

    assert seating_check(8, Error(0, 0, 0), float("nan")) == "invalid load"
