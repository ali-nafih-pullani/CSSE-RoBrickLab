"""Observed joints persist in one scene. No planned link is substituted for a press."""

import gzip
import json

import numpy as np
import pytest

from csse_robricklab.bricks import BLUE, RED, HEIGHT
from csse_robricklab.jaw_assembly import JawStrategy
from csse_robricklab.joining import CAP
from csse_robricklab.layouts import span
from csse_robricklab.structure import Placement

pytest.importorskip("csse_robricklab.mechanics", exc_type=ModuleNotFoundError)
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.mechanics.build import place
from csse_robricklab.mechanics.manipulation import Limits
from csse_robricklab.mechanics.recording import record_place, settings


def jaws(parts):
    return Assembly(parts, robot=True, tool="jaws", config=BRICKSIM)


def test_reference_model_and_guards():
    w = jaws(span()[:2])
    s = settings(w)
    assert s["parts"][1]["size_m"] == [.016, .032, HEIGHT]
    assert s["parts"][1]["mass_kg"] == pytest.approx(.00216)
    assert s["parts"][1]["center_of_mass_m"] == [0, 0, 0]
    assert s["timestep_s"] == .001 and s["contact_m"] == CAP
    assert s["pad_friction"][0] == 1.2 and s["stud_friction"] == .2
    assert not w.engaged and w.model.neq == 1
    with pytest.raises(RuntimeError, match="measured"):
        w.connect((0, 1))
    with pytest.raises(ValueError, match="travel"):
        place(w, 1, strategy=JawStrategy(press_mm=1.1))
    with pytest.raises(ValueError, match="force"):
        place(w, 1, limits=Limits(press_n=.5))
    with pytest.raises(ValueError, match="overlapping"):
        Assembly(span(), contact=True, engaged=[(0, 3)])


def test_jaws_span_two_supports_and_checkpoint(tmp_path):
    w = jaws(span())
    w.start_collapse()
    original = w.model
    before = w.checkpoint()
    assert original.neq == 6 and all(original.equality(k).name.startswith("link")
                                     for k in range(original.neq))
    path = tmp_path / "pier.jsonl.gz"
    pier = record_place(path, w, 2)
    assert pier.outcome == "assembled" and pier.verification.ok
    assert w.verify().missing == ((0, 1), (1, 3), (2, 3))
    with gzip.open(path, "rt") as stream:
        metadata = json.loads(next(stream))
        assert metadata["model"]["config"]["profile"] == "BrickSim"
        assert metadata["index"] == 2
        steps = placements = 0
        for line in stream:
            row = json.loads(line)
            if row["kind"] == "step":
                steps += 1
                placements += len(row["joins"])
                assert len(row["ctrl"]) == 8 and len(row["pads_n"]) == 2
                assert row["end_s"]-row["start_s"] == pytest.approx(.001)
        assert placements == 1 and steps == round(pier.duration_s*1000)
        assert row["kind"] == "result" and row["result"]["outcome"] == "assembled"
    for i in [1, 3]:
        result = place(w, i)
        assert result.outcome == "assembled"
        assert result.carried and min(result.pad_n) > .95 and result.lift_mm > 79
        assert result.slip_mm < .25 and result.press.force_n >= 1
    assert w.model is original and w.checks > 20000 and w.last.status == "holding"
    assert w.engaged == {(0, 1), (0, 2), (1, 3), (2, 3)}
    assert w.verify().ok and len(result.verification.matched) == 4
    assert list(map(len, (j.studs for j in w.joints.values()))) == [8, 8, 4, 4]
    assert len(result.joins) == 1 and len(result.joins[0].joints) == 2
    assert w.data.eq_active.sum() == 3 and not w.first and not w.unresolved
    assert w.step(100).status == "holding"
    w.restore(before)
    assert w.data.time == 0. and not w.data.eq_active.any() and not w.engaged and not w.joins
    assert w.model.actuator("left").forcerange[1] == 2.
    assert w.attempted == {0}


def test_cap_cannot_reseat_a_stationary_release():
    w = Assembly(span()[:2], contact=True, engaged=(), config=BRICKSIM)
    w.step(100)
    assert not w.joins and w.presses[0].reason == "light touch"
    w.load(1, (0, 0, -1.2))
    w.step(100)
    assert w.engaged == {(0, 1)} and len(w.joins) == 1
    w.load(1, (0, 0, 0))
    w.step(100)
    h = w.pose(1)[0][2]
    w.disconnect((0, 1))
    saved = w.checkpoint()
    w.step(100)
    assert not w.engaged and abs(w.pose(1)[0][2]-h) < .00002
    assert w._blocked == {(0, 1)}
    w.data.joint("brick1_free").qpos[2] += CAP+.0005
    w.step(2)
    assert not w._blocked
    w.load(1, (0, 0, -1.2))
    w.step(100)
    assert w.engaged and len(w.joins) == 2
    w.restore(saved)
    assert w._blocked == {(0, 1)} and len(w.joins) == 1
    w.step(50)
    assert not w.engaged


def test_free_pair_conserves_combined_velocity_on_join():
    parts = [Placement(BLUE, 0, 0, 0), Placement(RED, 0, 0, 1)]
    w = Assembly(parts, contact=True, engaged=(), fixed=(), config=BRICKSIM)
    for i in range(2):
        w.data.joint(f"brick{i}_free").qvel[:3] = [.1, -.02, 0.]
        w.load(i, (0, 0, 1.5 if i == 0 else -1.5))
    w.step(5)
    assert w.engaged
    for i in range(2):
        w.load(i, (0, 0, 0))
    w.step(80)
    mean = w.data.qvel.reshape(2, 6).mean(axis=0)[:3]
    np.testing.assert_allclose(mean, [.1, -.02, -9.81*w.data.time], atol=1e-8)
    assert not w.unresolved and not w.halted


def test_turned_contact_after_an_unplanned_landing():
    parts = span()[:2] + [Placement(RED, 7, 1, 2)]
    w = Assembly(parts, contact=True, engaged=[(0, 1)], config=BRICKSIM)
    q = w.data.joint("brick2_free").qpos
    q[:3] = w.design[1] + [0, 0, HEIGHT+CAP]
    q[3:] = [2**-.5, 0., 0., 2**-.5]
    w.load(2, (0, 0, -1.2))
    w.step(120)
    assert (1, 2) not in w.planned and w.engaged == {(0, 1), (1, 2)}
    assert w.verify().extra == ((1, 2),)
    assert w.joints[1, 2].turn == 1 and len(w.joints[1, 2].studs) == 8
    assert w.last.reactions[1, 2].vertical_n == pytest.approx(1.2+w.mass[2]*9.81, abs=.001)
    np.testing.assert_allclose(w.pose(2)[1][:, 0], [0, 1, 0], atol=1e-5)


def test_release_is_checked_even_during_another_press():
    parts = [Placement(BLUE, 0, 0, 0), Placement(RED, 3, 0, 1), Placement(RED, 3, 0, 2)]
    w = Assembly(parts, contact=True, engaged=[(0, 1)], config=BRICKSIM)
    assert w.pose(2)[0][2] == pytest.approx(w.design[2, 2]+CAP)
    w.start_collapse()
    w.step(80)
    w.load(2, (0, 0, -3.))
    w.step(10)
    assert w.joins and w.first and w.failures and (0, 1) in w.broken
    assert not w.halted and not w.unresolved
    assert w.verify().missing == ((0, 1),)


def test_wrong_column_with_all_eight_studs_and_regrip():
    w = jaws(span()[:3])
    saved = w.checkpoint()
    off = place(w, 1, strategy=JawStrategy(place_mm=8, correct=True))
    assert off.outcome == "wrong joint" and off.verification.wrong == ((0, 1),)
    assert not off.verification.missing and not off.verification.extra
    assert len(off.verification.observed[0].studs) == len(off.verification.expected[0].studs) == 8
    assert w.pose(1)[0][0]-w.design[1, 0] == pytest.approx(.008, abs=.00001)
    with pytest.raises(RuntimeError, match="earlier"):
        place(w, 2)
    wrong = w.checkpoint()
    w.disconnect((0, 1))
    w.step(100)
    assert not w.engaged and w.verify(w.attempted).missing == ((0, 1),)
    retry = place(w, 1)
    assert retry.outcome == "assembled" and retry.verification.ok
    assert w.joints[0, 1] == w.planned[0, 1]
    assert w.data.time > off.duration_s and len(w.joins) == 2
    w.restore(wrong)
    w.step(80)
    assert w.verify(w.attempted) == off.verification
    assert w.pose(1)[0][0]-w.design[1, 0] == pytest.approx(.008, abs=.00001)
    w.restore(saved)
    assert not w.engaged and not w.joins


def test_weak_grasp_requires_recovery_before_next_move():
    w = jaws(span()[:2])
    saved = w.checkpoint()
    lost = place(w, 1, strategy=JawStrategy(grip_n=.004))
    assert lost.outcome == "lost grip" and not lost.carried and not lost.verification.ok
    assert w.paused and not w.engaged
    with pytest.raises(RuntimeError, match="checkpoint"):
        place(w, 1)
    w.restore(saved)
    assert not w.paused and w.verify(w.attempted).ok


def test_verification_catches_physical_drift_and_missing_support():
    w = Assembly(span(), contact=True, config=BRICKSIM)
    assert w.verify().ok
    w.data.joint("brick3_free").qpos[0] += .0006
    assert w.verify().shifted == ((1, 3), (2, 3))
    w.data.joint("brick3_free").qpos[0] -= .0006
    w.disconnect((1, 3))
    assert not w.verify().ok and w.verify().missing == ((1, 3),)
    assert w.groups == ((0, 1, 2, 3),)


def test_missing_tilted_and_unreachable_stock_stop_before_motion():
    w = jaws(span()[:2])
    start = w.checkpoint()
    for reason in ("missing brick", "tilted pickup", "unreachable"):
        w.restore(start)
        q = w.data.joint("brick1_free").qpos
        if reason == "missing brick":
            q[2] = -.05
        elif reason == "tilted pickup":
            q[3:] = [np.cos(.1), np.sin(.1), 0, 0]
        else:
            q[0] = 2.
        result = place(w, 1)
        assert result.outcome == reason and w.paused and not result.verification.ok
        assert w.data.time == 0 and not w.engaged


def test_impossible_overlap_and_two_clamps_do_not_merge():
    from dataclasses import replace
    from csse_robricklab.mechanics import seating

    w = Assembly(span()[:3], contact=True, engaged=[(0, 1)], config=BRICKSIM)
    # A click suggested directly inside the other pier cannot create two solids there.
    collision = replace(w.planned[0, 1], upper=2)
    assert seating.merge(w.parts, w.layout, w.groups, w.fixed, collision) is None
    assert seating.merge(w.parts, w.layout, w.groups, {0, 2}, w.planned[0, 2]) is None
    assert w.engaged == {(0, 1)} and w.data.eq_active.sum() == 1


def test_persistent_suction_uses_a_press_and_releases_the_tool():
    w = Assembly(span()[:2], robot=True, contact=True, config=BRICKSIM)
    result = place(w, 1)
    assert result.outcome == "assembled" and result.press.force_n >= 1
    assert not w.data.eq_active[w.model.equality("grip1").id] and w.verify().ok
