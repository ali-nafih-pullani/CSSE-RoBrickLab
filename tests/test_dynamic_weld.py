"""Transfer measured forces and moments to BrickSim without counting the snap."""

from copy import copy

import mujoco as mj
import numpy as np
import pytest

from csse_robricklab.assembly import Experiment, Strategy, measure
from csse_robricklab.bricks import Stack
from csse_robricklab.jaw_assembly import JawExperiment
from csse_robricklab.load_demo import Comparison
from csse_robricklab.robot import hold

dynamic = pytest.importorskip("csse_robricklab.mechanics.dynamics", exc_type=ModuleNotFoundError)
PAIR = Stack(column=3)


@pytest.fixture(scope="module")
def seated():
    trial = Experiment(PAIR, dynamic=True)
    assert trial.run().outcome == "assembled"
    return trial.model, trial.data


@pytest.mark.parametrize("grams,arm,holds", [
    (0, 20, True), (40, 20, True), (80, 20, True), (81.043, 20, True),
    (81.044, 20, False), (82, 20, False), (80, 10, True), (80, 15, True), (80, 24, False),
])
def test_measured_ramp_matches_static_boundary(seated, grams, arm, holds):
    model, initial = seated
    data = copy(initial)
    weld = dynamic.DynamicWeld(model)
    # Apply a smooth force in MuJoCo, never pass a mass or arm to the monitor.
    # A sudden step also excites the compliant snap and has a different peak.
    for i in range(1, 401):
        x = min(i / 300, 1)
        force = grams * .00981 * x*x*(3-2*x)
        data.body("piece").xfrc_applied[:] = [0, 0, -force, 0, force*(arm-8.1)/1000, 0]
        weld.step(data)
        if weld.failure:
            break
    assert not data.warning.number.any() and weld.unresolved == 0
    assert bool(data.eq_active[weld.snap]) == holds
    assert weld.last.solution.stable == holds
    assert (weld.last.solution.relaxation <= .001) == holds
    if holds:
        sample = weld.last
        assert sample.wrench.force_n[2] == pytest.approx(-force - .00232 * 9.81)
        assert sample.wrench.torque_nm[1] == pytest.approx(force*(arm-8.1)/1000, abs=1e-10)
        reference = weld.solver.solve(grams, arm)
        assert sample.solution.relaxation == pytest.approx(reference.relaxation, abs=1e-8)
        assert sample.solution.axial_n == pytest.approx(reference.axial_n, abs=1e-7)
    else:
        event = weld.failure
        data.xfrc_applied[:] = 0
        weld.step(data, 200)
        assert weld.last is event and not data.eq_active[weld.snap]
        assert measure(data, "bottom", "target").angle_deg > 10


def test_off_centre_side_push_transfers_all_six_components(seated):
    model, initial = seated
    data = copy(initial)
    weld = dynamic.DynamicWeld(model)
    piece = model.body("piece").id
    force = np.array([.04, -.03, 0.])
    offset = np.array([.012, .002, .004])
    # Apply a horizontal push above and away from the centre. MuJoCo maps
    # the application point into joint forces. Check the moment independently.
    for _ in range(150):
        data.qfrc_applied[:] = 0
        mj.mj_applyFT(model, data, force, np.zeros(3), data.xpos[piece] + offset, piece,
                      data.qfrc_applied)
        weld.step(data)
    assert weld.failure is None and weld.unresolved == 0
    sample = weld.last
    np.testing.assert_allclose(sample.wrench.force_n, force + [0, 0, -.00232*9.81], atol=1e-8)
    np.testing.assert_allclose(sample.wrench.torque_nm, np.cross(offset, force), atol=1e-9)
    assert sample.solution.certified and sample.solution.stable


def test_free_fall_has_no_internal_demand(seated):
    model, initial = seated
    d = copy(initial)
    d.eq_active[:] = False
    d.joint("piece_free").qpos[2] += .04
    d.body("piece").xfrc_applied[:] = [.2, -.1, -.4, .0003, -.0004, .0002]
    mj.mj_step(model, d)
    wrench = dynamic.measure_wrench(model, d)
    np.testing.assert_allclose(wrench.interaction_n, [.2, -.1, -.4], atol=1e-10)
    np.testing.assert_allclose(wrench.force_n, 0, atol=1e-10)
    np.testing.assert_allclose(wrench.torque_nm, 0, atol=1e-10)


def test_jaw_release_checked_at_physics_rate():
    trial = JawExperiment(PAIR, dynamic=True)
    result = trial.run()
    assert result.outcome == "assembled"
    assert trial.weld.checks == 1550 and trial.weld.unresolved == 0
    assert trial.weld.last.wrench.force_n[2] == pytest.approx(-.00232 * 9.81)
    assert trial.weld.last.solution.stable


def test_solver_failure_never_releases_and_recovers(seated, monkeypatch):
    model, initial = seated
    data = copy(initial)
    weld = dynamic.DynamicWeld(model)

    def fail(*args):
        raise RuntimeError("no certificate")

    with monkeypatch.context() as patch:
        patch.setattr(dynamic.OverhangSolver, "solve_wrench", fail)
        hold(model, data, 3, weld=weld)
        assert data.eq_active[weld.snap] and weld.failure is None
        assert weld.unresolved == 3 and weld.last.error == "no certificate"
    weld.step(data)
    assert weld.last.solution.stable and weld.last_error.error == "no certificate"


def test_invalid_geometry_and_failed_seating():
    with pytest.raises(ValueError, match="column 3"):
        Experiment(Stack(column=1), dynamic=True)
    trial = Experiment(PAIR, dynamic=True)
    assert trial.run(Strategy(place_mm=1)).outcome == "missed snap"
    assert trial.weld.checks == 0


@pytest.mark.parametrize("action,arm,depth,breaks", [
    ("press", 20, .05, False), ("press", 10, .20, False), ("press", 20, .20, True),
    ("tap", 20, .2, True), ("pull", 20, .2, True),
])
def test_robot_driven_comparison(action, arm, depth, breaks):
    seen = []

    def sample(demo):
        if not demo.weld.failure:
            np.testing.assert_allclose(demo.old.qpos, demo.new.qpos, atol=1e-12)
        seen.append(demo.stage)

    trial = Comparison(action, arm, depth).run(sample)
    assert seen[0] == "Ready" and seen[-1] == "Finish"
    assert trial.weld.checks > len(seen) and trial.weld.unresolved == 0
    assert trial.old.eq_active[trial.weld.snap]
    assert measure(trial.old, "bottom", "target").fits()
    assert trial.peaks[0] > 0
    assert bool(trial.new.eq_active[trial.weld.snap]) != breaks
    if not breaks:
        assert trial.weld.failure is None and trial.peaks[0] == pytest.approx(trial.peaks[1])
        return
    event = trial.weld.failure
    assert event.solution.certified and event.solution.relaxation > .001
    assert trial.release_n > 0
    final = measure(trial.new, "bottom", "target")
    if action == "pull":
        assert event.wrench.interaction_n[2] > 0
        assert trial.new.eq_active[trial.model.equality("grip").id]
        assert final.height_mm > 4
    else:
        assert event.wrench.interaction_n[2] < 0 and event.wrench.torque_nm[1] > 0
        assert final.angle_deg > 10
    if action == "tap":
        assert trial.weld.checks % 20 != 0  # an impact between display samples
