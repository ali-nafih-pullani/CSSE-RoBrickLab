"""Two-brick MuJoCo trials using the optional native solver."""

import sys

import numpy as np
import pytest

from csse_robricklab.assembly import Experiment, Strategy
from csse_robricklab.bricks import Brick, Stack
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.replay import Replay
from csse_robricklab.viewer import Player

mechanics = pytest.importorskip(
    "csse_robricklab.mechanics", exc_type=ModuleNotFoundError, reason="Run ./lab solver first"
)
Overhang = mechanics.Overhang
PAIR = Stack(column=3)


@pytest.mark.parametrize("trial", [Experiment, JawExperiment])
def test_prediction_does_not_change_motion(trial):
    baseline = trial(PAIR)
    test = trial(PAIR, overhang=Overhang(82))
    expected = baseline.run()
    result = test.run()
    assert result.outcome == expected.outcome == "assembled"
    assert result.final == expected.final
    assert result.stability.verdict == "overloaded"
    assert not result.stability.applied
    assert test.data.time == baseline.data.time
    for field in ("qpos", "qvel", "eq_active", "ctrl"):
        np.testing.assert_array_equal(getattr(test.data, field), getattr(baseline.data, field))


@pytest.mark.parametrize("mass,arm,holds", [
    (0, 20, True), (40, 20, True), (50, 20, True), (80, 20, True),
    (81.043, 20, True), (81.044, 20, False), (82, 20, False), (100, 20, False),
    (80, 10, True), (80, 15, True), (80, 24, False),
])
def test_breakable_snap(mass, arm, holds):
    trial = Experiment(PAIR, overhang=Overhang(mass, arm, breakable=True))
    m, d = trial.model, trial.data
    snap = m.equality("snap").id
    states = {}

    def check(stage, model, data):
        assert not data.warning.number.any()
        states[stage] = (bool(data.eq_active[snap]), model.body("payload").mass[0])
        if stage == "load":
            # Verify actual gravity and torque about the piece centre, independently
            # of the report, including the off-centre mass in MuJoCo's dynamics.
            weight = mass / 1000 * 9.81
            offset = (arm - 8.1) / 1000
            delta = data.body("payload").xipos - data.body("piece").xpos
            assert delta[0] == pytest.approx(offset, abs=1e-8)
            assert data.qfrc_bias[-4] == pytest.approx(.00232 * 9.81 + weight)
            assert data.qfrc_bias[-2] == pytest.approx(-weight * offset, abs=1e-8)

    result = trial.run(checkpoint=check)
    s = result.stability
    assert s.applied
    assert s.solution.stable == holds
    assert (s.solution.relaxation <= .001) == holds
    assert s.moment_nmm == pytest.approx(9.81 * (.00232 * 8.1 + mass / 1000 * arm))
    assert states["release"] == (True, 0)
    assert states["load"] == states["finish"] == (holds, mass / 1000)
    if holds:
        assert result.outcome == "assembled" and result.final.fits()
        if mass >= 50 and arm == 20:
            assert s.solution.utilization >= 1 - 1e-8
    else:
        assert result.outcome == "broken snap" and result.final.angle_deg > 10
        assert not d.eq_active.any()
        assert d.ncon > 0


def test_jaw_rewind_and_reset_after_breakage():
    trial = JawExperiment(PAIR, overhang=Overhang(82, breakable=True))
    replay = Replay(trial, JawStrategy())
    assert replay.result.outcome == "broken snap"
    assert replay.result.final.angle_deg > 10
    assert np.all(np.diff(replay.times) > 0)
    for stage, loaded in (("finish", True), ("release", False), ("load", True)):
        replay.seek(stage)
        assert bool(replay.stability) == loaded
        assert replay.model.body("payload").mass[0] == (.082 if loaded else 0)
        assert bool(replay.data.eq_active[replay.model.equality("snap").id]) != loaded
    assert replay.index < replay.stages["finish"]
    player = Player(replay)
    player.action("M")
    assert not player.mechanics
    player.action("M")
    assert player.mechanics
    # Reuse the loaded trial for a failed seating. No new solve, mass or snap.
    missed = trial.run(JawStrategy(press_mm=0))
    assert missed.outcome == "underload"
    assert missed.stability is None
    assert trial.model.body("payload").mass[0] == 0
    assert not trial.data.eq_active.any()


def test_no_load_on_missed_snap():
    trial = Experiment(PAIR, overhang=Overhang(100, breakable=True))
    result = trial.run(Strategy(place_mm=1))
    assert result.outcome == "missed snap"
    assert result.stability is None
    assert trial.model.body("payload").mass[0] == 0


def test_numerical_failure_does_not_release(monkeypatch):
    def unresolved(*args):
        raise RuntimeError("unresolved")

    monkeypatch.setattr(mechanics.OverhangSolver, "solve", unresolved)
    trial = Experiment(PAIR, overhang=Overhang(82, breakable=True))
    result = trial.run()
    assert result.outcome == "unresolved load"
    assert result.stability.verdict == "unknown"
    assert result.stability.error == "unresolved"
    assert not result.stability.applied
    assert trial.data.eq_active[trial.model.equality("snap").id]
    assert trial.model.body("payload").mass[0] == 0


@pytest.mark.parametrize("stack", [
    Stack(), Stack(column=3, row=1), Stack(column=3, piece=Brick(2, 2, "1 0 0 1")),
])
def test_no_prediction_for_uncalibrated_geometry(stack):
    with pytest.raises(ValueError, match="two 2×4"):
        Experiment(stack, overhang=Overhang(80))


@pytest.mark.parametrize("mass,arm", [(-1, 0), (0, -1), (np.inf, 20), (10, np.nan)])
def test_invalid_load(mass, arm):
    with pytest.raises(ValueError):
        Overhang(mass, arm, breakable=True)


@pytest.mark.parametrize("args,expected", [
    (["--mode", "predict", "--mass-g", "82"], ("assembled", "Hypothetical", "OVERLOADED")),
    (["--mode", "bricksim", "--mass-g", "80", "--tool", "jaws"],
     ("assembled", "Applied", "STABLE", "15.880 N·mm", "0.7541, 0.7541 N")),
    (["--mode", "bricksim", "--mass-g", "80", "--arm-mm", "24"],
     ("broken snap", "Applied", "OVERLOADED")),
])
def test_demo(monkeypatch, capsys, args, expected):
    from csse_robricklab.demo import main

    monkeypatch.setattr(sys, "argv", ["demo", *args])
    main()
    report = capsys.readouterr().out
    for text in expected:
        assert text in report
