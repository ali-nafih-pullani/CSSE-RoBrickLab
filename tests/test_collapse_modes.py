"""Phase 7.1. Test the rule independently, then drive actual MuJoCo worlds."""

from dataclasses import replace
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip("csse_robricklab.mechanics", exc_type=ModuleNotFoundError)
from csse_robricklab import collapse_demo as demo
from csse_robricklab.bricks import BLUE, RED
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, BRICKSIM, PHASE7, CollapseConfig, collapse_ramp
from csse_robricklab.mechanics.components import Reaction, Sample
from csse_robricklab.mechanics.failure import select_releases
from csse_robricklab.structure import Placement as P


def decisions(scores, config=BRICKSIM):
    group = SimpleNamespace(ids=tuple(sorted({i for e in scores for i in e})), grips=tuple(scores))
    loads = {e: Reaction((), (), r, None) for e, r in scores.items()}
    sample = Sample(0., loads, (), tuple(e for e, r in scores.items() if r > .001), ())
    return select_releases(sample, [group], config)


def test_cut_protects_healthy_paths_and_counts_parallel_grips():
    scores = {(0, 1): 0., (0, 2): .001, (1, 3): 0., (2, 3): .1}
    assert decisions(scores, PHASE7) == (((2, 3),),)
    assert decisions(scores) == ()
    # The worst grip inside a healthy loop cannot hide an eligible weaker one.
    assert decisions({**scores, (3, 4): .01}) == (((3, 4),),)
    scores[1, 3] = .02
    assert decisions(scores) == (((1, 3), (2, 3)),)
    # Of two equally overloaded choices, one grip beats a cut of size two.
    assert decisions({**scores, (3, 4): .1}) == (((3, 4),),)
    assert decisions({**scores, (3, 4): .1-1e-10}) == (((1, 3), (2, 3)),)


def test_min_cut_with_two_paths_and_nonconsecutive_ids():
    scores = {(2, 3): .02, (2, 5): .01, (3, 7): .003, (5, 7): .003, (7, 9): .5}
    assert decisions(scores) == (((7, 9),),)
    scores[7, 9] = .002
    assert decisions(scores) == (((2, 3), (2, 5)),)


@pytest.mark.parametrize("changes", [
    {"rule": "all"}, {"profile": "other"}, {"correct_moments": 1},
    {"cooldown_s": -1}, {"cooldown_s": np.nan}, {"cooldown_s": True}, {"cooldown_s": np.inf}
])
def test_bad_settings(changes):
    with pytest.raises(ValueError):
        replace(BRICKSIM, **changes)


def test_mass_and_box_sizes_match_the_selected_profile():
    default = Assembly(demo.stairs(2))
    preset = Assembly(demo.stairs(2), config=BRICKSIM)
    assert default.config == PHASE7 == CollapseConfig()
    assert default.model.opt.timestep == preset.model.opt.timestep == .002
    for w, grams, length in [(default, 2.32, 31.8), (preset, 2.16, 32.)]:
        assert w.mass[1]*1000 == pytest.approx(grams)
        assert w.model.body("brick1").mass[0] == pytest.approx(w.mass[1])
        assert w.model.geom("brick1").size[0]*2000 == pytest.approx(length)
    assert Assembly(span(), config=BRICKSIM).mass[3]*1000 == pytest.approx(
        .1523*20 + .2498*12 - .2485)
    with pytest.raises(TypeError):
        Assembly(span(), config="BRICKSIM")


def test_wait_starts_when_seated_and_checkpoint_restores_both_clocks():
    cfg = replace(BRICKSIM, cooldown_s=.005)
    w = Assembly(demo.stairs(2) + [P(BLUE, 9, 0, 0), P(RED, 12, 0, 1)],
                 fixed=(0, 2), timestep=.001, config=cfg)
    w.step(2)
    w.disconnect((2, 3))
    w.connect((2, 3))
    w.start_collapse()
    for i in (1, 3):
        w.load(i, (0, 0, -4), (11.9, 0, 0))
    w.step(2)
    assert w.last.overloaded and not w.failures
    saved = w.checkpoint()
    for _ in range(2):
        w.step()
        assert w.broken == {(0, 1)}
        w.step()
        assert w.broken == {(0, 1)}
        w.step()
        assert w.broken == {(0, 1), (2, 3)}
        assert [f.time for f in w.failures] == pytest.approx([.005, .007])
        w.restore(saved)


def test_held_warning_does_not_unload_or_change_grips():
    w = Assembly(span(), bench=True, timestep=.000125, config=BRICKSIM)
    w.step(400)
    t = collapse_ramp(w, 3, -10.55, 24, follow_s=0, unload_on_first=True)
    assert t.complete and t.status == "holding" and t.bracket_ms is None
    assert w.first and w.first.overloaded and not w.broken and w.engaged == set(w.possible)
    assert t.forces_n[-1] == pytest.approx(-10.55)
    assert t.config == BRICKSIM and not w.data.body("brick3").xfrc_applied.any()


def test_moment_correction_preserves_forces_on_a_free_rotated_stack():
    balances = []
    for correct in (False, True):
        config = replace(PHASE7, correct_moments=correct)
        w = Assembly(demo.stairs(3), fixed=(), timestep=.000125, config=config)
        # A small offset and twist like those left by a table impact.
        w.data.joint("brick1_free").qpos[0] += .00003
        w.data.joint("brick0_free").qpos[3:] = [np.cos(.001), 0., np.sin(.001), 0.]
        w.load(2, (0, 0, -1))
        w.start_collapse()
        balances.append(w.step().balances[0])
        assert w.halted != correct
    old, new = balances
    np.testing.assert_allclose(old.demand[:, :3], new.demand[:, :3], atol=1e-12)
    assert old.net_torque_nm > 1e-6 and new.net_torque_nm < 1e-10
    assert new.net_force_n < 1e-10


def test_bridge_live_comparison_and_render():
    frames = []
    run = demo.compare_modes(follow_s=.004, live=lambda _, f, event: frames.append(event))
    left, right = run.left_trace, run.trace
    assert left.complete and right.complete and left.final_groups == right.final_groups
    assert [f.removed for f in left.failures] == [((2, 3),), ((1, 3),)]
    assert [f.removed for f in right.failures] == [((1, 3), (2, 3))]
    assert right.failures[0].config == BRICKSIM and right.failures[0].policy == BRICKSIM.policy
    assert len(run.changes) == sum(frames) == 3
    a, b = run.frames[run.changes[0]]
    assert a.time_ms == pytest.approx(b.time_ms) and a.lost and not b.lost
    svg = demo.snapshot(run, run.changes[0]).data
    ET.fromstring(svg)
    assert "BRICKSIM PRESET" in svg and "PHASE 7" in svg


def test_staircase_wait_only():
    run = demo.compare_modes("Staircase", left=replace(BRICKSIM, cooldown_s=0), follow_s=.01)
    assert run.left_trace.complete and run.trace.complete
    assert [f.removed for f in run.left_trace.failures] == [((0, 1),), ((3, 4),)]
    assert [f.removed for f in run.trace.failures] == [((0, 1),)]
    assert len(run.left_trace.final_groups) == 3 and len(run.trace.final_groups) == 2


def test_live_controls_and_replay(monkeypatch):
    monkeypatch.setattr(demo, "sleep", lambda _: None)
    scene, settings, profile, buttons, board, scrub, note = demo.live_modes().children
    run, replay, jump, early = buttons.children
    scene.children[1].value = -10.55
    run.click()
    assert "Left · split" in note.value and "Right · holding" in note.value
    jump.index = 1
    assert scrub.value and "Damaged" in board.value
    replay.click()
    assert scrub.value == scrub.max
    settings.children[1].value = 0
    assert replay.disabled and "RIGHT" in board.value
    settings.children[0].value = "largest"
    profile.children[0].value = "RoBrickLab"
    profile.children[1].value = False
    assert board.value.count("PHASE 7") == 2
