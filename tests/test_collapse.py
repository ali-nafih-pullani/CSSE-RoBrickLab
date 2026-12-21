"""Real Phase 7 scenes, including continued motion after loss of the last grip."""

from types import SimpleNamespace

import numpy as np
import pytest

from csse_robricklab.bricks import BLUE, HEIGHT, RED
from csse_robricklab.layouts import plan, span
from csse_robricklab.structure import Placement as P

pytest.importorskip("csse_robricklab.mechanics", exc_type=ModuleNotFoundError)
from csse_robricklab.mechanics import Assembly, collapse_ramp, ramp
from csse_robricklab.mechanics.components import Reaction, evaluate
from csse_robricklab.mechanics.failure import select_releases

DT = .000125
PAIR = [P(BLUE, 0, 0, 0), P(RED, 3, 0, 1)]


def settled(parts, dt=DT, **kwargs):
    w = Assembly(parts, bench=True, timestep=dt, **kwargs)
    w.step(round(.05/dt))
    assert not w.first and not w.unresolved
    return w


def test_threshold_tie_and_independent_selection():
    scores = {(0, 1): .001, (1, 2): .002, (2, 3): .002000009, (3, 4): .00199999,
              (4, 5): None, (6, 7): .003}
    reactions = {e: Reaction((), (), r, None) for e, r in scores.items()}
    class Group:
        ids = (0, 1, 2, 3, 4, 5)
        root = 0
        grips = tuple(scores)[:4]

        def evaluate(self, internal, rotation):
            return None, reactions, None

    g = Group()
    s = evaluate([g], None, [None], 0.)
    assert (0, 1) not in s.overloaded and (4, 5) not in s.overloaded
    assert select_releases(s, (g, SimpleNamespace(grips=((6, 7),)))) == (
        ((1, 2), (2, 3)), ((6, 7),))


@pytest.mark.parametrize("grams,broken", [(81.043, False), (81.044, True)])
def test_overhang_and_landing(grams, broken):
    w = settled(PAIR, .002)
    trace = collapse_ramp(w, 1, grams*.00981, 11.9, seconds=.6, follow_s=.3)
    assert trace.complete and not w.halted
    assert len(trace.failures) == int(broken)
    assert trace.final_groups == (((0,), (1,)) if broken else ((0, 1),))
    assert (trace.bracket_ms is not None) == broken
    if broken:
        assert trace.added((0, 1)) is None
        assert w.first is trace.failures[0].sample and w.last.status == "separate"
        assert not w.data.eq_active.any() and w.data.ncon
        assert w.pose(1)[1][2, 2] < np.cos(np.deg2rad(10))
    assert not w.data.xfrc_applied.any()


@pytest.mark.parametrize("x,expected", [(24, [((2, 3),), ((1, 3),)]),
                                        (-24, [((1, 3),), ((2, 3),)]),
                                        (0, [((1, 3), (2, 3))])])
def test_span_cascade_and_phase6_parity(x, expected):
    w = settled(span())
    ready = w.checkpoint()
    old = ramp(w, 3, -20, x)
    assert w.halted and w.step() is old.last and not w.failures
    with pytest.raises(RuntimeError):
        w.start_collapse()
    w.restore(ready)
    trace = collapse_ramp(w, 3, -20, x, follow_s=.03)
    assert trace.status == "split" and trace.bracket_ms == old.bracket_ms
    assert [f.removed for f in trace.failures] == expected
    assert w.broken == {(1, 3), (2, 3)}
    assert w.engaged == {(0, 1), (0, 2)} and w.groups == ((0, 1, 2), (3,))
    assert w.data.eq_active.sum() == 2 and w.data.ncon > 0
    assert trace.failures[-1].welds_off == ((0, 3),)
    assert all(f.time == pytest.approx(f.sample.time+DT) for f in w.failures)
    if x:
        a, b = w.failures
        assert not a.split and not a.welds_off and b.split
        assert a.time < b.time and len(b.sample.overloaded) > len(b.removed)
        assert not w.data.xfrc_applied.any()


def test_release_is_atomic_and_resume_mid_ramp(monkeypatch):
    w = settled(span())
    original = w._configure
    checkpoints = []

    def checked(new):
        q, v, t = w.data.qpos.copy(), w.data.qvel.copy(), w.data.time
        original(new)
        np.testing.assert_array_equal(w.data.qpos, q)
        np.testing.assert_array_equal(w.data.qvel, v)
        assert w.data.time == t
        assert w.data.eq_active[w._artificial].sum() == len(w.parts)-len(w.groups)

    def capture(world, sample, value, baseline):
        if sample.overloaded or len(checkpoints) == 0:
            checkpoints.append((len(trace_steps)+1, world.checkpoint()))
        trace_steps.append(value)

    trace_steps = []
    with monkeypatch.context() as m:
        m.setattr(w, "_configure", checked)
        trace = collapse_ramp(w, 3, -20, 24, follow_s=.04, observe=capture)
    final = w.data.qpos.copy()
    assert len(checkpoints) == 3
    for done, state in checkpoints:
        w.restore(state)
        w.step(len(trace.samples)-done)
        assert w.failures == trace.failures and w.first is w.failures[0].sample
        assert w.groups == trace.final_groups and not w.halted
        np.testing.assert_allclose(w.data.qpos, final, atol=1e-10)
    with pytest.raises(RuntimeError):
        w.connect((1, 3))
    with pytest.raises(RuntimeError):
        w.disconnect((0, 1))
    with pytest.raises(RuntimeError):
        ramp(w, 3, 1)


def test_partial_damage_keeps_a_push_only_face_and_unrelated_load():
    w = settled(span())
    w.load(1, (0, 0, -.01))
    t = collapse_ramp(w, 3, -20, 24, unload_on_first=True, follow_s=.03)
    assert t.status == "damaged" and w.broken == {(2, 3)}
    assert len(w.welds) == 3 and not w.data.ncon
    assert w.last.reactions[2, 3].relaxation is None
    assert w.last.reactions[2, 3].vertical_n >= -1e-8
    assert w.data.body("brick1").xfrc_applied[2] == -.01
    assert not w.data.body("brick3").xfrc_applied.any()


def test_unknown_stops_all_components_without_mutation(monkeypatch):
    w = settled(PAIR+[P(BLUE, 9, 0, 0), P(RED, 12, 0, 1)], fixed=(0, 2))
    def fail(_):
        raise RuntimeError("no certificate")

    w.start_collapse()
    w.load(1, (0, 0, -4), (11.9, 0, 0))
    monkeypatch.setattr(w.components[1], "solver", SimpleNamespace(solve=fail))
    sample = w.step(10)
    assert w.halted and w.last_error is sample and w.unresolved == 1
    assert sample.errors and sample.overloaded == ((0, 1),)
    assert not w.first and not w.failures and len(w.engaged) == 2
    when = w.data.time
    assert w.step() is sample and w.data.time == when


def test_failed_graph_edit_rolls_back(monkeypatch):
    w = settled(PAIR)
    w.start_collapse()
    w.load(1, (0, 0, -4), (11.9, 0, 0))
    saved = w.checkpoint()
    original = w._configure

    def reject(new):
        original(new)
        if not new:
            raise RuntimeError("injected failure")

    monkeypatch.setattr(w, "_configure", reject)
    with pytest.raises(RuntimeError, match="injected"):
        w.step()
    assert w.engaged == saved.engaged and not w.failures and w.first is None and w.halted
    assert w.data.eq_active.sum() == 1
    np.testing.assert_allclose(w.checkpoint().state, saved.state, atol=1e-12)


def test_bench_and_mirrored_numbering():
    for order in [[0, 1, 2, 3], [3, 0, 2, 1]]:
        w = settled([span()[i] for i in order], fixed=(order.index(0),))
        assert w.pose(order.index(0))[0][2] == pytest.approx(HEIGHT/2)
        t = collapse_ramp(w, order.index(3), -20, 24, follow_s=.01)
        assert [tuple(order[i] for i in f.removed[0]) for f in t.failures] == [(2, 3), (1, 3)]


def test_free_fall_then_contact_and_tipping():
    w = Assembly([P(RED, 3*i, 0, i) for i in range(3)], fixed=(), bench=True,
                 clearance_mm=20, timestep=.0005)
    w.start_collapse()
    w.step(80)
    assert w.data.ncon == 0 and not w.failures
    np.testing.assert_allclose(w.last.balances[0].demand, 0, atol=1e-8)
    w.step(1500)
    assert w.data.ncon and not w.unresolved
    assert not w.broken and w.pose(0)[1][2, 2] < .98


@pytest.mark.parametrize("speed,breaks", [(1., False), (2., True)])
def test_falling_brick_hits_a_separate_overhang(speed, breaks):
    # One loose brick starts one brick height above the exposed tip.
    w = Assembly(PAIR+[P(RED, 6, 0, 3)], bench=True, timestep=DT)
    w.step()
    w.data.joint("brick2_free").qvel[2] = -speed
    w.start_collapse()
    w.step(640)
    assert not w.halted and not w.unresolved
    assert w.broken == ({(0, 1)} if breaks else set())
    if breaks:
        assert not w.failures[0].applied  # contact alone caused the loss
        assert w.groups == ((0,), (1,), (2,))


def test_four_brick_drop_breaks_only_after_landing():
    w = Assembly([P(RED, 3*i, 0, i) for i in range(4)], fixed=(), bench=True,
                 clearance_mm=144, timestep=.00025)
    w.start_collapse()
    w.step(640)
    assert not w.failures and not w.data.ncon
    w.step(480)
    assert not w.halted and w.groups == ((0,), (1, 2, 3))
    assert w.broken == {(0, 1)} and .16 < w.failures[0].time < .19


def test_static_span_before_and_after_grip_loss():
    w = Assembly(span())

    def check(pull, offset, expected):
        loads = np.zeros((4, 6))
        loads[:, 2] = w.mass * 9.81
        loads[3, 2] -= pull
        loads[3, 4] = pull*offset*.001
        _, reactions, error = w.components[0].evaluate(loads, np.eye(3))
        assert error is None
        for edge, score in zip(sorted(w.possible), expected, strict=True):
            actual = reactions[edge].relaxation
            if score is None:
                assert actual is None
            else:
                assert actual == pytest.approx(score, abs=1e-6)

    check(10.48, 24, (0., 0., 0., 0.))
    check(10.50, 24, (0., 0., .000178, .001647))
    check(16.79, 0, (0., 0., .001712, .001712))
    w.disconnect((2, 3))
    check(10.50, 24, (4.036920, 0., 9.216046, None))


def test_multi_fragment_staircase():
    w = settled([P(RED, 3*i, 0, i) for i in range(6)])
    t = collapse_ramp(w, 5, .35, 11.9, seconds=.08, follow_s=.18, unload_on_split=False)
    assert t.complete and len(w.failures) >= 2
    assert len(w.groups) >= 3 and w.data.ncon and not w.data.xfrc_applied.any()
    assert w.failures[0].time < w.failures[1].time


def test_deck_detaches_with_ties_intact():
    w = settled(plan())
    t = collapse_ramp(w, 5, -40, 0, follow_s=.035)
    assert t.status == "split" and len(w.failures) >= 2
    assert w.groups == ((0, 1, 2, 3, 4), (5, 6, 7, 8, 9))
    assert len(w.engaged) == 10 and len(w.welds) == 8
    assert not w.unresolved and not w.data.warning.number.any()


def test_invalid_inputs_leave_world_disarmed():
    w = settled(span())
    for kw in [dict(seconds=.0001), dict(follow_s=-1), dict(follow_s=float("nan"))]:
        with pytest.raises(ValueError):
            collapse_ramp(w, 3, -20, **kw)
        assert not w.progressive
    with pytest.raises(ValueError):
        Assembly(span(), clearance_mm=5)


def test_two_groups_can_release_together_and_fall():
    w = settled(PAIR+[P(BLUE, 9, 0, 0), P(RED, 12, 0, 1)], fixed=(0, 2))
    w.start_collapse()
    for i in (1, 3):
        w.load(i, (0, 0, -4), (11.9, 0, 0))
    w.step()
    assert len(w.failures) == 1
    event = w.failures[0]
    assert event.selected == (((0, 1),), ((2, 3),))
    assert event.after == ((0,), (1,), (2,), (3,))
    assert len(event.applied) == 2 and not w.welds
    for i in (1, 3):
        w.load(i, (0, 0, 0))
    w.step(1500)
    assert w.data.ncon and not w.halted and not w.engaged


def test_warning_aborts_before_any_release():
    w = settled(PAIR)
    w.start_collapse()
    w.load(1, (0, 0, -4), (11.9, 0, 0))
    saved = w.checkpoint()
    w.data.warning.number[0] = 1
    with pytest.raises(RuntimeError, match="warning"):
        w.step()
    assert w.halted and not w.failures and w.engaged == saved.engaged
    w.restore(saved)
    w.step()
    assert not w.halted and w.broken == {(0, 1)}


def test_finer_steps_preserve_release_order_and_groups():
    runs = []
    for dt in (DT, DT/2):
        w = settled(span(), dt)
        t = collapse_ramp(w, 3, -20, 24, follow_s=.01)
        assert t.complete and t.bracket_ms is not None
        runs.append(t)
    a, b = runs
    assert a.final_groups == b.final_groups
    assert [f.removed for f in a.failures] == [f.removed for f in b.failures]
    assert abs(a.bracket_ms[1]-b.bracket_ms[1]) <= 1000*DT


def test_phase7_live_controls_and_stop_early(monkeypatch):
    pytest.importorskip("ipywidgets")
    from csse_robricklab import collapse_demo as demo

    monkeypatch.setattr(demo, "sleep", lambda _: None)
    settings, actions, board, scrub, note = demo.live_demo().children
    run, replay, jump, early = actions.children
    run.click()
    assert "2 release steps" in note.value and "Paused at overload" in board.value
    assert "2 grips   /   2 groups" in board.value and not scrub.disabled
    final = board.value
    jump.index = 1
    assert "Damaged" in board.value and "3 grips   /   1 group" in board.value
    scrub.value = 0
    assert "Lost" not in board.value
    replay.click()
    assert board.value == final
    early.value = True
    assert scrub.disabled and replay.disabled
    run.click()
    assert "1 release step." in note.value and "Damaged" in board.value
    settings.children[0].value = "Overhang"
    assert not early.value and scrub.disabled
