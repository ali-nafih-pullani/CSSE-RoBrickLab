"""Phase 6. These tests run against the same compiled extension as Phase 5."""

import csv
from pathlib import Path

import numpy as np
import pytest

from csse_robricklab.bricks import BLUE, RED, HEIGHT
from csse_robricklab.layouts import plan, span
from csse_robricklab.structure import Placement

mechanics = pytest.importorskip("csse_robricklab.mechanics", exc_type=ModuleNotFoundError)
from csse_robricklab.mechanics import Assembly, _bricksim, collapse_ramp, ramp
from csse_robricklab.mechanics.build import place


def stack(x=0):
    return [Placement(RED, x, 0, level) for level in range(3)]


@pytest.mark.parametrize("profile,mass,g,inset", [
    ("RoBrickLab", .00232, 9.81, .0001), ("BrickSim", .00216, 9.8, 0.),
])
def test_component_reproduces_reference_sweep(profile, mass, g, inset):
    path = Path(__file__).resolve().parents[1] / "calibration/overhang/results/sweep.csv"
    s = _bricksim.ComponentSolver([(0, 0, 0, 4, 2), (3, 0, 1, 4, 2)], [mass]*2,
                                   [(0, 1)], inset=inset)
    assert s.point_count == 6
    count = 0
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if row["profile"] != profile:
                continue
            count += 1
            load = float(row["mass_g"])*.001*g
            weight = mass*g + load
            moment = -load*(.012-inset)
            r = s.solve([[0, 0, -weight, 0, .024*weight-moment, 0],
                         [0, 0, weight, 0, moment, 0]])
            assert r.converged and r.normal_converged and r.certified
            assert r.relaxation[0] == pytest.approx(float(row["relaxation"]), abs=1e-8)
            assert (r.relaxation[0] <= .001) == bool(int(row["stable"]))
    assert count == 5107


@pytest.mark.parametrize("grams,status", [(81.043, "holding"), (81.044, "overload")])
def test_same_two_stud_boundary_as_dynamic_weld(grams, status):
    world = Assembly([Placement(BLUE, 0, 0, 0), Placement(RED, 3, 0, 1)])
    world.step(50)
    trace = ramp(world, 1, grams*.00981, 11.9, seconds=.6)
    assert trace.status == status
    assert not trace.unresolved
    assert world.data.eq_active.sum() == 1


def test_free_fall_pull_and_spin():
    world = Assembly(stack(), fixed=())
    fall = world.step(25)
    np.testing.assert_allclose(fall.balances[0].demand, 0, atol=1e-9)
    saved = world.checkpoint()
    world.load(2, (0, 0, .30))
    s = world.step(100)
    assert s.reactions[0, 1].vertical_n == pytest.approx(-.10, abs=1e-5)
    assert s.reactions[1, 2].vertical_n == pytest.approx(-.20, abs=1e-5)
    assert not world.unresolved

    world.restore(saved)
    for i in range(3):
        v = world.data.joint(f"brick{i}_free").qvel
        v[1] = -(i-1)*HEIGHT*5
        v[3] = 5
    spin = world.step(25)
    for r in spin.reactions.values():
        assert r.vertical_n == pytest.approx(-.00232*HEIGHT*5**2, rel=.01)
    assert not world.unresolved


def test_two_independent_components_and_a_real_bench_contact():
    world = Assembly(stack()+stack(6), fixed=(), bench=True)
    s = world.step(120)
    assert len(s.balances) == 2 and world.data.ncon > 0
    assert s.reactions[0, 1].vertical_n == pytest.approx(2*.00232*9.81, abs=1e-5)
    world.load(2, (.0, .0, -.2))
    t = world.step(120)
    assert t.reactions[0, 1].vertical_n-s.reactions[0, 1].vertical_n == pytest.approx(.2, abs=1e-5)
    assert t.reactions[3, 4].vertical_n == pytest.approx(s.reactions[3, 4].vertical_n, abs=1e-6)
    assert not world.unresolved


def test_side_push_and_torque_at_an_offset():
    world = Assembly(stack())
    force = [.04, -.03, 0.]
    offset = np.array([12., 2., 4.])
    world.load(2, force, offset)
    balance = world.step(150).balances[0]
    np.testing.assert_allclose(balance.demand[2, :3], [-.04, .03, .00232*9.81], atol=1e-7)
    np.testing.assert_allclose(balance.demand[2, 3:], -np.cross(offset*.001, force), atol=1e-8)
    assert not world.unresolved


def test_contact_between_two_free_groups():
    parts = [Placement(RED, 0, 0, i) for i in range(4)]
    world = Assembly(parts, fixed=(), engaged=[(0, 1), (2, 3)])
    for i in (2, 3):
        world.data.joint(f"brick{i}_free").qvel[2] = -.02
    result = world.step()
    assert result.status == "holding" and world.data.ncon > 0
    # The upper pair pushes down as much as the lower pair pushes up.
    force = world.mass * (world.data.qacc.reshape(4, 6)[:, 2]+9.81)
    assert force[:2].sum() < 0
    assert force[:2].sum() == pytest.approx(-force[2:].sum(), abs=1e-8)
    assert result.reactions[0, 1].vertical_n == pytest.approx(result.reactions[2, 3].vertical_n)


def test_bridge_twist_and_replay_from_loaded_state():
    world = Assembly(span())
    world.load(3, (.04, -.03, 0.), torque_nm=(0., 0., .001))
    world.step(30)
    saved = world.checkpoint()
    first = world.step(120)
    world.load(3, (0, 0, 0))
    world.step(15)
    world.restore(saved)
    replay = world.step(120)
    assert not world.unresolved
    np.testing.assert_allclose(first.balances[0].demand, replay.balances[0].demand, atol=1e-8)
    np.testing.assert_allclose(replay.balances[0].demand[3], [-.04, .03, world.mass[3]*9.81,
                                                           0, 0, -.001], atol=1e-8)


def test_split_restore_and_face_without_grip():
    world = Assembly(span())
    assert len(world.engaged) == 4 and len(world.welds) == 3
    assert (0, 3) in world.welds and (0, 3) not in world.engaged
    assert world.data.ncon == 0
    saved = world.checkpoint()
    world.disconnect((2, 3))
    assert world.components[0].faces == ((2, 3),)
    face = world.step().reactions[2, 3]
    assert face.relaxation is None and face.vertical_n >= -1e-8
    world.disconnect((1, 3))
    assert world.groups == ((0, 1, 2), (3,))
    assert world.data.eq_active.sum() == 2
    world.step(25)
    assert world.data.ncon > 0
    world.restore(saved)
    assert len(world.engaged) == 4 and world.data.ncon == 0 and not world.events
    world.disconnect((2, 3), (1, 3))
    world.connect((1, 3), (2, 3))
    assert world.events[-1][2] == ((1, 3), (2, 3))
    assert world.checks == 0 and world.step().status == "holding"


def test_invalid_seating_is_atomic():
    with pytest.raises(ValueError, match="same space"):
        Assembly(stack()+stack())
    with pytest.raises(ValueError, match="one clamp"):
        Assembly(span(), fixed=(1, 2))
    world = Assembly(span(), engaged=())
    world.data.joint("brick2_free").qpos[0] += .002
    with pytest.raises(ValueError, match="aligned"):
        world.connect((0, 1), (0, 2))
    assert not world.engaged and not world.data.eq_active.any()
    world.data.joint("brick1_free").qvel[1] = .2
    with pytest.raises(ValueError, match="settle"):
        world.connect((0, 1))
    with pytest.raises(ValueError, match="overlap"):
        world.connect((0, 3))
    assert world.step().status == "separate"


def test_unknown_is_never_an_all_clear_or_a_release(monkeypatch):
    world = Assembly(span())
    def fail(_):
        raise RuntimeError("no solution")
    with monkeypatch.context() as m:
        m.setattr(world.components[0], "solver", type("Failed", (), {"solve": staticmethod(fail)})())
        sample = world.step()
    assert sample.status == "unknown" and not world.first
    assert world.unresolved == 1 and world.data.eq_active.sum() == 3
    t = ramp(world, 3, 1)
    assert t.status == "unknown" and t.bracket_ms is None


def test_centre_offset_mirror_and_replay():
    world = Assembly(span())
    world.step(25)
    saved = world.checkpoint()
    for x, right in [(0, .5), (24, .8535), (-24, .1465)]:
        world.restore(saved)
        t = ramp(world, 3, 1, x)
        assert t.status == "holding"
        assert t.added((0, 1)) == pytest.approx(1-right, abs=.001)
        assert t.added((0, 2)) == pytest.approx(right, abs=.001)
        assert max(b.force_error_n for s in t.samples for b in s.balances) < 1e-6


@pytest.mark.parametrize("offset,edges", [
    (32, ((2, 3),)), (24, ((2, 3),)), (-24, ((1, 3),)), (0, ((1, 3), (2, 3))),
])
def test_first_overload_keeps_welds_and_reports_ties(offset, edges):
    world = Assembly(span())
    world.step(25)
    saved = world.checkpoint()
    t = ramp(world, 3, -20, offset)
    assert t.coarse_edges == ((1, 3), (2, 3))
    assert t.status == "overload" and t.last.overloaded == edges
    assert t.bracket_ms and t.bracket_ms[1]-t.bracket_ms[0] == pytest.approx(.125)
    stopped = world.data.time
    assert world.step(50) is t.last and world.data.time == stopped
    assert world.engaged == saved.engaged and world.data.eq_active.sum() == 3
    with pytest.raises(RuntimeError):
        world.disconnect(*edges)
    world.restore(saved)
    assert not world.first and world.model.opt.timestep == .002
    again = ramp(world, 3, -20, offset)
    assert again.bracket_ms == t.bracket_ms and again.last.overloaded == edges


def test_full_robot_bridge_matches_preassembled_bridge():
    parts = plan()
    world = Assembly(parts, robot=True)
    model, data = world.model, world.data
    for i in range(1, len(parts)):
        assert place(world, i).status == "holding"
        assert world.model is model and world.data is data
        assert world.data.eq_active.sum() == i
        assert world.events[-1][2] == tuple(e for e in world.possible if e[1] == i)
    assert world.checks > 30000 and not world.unresolved
    assert len(world.engaged) == 14 and len(world.welds) == 9
    for bridge in (world, Assembly(parts)):
        bridge.step(40)
        ready = bridge.checkpoint()
        trace = ramp(bridge, 8, 1)
        assert trace.status == "holding"
        for e in ((0, 1), (0, 2)):
            assert trace.added(e) == pytest.approx(.5, abs=.001)

        # Switch to Phase 7 on the completed build, with the tool already parked.
        bridge.restore(ready)
        bridge.model.opt.timestep = .000125
        pull = collapse_ramp(bridge, 8, -40, follow_s=.01)
        assert pull.status == "split" and bridge.broken == {(5, 8), (6, 8)}
        assert (8,) in bridge.groups and bridge.data.eq_active.sum() == 8
    assert world.model is model and world.data is data


def test_notebook_comparison_and_live_replay(monkeypatch):
    pytest.importorskip("ipywidgets")
    from csse_robricklab import bridge_demo

    assert bridge_demo.compare_pair() == [
        ("Phase 5", "overload", "off"), ("Phase 6", "overload", "on")]
    monkeypatch.setattr(bridge_demo, "sleep", lambda _: None)
    controls, board, scrub, note = bridge_demo.live_demo().children
    action, position, button = controls.children
    button.click()
    assert board.value.count("+0.50 N") == 2 and "0 unknown steps" in note.value
    action.value = -20.
    for offset, first in [(-32, "left"), (24, "right")]:
        position.value = offset
        assert scrub.disabled
        button.click()
        assert f"Stop at {first} beam end" in board.value
        assert "3 welds still on" in note.value
        scrub.value -= 1
        assert "Holding" in board.value


def test_renumbering_parts_preserves_the_physical_overload():
    order = [3, 0, 2, 1]
    parts = span()
    world = Assembly([parts[k] for k in order], fixed=(order.index(0),))
    world.step(25)
    trace = ramp(world, order.index(3), -20, 24)
    assert [(order[i], order[j]) for i, j in trace.last.overloaded] == [(2, 3)]
    assert trace.bracket_ms is not None
