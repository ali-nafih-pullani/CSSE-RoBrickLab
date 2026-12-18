"""Numerical and playback checks. No graphics context required."""

import numpy as np
import pytest

from csse_robricklab.assembly import Experiment, Strategy
from csse_robricklab.contacts import contacts, summary
from csse_robricklab.gripper import normal_force
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.replay import Replay
from csse_robricklab.viewer import Player


@pytest.fixture(scope="module")
def recording():
    return Replay(JawExperiment(), JawStrategy())


def test_contact_sides_and_force_signs(recording):
    r = recording.seek("lift")
    m, d = r.model, r.data
    rows = contacts(m, d)
    assert len(rows) == d.ncon
    assert {row.face for row in rows} == {"-Y", "+Y"}
    for row in rows:
        assert row.bodies[1] == "piece"
        assert row.active and row.normal_n > 0
        assert (row.force_xyz[1] > 0) == (row.face == "-Y")
        assert np.linalg.norm(row.force_xyz) == pytest.approx(
            np.hypot(row.normal_n, row.tangent_n))
    # During the stationary lift the pads balance gravity.
    force = sum(row.force_xyz for row in rows)
    np.testing.assert_allclose(force, -m.body("piece").mass * m.opt.gravity, atol=1e-5)


def test_support_load_and_separate_weld(recording):
    r = recording.seek("press")
    rows = contacts(r.model, r.data)
    count, load = summary(rows)["support", "piece", "-Z"]
    assert count == 4
    assert load == pytest.approx(r.result.load_n)
    assert load == pytest.approx(normal_force(r.model, r.data, "piece", "support"))
    assert not r.data.eq_active.any()
    before = r.data.qpos.copy()
    r.seek("finish")
    assert r.data.eq_active[r.model.equality("snap").id]
    r.seek("press")
    np.testing.assert_array_equal(r.data.qpos, before)
    assert summary(contacts(r.model, r.data)) == summary(rows)


def test_weak_grasp_restores_effort_limits_and_shorter_timeline():
    trial = JawExperiment()
    r = Replay(trial, JawStrategy(grip_n=.004))
    assert "press" not in r.stages
    r.seek("grasp")
    assert r.model.actuator("left").forcerange[1] == .004
    assert trial.model.actuator("left").forcerange[1] == 1
    assert r.data.actuator("left").force[0] == pytest.approx(.004)
    assert r.result.outcome == "lost grip"


def test_replay_controls_and_pause(recording):
    r = recording.seek(0)
    assert np.all(np.diff(r.times) > 0)
    p = Player(r)
    p.advance(1)
    assert r.index == 0
    p.action("SPACE")
    p.advance(1)
    assert 0 < r.data.time <= 1
    p.action("press")
    assert p.paused and r.stage == "press"
    p.action("LEFT")
    assert r.index == r.stages["press"] - 1
    p.action("RIGHT")
    p.action("TAB")
    assert p.selected == 0
    p.action("3")
    old = p.cam.distance
    p.action("+")
    assert p.cam.distance < old
    p.action("F")
    assert not p.layers.forces
    p.action("SPACE")
    p.advance(100.)
    assert p.paused and r.stage == "finish"
    p.action("SPACE")
    assert not p.paused and r.index == 0


def test_pad_replay_and_zero_contacts():
    r = Replay(Experiment(), Strategy())
    r.seek("lift")
    assert r.data.eq_active[r.model.equality("grip").id]
    assert contacts(r.model, r.data) == []
    r.seek("finish")
    assert r.result.outcome == "assembled"
    assert r.data.eq_active[r.model.equality("snap").id]


def test_notebook_controls_restore_cursor(recording, monkeypatch):
    from PIL import Image
    from csse_robricklab import widgets

    calls = []

    def render(replay, view, zoom, layers, selected):
        calls.append((replay.stage, view, zoom, layers.forces, selected))
        return Image.new("RGB", (4, 4))

    monkeypatch.setattr(widgets, "inspect_frame", render)
    recording.seek("finish")
    ui = widgets.explorer(recording)
    transport, view, selection, layers, image, report = ui.children
    play, stage = transport.children
    zoom, point = selection.children
    stage.value = "press"
    assert play.value == list(recording.stages).index("press")
    view.value = "Side"
    zoom.value = 1.2
    layers.children[1].value = False
    point.value = "0"
    assert calls[-1] == ("press", "Side", 1.2, False, 0)
    assert "support / piece" in report.value and "shear" in report.value
    play.value = list(recording.stages).index("lift")
    assert point.value == "All"
    assert "support / piece" not in report.value
    assert recording.stage == "finish"


def test_force_colours_use_total_per_point_and_fixed_scale(recording):
    from csse_robricklab.inspection import FORCE_N, FORCE_RGB, force_color, force_legend

    recording.seek("press")
    row = contacts(recording.model, recording.data)[0]
    assert row.magnitude_n == pytest.approx(np.hypot(row.normal_n, row.tangent_n))
    assert row.magnitude_n > row.normal_n
    for i, value in enumerate(FORCE_N):
        assert force_color(value) == FORCE_RGB[i]
        assert force_legend().getpixel((17 + 60 * i, 30)) == FORCE_RGB[i]
    assert force_color(.6) == force_color(.3)
    assert force_color(.15) not in FORCE_RGB
