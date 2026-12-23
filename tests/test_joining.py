"""A detected press needs a real top-to-bottom force and valid interface geometry."""

from math import cos, radians, sin

import mujoco as mj
import numpy as np
import pytest

from csse_robricklab.assembly import Experiment, Strategy
from csse_robricklab.bricks import BLUE, RED, HEIGHT, PITCH
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.joining import CAP, ContactMonitor, JoinRule, check_press, joint_at, rotation
from csse_robricklab.replay import Replay


def press(x=0., z=CAP, force=1., r=np.eye(3), rule=JoinRule()):
    return check_press(0, 1, BLUE, RED, [x, 0, HEIGHT+z], r, force, rule=rule)


def test_native_bounds_and_tilt():
    assert press(.002).accepted and press(-.002).accepted
    assert press(.002001).reason == "between studs"
    assert press(.004).joint.column == 1 and press(-.004).joint.column == -1
    assert press(force=.99999).reason == "light touch"
    assert press(force=0.).accepted is False
    assert press(force=np.nan).reason == "invalid force"
    assert press(z=CAP+.001).accepted
    assert press(z=CAP+.00101).reason == "height"
    assert press(z=CAP-.005).accepted
    assert press(z=CAP-.00501).reason == "height"
    assert press(z=0, rule=JoinRule(penetration_mm=1.)).reason == "height"
    assert press(x=PITCH*4).reason == "no overlap"
    with pytest.raises(ValueError):
        JoinRule(force_n=0.)
    with pytest.raises(ValueError):
        JoinRule(lateral_mm=np.nan)
    c, s = cos(radians(6)), sin(radians(6))
    assert press(r=np.array([[1,0,0],[0,c,-s],[0,s,c]])).reason == "tilt"
    assert press(r=np.array([[c,-s,0],[s,c,0],[0,0,1]])).reason == "turn"


def test_turns_map_individual_studs():
    assert press(x=.008).joint.studs == tuple((u+1,v,u,v) for u in range(3) for v in range(2))
    for turn, corner in enumerate(((0,0), (3,-1), (4,2), (1,3))):
        candidate = press(r=rotation(turn))
        assert candidate.accepted
        assert candidate.joint == joint_at(0, 1, BLUE, RED, *corner, turn)
        assert len(candidate.joint.studs) == (4 if turn % 2 else 8)
        np.testing.assert_allclose(candidate.joint.offset(BLUE, RED), [0,0,HEIGHT])
    assert (2,0,1,0) in press(r=rotation(1)).joint.studs


def test_contact_suction_needs_load_and_resets():
    trial = Experiment(contact=True)
    hover = trial.run(Strategy(gap_mm=2))
    assert hover.press is None and not trial.data.eq_active.any()
    before = trial.run(Strategy(gap_mm=.34))
    assert before.press.accepted and before.press.force_n >= 1
    assert before.outcome == "assembled"
    # The same command used to activate the snap with zero force.
    assert before.press.gap_mm > 1
    trial.run(Strategy(gap_mm=2))
    assert not trial.data.eq_active.any() and trial.press.sample is None


def test_jaw_contact_rejects_miss_and_seats_at_the_detected_offset():
    trial = JawExperiment(contact=True)
    plain = JawExperiment()
    for name in ("support", "piece"):
        for key in ("mass", "inertia"):
            np.testing.assert_allclose(getattr(trial.model.body(name), key),
                                       getattr(plain.model.body(name), key))
    wrong = trial.run(JawStrategy(place_mm=8))
    assert wrong.outcome == "wrong joint" and trial.data.eq_active[0]
    assert wrong.press.joint.column == 1 and len(wrong.press.joint.studs) == 6
    assert wrong.final.lateral_mm == pytest.approx(8., abs=.05)
    assert trial.data.ncon == 0
    miss = trial.run(JawStrategy(place_mm=3))
    assert miss.outcome == "between studs" and not trial.data.eq_active[0]
    assert miss.final.height_mm > 1.5
    ok = trial.run()
    assert ok.outcome == "assembled" and ok.final.fits()
    assert ok.press.force_n == pytest.approx(1.012410, abs=.005)
    assert ok.press.time-trial.press.first_touch == pytest.approx(.046, abs=.001)
    assert not trial.data.warning.number.any()
    assert not trial.data.ncon
    assert trial.run(JawStrategy(grip_n=.004)).press is None


def test_contact_order_and_a_tilted_base():
    # Rotate the whole assembly together by 30 degrees. Both faces are parallel.
    h = HEIGHT+CAP-.00001
    c, s = cos(radians(30)), sin(radians(30))
    m = mj.MjModel.from_xml_string(f"""
      <mujoco>
        <option gravity="0 0 0" timestep=".001"/>
        <default><geom solref=".005 1"/></default>
        <worldbody>
          <body name="lower" euler="30 0 0">
            <geom type="box" name="lower" size=".016 .008 .0048"/>
            <geom type="box" name="lower_cap" size=".016 .008 .00085" pos="0 0 .00565"/>
          </body>
          <body name="upper" euler="30 0 0" pos="0 {-s*h} {c*h}">
            <freejoint/>
            <geom type="box" name="upper" size=".016 .008 .0048" mass=".00216"/>
          </body>
        </worldbody>
      </mujoco>""")
    d = mj.MjData(m)
    d.body("upper").xfrc_applied[:3] = [0, 1.1*s, -1.1*c]
    monitor = ContactMonitor(m, (BLUE, RED), ("lower", "upper"))
    mj.mj_step(m, d, nstep=50)
    first, = monitor.read(m, d, d.time-.001)
    assert first.accepted and first.force_n == pytest.approx(1.1, abs=.05)
    assert first.tilt_deg < .01 and sum(p.along_studs_n for p in first.points) == first.force_n
    for contact in d.contact:
        contact.geom[:] = contact.geom[::-1].copy()
        contact.frame[:3] *= -1
    swapped, = monitor.read(m, d, d.time-.001)
    assert swapped == first


def test_replay_preserves_measured_seat_in_both_directions():
    trial = JawExperiment(contact=True)
    replay = Replay(trial, JawStrategy(place_mm=8))
    assert replay.result.outcome == "wrong joint"
    cap, seat = replay.model.geom("support_cap"), replay.model.site("seat")
    replay.seek("finish")
    assert seat.pos[0] == pytest.approx(.008) and int(cap.conaffinity[0]) == 1
    replay.seek("press")
    assert seat.pos[0] == 0. and int(cap.conaffinity[0]) == 7
    assert replay.data.ncon and not replay.data.eq_active.any()
    replay.seek("finish")
    assert seat.pos[0] == pytest.approx(.008) and replay.data.eq_active.any()


def test_observed_site_axes_turn_with_the_connected_brick():
    trial = JawExperiment(contact=True)
    crossed = trial.run(JawStrategy(yaw_deg=90))
    assert crossed.outcome == "wrong joint" and crossed.press.joint.turn == 1
    for name in ("seat", "bottom"):
        np.testing.assert_allclose(trial.data.site(name).xmat.reshape(3, 3), rotation(1), atol=1e-6)
