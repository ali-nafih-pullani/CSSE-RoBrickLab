"""The grip correction must use a measurement, independent of the requested pickup."""

from dataclasses import replace
from math import pi

import numpy as np
import pytest

from csse_robricklab.gripper import Grasp
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy


def test_grasp_rotates_in_the_hand_and_preserves_depth():
    g = Grasp(-4, 2, 1, 15)
    p, yaw = g.aim([.1, .2, .3], np.deg2rad(105))
    assert yaw == pytest.approx(pi/2)
    np.testing.assert_allclose(p, [.102, .204, .3])
    with pytest.raises(ValueError):
        Grasp(np.nan, 0, 0, 0)
    with pytest.raises(ValueError):
        JawStrategy(pick_mm=np.inf)


def test_one_after_lift_reading_and_sensor_error():
    trial = JawExperiment(contact=True)
    strategy = JawStrategy(pick_mm=4, correct=True)
    direct = trial.run(replace(strategy, correct=False))
    corrected = trial.run(strategy)
    assert direct.outcome == "between studs" and direct.placement.lateral_mm > 3.8
    assert corrected.outcome == "assembled" and corrected.placement.lateral_mm < .1
    assert corrected.grasp.x_mm == pytest.approx(-4., abs=.05)
    assert corrected.lift_mm == pytest.approx(direct.lift_mm)
    # A bad sensor must actually change the command.
    readings = []

    def sensor(g):
        readings.append(g)
        return replace(g, x_mm=g.x_mm+3)

    noisy = trial.run(strategy, sensor=sensor)
    assert noisy.outcome == "between studs" and noisy.placement.lateral_mm > 2.8
    lost = trial.run(replace(strategy, grip_n=.004), sensor=sensor)
    assert lost.grasp is None and len(readings) == 1


def test_short_axis_is_already_mostly_centered():
    trial = JawExperiment(contact=True)
    result = trial.run(JawStrategy(pick_y_mm=-3, correct=True))
    assert result.outcome == "assembled"
    assert abs(result.grasp.y_mm) < .3
    assert result.placement.lateral_mm < .1
    # Keep an intentional placement change even with correction enabled.
    wrong = trial.run(JawStrategy(pick_mm=-4, correct=True, place_mm=8))
    assert wrong.outcome == "wrong joint" and wrong.press.joint.column == 1
