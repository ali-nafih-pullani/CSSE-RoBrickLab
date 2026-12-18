"""Run with ./lab test after the optional ./lab solver build."""

from pathlib import Path

import pytest

mechanics = pytest.importorskip(
    "csse_robricklab.mechanics", exc_type=ModuleNotFoundError, reason="Run ./lab solver first"
)
OverhangSolver = mechanics.OverhangSolver


@pytest.mark.parametrize("profile,last,first", [
    ("RoBrickLab", 81.043, 81.044),
    ("BrickSim", 83.306, 83.307),
])
def test_failure_boundary(profile, last, first):
    solver = OverhangSolver(profile)
    held = solver.solve(last)
    failed = solver.solve(first)
    assert held.stable and not failed.stable
    assert held.relaxation <= 0.001 < failed.relaxation
    assert solver.solve(last).relaxation == held.relaxation


def test_load_position_and_contact_forces():
    solver = OverhangSolver()
    result = solver.solve(mass_g=80, arm_mm=20)
    assert result.stable and result.utilization == pytest.approx(1.0)
    assert result.relaxation == 0
    assert result.axial_n == pytest.approx(
        [0.5633165, 0.7, 0.7541186, 0.7, 0.5633165, 0.7541186]
    )
    assert solver.solve(82, arm_mm=10).stable
    assert not solver.solve(80, arm_mm=24).stable


def test_grip_parameters_affect_strength():
    assert not OverhangSolver(friction=0.1).solve(60).stable
    assert not OverhangSolver(preload_n=1.75).solve(60).stable
    assert OverhangSolver().solve(60).stable


@pytest.mark.parametrize("mass,arm", [
    (-1, 20), (10, -1), (float("nan"), 20), (10, float("inf")),
])
def test_invalid_load(mass, arm):
    with pytest.raises(ValueError):
        OverhangSolver().solve(mass, arm)


def test_invalid_settings():
    with pytest.raises(ValueError):
        OverhangSolver("unknown")
    with pytest.raises(ValueError):
        OverhangSolver(friction=0)
    with pytest.raises(ValueError):
        OverhangSolver(preload_n=float("nan"))


def test_full_reference_sweep(monkeypatch, tmp_path):
    experiment = Path(__file__).resolve().parents[1] / "calibration" / "overhang"
    monkeypatch.syspath_prepend(str(experiment))
    from run_python import run

    run(tmp_path)
