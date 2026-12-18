#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "../../calibration/overhang/load.hpp"

namespace py = pybind11;
using overhang::LoadResult;
using overhang::OverhangSolver;

static auto make_solver(std::string_view profile, double friction, double preload_n) {
	if (!std::isfinite(friction) || friction <= 0 ||
	    !std::isfinite(preload_n) || preload_n <= 0) {
		throw std::invalid_argument("Friction and preload must be finite and positive");
	}
	bricksim::BreakageParameters parameters;
	parameters.FrictionCoefficient = friction;
	parameters.PreloadForce = preload_n;
	return std::make_unique<OverhangSolver>(profile, parameters);
}

PYBIND11_MODULE(_bricksim, module) {
	module.doc() = "BrickSim calculations for two fully seated 2x4 bricks.";
	const bricksim::BreakageParameters defaults;

	py::class_<LoadResult>(module, "LoadResult")
	    .def_readonly("stable", &LoadResult::stable)
	    .def_readonly("converged", &LoadResult::converged)
	    .def_readonly("normal_converged", &LoadResult::normal_converged)
	    .def_readonly("certified", &LoadResult::certified)
	    .def_readonly("utilization", &LoadResult::utilization)
	    .def_readonly("relaxation", &LoadResult::relaxation)
	    .def_readonly("residual", &LoadResult::residual)
	    .def_readonly("unbalanced", &LoadResult::unbalanced)
	    .def_readonly("peak_axial_n", &LoadResult::peak_axial_n)
	    .def_readonly("peak_lateral_n", &LoadResult::peak_lateral_n)
	    .def_readonly("vertical_error_n", &LoadResult::vertical_error_n)
	    .def_readonly("moment_error_nmm", &LoadResult::moment_error_nmm)
	    .def_readonly("axial_n", &LoadResult::axial_n, "Pull at each of the six contacts, in newtons.");

	py::class_<OverhangSolver>(module, "OverhangSolver",
	                          "Two studs engaged, lower brick fixed. Choose RoBrickLab or BrickSim.")
	    .def(py::init(&make_solver), py::arg("profile") = "RoBrickLab", py::kw_only(),
	         py::arg("friction") = defaults.FrictionCoefficient,
	         py::arg("preload_n") = defaults.PreloadForce)
	    .def("describe", &OverhangSolver::describe, "Contact positions and initial forces.")
	    .def("solve_wrench", &OverhangSolver::solve_wrench, py::arg("force_n"), py::arg("torque_nm"),
	         "Effective force and torque about the upper centre in fixture axes, including gravity.",
	         py::call_guard<py::gil_scoped_release>())
	    .def("solve", &OverhangSolver::solve, py::arg("mass_g"), py::arg("arm_mm") = 20.,
	         "Test a centred load in grams at a distance in mm beyond the support edge.",
	         py::call_guard<py::gil_scoped_release>());
}
