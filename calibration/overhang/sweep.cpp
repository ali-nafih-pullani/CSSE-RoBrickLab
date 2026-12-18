// Static load test. Emit the sweep on stdout and the input geometry on stderr.
#include "fixture.hpp"

namespace overhang {

constexpr double arm_mm = 20.0;
constexpr double mm_to_m = 0.001;
constexpr double g_to_kg = 0.001;

void run_load(const Profile &p, const BreakageSolver &solver, double mass_g) {
	const auto &geometry = solver.geometry();
	const double scale = geometry.rotation_scale;
	const double weight = p.mass * p.gravity;
	const double payload = mass_g * g_to_kg * p.gravity;
	const double load_x = p.half_length + arm_mm * mm_to_m;

	// Take moments about each brick's centre. The clamp balances the whole pair.
	const Vector3d gravity(0, 0, -weight), load(0, 0, -payload);
	const Vector3d top(dx, 0, height), hanger(load_x, 0, height);
	const Vector3d top_force = gravity + load;
	const Vector3d top_torque = (hanger - top).cross(load);
	const Vector3d base_force = -top_force;
	const Vector3d base_torque = -(top.cross(gravity) + hanger.cross(load));

	// BrickSim uses minus the external force and minus the scaled torque at rest.
	VectorXd b(12);
	b << -base_force, -base_torque / scale, -top_force, -top_torque / scale;
	BreakageSolverState state{};  // A fresh start at every mass.
	const auto result = solver.solve(b, state);
	const auto &info = result.info;
	if (!info.converged || !info.normal_force_converged || !info.relaxation_certified) {
		throw std::runtime_error(std::format("Unresolved {} load of {} g", p.name, mass_g));
	}
	const bool stable = (result.relaxation.array() <= OverloadTolerance).all();

	// Independently sum vertical forces and turning effects about the support edge.
	double force = -weight - payload;
	double moment = weight * (dx - p.half_length) + payload * (load_x - p.half_length);
	double peak_axial = 0, peak_lateral = 0;
	for (int k = 0; k < geometry.num_clutch_points(); ++k) {
		const double axial = result.point_forces(3 * k);
		force -= axial;
		moment += axial * (dx / 2 + geometry.point_positions(k, 0) - p.half_length);
		peak_axial = std::max(peak_axial, axial);
		peak_lateral = std::max(peak_lateral, std::abs(result.point_forces(3 * k + 2)));
	}
	for (int k = 0; k < geometry.num_face_vertices(); ++k) {
		const double push = result.face_forces(k);
		force += push;
		moment -= push * (dx / 2 + geometry.face_vertex_positions(k, 0) - p.half_length);
	}

	std::cout << p.name << ',' << mass_g << ',' << arm_mm << ',' << stable
	          << ',' << info.converged << ',' << info.normal_force_converged
	          << ',' << info.relaxation_certified << ',' << result.utilization(0)
	          << ',' << result.relaxation(0) << ',' << info.residual
	          << ',' << result.unbalanced_load.norm() << ',' << peak_axial
	          << ',' << peak_lateral << ',' << force << ',' << moment * 1e3;
	for (int k = 0; k < geometry.num_clutch_points(); ++k) {
		std::cout << ',' << result.point_forces(3 * k);
	}
	std::cout << '\n';
}

} // namespace overhang

int main() {
	using namespace overhang;
	std::cout << std::setprecision(14)
	          << "profile,mass_g,arm_mm,stable,converged,normal_converged,certified,"
	             "utilization,relaxation,residual,unbalanced,peak_axial_N,peak_lateral_N,"
	             "vertical_error_N,moment_error_Nmm,axial0,axial1,axial2,axial3,axial4,axial5\n";
	const BreakageParameters parameters{};
	for (const auto &p : profiles) {
		const BreakageSolver solver(build(p, parameters), contact_model(parameters));
		const auto &g = solver.geometry();
		std::cerr << p.name << " (kg, m/s2, half length m, scale m) " << p.mass
		          << ' ' << p.gravity << ' ' << p.half_length << ' ' << g.rotation_scale
		          << "\npoints\n" << g.point_positions << "\nface\n" << g.face_vertex_positions
		          << "\npreloads N\n" << g.preload.transpose()
		          << "\noverload tolerance " << OverloadTolerance << '\n';

		for (int grams = 0; grams <= 105; ++grams) run_load(p, solver, grams);
		// Integer milligrams avoid accumulating rounding errors between samples.
		for (int mg = 79500; mg <= 84500; ++mg) run_load(p, solver, mg / 1000.);
	}
}
