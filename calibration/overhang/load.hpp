#pragma once

#include "fixture.hpp"

namespace overhang {

struct LoadResult {
	bool stable, converged, normal_converged, certified;
	double utilization, relaxation, residual, unbalanced;
	double peak_axial_n, peak_lateral_n, vertical_error_n, moment_error_nmm;
	std::array<double, 6> axial_n;
};

// Reuse the contact geometry. Each trial starts without any previous load.
class OverhangSolver {
	const Profile profile_;
	const BreakageSolver solver_;

	static Profile find_profile(std::string_view name) {
		for (const auto &profile : profiles) {
			if (name == profile.name) return profile;
		}
		throw std::invalid_argument("Choose RoBrickLab or BrickSim");
	}

  public:
	explicit OverhangSolver(std::string_view name, const BreakageParameters &parameters = {})
	    : profile_(find_profile(name)),
	      solver_(build(profile_, parameters), contact_model(parameters)) {}

	std::string describe() const {
		const auto &p = profile_;
		const auto &g = solver_.geometry();
		std::ostringstream log;
		log << p.name << " (kg, m/s2, half length m, scale m) " << p.mass
		    << ' ' << p.gravity << ' ' << p.half_length << ' ' << g.rotation_scale
		    << "\npoints\n" << g.point_positions << "\nface\n" << g.face_vertex_positions
		    << "\npreloads N\n" << g.preload.transpose()
		    << "\noverload tolerance " << OverloadTolerance << '\n';
		return log.str();
	}

	LoadResult solve(double mass_g, double arm_mm = 20.0) const {
		if (!std::isfinite(mass_g) || mass_g < 0 || !std::isfinite(arm_mm) || arm_mm < 0) {
			throw std::invalid_argument("Mass and distance must be finite and nonnegative");
		}
		const auto &p = profile_;
		constexpr double mm_to_m = 0.001;
		constexpr double g_to_kg = 0.001;
		const double weight = p.mass * p.gravity;
		const double payload = mass_g * g_to_kg * p.gravity;
		const double load_x = p.half_length + arm_mm * mm_to_m;

		// Take moments about each brick's centre. The clamp balances the whole pair.
		const Vector3d gravity(0, 0, -weight), load(0, 0, -payload);
		const Vector3d top(dx, 0, height), hanger(load_x, 0, height);
		const Vector3d top_force = gravity + load;
		const Vector3d top_torque = (hanger - top).cross(load);
		const Vector3d base_torque = -(top.cross(gravity) + hanger.cross(load));
		const double moment = weight * (dx - p.half_length) + payload * (load_x - p.half_length);
		return evaluate(top_force, top_torque, base_torque, moment);
	}

	// Total effective load on the upper brick, about its centre, in fixture axes.
	// Gravity and inertial corrections are already included by the caller.
	LoadResult solve_wrench(const std::array<double, 3> &force_n,
	                        const std::array<double, 3> &torque_nm) const {
		const Vector3d force(force_n.data()), torque(torque_nm.data());
		const Vector3d top(dx, 0, height);
		const Vector3d base_torque = -(top.cross(force) + torque);
		const Vector3d arm(dx - profile_.half_length, 0, height / 2);
		return evaluate(force, torque, base_torque, (torque + arm.cross(force)).y());
	}

  private:
	LoadResult evaluate(const Vector3d &top_force, const Vector3d &top_torque,
	                    const Vector3d &base_torque, double moment) const {
		const auto &p = profile_;
		const auto &geometry = solver_.geometry();
		const double scale = geometry.rotation_scale;
		const Vector3d base_force = -top_force;
		// BrickSim uses minus the external force and minus the scaled torque at rest.
		VectorXd b(12);
		b << -base_force, -base_torque / scale, -top_force, -top_torque / scale;
		if (!b.allFinite()) throw std::invalid_argument("Load exceeds finite range");
		BreakageSolverState state{};
		const auto result = solver_.solve(b, state);
		const auto &info = result.info;
		if (!info.converged || !info.normal_force_converged || !info.relaxation_certified ||
		    !result.relaxation.allFinite() || !result.utilization.allFinite() ||
		    !result.point_forces.allFinite() || !result.face_forces.allFinite()) {
			throw std::runtime_error(std::format("Unresolved {} load", p.name));
		}
		const bool stable = (result.relaxation.array() <= OverloadTolerance).all();

		// Independently sum vertical forces and turning effects about the support edge.
		double force = top_force.z();
		double peak_axial = 0, peak_lateral = 0;
		std::array<double, 6> pulls{};
		for (int k = 0; k < geometry.num_clutch_points(); ++k) {
			const double axial = result.point_forces(3 * k);
			pulls[k] = axial;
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

		return {stable, info.converged, info.normal_force_converged, info.relaxation_certified,
		        result.utilization(0), result.relaxation(0), info.residual,
		        result.unbalanced_load.norm(), peak_axial, peak_lateral, force, moment * 1e3, pulls};
	}
};

} // namespace overhang
