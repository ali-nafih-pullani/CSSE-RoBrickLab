// Adapted from BrickSim f852149. See LICENSE and README.md in this directory.
#pragma once

#include "solver.hpp"

namespace bricksim {

using BrickUnit = int;
constexpr double BrickUnitLength = 0.008; // 8 mm per stud

using PlateUnit = int;
constexpr double PlateUnitHeight = 0.0032;   // 3.2 mm per plate
constexpr BrickUnit BrickHeightPerPlate = 3; // 1 brick height = 3 plates

constexpr double StudDiameter = 0.0048; // 4.8 mm stud diameter
constexpr double StudHeight = 0.0017;   // 1.7 mm stud height

using Transformd = std::pair<Eigen::Quaterniond, Eigen::Vector3d>;
struct InterfaceSpec { int L, W; };
using YawC4 = int;

inline Eigen::Vector2i c4_rotate(int yaw, Eigen::Vector2i a) {
    if (yaw != 0) throw std::invalid_argument("Only parallel bricks are supported");
    return a;
}

constexpr bool UseRealBrickMass = true;

constexpr double fit_brick_mass(int L, int W, int H) {
	// Experimental formula to fit mass of arbitrary bricks
	int bricks = H / 3;
	int rem = H % 3;
	double m_brick = 0.1523 * (L * W) + 0.2498 * (L + W) - 0.2485;
	double m_plate = 0.10937 * (L * W) + 0.05671 * (L + W) - 0.02207;
	return (bricks * m_brick + rem * m_plate) / 1000;
}

constexpr double brick_mass_in_kg(int L, int W, int H) {
	if constexpr (UseRealBrickMass) {
		if (H == 3) {
			auto [d1, d2] = std::minmax(L, W);
			if (d1 == 1) {
				if (d2 == 1) {
					return 0.00043; // 1x1
				}
				if (d2 == 2) {
					return 0.00081; // 1x2
				}
				if (d2 == 4) {
					return 0.00157; // 1x4
				}
				if (d2 == 6) {
					return 0.00228; // 1x6
				}
				if (d2 == 8) {
					return 0.00303; // 1x8
				}
			} else if (d1 == 2) {
				if (d2 == 2) {
					return 0.00115; // 2x2
				}
				if (d2 == 4) {
					return 0.00216; // 2x4
				}
				if (d2 == 6) {
					return 0.00323; // 2x6
				}
			}
		}
	}
	return fit_brick_mass(L, W, H);
}

struct ConnectionOverlap {
	Eigen::Vector2i stud_start{};
	Eigen::Vector2i stud_end{};
	Eigen::Vector2i hole_start{};
	Eigen::Vector2i hole_end{};
	Eigen::Vector2i ov_start{};
	Eigen::Vector2i ov_end{};
	Eigen::Vector2d ov_mid{};
	Eigen::Vector2i overlap{};

	bool is_valid() const {
		return overlap.x() > 0 && overlap.y() > 0;
	}
};

struct ConnectionContactPoint {
	Eigen::Vector2d p_local{};
	Eigen::Vector2d n_local{};
};

struct ConnectionSegment {
	// offset of hole's origin relative to stud in stud interface grid
	Eigen::Vector2i offset{};
	// yaw of hole relative to stud
	YawC4 yaw{};

	ConnectionOverlap compute_overlap(const InterfaceSpec &stud,
	                                  const InterfaceSpec &hole) const {
		using namespace Eigen;
		Vector2i stud_min = Vector2i::Zero();
		Vector2i stud_max{stud.L, stud.W};
		Vector2i hole_min = offset;
		Vector2i hole_max = hole_min + c4_rotate(yaw, Vector2i{hole.L, hole.W});
		Vector2i stud_start = stud_min;
		Vector2i stud_end = stud_max;
		Vector2i hole_start = hole_min.cwiseMin(hole_max);
		Vector2i hole_end = hole_min.cwiseMax(hole_max);
		Vector2i ov_start = stud_start.cwiseMax(hole_start);
		Vector2i ov_end = stud_end.cwiseMin(hole_end);
		Vector2d ov_mid = (ov_start + ov_end).cast<double>() / 2.0;
		Vector2i overlap = (ov_end - ov_start).cwiseMax(Vector2i::Zero());
		return {
		    .stud_start = stud_start,
		    .stud_end = stud_end,
		    .hole_start = hole_start,
		    .hole_end = hole_end,
		    .ov_start = ov_start,
		    .ov_end = ov_end,
		    .ov_mid = ov_mid,
		    .overlap = overlap,
		};
	}
	// Contact points of the connection, where the studs touch the walls and
	// tubes of the hole part: positions in the connection local frame and
	// inward unit normals (toward the stud axis)
	std::vector<ConnectionContactPoint>
	contact_points([[maybe_unused]] const InterfaceSpec &stud,
	               const InterfaceSpec &hole,
	               const ConnectionOverlap &ov) const {
		using namespace Eigen;
		std::vector<ConnectionContactPoint> out;
		constexpr double R = StudDiameter / 2.0;
		constexpr double R_sqrt2 = R / std::numbers::sqrt2;
		for (int i = ov.ov_start.x(); i < ov.ov_end.x(); ++i) {
			for (int j = ov.ov_start.y(); j < ov.ov_end.y(); ++j) {
				Vector2d center =
				    (Vector2d{i + 0.5, j + 0.5} - ov.ov_mid) * BrickUnitLength;
				auto contact_point = [&](double x, double y) {
					return ConnectionContactPoint{
					    .p_local = center + Vector2d{x, y},
					    .n_local = Vector2d{-x, -y}.normalized(),
					};
				};
				if (hole.L == 1 || hole.W == 1) {
					// Single stud hole
					out.push_back(contact_point(R, 0));
					out.push_back(contact_point(0, R));
					out.push_back(contact_point(-R, 0));
					out.push_back(contact_point(0, -R));
				} else if (i == ov.hole_start.x() && j == ov.hole_start.y()) {
					out.push_back(contact_point(-R, 0));
					out.push_back(contact_point(0, -R));
					out.push_back(contact_point(R_sqrt2, R_sqrt2));
				} else if (i == ov.hole_start.x() && j == ov.hole_end.y() - 1) {
					out.push_back(contact_point(0, R));
					out.push_back(contact_point(-R, 0));
					out.push_back(contact_point(R_sqrt2, -R_sqrt2));
				} else if (i == ov.hole_end.x() - 1 && j == ov.hole_start.y()) {
					out.push_back(contact_point(0, -R));
					out.push_back(contact_point(R, 0));
					out.push_back(contact_point(-R_sqrt2, R_sqrt2));
				} else if (i == ov.hole_end.x() - 1 &&
				           j == ov.hole_end.y() - 1) {
					out.push_back(contact_point(R, 0));
					out.push_back(contact_point(0, R));
					out.push_back(contact_point(-R_sqrt2, -R_sqrt2));
				} else if (i == ov.hole_start.x()) {
					out.push_back(contact_point(-R, 0));
					out.push_back(contact_point(R_sqrt2, -R_sqrt2));
					out.push_back(contact_point(R_sqrt2, R_sqrt2));
				} else if (i == ov.hole_end.x() - 1) {
					out.push_back(contact_point(R, 0));
					out.push_back(contact_point(-R_sqrt2, R_sqrt2));
					out.push_back(contact_point(-R_sqrt2, -R_sqrt2));
				} else if (j == ov.hole_start.y()) {
					out.push_back(contact_point(0, -R));
					out.push_back(contact_point(R_sqrt2, R_sqrt2));
					out.push_back(contact_point(-R_sqrt2, R_sqrt2));
				} else if (j == ov.hole_end.y() - 1) {
					out.push_back(contact_point(0, R));
					out.push_back(contact_point(-R_sqrt2, -R_sqrt2));
					out.push_back(contact_point(R_sqrt2, -R_sqrt2));
				} else {
					out.push_back(contact_point(R_sqrt2, R_sqrt2));
					out.push_back(contact_point(-R_sqrt2, R_sqrt2));
					out.push_back(contact_point(-R_sqrt2, -R_sqrt2));
					out.push_back(contact_point(R_sqrt2, -R_sqrt2));
				}
			}
		}
		return out;
	}
};

// Clutch friction limit at each contact point: mu times the current normal
// force F_0^(f) + F_r (Coulomb) when true, mu F_0^(f) (Tresca) when false.
// With the current normal force, the solver repeats its solve with the normal
// forces frozen at the previous result until they stop changing.
constexpr bool EnableCoulombClutchFriction = true;
// Iteration limit of the balanced-preload active set (build_system).
constexpr int MaxPreloadIterations = 100;
// Regularization of the balanced-preload least squares, relative to its O(1)
// normal matrix; it pins the displacements no contact point resists.
constexpr double PreloadRegularization = 1e-9;
// Lower bound of the rotation scale L0, m
constexpr double MinRotationScale = 1e-3;

using Eigen::Dynamic;
using Eigen::Index;
using Eigen::Map;
using Eigen::Matrix;
using Eigen::Matrix3d;
using Eigen::MatrixBase;
using Eigen::Quaterniond;
using Eigen::SimplicialLDLT;
using Eigen::SparseMatrix;
using Eigen::Triplet;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using MatrixX2d = Matrix<double, Dynamic, 2>;
using MatrixX3d = Matrix<double, Dynamic, 3>;

constexpr double TripletRelTol = 1e-14;
constexpr double TripletAbsTol = 1e-18;

template <class Derived>
double triplet_tol(const MatrixBase<Derived> &M, double rel = TripletRelTol,
                   double abs = TripletAbsTol) {
	double max_abs = M.cwiseAbs().maxCoeff();
	return std::max(abs, rel * max_abs);
}

template <class Derived>
void add_block_triplets(std::vector<Triplet<double>> &out, int row0, int col0,
                        const MatrixBase<Derived> &M, double tol = -1.0) {
	if (tol < 0.0) {
		tol = triplet_tol(M);
	}
	for (int r = 0; r < M.rows(); ++r) {
		for (int c = 0; c < M.cols(); ++c) {
			double v = M(r, c);
			if (std::abs(v) > tol) {
				out.emplace_back(row0 + r, col0 + c, v);
			}
		}
	}
}

// Parameters of the breakage model and its runtime. Compliances are inverse
// contact stiffnesses, m/N; only their ratios change forces, relaxations and
// verdicts. Their scale is fitted to the measured sag of a staircase of 2x4
// bricks, each offset by two studs, at the ratios w_a : w_r : w_t : w_c =
// 1 : 1 : 1 : 0.1. The sag measures the tilt stiffness of a connection, to
// which w_a and w_c contribute in series.
struct BreakageParameters {
	bool Enabled{true};
	// Compliance w_c of the face contact vertices
	double FaceCompliance{6.7e-6};
	double ClutchAxialCompliance{6.7e-5};
	double ClutchRadialCompliance{6.7e-5};
	double ClutchTangentialCompliance{6.7e-5};
	double FrictionCoefficient{0.2};
	// Nominal preload F_0 of a clutch contact point, N
	double PreloadForce{3.5};
	// A warning is logged when the unbalanced load (the net wrench of the
	// load) exceeds this fraction of the load or, for smaller loads, of the
	// component's weight
	double UnbalancedFractionWarn{0.1};
	bool DebugDump{false};
	// Time after a component's topology changes during which none of its
	// connections break, s
	double BreakageCooldownTime{0.05};
};

inline BreakageContactModel contact_model(const BreakageParameters &parameters = {}) {
	return {
	    .friction_coefficient = parameters.FrictionCoefficient,
	    .preload_force = parameters.PreloadForce,
	    .axial_compliance = parameters.ClutchAxialCompliance,
	    .radial_compliance = parameters.ClutchRadialCompliance,
	    .tangential_compliance = parameters.ClutchTangentialCompliance,
	    .face_compliance = parameters.FaceCompliance,
	    .coulomb = EnableCoulombClutchFriction,
	};
}

struct ClutchPoint {
	int index_i;
	int index_j;
	Vector3d x_f;
	Vector3d n_f;
};

// Compute the initial squeeze before applying gravity or the payload.
inline void balance_preload(BreakageGeometry &geometry,
                            const std::vector<ClutchPoint> &clutch_points,
                            const BreakageParameters &parameters) {
	const double inv_rotation_scale = 1.0 / geometry.rotation_scale;
	// Balanced preload. Snap-fit gives every clutch contact point the same
	// interference; the parts then shift by small rigid displacements until
	// the contact forces balance. With equal contact stiffness, point f
	// carries F_0^(f) = F_0 max(0, 1 + (B q)_f), F_0 = PreloadForce, where
	// (B q)_f = n_f . (xi_j(x_f) - xi_i(x_f)) is the change of interference in
	// units of the interference, xi_p(x) = d_p + theta_p x (x - c_p) is the
	// displacement of part p, and q stacks (d_p, L0 theta_p) per part. q
	// minimizes the elastic energy sum_f max(0, 1 + (B q)_f)^2: each
	// active-set iteration solves the least squares over the points in
	// contact, until the contact set repeats. Symmetric studs keep F_0; a
	// lone corner stud has 0.854 F_0 at its walls and 1.207 F_0 at its
	// tube.
	int num_points = static_cast<int>(clutch_points.size());
	std::vector<Triplet<double>> B_triplets;
	for (int f = 0; f < num_points; ++f) {
		const auto &[index_i, index_j, x_f, n_f] = clutch_points[f];
		for (auto [index_p, sign] :
		     {std::pair{index_i, -1.0}, std::pair{index_j, 1.0}}) {
			Vector3d r_p = x_f - geometry.centers_of_mass.row(index_p).transpose();
			Vector6d B_p;
			B_p.head<3>() = sign * n_f;
			B_p.tail<3>() = sign * inv_rotation_scale * r_p.cross(n_f);
			add_block_triplets(B_triplets, f, 6 * index_p, B_p.transpose());
		}
	}
	SparseMatrix<double> B(num_points, 6 * geometry.num_parts);
	B.setFromTriplets(B_triplets.begin(), B_triplets.end());
	SparseMatrix<double> regularization(6 * geometry.num_parts,
	                                    6 * geometry.num_parts);
	regularization.setIdentity();
	regularization *= PreloadRegularization;
	VectorXd in_contact = VectorXd::Ones(num_points);
	VectorXd interference = VectorXd::Ones(num_points);
	for (int iteration = 0; num_points > 0; ++iteration) {
		if (iteration == MaxPreloadIterations) {
			throw std::runtime_error(
			    "BreakageChecker::build_system: balanced preload did not "
			    "converge");
		}
		SparseMatrix<double> B_active = in_contact.asDiagonal() * B;
		SparseMatrix<double> normal_matrix =
		    SparseMatrix<double>(B_active.transpose()) * B_active +
		    regularization;
		SimplicialLDLT<SparseMatrix<double>> ldlt{normal_matrix};
		if (ldlt.info() != Eigen::Success) {
			throw std::runtime_error(
			    "BreakageChecker::build_system: balanced preload "
			    "factorization failed");
		}
		VectorXd q = ldlt.solve(-(B_active.transpose() * in_contact));
		interference = VectorXd::Ones(num_points) + B * q;
		VectorXd in_contact_new =
		    (interference.array() > 0.0).cast<double>().matrix();
		if (in_contact_new == in_contact) {
			break;
		}
		in_contact = std::move(in_contact_new);
	}
	geometry.preload = parameters.PreloadForce * interference.cwiseMax(0.0);
}

} // namespace bricksim
