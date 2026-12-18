#pragma once

#include "../bricksim/contacts.hpp"

namespace overhang {

using namespace bricksim;

// Three stud columns along the long axis. All input lengths are in metres.
constexpr int offset = 3;
constexpr double dx = offset * BrickUnitLength;
constexpr double height = 3 * PlateUnitHeight;

struct Profile {
	const char *name;
	double mass, gravity, half_length, half_width;
};

constexpr Profile profiles[] = {
    {"RoBrickLab", 0.00232, 9.81, 0.0159, 0.0079},
    {"BrickSim", brick_mass_in_kg(4, 2, 3), 9.8, 0.016, 0.008},
};

// The lower brick is part 0. Its centre in the table plane is the origin.
inline BreakageGeometry build(const Profile &profile, const BreakageParameters &parameters) {
	BreakageGeometry geometry;
	geometry.num_parts = 2;
	geometry.num_clutches = 1;
	geometry.centers_of_mass.resize(2, 3);
	geometry.centers_of_mass << 0, 0, height / 2, dx, 0, 1.5 * height;

	// Use BrickSim's mass-weighted length scale for rotations.
	const VectorXd masses = VectorXd::Constant(2, profile.mass);
	const double total_mass = masses.sum();
	const Vector3d weighted_sum = geometry.centers_of_mass.transpose() * masses;
	const double sum_sq = geometry.centers_of_mass.rowwise().squaredNorm().dot(masses);
	const double scale_sq = (sum_sq - weighted_sum.squaredNorm() / total_mass) / total_mass;
	geometry.rotation_scale = std::max(MinRotationScale, std::sqrt(std::max(0., scale_sq)));
	const double inv_rotation_scale = 1.0 / geometry.rotation_scale;

	// Map from the micro-displacements [q_i; q_j] of parts i and j to the
	// micro-displacement of j relative to i at the origin o of the link
	// frame T_CC_link, in link coordinates. A part p moves the point o by
	// d_p + theta_p x (o - c_p) = d_p - [o - c_p]x q_rot,p / s.
	auto make_link = [&](int index_i, int index_j,
	                     const Transformd &T_CC_link) -> BreakageLink {
		const auto &[q_CC_link, t_CC_link] = T_CC_link;
		Matrix3d R_T = q_CC_link.toRotationMatrix().transpose();
		BreakageLink link{.part_i = index_i, .part_j = index_j};
		link.transform.setZero();
		for (auto [col, index_p, sign] :
		     {std::tuple{0, index_i, -1.0}, std::tuple{6, index_j, 1.0}}) {
			Vector3d lever = t_CC_link - geometry.centers_of_mass.row(index_p).transpose();
			link.transform.block<3, 3>(0, col) = sign * R_T;
			link.transform.block<3, 3>(0, col + 3) =
			    -sign * inv_rotation_scale * R_T *
			    lever.asSkewSymmetric().toDenseMatrix();
			link.transform.block<3, 3>(3, col + 3) = sign * R_T;
		}
		return link;
	};

	// The clutch and the rectangular supporting face share a local origin.
	const Transformd centre{Quaterniond::Identity(), Vector3d{dx / 2, 0, height}};
	const auto link = make_link(0, 1, centre);
	geometry.links = {link, link};
	const double x = profile.half_length - dx / 2;
	const double y = profile.half_width;
	geometry.face_vertex_positions.resize(4, 2);
	geometry.face_vertex_positions << -x, -y, x, -y, x, y, -x, y;
	geometry.face_vertex_offsets = {0, 4};

	const InterfaceSpec brick{4, 2};
	const ConnectionSegment connection{{offset, 0}, 0};
	const auto overlap = connection.compute_overlap(brick, brick);
	const auto points = connection.contact_points(brick, brick, overlap);
	if (overlap.overlap != Eigen::Vector2i(1, 2) || points.size() != 6) {
		throw std::runtime_error("Expected one column, two studs and six contacts");
	}

	geometry.clutch_point_offsets = {0, int(points.size())};
	geometry.point_positions.resize(points.size(), 2);
	geometry.point_normals.resize(points.size(), 2);
	std::vector<ClutchPoint> clutch;
	for (size_t i = 0; i < points.size(); ++i) {
		const auto &[position, normal] = points[i];
		geometry.point_positions.row(i) = position;
		geometry.point_normals.row(i) = normal;
		clutch.push_back({0, 1, centre.second + Vector3d{position.x(), position.y(), 0},
		                  Vector3d{normal.x(), normal.y(), 0}});
	}
	balance_preload(geometry, clutch, parameters);
	return geometry;
}

} // namespace overhang
