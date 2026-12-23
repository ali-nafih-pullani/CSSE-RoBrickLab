#pragma once
#include "component_view.hpp"

namespace bricksim {
static void add_face(BreakageGeometry &g, int i, int j, double half_width,
                     const Vector3d& midpoint, int axis) {
    BreakageLink link{.part_i=i, .part_j=j};
    link.transform.setZero();
    Matrix3d r;
    // Rotate world to local coordinates. The face normal becomes local +Z.
    if (axis == 0) r << 0,1,0, 0,0,1, 1,0,0;
    else if (axis == 1) r << -1,0,0, 0,0,1, 0,1,0;
    else throw std::invalid_argument("Expected X or Y normal");
    for (auto [col, part, sign] : {std::tuple{0,i,-1.}, std::tuple{6,j,1.}}) {
        Vector3d arm = midpoint - g.centers_of_mass.row(part).transpose();
        link.transform.block<3,3>(0,col) = sign*r;
        link.transform.block<3,3>(0,col+3) =
            -sign*r*arm.asSkewSymmetric().toDenseMatrix()/g.rotation_scale;
        link.transform.block<3,3>(3,col+3) = sign*r;
    }
    g.links.push_back(link);
    int start = g.num_face_vertices();
    g.face_vertex_positions.conservativeResize(start+4, 2);
    g.face_vertex_positions.bottomRows(4) << -half_width,-.0048, half_width,-.0048, half_width,.0048, -half_width,.0048;
    g.face_vertex_offsets.push_back(start+4);
}
} // namespace bricksim
