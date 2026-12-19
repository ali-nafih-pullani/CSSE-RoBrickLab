// Coupled loads for a connected set of parallel bricks. SI units throughout.
#pragma once

#include "contacts.hpp"

namespace bricksim {
using Cell = std::array<int, 5>; // first column, row, level, length, width
using Edge = std::array<int, 2>; // lower and upper local part indices
using Wrench = std::array<double, 6>;

struct ComponentResult {
    bool converged, normal_converged, certified;
    double residual, projection, force_error, torque_error;
    std::vector<double> relaxation, utilization;
    std::vector<Wrench> reactions; // on upper part, about overlap centre
};

// Each engaged interface has both clutch points and a supporting face.
// Additional touching surfaces in the same component can only push.
class ComponentSolver {
    std::vector<Vector3d> origins_;
    std::vector<ClutchPoint> points_;
    BreakageSolver solver_;

    BreakageGeometry build(const std::vector<Cell>& parts, const std::vector<double>& mass,
                           const std::vector<Edge>& grips, const std::vector<Edge>& faces,
                           double inset, const BreakageParameters& parameters) {
        const int n = int(parts.size());
        if (n < 2 || parts.size() != mass.size() || grips.empty() ||
            !(inset >= 0 && inset < BrickUnitLength / 2))
            throw std::invalid_argument("Invalid component dimensions");
        BreakageGeometry g{};
        g.num_parts = n;
        g.num_clutches = int(grips.size());
        g.centers_of_mass.resize(n, 3);
        constexpr double pitch = BrickUnitLength, height = 3 * PlateUnitHeight;
        for (int i = 0; i < n; ++i) {
            const auto [x,y,z,l,w] = parts[i];
            if (l <= 0 || w <= 0 || !std::isfinite(mass[i]) || mass[i] <= 0 ||
                std::any_of(parts[i].begin(), parts[i].end(), [](int v){return v < -100000 || v > 100000;}))
                throw std::invalid_argument("Invalid grid cell or mass");
            g.centers_of_mass.row(i) << (x+l*.5)*pitch, (y+w*.5)*pitch, (z+.5)*height;
            for (int j = 0; j < i; ++j) {
                const auto [a,b,c,u,v] = parts[j];
                if (c == z && a < x+l && x < a+u && b < y+w && y < b+v)
                    throw std::invalid_argument("Two bricks occupy the same space");
            }
        }
        const Map<const VectorXd> m(mass.data(), n);
        Vector3d com = g.centers_of_mass.transpose()*m / m.sum();
        const double variance = (g.centers_of_mass.rowwise() - com.transpose())
                                  .rowwise().squaredNorm().dot(m) / m.sum();
        if (!std::isfinite(variance)) throw std::invalid_argument("Invalid mass scale");
        g.rotation_scale = std::max(MinRotationScale, std::sqrt(variance));
        g.clutch_point_offsets = {0};
        g.face_vertex_offsets = {0};
        std::vector<Edge> patches = grips;
        patches.insert(patches.end(), faces.begin(), faces.end());
        g.links.resize(grips.size() + patches.size());
        g.face_vertex_positions.resize(4 * patches.size(), 2);
        std::vector<int> groups(n);
        std::iota(groups.begin(), groups.end(), 0);
        std::set<Edge> seen;
        std::vector<ConnectionContactPoint> local;
        for (int k = 0; k < int(patches.size()); ++k) {
            const auto [i,j] = patches[k];
            if (i < 0 || j < 0 || i >= n || j >= n || !seen.insert(patches[k]).second)
                throw std::invalid_argument("Bad or duplicate interface");
            const auto [x,y,z,l,w] = parts[i];
            const auto [a,b,c,u,v] = parts[j];
            InterfaceSpec stud{l,w}, hole{u,v};
            ConnectionSegment segment{{a-x,b-y}, 0};
            auto overlap = segment.compute_overlap(stud, hole);
            if (!overlap.is_valid() || z + 1 != c)
                throw std::invalid_argument("Expected adjacent levels with shared studs");
            Vector3d origin{pitch*(x+overlap.ov_mid.x()), pitch*(y+overlap.ov_mid.y()), height*c};
            origins_.push_back(origin);
            BreakageLink link{.part_i=i, .part_j=j};
            link.transform.setZero();
            for (auto [col, index, sign] : {std::tuple{0,i,-1.}, std::tuple{6,j,1.}}) {
                Vector3d r = origin - g.centers_of_mass.row(index).transpose();
                link.transform.block<3,3>(0,col) = sign * Matrix3d::Identity();
                link.transform.block<3,3>(0,col+3) =
                    -sign * r.asSkewSymmetric().toDenseMatrix() / g.rotation_scale;
                link.transform.block<3,3>(3,col+3) = sign * Matrix3d::Identity();
            }
            g.links[g.num_clutches+k] = link;
            double hx = pitch*.5*overlap.overlap.x()-inset;
            double hy = pitch*.5*overlap.overlap.y()-inset;
            g.face_vertex_positions.middleRows(4*k,4) << -hx,-hy, hx,-hy, hx,hy, -hx,hy;
            g.face_vertex_offsets.push_back(4*(k+1));
            if (k >= g.num_clutches) continue;
            const int from = groups[j], to = groups[i];
            std::replace(groups.begin(), groups.end(), from, to);
            g.links[k] = link;
            for (const auto& pt : segment.contact_points(stud, hole, overlap)) {
                local.push_back(pt);
                points_.push_back({i,j, origin+Vector3d{pt.p_local.x(),pt.p_local.y(),0},
                                   Vector3d{pt.n_local.x(),pt.n_local.y(),0}});
            }
            g.clutch_point_offsets.push_back(int(local.size()));
        }
        if (std::any_of(groups.begin(), groups.end(), [&](int i){return i != groups.front();}))
            throw std::invalid_argument("Disconnected clutch graph");
        g.point_positions.resize(local.size(),2);
        g.point_normals.resize(local.size(),2);
        for (int p = 0; p < int(local.size()); ++p) {
            g.point_positions.row(p) = local[p].p_local;
            g.point_normals.row(p) = local[p].n_local;
        }
        balance_preload(g, points_, parameters);
        return g;
    }

  public:
    ComponentSolver(const std::vector<Cell>& parts, const std::vector<double>& mass,
                    const std::vector<Edge>& grips, const std::vector<Edge>& faces,
                    double inset, const BreakageParameters& parameters)
        : solver_(build(parts, mass, grips, faces, inset, parameters), contact_model(parameters)) {}

    int point_count() const { return solver_.geometry().num_clutch_points(); }

    ComponentResult solve(const std::vector<Wrench>& demand) const {
        const auto& g = solver_.geometry();
        if (int(demand.size()) != g.num_parts)
            throw std::invalid_argument("Expected one internal wrench per brick");
        VectorXd b(6*g.num_parts);
        for (int i = 0; i < g.num_parts; ++i)
            b.segment<6>(6*i) = Map<const Vector6d>(demand[i].data());
        VectorXd error = -b;
        for (int i = 0; i < g.num_parts; ++i) b.segment<3>(6*i+3) /= g.rotation_scale;
        if (!b.allFinite()) throw std::invalid_argument("Nonfinite wrench");
        BreakageSolverState state{};
        const auto r = solver_.solve(b,state);
        const auto& info = r.info;
        ComponentResult out{};
        out.converged = info.converged;
        out.normal_converged = info.normal_force_converged;
        out.certified = info.relaxation_certified;
        out.residual = info.residual;
        out.projection = r.unbalanced_load.norm();
        if (!r.point_forces.allFinite() || !r.face_forces.allFinite() ||
            !r.relaxation.allFinite() || !r.utilization.allFinite())
            throw std::runtime_error("Nonfinite contact solution");
        out.relaxation.assign(r.relaxation.data(), r.relaxation.data()+g.num_clutches);
        out.utilization.assign(r.utilization.data(), r.utilization.data()+g.num_clutches);
        out.reactions.resize(g.num_face_links());
        for (int k = 0; k < g.num_face_links(); ++k) {
            const auto& link = g.links[g.num_clutches+k];
            Map<Vector6d> wrench(out.reactions[k].data());
            wrench.setZero();
            auto add = [&](const Vector3d& point, const Vector3d& lower_force) {
                wrench.head<3>() -= lower_force;
                wrench.tail<3>() -= (point - origins_[k]).cross(lower_force);
                for (auto [i,sign] : {std::pair{link.part_i,1.}, std::pair{link.part_j,-1.}}) {
                    error.segment<3>(6*i) += sign * lower_force;
                    Vector3d arm = point - g.centers_of_mass.row(i).transpose();
                    error.segment<3>(6*i+3) += sign * arm.cross(lower_force);
                }
            };
            if (k < g.num_clutches) {
                for (int p=g.clutch_point_offsets[k]; p<g.clutch_point_offsets[k+1]; ++p) {
                    const auto& pt = points_[p];
                    const auto& f = r.point_forces;
                    add(pt.x_f, f(3*p)*Vector3d::UnitZ() + (f(3*p+1)+g.preload(p))*pt.n_f
                                  + f(3*p+2)*Vector3d::UnitZ().cross(pt.n_f));
                }
            }
            for (int p=4*k; p<4*k+4; ++p) {
                auto v = g.face_vertex_positions.row(p);
                add(origins_[k]+Vector3d{v.x(),v.y(),0}, -r.face_forces(p)*Vector3d::UnitZ());
            }
            if (!wrench.allFinite()) throw std::runtime_error("Invalid reaction");
        }
        for (int i=0; i<g.num_parts; ++i) {
            out.force_error = std::max(out.force_error,error.segment<3>(6*i).norm());
            out.torque_error = std::max(out.torque_error,error.segment<3>(6*i+3).norm());
        }
        return out;
    }
};
} // namespace bricksim
