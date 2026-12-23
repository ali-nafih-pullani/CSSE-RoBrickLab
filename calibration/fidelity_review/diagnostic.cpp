// Independent readout for two specific fixtures. See diagnostic.py for the temporary accessor.
#include "side.hpp"

using namespace bricksim;

static BreakageSolverResult check(const BreakageSolver &solver, const VectorXd &b,
                                  BreakageSolverState &state) {
    auto r = solver.solve(b, state);
    if (!r.info.converged || !r.info.normal_force_converged || !r.info.relaxation_certified ||
        r.unbalanced_load.norm() > 1e-8 || r.info.residual > 1e-6 || !state.q.allFinite())
        throw std::runtime_error("Unresolved diagnostic");
    return r;
}

// The base is the first 2x4. Each following brick advances 16 mm.
static void stair(int n) {
    std::vector<Cell> parts;
    std::vector<Edge> grips;
    double m = brick_mass_in_kg(4, 2, 3);
    for (int i = 0; i < n; ++i) {
        parts.push_back({2*i, 0, i, 4, 2});
        if (i) grips.push_back({i-1, i});
    }
    ComponentSolver component(parts, std::vector<double>(n, m), grips, {}, 0., {});
    const auto &solver = component.readout();
    double length = solver.geometry().rotation_scale;
    VectorXd b = VectorXd::Zero(6*n);
    for (int i = 1; i < n; ++i) {
        b[6*i+2] = m*9.8;
        b[2] -= m*9.8;
        b[4] += i*.016*m*9.8/length;
    }
    BreakageSolverState state{};
    auto ans = check(solver, b, state);
    // Merged solution displacements can include a failure mechanism under overload.
    // Report them only when the solution needs zero extra friction.
    double v = ans.relaxation.maxCoeff();
    if (v > 1e-10) throw std::runtime_error("Do not interpret overload as elastic sag");
    std::cout << n << ',' << -1000*state.q[6*(n-1)+2] << ','
              << state.q[6*(n-1)+4]/length*180/std::numbers::pi << ',' << v << '\n';
}

static void add_x_face(BreakageGeometry &g, int i, int j, double half_width) {
    Vector3d center = .5*(g.centers_of_mass.row(i)+g.centers_of_mass.row(j)).transpose();
    add_face(g, i, j, half_width, center, 0);
}

// Two adjacent 2x2 bricks on a fixed 2x4. A single optional vertical patch,
// normal +X from left to right. Local X runs along world Y, local Y along Z.
static void side(bool patch) {
    std::vector<Cell> parts{{0,0,0,4,2}, {0,0,1,2,2}, {2,0,1,2,2}};
    ComponentSolver component(parts, {.00216, .00115, .00115}, {{0,1},{0,2}}, {}, 0., {});
    BreakageGeometry g = component.readout().geometry();
    if (patch) add_x_face(g, 1, 2, .008);
    double weight = .00115*9.8;
    BreakageSolver solver(g, contact_model());
    for (double f : {-1., 0., 1., 5., 10., 15., 20., 25., 30.}) {
        // Equal and opposite lateral pushes at the upper centers. Gravity balances on the base.
        VectorXd b = VectorXd::Zero(18);
        b[2] = -2*weight;
        b[8] = b[14] = weight;
        b[6] = -f;
        b[12] = f;
        BreakageSolverState state{};
        auto ans = check(solver, b, state);
        double compressed = patch ? ans.face_forces.tail(4).sum() : 0.;
        double v = ans.relaxation.maxCoeff();
        std::cout << patch << ',' << f << ',' << compressed << ',' << ans.utilization.maxCoeff()
                  << ',' << v << ',' << (v <= OverloadTolerance ? "hold" : "overload") << '\n';
    }
}

// Adjacent 1x8 beams joined by a 1x2 across each seam. Layout from Luo et al., Fig. 7.
// Extend only the face list, using the same +X normal as in the two-block example.
static void beam(bool top, bool patch, bool measured) {
    for (int n=1; n<=12; ++n) {
        std::vector<Cell> parts{{0,0,0,3,1}};
        std::vector<Edge> grips{{0,1}};
        std::vector<double> masses{brick_mass_in_kg(3,1,3)};
        for (int i=0; i<n; ++i) {
            parts.push_back({8*i,0,1,8,1});
            masses.push_back(measured ? .00308 : brick_mass_in_kg(8,1,3));
        }
        for (int i=1; i<n; ++i) {
            parts.push_back({8*i-1,0,top ? 2 : 0,2,1});
            masses.push_back(measured ? .00078 : brick_mass_in_kg(2,1,3));
            for (int side : {i, i+1})
                grips.push_back(top ? Edge{side,n+i} : Edge{n+i,side});
        }
        ComponentSolver comp(parts, masses, grips, {}, 0., {});
        auto g = comp.readout().geometry();
        if (patch)
            for (int i=1; i<n; ++i) add_x_face(g, i, i+1, .004);
        VectorXd b = VectorXd::Zero(6*g.num_parts);
        for (int i=1; i<g.num_parts; ++i) {
            double weight = masses[i]*9.8;
            b[6*i+2] = weight;
            b[2] -= weight;
            b[4] += (g.centers_of_mass(i,0)-g.centers_of_mass(0,0))*weight/g.rotation_scale;
        }
        BreakageSolver solver(g, contact_model());
        BreakageSolverState state{};
        auto ans = check(solver, b, state);
        Eigen::Index worst;
        double v = ans.relaxation.maxCoeff(&worst);
        double total = patch ? ans.face_forces.tail(4*(n-1)).sum() : 0.;
        std::cout << (top ? "above" : "below") << ',' << (measured ? "Luo" : "BrickSim")
                  << ',' << patch << ',' << n << ',' << total << ',' << ans.utilization.maxCoeff()
                  << ',' << v << ',' << (v <= OverloadTolerance ? "hold" : "overload") << ',';
        if (v > OverloadTolerance) std::cout << grips[worst][0] << '-' << grips[worst][1];
        std::cout << '\n';
        if (v > OverloadTolerance) break;
    }
}

int main() {
    std::cout << std::setprecision(10);
    std::cout << "bricks,solver_sag_mm,solver_pitch_deg,max_relaxation\n";
    for (int n=2; n<=21; ++n) stair(n);
    std::cout << "\nside_patch,inward_N_per_brick,side_compression_N,max_utilization,max_relaxation,status\n";
    side(false);
    side(true);
    std::cout << "\njoiners,masses,side_patch,beams,total_side_N,max_utilization,max_relaxation,status,worst_pair\n";
    for (bool top : {false,true})
        for (bool measured : {false,true})
            for (bool patch : {false,true}) beam(top, patch, measured);
}
