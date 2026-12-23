// Compare the local vertical faces with a proposed extra face on each touching side.
// Static only. Both variants have a fixed 32x32 normal brick as their first member.
#include "side.hpp"

using namespace bricksim;

static void verdict(const BreakageSolver &solver, const VectorXd &b) {
    BreakageSolverState state{};
    auto ans = solver.solve(b, state);
    const auto &info = ans.info;
    if (!info.converged || !info.normal_force_converged || !info.relaxation_certified ||
        !(ans.unbalanced_load.norm() < 1e-8 && info.residual < 1e-6) ||
        !ans.relaxation.allFinite() || !ans.utilization.allFinite()) {
        std::cout << ",unknown,,";
        return;
    }
    double v = ans.relaxation.maxCoeff();
    std::cout << ',' << (v <= OverloadTolerance ? "hold" : "overload")
              << ',' << v << ',' << ans.utilization.maxCoeff();
}

int main() {
    int index, n, edges, sides;
    std::cout << std::setprecision(10);
    while (std::cin >> index >> n >> edges >> sides) {
        std::vector<Cell> parts(n);
        std::vector<double> mass;
        for (auto &p : parts) {
            for (auto &v : p) std::cin >> v;
            mass.push_back(brick_mass_in_kg(p[3], p[4], 3));
        }
        std::vector<Edge> grips(edges);
        for (auto &e : grips) std::cin >> e[0] >> e[1];
        ComponentSolver comp(parts, mass, grips, {}, 0., {});
        auto g = comp.readout().geometry();
        VectorXd b = VectorXd::Zero(6*n);
        for (int i=1; i<n; ++i) {
            const Vector3d arm = (g.centers_of_mass.row(i)-g.centers_of_mass.row(0)).transpose();
            Vector3d weight(0.,0.,mass[i]*9.8);
            b.segment<3>(6*i) = weight;
            b.head<3>() -= weight;
            b.segment<3>(3) -= arm.cross(weight)/g.rotation_scale;
        }
        std::cout << index;
        verdict(comp.readout(), b);
        for (int k=0; k<sides; ++k) {
            int i,j,axis;
            double x,y,half;
            std::cin >> i >> j >> axis >> x >> y >> half;
            Vector3d center(x*.008, y*.008, g.centers_of_mass(i,2));
            add_face(g, i, j, half*.008, center, axis);
        }
        if (!std::cin) return 1;
        verdict(BreakageSolver(g, contact_model()), b);
        std::cout << '\n';
    }
    return std::cin.eof() ? 0 : 1;
}
