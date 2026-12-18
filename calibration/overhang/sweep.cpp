// Static load test. Emit the sweep on stdout and the input geometry on stderr.
#include "load.hpp"

int main() {
	using namespace overhang;
	std::cout << std::setprecision(14)
	          << "profile,mass_g,arm_mm,stable,converged,normal_converged,certified,"
	             "utilization,relaxation,residual,unbalanced,peak_axial_N,peak_lateral_N,"
	             "vertical_error_N,moment_error_Nmm,axial0,axial1,axial2,axial3,axial4,axial5\n";
	for (const auto &p : profiles) {
		const OverhangSolver solver(p.name);
		std::cerr << solver.describe();
		auto run = [&](double mass_g) {
			constexpr double arm_mm = 20.0;
			const auto r = solver.solve(mass_g, arm_mm);
			std::cout << p.name << ',' << mass_g << ',' << arm_mm << ',' << r.stable
			          << ',' << r.converged << ',' << r.normal_converged << ',' << r.certified
			          << ',' << r.utilization << ',' << r.relaxation << ',' << r.residual
			          << ',' << r.unbalanced << ',' << r.peak_axial_n << ',' << r.peak_lateral_n
			          << ',' << r.vertical_error_n << ',' << r.moment_error_nmm;
			for (double pull : r.axial_n) std::cout << ',' << pull;
			std::cout << '\n';
		};
		for (int grams = 0; grams <= 105; ++grams) run(grams);
		// Integer milligrams avoid accumulating rounding errors between samples.
		for (int mg = 79500; mg <= 84500; ++mg) run(mg / 1000.);
	}
}
