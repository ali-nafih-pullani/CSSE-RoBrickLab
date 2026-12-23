// CPU replay only. The temporary header contains the original BrickSim contact decision.
#include <bits/stdc++.h>
#include <Eigen/Dense>
#include "checker.hpp"

int main() {
    using namespace bricksim;
    using Eigen::Quaterniond;
    using Eigen::Vector3d;
    // The incoming transforms describe the box centers. The native interface
    // corners are measured from those centers, using the nominal stud grid.
    const InterfaceSpec lower{1, InterfaceType::Stud, 4, 2,
                              {Quaterniond::Identity(), Vector3d(-.016, -.008, .0048)}};
    const InterfaceSpec upper{0, InterfaceType::Hole, 4, 2,
                              {Quaterniond::Identity(), Vector3d(-.016, -.008, -.0048)}};
    const Transformd base{Quaterniond::Identity(), Vector3d::Zero()};
    AssemblyChecker detector;
    double x,y,z,qw,qx,qy,qz,fx,fy,fz;
    std::cout << std::setprecision(12);
    while (std::cin >> x >> y >> z >> qw >> qx >> qy >> qz >> fx >> fy >> fz) {
        AssemblyDebugInfo debug{};
        auto result = detector.detect_assembly(lower, upper, base,
            {Quaterniond(qw,qx,qy,qz), Vector3d(x,y,z)}, Vector3d(fx,fy,fz), &debug);
        std::cout << result.has_value() << ' ' << debug.grid_pos_snapped.transpose() << ' '
                  << -debug.projected_force << ' ' << debug.position_error*1000 << ' '
                  << (debug.relative_distance + StudHeight)*1000 << ' ' << debug.yaw_error*180/std::numbers::pi
                  << ' ' << debug.tilt*180/std::numbers::pi << '\n';
    }
    return std::cin.eof() ? 0 : 1;
}
