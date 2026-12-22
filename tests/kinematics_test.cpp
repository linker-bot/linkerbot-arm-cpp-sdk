#include <linkerbot/arm/kinematics.hpp>

#include <cmath>
#include <stdexcept>

using namespace linkerbot::arm::planning;

namespace {
    void near(double value, double expected, double tolerance = 1e-10) {
        if (std::abs(value - expected) > tolerance || !std::isfinite(value))
            throw std::runtime_error("kinematics mismatch");
    }
}

int main() {
    // Two revolute Z joints a metre apart, with a one metre tool.
    const Kinematics chain({Twist{0, 0, 0, 0, 0, 1}, Twist{0, -1, 0, 0, 0, 1}},
                           pose_transform({2, 0, 0, 0, 0, 0}));
    const double half_pi = std::acos(0.);
    const auto target = chain.forward({half_pi, -half_pi});
    near(target.translation[0], 1);
    near(target.translation[1], 1);
    near(target.rotation[0], 1);
    const auto jac = chain.jacobian({half_pi, -half_pi});
    near(jac[0][0], -1);
    near(jac[0][1], 1);
    near(jac[1][0], 0);
    near(jac[1][1], 1);
    const auto solution = chain.inverse(target, {1.4, -1.4}, {{-3, 3}, {-3, 3}}, 1e-9).value();
    near(solution[0], half_pi, 1e-8);
    near(solution[1], -half_pi, 1e-8);
    if (chain.inverse(target, {0, 0}, {{0, 0}, {0, 0}}))
        throw std::runtime_error("out-of-bounds IK accepted");

    const Pose from{0, 0, 0, 0, 0, 3.1}, to{0.1, 0, 0, 0, 0, -3.1};
    CartesianLine line(from, to, 0.2, 1, 0.2, 1, 0.01);
    near(line.duration(), 0.7);
    Pose last = from;
    while (auto point = line.next()) {
        if ((*point)[0] < last[0] || std::abs((*point)[5]) < 3.09)
            throw std::runtime_error("Cartesian direction or rotation branch");
        last = *point;
    }
    if (last != to)
        throw std::runtime_error("missing exact Cartesian endpoint");
    CartesianLine stationary(from, from, 1, 1, 1, 1, 0.01);
    if (stationary.duration() != 0 || stationary.next().value() != from || stationary.next())
        throw std::runtime_error("stationary path");
}
