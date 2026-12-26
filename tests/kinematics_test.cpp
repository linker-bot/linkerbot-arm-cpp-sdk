#include <linkerbot/arm/kinematics.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace linkerbot::arm::planning;

namespace {
    void near(double value, double expected, double tolerance = 1e-10) {
        if (std::abs(value - expected) > tolerance || !std::isfinite(value))
            throw std::runtime_error("kinematics mismatch");
    }
}

int main() {
    const std::array<double, 3> tool{.1, -.2, .3}, j2{.4, .5, .6};
    const auto [base, tcp] = calibration_frames(tool, j2);
    near(base.translation[0], .5);
    near(base.translation[1], -.4);
    near(base.translation[2], -.6);
    near(base.rotation[1], -1);
    near(tcp.rotation[1], 1);
    near(tcp.translation[1], -.2);
    validate_joint_bounds({{0., 0.}, {-INFINITY, INFINITY}}, 2);
    try {
        validate_joint_bounds({{0., std::numeric_limits<double>::quiet_NaN()}}, 1);
        throw std::runtime_error("NaN limit accepted");
    } catch (const std::invalid_argument &) {
    }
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
    const auto [distance, angle] = line_extent(from, to);
    near(distance, 0.1);
    near(angle, 4 * half_pi - 6.2);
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

    // At the exact stop a null-space avoidance gradient can prevent DLS
    // from reaching the requested accuracy. The bounded retry must not
    // loosen the tolerance or move a joint beyond its permitted range.
    const Kinematics wrist({Twist{0, 0, 0, 0, 0, 1}}, pose_transform({}));
    const JointBounds bounds{{0, 1}};
    CartesianLine same({}, {}, 1, 1, 1, 1, .01);
    for (auto invalid : {Joints{2}, Joints{std::numeric_limits<double>::quiet_NaN()}, Joints{1, 1}}) {
        for (int mode : {0, 1, 2}) {
            try {
                if (mode == 0)
                    (void)same.next_joints(wrist, invalid, bounds);
                else if (mode == 1)
                    (void)same.sample_joints(wrist, invalid, bounds);
                else
                    (void)plan_cartesian(wrist, bounds, invalid, {}, {}, {1, 1, 1, 1}, {}, .01);
                throw std::runtime_error("invalid stationary seed accepted");
            } catch (const std::invalid_argument &) {
            }
        }
    }
    if (same.sample_joints(wrist, {0}, bounds) != std::vector<Joints>{{0}})
        throw std::runtime_error("invalid seed consumed the stationary cursor");
    near(wrist.inverse(wrist.forward({1}), {0}, bounds, 1e-10).value()[0], 1);
    Joints seed{0};
    const Pose end{0, 0, 0, 0, 0, 1};
    CartesianLine path({}, end, 1, 1, 1, 1, .05);
    while (const auto point = path.next_joints(wrist, seed, bounds, 1e-10)) {
        if (point->second != seed || seed.empty())
            throw std::runtime_error("Cartesian seed not updated");
        near(seed[0], point->first[5]);
    }
    near(seed[0], 1);
    CartesianLine unreachable(end, {0, 0, 0, 0, 0, 1.1}, 1, 1, 1, 1, 1);
    const auto failed = unreachable.next_joints(wrist, seed, bounds).value();
    if (!failed.second.empty() || seed.size() != 1 || failed.first[5] != 1.1)
        throw std::runtime_error("partial Cartesian solution leaked");
    near(seed[0], 1);

    const CartesianLine batch({}, end, 1, 1, 1, 1, .05);
    int checks = 0;
    const auto interrupted = batch.sample_joints(wrist, {0}, bounds, 1e-10,
                                                 [&] { return ++checks == 2; });
    if (!interrupted.empty() || checks != 2)
        throw std::runtime_error("cancelled batch leaked waypoints");
    const auto complete = batch.sample_joints(wrist, {0}, bounds, 1e-10);
    if (complete.empty())
        throw std::runtime_error("cancelled batch consumed the cursor");
    near(complete.back()[0], 1);
    bool rejected = false;
    try {
        const CartesianLine impossible(end, {0, 0, 0, 0, 0, 1.1}, 1, 1, 1, 1, 1);
        (void)impossible.sample_joints(wrist, seed, bounds);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    if (!rejected)
        throw std::runtime_error("unreachable batch returned a target");
}
