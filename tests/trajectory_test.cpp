#include <linkerbot/arm/trajectory.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace linkerbot::arm::planning;

namespace {
    void check(bool ok, const char *msg) {
        if (!ok)
            throw std::runtime_error(msg);
    }
}

int main() {
    const Profiles bounds{Joints{0.5, 2}, Joints{1, 4}, Joints{2, 2}};
    const auto csp = JointTrajectory::synchronized({0, 1}, {1, -1}, bounds, 0.01);
    check(csp.size() == 250, "unexpected acceleration, cruise or braking time");
    check(csp.point(csp.size() - 1) == Joints{1, -1}, "final point");
    std::vector<Joints> points;
    for (size_t i = 0; i < csp.size(); ++i) {
        auto sample = csp.point(i);
        check(std::abs(1 - 2 * sample[0] - sample[1]) < 1e-12, "axes are not synchronized");
        points.push_back(sample);
    }
    check(required_scale(peaks({0, 1}, points, 0.01), bounds) < 1 + 1e-9,
          "CSP samples exceed configured bounds");
    check(JointTrajectory::synchronized({0, 1}, {0, 1}, bounds, 0.01).size() == 0,
          "stationary CSP target");

    // A streaming client can keep a bounded window even for a very slow
    // trajectory. Reading the endpoint first must not advance a hidden cursor.
    const auto slow = JointTrajectory::synchronized(
        Joints(7, 0), Joints(7, 1), {Joints(7, 0.0001), Joints(7, 1), Joints(7, 1)}, 0.01);
    check(slow.size() == 1000001, "slow trajectory truncated");
    check(slow.point(slow.size() - 1) == Joints(7, 1), "slow trajectory endpoint");
    const auto mid = slow.size() / 2;
    const auto before = slow.point(mid - 1)[0];
    const auto after = slow.point(mid)[0];
    check(before < 0.5 && after > 0.5 && after - before <= 1e-6,
          "discontinuous window boundary");
    check(slow.point(0)[0] < before, "trajectory indexing must be independent");

    const auto p7 = JointTrajectory::independent({0, 0}, {1, 1}, {1, 10}, {2, 1}, 0.01);
    check(JointTrajectory::independent({0}, {0.5}, {1}, {0.5}, 0.01).size() == 200,
          "roundoff added a trailing sample");
    check(p7.size() == 200, "P7 slowest duration");
    const auto quarter = p7.point(49);
    check(std::abs(quarter[0] - 0.140625) < 1e-12 && std::abs(quarter[1] - 0.125) < 1e-12,
          "individual trapezoids");
    const auto reversal = peaks({0}, {{1}, {-2}}, 1);
    check(reversal == Profiles{Joints{3}, Joints{4}, Joints{4}}, "reversal must count both ramps");
    check(required_scale(reversal, {Joints{}, Joints{1}, Joints{4}}) == 2, "quadratic scaling");
    try {
        (void)JointTrajectory::synchronized({0, 0}, {0, NAN}, bounds, 0.01);
        throw std::runtime_error("nonfinite position accepted");
    } catch (const std::invalid_argument &) {}
}
