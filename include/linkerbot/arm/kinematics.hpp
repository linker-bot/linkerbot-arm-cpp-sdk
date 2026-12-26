#pragma once

#include <linkerbot/arm/trajectory.hpp>

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <utility>

namespace linkerbot::arm::planning {
    // XYZ in metres, then RX, RY, RZ in radians. R = Rx * Ry * Rz.
    using Pose = std::array<double, 6>;
    using JointBounds = std::vector<std::pair<double, double>>;
    using Twist = std::array<double, 6>; // World spatial Jacobian column [v; omega].

    struct Transform {
        std::array<double, 3> translation;
        std::array<double, 9> rotation; // Row major
    };

    Transform pose_transform(const Pose &pose);
    Pose transform_pose(const Transform &transform);
    // Left-multiply the root and right-multiply the last link, respectively.
    // Supplying the zero-pose J2 origin selects Maestro's coordinate frame.
    [[nodiscard]] std::pair<Transform, Transform> calibration_frames(
        const std::array<double, 3> &tcp_offset,
        const std::optional<std::array<double, 3>> &maestro_origin = {});
    void validate_joint_bounds(const JointBounds &bounds, size_t joint_count);
    [[nodiscard]] bool poses_close(const Pose &a, const Pose &b,
                                   double position_tolerance = 1e-3, double rotation_tolerance = 1e-2);
    // Cartesian distance in metres and shortest rotation angle in radians.
    [[nodiscard]] std::pair<double, double> line_extent(const Pose &from, const Pose &to);

    // Immutable revolute chain. Construct once with the model's WORLD
    // Jacobian and TCP transform at zero. Any fixed tool offset belongs in
    // zero_tcp. The optional Pinocchio adapter is in kinematics_pinocchio.hpp.
    class Kinematics {
      public:
        Kinematics(std::vector<Twist> world_axes, const Transform &zero_tcp);
        [[nodiscard]] Transform forward(const Joints &angles) const;
        [[nodiscard]] std::vector<Twist> jacobian(const Joints &angles) const;
        // Bounded DLS with a projected trust-region retry for difficult targets.
        // No intermediate joint vector is returned on failure.
        [[nodiscard]] std::optional<Joints> inverse(const Transform &target, const Joints &seed,
                                                    const JointBounds &bounds,
                                                    double tolerance = 1e-4) const;

      private:
        friend class CartesianLine;
        void validate_seed(const Joints &seed, const JointBounds &bounds, double tolerance,
                           bool require_in_bounds) const;
        struct Chain;
        std::shared_ptr<const Chain> chain_;
    };

    // Shortest-arc orientation and Cartesian translation follow independent
    // trapezoids. Iterating lazily lets a caller cancel before the next IK solve.
    class CartesianLine {
      public:
        CartesianLine(Pose from, Pose to, double speed, double acceleration,
                      double angular_speed, double angular_acceleration, double period);
        [[nodiscard]] double duration() const noexcept { return duration_; }
        // Custom profiles can supply independent normalized progress while
        // using the same translation and shortest-arc orientation as next().
        [[nodiscard]] Pose interpolate(double translation, double rotation) const;
        [[nodiscard]] std::optional<Pose> next();
        // A missing point ends the line. An empty joint vector reports an
        // unsolved pose without replacing the last successful seed.
        [[nodiscard]] std::optional<std::pair<Pose, Joints>> next_joints(
            const Kinematics &chain, Joints &seed, const JointBounds &bounds,
            double tolerance = 1e-4);
        // Solve from a private copy of the current cursor. Cancellation
        // discards the entire path; an unreachable sample fails the plan.
        using Fallback = std::function<Joints(const Pose &, const Joints &, double)>;
        [[nodiscard]] std::vector<Joints> sample_joints(
            const Kinematics &chain, Joints seed, const JointBounds &bounds,
            double tolerance = 1e-4, const std::function<bool()> &cancelled = {},
            const Fallback &fallback = {}) const;

      private:
        Pose from_, to_;
        double period_, duration_, time_ = 0;
        bool done_ = false;
        Trapezoid translation_, rotation_;
    };

    std::optional<LinearPlan> plan_cartesian(
        const Kinematics &chain, const JointBounds &bounds, const Joints &start,
        const Pose &from, const Pose &to, const LineRates &rates, const Profiles &limits,
        double period, const std::function<bool()> &cancelled = {},
        const CartesianLine::Fallback &fallback = {});
} // namespace linkerbot::arm::planning
