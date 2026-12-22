#pragma once

#include <linkerbot/arm/trajectory.hpp>

#include <array>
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

    // Immutable revolute chain. Construct once with the model's WORLD
    // Jacobian and TCP transform at zero. Any fixed tool offset belongs in
    // zero_tcp. The optional Pinocchio adapter is in kinematics_pinocchio.hpp.
    class Kinematics {
      public:
        Kinematics(std::vector<Twist> world_axes, const Transform &zero_tcp);
        [[nodiscard]] Transform forward(const Joints &angles) const;
        [[nodiscard]] std::vector<Twist> jacobian(const Joints &angles) const;
        // Bounded damped least squares. No partial solution is returned on failure.
        [[nodiscard]] std::optional<Joints> inverse(const Transform &target, const Joints &seed,
                                                    const JointBounds &bounds,
                                                    double tolerance = 1e-4) const;

      private:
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
        [[nodiscard]] std::optional<Pose> next();

      private:
        Pose from_, to_;
        double period_, duration_, time_ = 0;
        bool done_ = false;
        Trapezoid translation_, rotation_;
    };
} // namespace linkerbot::arm::planning
