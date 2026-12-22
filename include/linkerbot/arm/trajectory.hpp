#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace linkerbot::arm::planning {
    using Joints = std::vector<double>;
    // Velocity, acceleration and braking, in rad/s, rad/s² and rad/s².
    using Profiles = std::array<Joints, 3>;

    // Shared arrival time uses the same stable expression as point commands.
    [[nodiscard]] double trapezoidal_duration(double distance, double speed, double acceleration);

    class Trapezoid {
      public:
        Trapezoid(double distance, double speed, double acceleration);
        Trapezoid(double distance, double speed, double acceleration, double deceleration);
        [[nodiscard]] double duration() const noexcept { return duration_; }
        [[nodiscard]] double progress(double time) const;

      private:
        double distance_, acceleration_, deceleration_;
        double peak_ = 0, ramp_ = 0, cruise_ = 0, duration_ = 0;
    };

    // Lazy sampling keeps even a long move cancellable without allocating the whole path.
    class JointTrajectory {
      public:
        // CSP: all joints use the same scalar progress, including the braking phase.
        static JointTrajectory synchronized(Joints start, Joints goal, const Profiles &limits,
                                            double period);
        // P7: stretch the individual trapezoids to the slowest joint's duration.
        static JointTrajectory independent(Joints start, Joints goal, const Joints &speeds,
                                           const Joints &accelerations, double period);
        [[nodiscard]] size_t size() const noexcept { return steps_; }
        [[nodiscard]] double duration() const noexcept { return duration_; }
        // Zero based. The first point is after the start and the last is exactly goal.
        [[nodiscard]] Joints point(size_t index) const;

      private:
        JointTrajectory(Joints start, Joints goal, double period);
        Joints start_, goal_;
        double period_, duration_ = 0;
        size_t steps_ = 0;
        bool common_ = false;
        std::vector<Trapezoid> ramps_;
    };

    // Includes entering and leaving rest. At reversal both ramp limits apply.
    [[nodiscard]] Profiles peaks(const Joints &start, const std::vector<Joints> &points,
                                 double period);
    // An empty row means that dimension is unconstrained.
    [[nodiscard]] double required_scale(const Profiles &measured, const Profiles &limits);
} // namespace linkerbot::arm::planning
