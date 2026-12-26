#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace linkerbot::transport::axis { class AxisCycle; }

namespace linkerbot::arm::planning {
    using Joints = std::vector<double>;
    // Velocity, acceleration and braking, in rad/s, rad/s² and rad/s².
    using Profiles = std::array<Joints, 3>;

    // An estimated point deadline, or an explicitly completed stream. No
    // timer worker is needed; a reset wakes waiters to re-read the deadline.
    class MotionClock {
      public:
        void start(std::optional<double> duration_s = {});
        void finish();
        // Keep the reservation across cancellation until the worker unwinds.
        // A point may pass its original submission deadline to release().
        [[nodiscard]] bool reserve();
        [[nodiscard]] bool reserved() const;
        void handoff(double duration_s);
        void release();
        // The arm's native cycle owns the stream. Keep only a weak reference
        // so a stopped or closed connection does not stay alive for the clock.
        bool submit_stream(const std::shared_ptr<transport::axis::AxisCycle> &, uint64_t key,
                           const std::function<void()> &admit);
        void track_stream(const std::shared_ptr<transport::axis::AxisCycle> &, uint64_t key);
        void clear_stream(uint64_t key);
        void request_cancel();
        [[nodiscard]] bool cancelled() const noexcept { return cancelled_.load(); }
        [[nodiscard]] bool done() const;
        [[nodiscard]] bool wait_done(std::optional<double> timeout_s = {}) const;
        // Cancellation can mark motion done before its owner has restored
        // controller settings. Close and disable must wait for that owner.
        [[nodiscard]] bool wait_released(double timeout_s) const;
        // The owner waits on its existing cancellation condition. An earlier
        // receipt may only wake it; completion is checked on the actual ticket.
        void notify_delivery();
        [[nodiscard]] bool wait_cancelled(double timeout_s, bool wake_on_delivery = false);

      private:
        using Clock = std::chrono::steady_clock;
        mutable std::mutex mutex_;
        mutable std::condition_variable changed_;
        Clock::time_point end_ = Clock::time_point::min();
        std::optional<Clock::time_point> point_;
        bool reserved_ = false;
        bool releasing_ = false;
        bool delivery_ = false;
        std::optional<std::pair<std::weak_ptr<transport::axis::AxisCycle>, uint64_t>> stream_;
        std::atomic<bool> cancelled_{false};
    };

    // Shared arrival time uses the same stable expression as point commands.
    [[nodiscard]] double trapezoidal_duration(double distance, double speed, double acceleration);
    [[nodiscard]] double joint_duration(const Joints &start, const Joints &goal,
                                        const Joints &speeds, const Joints &accelerations);

    // Host profiles must be positive. Controller settings being restored
    // may instead have an explicit inclusive lower bound, including zero.
    [[nodiscard]] bool valid_profile(const Joints &values, const Joints &maxima,
                                     std::optional<double> minimum = {});

    // P7 external target admission. Commit the returned state only after
    // successful submission, preserving the previous sample on rejection.
    [[nodiscard]] std::pair<Joints, Joints> limit_stream_target(
        const Joints &previous, const Joints &velocity, const Joints &target,
        const Joints &speeds, const Joints &accelerations, double elapsed);

    class Trapezoid {
      public:
        Trapezoid(double distance, double speed, double acceleration);
        Trapezoid(double distance, double speed, double acceleration, double deceleration);
        [[nodiscard]] double duration() const noexcept { return duration_; }
        [[nodiscard]] std::array<double, 4> parameters() const noexcept {
            return {ramp_, peak_, cruise_, duration_};
        }
        // Evaluate a previously supplied symmetric profile, including custom
        // durations supplied by an application.
        [[nodiscard]] static double symmetric_progress(double time, double ramp, double peak,
                                                       double cruise, double acceleration,
                                                       double distance);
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
        [[nodiscard]] const Joints &start() const noexcept { return start_; }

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

    struct LineRates {
        double velocity, acceleration, angular_velocity, angular_acceleration;
        [[nodiscard]] constexpr std::array<double, 4> components() const {
            return {velocity, angular_velocity, acceleration, angular_acceleration};
        }
    };
    inline constexpr LineRates move_l_defaults{.05, .1, .3, .1};
    inline constexpr LineRates move_l_maxima{.4, 1., 3., 1.};
    // Only the SDK's MoveL command has these caps. Generic planners may
    // legitimately use different rates for an application-supplied chain.
    [[nodiscard]] std::optional<size_t> invalid_move_l_rate(const LineRates &requested);
    [[nodiscard]] Profiles constrain_profiles(Profiles host, const Profiles &drive);
    [[nodiscard]] bool csp_start_matches(const Joints &actual, const Joints &expected);
    struct LinearPlan {
        std::vector<Joints> points;
        Profiles measured;
        double scale, duration, velocity, angular_velocity;
    };

    // Complete the entire IK path before a caller is allowed to change any
    // motor parameter. No solution is published when the caller cancels.
    using SampleLine = std::function<std::vector<Joints>(const LineRates &, double tolerance)>;
    [[nodiscard]] std::optional<LinearPlan> plan_linear(
        const Joints &start, double distance, double angle, const LineRates &requested,
        const Profiles &limits, double period, const SampleLine &sample,
        const std::function<bool()> &cancelled = {});

    // Explicit operations on controller settings. Mark each row *before* its
    // first write: a multi-axis operation may throw after a partial update.
    struct ProfileChange {
        bool velocity = false, acceleration = false;
        void apply(const std::function<void()> &set_velocity,
                   const std::function<void()> &set_acceleration,
                   const std::function<bool()> &cancelled);
        void restore(const std::function<void()> &set_velocity,
                     const std::function<void()> &set_acceleration,
                     const std::function<void()> &set_braking = {}) const;
    };
} // namespace linkerbot::arm::planning
