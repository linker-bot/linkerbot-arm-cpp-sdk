#pragma once

#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/trajectory.hpp>
#include <linkerbot/transport/axis_cycle.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <memory>
#include <variant>

namespace linkerbot::arm {
    // A bounded joint ramp or already-solved Cartesian points. No Python
    // callbacks are retained: the cycle samples the same validated path that
    // a receipt consumer uses to publish the accepted joint position.
    class ArmPath {
      public:
        using Points = std::vector<planning::Joints>;
        using SharedPlan = std::shared_ptr<const planning::LinearPlan>;
        using Path = std::variant<planning::JointTrajectory, Points, SharedPlan>;
        using Axes = std::array<int, 7>;

        template <typename State>
        ArmPath(std::shared_ptr<State> state, Path path, Axes ids, A7LiteState::Limits limits)
            : path_(std::move(path)), ids_(ids) {
            const auto *plan = std::get_if<SharedPlan>(&path_);
            if (!state || (plan && !*plan) || !size())
                throw can::ValidationError("Missing arm trajectory or state");
            encode_ = [state = std::move(state), limits](const auto &angles) {
                return state->encode_positions(angles, limits);
            };
        }

        [[nodiscard]] size_t size() const {
            if (const auto *ramp = std::get_if<planning::JointTrajectory>(&path_))
                return ramp->size();
            return points().size();
        }
        [[nodiscard]] planning::Joints position(size_t i) const {
            if (const auto *ramp = std::get_if<planning::JointTrajectory>(&path_))
                return ramp->point(i);
            return points().at(i);
        }
        [[nodiscard]] transport::axis::Waypoint operator()(size_t i) const {
            if (!ready_.load(std::memory_order_acquire))
                throw can::ValidationError("Arm path requires preflight before dispatch");
            return encode(position(i));
        }
        static void submit(std::shared_ptr<const ArmPath> path, transport::axis::AxisCycle &cycle,
                           uint64_t key, double period, const transport::axis::Values &limits) {
            if (!path) throw can::ValidationError("Missing arm trajectory");
            cycle.stream_source(key, path->size(), [path](size_t i) { return (*path)(i); },
                                period, limits);
        }

        static bool submit_owned(const std::shared_ptr<const ArmPath> &path, planning::MotionClock &clock,
                                 const std::shared_ptr<transport::axis::AxisCycle> &cycle,
                                 uint64_t key, double period, const transport::axis::Values &limits) {
            return clock.submit_stream(cycle, key, [&] { submit(path, *cycle, key, period, limits); });
        }

      private:
        [[nodiscard]] const Points &points() const {
            if (const auto *plan = std::get_if<SharedPlan>(&path_))
                return (*plan)->points;
            return std::get<Points>(path_);
        }

        [[nodiscard]] transport::axis::Waypoint encode(planning::Joints row) const {
            A7LiteState::Angles angles{};
            if (row.size() != angles.size())
                throw can::ValidationError("Trajectory joint count mismatch");
            std::copy(row.begin(), row.end(), angles.begin());
            const auto frames = encode_(angles);
            transport::axis::Input input;
            input.reserve(frames.size());
            for (size_t j = 0; j < frames.size(); ++j) {
                if (int(frames[j].id & 255) != ids_[j])
                    throw can::ValidationError("Native arm batch does not match configured motor order");
                input.emplace_back(ids_[j], frames[j]);
            }
            return {std::move(input), std::move(row)};
        }
      public:
        // Monotone joint ramps only need their extrema checked. A Cartesian
        // path can reverse, so check every point before the first dispatch.
        bool preflight(const std::function<bool()> &cancelled = {}) {
            if (const auto *ramp = std::get_if<planning::JointTrajectory>(&path_)) {
                (void)encode(ramp->start());
                (void)encode(position(size() - 1));
            } else {
                for (size_t i = 0; i < size(); ++i) {
                    if ((i % 64 == 0) && cancelled && cancelled())
                        return false;
                    (void)encode(position(i));
                }
            }
            if (cancelled && cancelled())
                return false;
            ready_.store(true, std::memory_order_release);
            return true;
        }

      private:
        std::atomic<bool> ready_{false};
        Path path_;
        Axes ids_;
        std::function<A7LiteState::Frames(const A7LiteState::Angles &)> encode_;
    };
} // namespace linkerbot::arm
