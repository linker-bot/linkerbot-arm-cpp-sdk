#include <linkerbot/arm/trajectory.hpp>
#include <linkerbot/transport/axis_cycle.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace linkerbot::arm::planning {
    namespace {
        using Clock = std::chrono::steady_clock;
        Clock::time_point deadline(std::optional<double> seconds) {
            if (!seconds) return Clock::time_point::max();
            if (!std::isfinite(*seconds) || *seconds < 0)
                throw std::invalid_argument("Duration must be finite and non-negative");
            const auto now = Clock::now();
            if (*seconds >= std::chrono::duration<double>(Clock::time_point::max() - now).count())
                return Clock::time_point::max();
            return now + std::chrono::ceil<Clock::duration>(std::chrono::duration<double>(*seconds));
        }

        void positive(double x) {
            if (!(x > 0) || !std::isfinite(x))
                throw std::invalid_argument("Trajectory rates and intervals must be finite and positive");
        }

        void check(const Joints &values, size_t n) {
            if (!n || values.size() != n)
                throw std::invalid_argument("Trajectory joint count mismatch");
            for (double value : values)
                if (!std::isfinite(value))
                    throw std::invalid_argument("Trajectory values must be finite");
        }

        size_t steps(double duration, double period) {
            const double count = std::ceil(duration / period);
            if (!std::isfinite(count) || count >= static_cast<double>(std::numeric_limits<size_t>::max()))
                throw std::invalid_argument("Trajectory step count is not representable");
            return std::max<size_t>(1, static_cast<size_t>(count));
        }
    } // namespace

    void MotionClock::start(std::optional<double> duration_s) {
        std::lock_guard lock(mutex_);
        if (reserved_) throw std::logic_error("A host trajectory is still active");
        end_ = deadline(duration_s);
        cancelled_.store(false);
        changed_.notify_all();
    }

    void MotionClock::finish() {
        std::lock_guard lock(mutex_);
        point_.reset();
        end_ = Clock::time_point::min();
        changed_.notify_all();
    }

    bool MotionClock::reserve() {
        std::lock_guard lock(mutex_);
        if (reserved_ || Clock::now() < end_) return false;
        reserved_ = true;
        end_ = Clock::time_point::max();
        cancelled_.store(false);
        return true;
    }

    bool MotionClock::reserved() const {
        std::lock_guard lock(mutex_);
        return reserved_;
    }

    void MotionClock::handoff(double duration_s) {
        std::lock_guard lock(mutex_);
        if (!reserved_) throw std::logic_error("No motion reserved for point submission");
        if (!cancelled() && !releasing_) point_ = deadline(duration_s);
    }

    void MotionClock::release() {
        decltype(stream_) abandoned;
        {
            std::lock_guard lock(mutex_);
            if (!reserved_ || releasing_) return;
            releasing_ = true;
            abandoned.swap(stream_);
        }
        // An adapter may fail before it receives its own admission result.
        // The reservation stays in place until incomplete admission is revoked.
        auto finish_release = [&] {
            std::lock_guard lock(mutex_);
            releasing_ = false;
            reserved_ = false;
            end_ = cancelled() ? Clock::time_point::min() : point_.value_or(Clock::time_point::min());
            point_.reset();
            changed_.notify_all();
        };
        try {
            if (abandoned)
                if (auto cycle = abandoned->first.lock())
                    cycle->cancel_stream(abandoned->second);
        } catch (...) {
            finish_release();
            throw;
        }
        finish_release();
    }

    bool MotionClock::submit_stream(const std::shared_ptr<transport::axis::AxisCycle> &cycle, uint64_t key,
                                    const std::function<void()> &admit) {
        if (!cycle) throw std::invalid_argument("Missing arm stream cycle");
        std::lock_guard lock(mutex_);
        if (!reserved_) throw std::logic_error("No motion reserved for stream submission");
        if (cancelled() || releasing_) return false;
        // Neither stop nor a stalled language adapter can observe an admitted
        // path without its cancellation key. Admission only enqueues work.
        admit();
        stream_.emplace(cycle, key);
        return true;
    }

    void MotionClock::track_stream(const std::shared_ptr<transport::axis::AxisCycle> &cycle, uint64_t key) {
        if (!cycle) throw std::invalid_argument("Missing arm stream cycle");
        {
            std::lock_guard lock(mutex_);
            if (!reserved_) throw std::logic_error("No motion reserved for stream submission");
            if (!cancelled() && !releasing_) {
                stream_.emplace(cycle, key);
                return;
            }
        }
        // The stop can arrive just as the owner submits the stream.
        cycle->cancel_stream(key);
    }

    void MotionClock::clear_stream(uint64_t key) {
        std::lock_guard lock(mutex_);
        if (stream_ && stream_->second == key)
            stream_.reset();
    }

    void MotionClock::request_cancel() {
        decltype(stream_) stream;
        {
            std::lock_guard lock(mutex_);
            cancelled_.store(true);
            stream.swap(stream_);
            changed_.notify_all();
        }
        if (stream) {
            if (auto cycle = stream->first.lock())
                cycle->cancel_stream(stream->second);
        }
    }

    bool MotionClock::done() const {
        std::lock_guard lock(mutex_);
        return Clock::now() >= end_;
    }

    bool MotionClock::wait_done(std::optional<double> timeout_s) const {
        const auto until = deadline(timeout_s);
        std::unique_lock lock(mutex_);
        for (;;) {
            const auto now = Clock::now();
            if (now >= end_) return true;
            if (now >= until) return false;
            const auto next = std::min(end_, until);
            if (next == Clock::time_point::max())
                changed_.wait(lock);
            else
                changed_.wait_until(lock, next);
        }
    }

    bool MotionClock::wait_released(double timeout_s) const {
        const auto until = deadline(timeout_s);
        std::unique_lock lock(mutex_);
        return changed_.wait_until(lock, until, [&] { return !reserved_; });
    }

    void MotionClock::notify_delivery() {
        std::lock_guard lock(mutex_);
        delivery_ = true;
        changed_.notify_all();
    }

    bool MotionClock::wait_cancelled(double timeout_s, bool wake_on_delivery) {
        const auto until = deadline(timeout_s);
        std::unique_lock lock(mutex_);
        changed_.wait_until(lock, until, [&] { return cancelled() || (wake_on_delivery && delivery_); });
        if (wake_on_delivery) delivery_ = false;
        return cancelled();
    }

    bool valid_profile(const Joints &values, const Joints &maxima, std::optional<double> minimum) {
        if (values.size() != maxima.size() || values.empty()) return false;
        for (size_t i = 0; i < values.size(); ++i) {
            const double value = values[i];
            if (!std::isfinite(value) || !(value <= maxima[i]) ||
                !(minimum ? value >= *minimum : value > 0))
                return false;
        }
        return true;
    }

    std::optional<size_t> invalid_move_l_rate(const LineRates &requested) {
        const auto values = requested.components();
        constexpr auto maxima = move_l_maxima.components();
        for (size_t i = 0; i < values.size(); ++i)
            if (!(0 < values[i] && values[i] <= maxima[i])) return i;
        return {};
    }

    Profiles constrain_profiles(Profiles host, const Profiles &drive) {
        for (size_t i = 0; i < host.size(); ++i) {
            check(drive[i], host[i].size());
            for (size_t j = 0; j < host[i].size(); ++j) {
                positive(host[i][j]);
                positive(drive[i][j]);
                host[i][j] = std::min(host[i][j], drive[i][j]);
            }
        }
        return host;
    }

    bool csp_start_matches(const Joints &actual, const Joints &expected) {
        return actual.size() == expected.size() &&
               std::equal(actual.begin(), actual.end(), expected.begin(),
                          [](double a, double b) { return std::abs(a - b) <= .01; });
    }

    double trapezoidal_duration(double distance, double speed, double acceleration) {
        if (!std::isfinite(distance) || distance < 0)
            throw std::invalid_argument("Motion distance must be finite and non-negative");
        if (distance < 1e-12)
            return 0;
        if (!(speed > 0 && std::isfinite(speed) && acceleration > 0 && std::isfinite(acceleration)))
            throw std::invalid_argument(
                "Nonzero motion requires finite positive control velocity and acceleration; "
                "set_velocities() and set_accelerations() before moving");
        // Preserve this order: even one ULP above a multiple of the period
        // would schedule an additional sample after ceil(duration / period).
        const double ramp = std::sqrt(distance) / std::sqrt(acceleration);
        const double duration = speed / acceleration >= ramp ? 2 * ramp
                                                            : distance / speed + speed / acceleration;
        if (!(duration > 0 && std::isfinite(duration)))
            throw std::invalid_argument("Motion duration is not finite; check control parameters");
        return duration;
    }

    double joint_duration(const Joints &start, const Joints &goal, const Joints &speeds,
                          const Joints &accelerations) {
        if (goal.size() != start.size() || speeds.size() != start.size() ||
            accelerations.size() != start.size())
            throw std::invalid_argument("Motion state and parameter counts must match the joint count");
        double duration = 0;
        for (size_t i = 0; i < start.size(); ++i) {
            if (!std::isfinite(start[i]) || !std::isfinite(goal[i]))
                throw std::invalid_argument("Joint " + std::to_string(i + 1) +
                                            " motion position must be finite");
            try {
                duration = std::max(duration, trapezoidal_duration(
                    std::abs(goal[i] - start[i]), speeds[i], accelerations[i]));
            } catch (const std::invalid_argument &error) {
                throw std::invalid_argument("Joint " + std::to_string(i + 1) + ": " + error.what());
            }
        }
        return duration;
    }

    std::pair<Joints, Joints> limit_stream_target(
        const Joints &previous, const Joints &velocity, const Joints &target,
        const Joints &speeds, const Joints &accelerations, double elapsed) {
        const auto size = previous.size();
        for (const auto *row : {&previous, &velocity, &target, &speeds, &accelerations})
            check(*row, size);
        positive(elapsed);
        Joints positions(previous), velocities(velocity);
        for (size_t i = 0; i < size; ++i) {
            const double error = target[i] - previous[i];
            if (error == 0 && velocity[i] == 0) continue;
            positive(accelerations[i]);
            if (speeds[i] < 0)
                throw std::invalid_argument("Negative stream velocity limit");
            const auto change = accelerations[i] * elapsed;
            const auto braking = std::sqrt(change * change + 2 * accelerations[i] * std::abs(error)) - change;
            const auto desired = std::copysign(
                std::min({speeds[i], braking, std::abs(error) / elapsed}), error);
            const auto next = std::clamp(desired, velocity[i] - change, velocity[i] + change);
            positions[i] += next * elapsed;
            velocities[i] = (positions[i] - previous[i]) / elapsed;
            if (!std::isfinite(braking) || !std::isfinite(positions[i]) || !std::isfinite(velocities[i]))
                throw std::invalid_argument("Stream profile exceeds numeric range");
        }
        return {std::move(positions), std::move(velocities)};
    }

    Trapezoid::Trapezoid(double distance, double speed, double acceleration)
        : distance_(distance), acceleration_(acceleration), deceleration_(acceleration) {
        // Match the per-axis profiles used for Cartesian and P7 interpolation.
        duration_ = trapezoidal_duration(distance, speed, acceleration);
        if (duration_ == 0)
            return;
        ramp_ = speed / acceleration;
        const auto ramp_distance = 0.5 * acceleration * (ramp_ * ramp_);
        if (2 * ramp_distance >= distance) {
            ramp_ = std::sqrt(distance / acceleration);
            peak_ = acceleration * ramp_;
        } else {
            peak_ = speed;
            cruise_ = (distance - 2 * ramp_distance) / speed;
        }
        duration_ = 2 * ramp_ + cruise_;
        if (!std::isfinite(duration_) || duration_ <= 0)
            throw std::invalid_argument("Trajectory duration must be finite");
    }

    Trapezoid::Trapezoid(double distance, double speed, double acceleration, double deceleration)
        : distance_(distance), acceleration_(acceleration), deceleration_(deceleration) {
        if (!std::isfinite(distance) || distance < 0)
            throw std::invalid_argument("Trajectory distance must be finite and nonnegative");
        if (distance < 1e-12)
            return;
        for (const auto rate : {speed, acceleration, deceleration})
            if (!(rate > 0) || !std::isfinite(rate))
                throw std::invalid_argument("CSP joint profile cannot be represented with finite rates");
        const auto peak = std::sqrt(2 * distance / (1 / acceleration + 1 / deceleration));
        peak_ = std::min(speed, peak);
        if (!(peak_ > 0))
            throw std::invalid_argument("CSP joint profile is below numeric resolution");
        ramp_ = peak_ / acceleration;
        const double braking = peak_ / deceleration;
        cruise_ = std::max(0.0, (distance - peak_ * (ramp_ + braking) / 2) / peak_);
        duration_ = ramp_ + cruise_ + braking;
        if (!std::isfinite(duration_) || duration_ <= 0)
            throw std::invalid_argument("CSP joint motion duration must be finite");
    }

    namespace {
        double progress_at(double time, double distance, double ramp, double peak, double cruise,
                           double acceleration, double deceleration, double duration) {
            if (!std::isfinite(time) || time < 0)
                throw std::invalid_argument("Invalid trajectory time");
            if (distance < 1e-12 || time >= duration)
                return 1;
            double position;
            if (time <= ramp)
                position = acceleration * time * time / 2;
            else if (time <= ramp + cruise)
                position = peak * (time - ramp / 2);
            else
                position = distance - deceleration * (duration - time) * (duration - time) / 2;
            return std::clamp(position / distance, 0.0, 1.0);
        }
    } // namespace

    double Trapezoid::symmetric_progress(double time, double ramp, double peak, double cruise,
                                         double acceleration, double distance) {
        return progress_at(time, distance, ramp, peak, cruise, acceleration, acceleration,
                           2 * ramp + cruise);
    }

    double Trapezoid::progress(double time) const {
        return progress_at(time, distance_, ramp_, peak_, cruise_, acceleration_, deceleration_,
                           duration_);
    }

    JointTrajectory::JointTrajectory(Joints start, Joints goal, double period)
        : start_(std::move(start)), goal_(std::move(goal)), period_(period) {
        positive(period);
        check(start_, start_.size());
        check(goal_, start_.size());
    }

    JointTrajectory JointTrajectory::synchronized(Joints start, Joints goal, const Profiles &limits,
                                                  double period) {
        JointTrajectory path(std::move(start), std::move(goal), period);
        path.common_ = true;
        const auto n = path.start_.size();
        for (const auto &row : limits)
            check(row, n);
        if (path.start_ == path.goal_)
            return path;
        std::array<double, 3> rates;
        rates.fill(std::numeric_limits<double>::infinity());
        for (size_t i = 0; i < n; ++i) {
            const auto d = std::abs(path.goal_[i] - path.start_[i]);
            if (d != 0)
                for (size_t k = 0; k < rates.size(); ++k)
                    rates[k] = std::min(rates[k], limits[k][i] / d);
        }
        path.ramps_.emplace_back(1, rates[0], rates[1], rates[2]);
        path.duration_ = path.ramps_[0].duration();
        path.steps_ = steps(path.duration_, period);
        return path;
    }

    JointTrajectory JointTrajectory::independent(Joints start, Joints goal, const Joints &speeds,
                                                 const Joints &accelerations, double period) {
        JointTrajectory path(std::move(start), std::move(goal), period);
        const auto n = path.start_.size();
        check(speeds, n);
        check(accelerations, n);
        for (size_t i = 0; i < n; ++i) {
            const auto d = std::abs(path.goal_[i] - path.start_[i]);
            path.ramps_.emplace_back(d, speeds[i], accelerations[i]);
            const auto duration = trapezoidal_duration(d, speeds[i], accelerations[i]);
            path.duration_ = std::max(path.duration_, duration);
        }
        path.steps_ = steps(path.duration_, period);
        return path;
    }

    Joints JointTrajectory::point(size_t index) const {
        if (index >= steps_)
            throw std::out_of_range("Trajectory point is outside the plan");
        if (index + 1 == steps_)
            return goal_;
        const auto time = common_ ? duration_ * (index + 1) / steps_ : period_ * (index + 1);
        Joints point(start_.size());
        for (size_t i = 0; i < point.size(); ++i) {
            const auto &ramp = ramps_[common_ ? 0 : i];
            const auto t = common_ ? time : time * ramp.duration() / duration_;
            point[i] = start_[i] + (goal_[i] - start_[i]) * ramp.progress(t);
        }
        return point;
    }

    Profiles peaks(const Joints &start, const std::vector<Joints> &points, double period) {
        positive(period);
        const auto n = start.size();
        check(start, n);
        Profiles result{Joints(n), Joints(n), Joints(n)};
        Joints previous(n);
        const Joints *position = &start;
        for (size_t k = 0; k <= points.size(); ++k) {
            const auto &target = k == points.size() ? *position : points[k];
            check(target, n);
            for (size_t i = 0; i < n; ++i) {
                const double velocity = (target[i] - (*position)[i]) / period;
                const double old = previous[i], change = std::abs(velocity - old) / period;
                if (!std::isfinite(change))
                    throw std::invalid_argument("Trajectory rates must be finite");
                result[0][i] = std::max(result[0][i], std::abs(velocity));
                const bool reversing = old * velocity < 0;
                const bool speeding = std::abs(velocity) > std::abs(old);
                if (speeding || reversing)
                    result[1][i] = std::max(result[1][i], change);
                if (!speeding || reversing)
                    result[2][i] = std::max(result[2][i], change);
                previous[i] = velocity;
            }
            position = &target;
        }
        return result;
    }

    double required_scale(const Profiles &measured, const Profiles &limits) {
        double scale = 1;
        for (size_t row = 0; row < 3; ++row) {
            if (limits[row].empty())
                continue;
            check(measured[row], measured[0].size());
            check(limits[row], measured[0].size());
            for (size_t i = 0; i < limits[row].size(); ++i) {
                positive(limits[row][i]);
                const auto ratio = measured[row][i] / limits[row][i];
                scale = std::max(scale, row ? std::sqrt(ratio) : ratio);
            }
        }
        return scale;
    }


    std::optional<LinearPlan> plan_linear(
        const Joints &start, double distance, double angle, const LineRates &requested,
        const Profiles &limits, double period, const SampleLine &sample,
        const std::function<bool()> &cancelled) {
        constexpr size_t capacity = 100000;
        positive(period);
        check(start, start.size());
        const auto duration = std::max(
            trapezoidal_duration(distance, requested.velocity, requested.acceleration),
            trapezoidal_duration(angle, requested.angular_velocity, requested.angular_acceleration));
        constexpr char too_long[] = "MoveL exceeds the 100000-waypoint planning capacity; no targets sent";
        double scale = 1;
        for (int attempt = 0; attempt < 8; ++attempt) {
            if (cancelled && cancelled())
                return {};
            if (!std::isfinite(duration * scale) || duration * scale / period > capacity)
                throw std::invalid_argument(too_long);
            const auto squared = scale * scale;
            const LineRates rates{requested.velocity / scale, requested.acceleration / squared,
                                  requested.angular_velocity / scale, requested.angular_acceleration / squared};
            const auto tolerance = std::clamp(std::min(rates.acceleration, rates.angular_acceleration)
                                              * (period * period) * 1e-4, 1e-12, 1e-8);
            auto points = sample(rates, tolerance);
            if (points.empty() || (cancelled && cancelled()))
                return {};
            if (points.size() > capacity)
                throw std::invalid_argument(too_long);
            auto measured = peaks(start, points, period);
            const double ratio = required_scale(measured, limits);
            if (ratio <= 1 + 1e-8) {
                const auto time = (points.size() + 1) * period;
                return LinearPlan{std::move(points), std::move(measured), scale, time,
                                  std::min(rates.velocity, std::sqrt(distance * rates.acceleration)),
                                  std::min(rates.angular_velocity, std::sqrt(angle * rates.angular_acceleration))};
            }
            if (!std::isfinite(ratio))
                break;
            scale *= std::max(1.02, ratio * 1.02);
        }
        throw std::invalid_argument(
            "MoveL cannot satisfy joint velocity/acceleration/deceleration limits; no targets sent");
    }

    void ProfileChange::apply(const std::function<void()> &set_velocity,
                              const std::function<void()> &set_acceleration,
                              const std::function<bool()> &cancelled) {
        velocity = true;
        set_velocity();
        if (cancelled && cancelled())
            return;
        acceleration = true;
        set_acceleration();
    }

    void ProfileChange::restore(const std::function<void()> &set_velocity,
                                const std::function<void()> &set_acceleration,
                                const std::function<void()> &set_braking) const {
        std::exception_ptr first;
        auto attempt = [&](const auto &write) {
            try {
                write();
            } catch (...) {
                if (!first)
                    first = std::current_exception();
            }
        };
        if (velocity)
            attempt(set_velocity);
        if (acceleration) {
            attempt(set_acceleration);
            if (set_braking)
                attempt(set_braking);
        }
        if (first)
            std::rethrow_exception(first);
    }
} // namespace linkerbot::arm::planning
