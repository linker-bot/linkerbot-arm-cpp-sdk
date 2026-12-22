#include <linkerbot/arm/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace linkerbot::arm::planning {
    namespace {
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

    double trapezoidal_duration(double distance, double speed, double acceleration) {
        if (!std::isfinite(distance) || distance < 0)
            throw std::invalid_argument("Trajectory distance must be finite and nonnegative");
        if (distance < 1e-12)
            return 0;
        positive(speed);
        positive(acceleration);
        // Preserve this order: even one ULP above a multiple of the period
        // would schedule an additional sample after ceil(duration / period).
        const double ramp = std::sqrt(distance) / std::sqrt(acceleration);
        const double duration = speed / acceleration >= ramp ? 2 * ramp
                                                            : distance / speed + speed / acceleration;
        positive(duration);
        return duration;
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

    double Trapezoid::progress(double time) const {
        if (!std::isfinite(time) || time < 0)
            throw std::invalid_argument("Invalid trajectory time");
        if (time >= duration_)
            return 1;
        double distance;
        if (time <= ramp_)
            distance = acceleration_ * time * time / 2;
        else if (time <= ramp_ + cruise_)
            distance = peak_ * (time - ramp_ / 2);
        else
            distance = distance_ - deceleration_ * (duration_ - time) * (duration_ - time) / 2;
        return std::clamp(distance / distance_, 0.0, 1.0);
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
} // namespace linkerbot::arm::planning
