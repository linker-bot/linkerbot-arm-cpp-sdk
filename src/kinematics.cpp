#include <linkerbot/arm/kinematics.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace linkerbot::arm::planning {
    namespace {
        using Vec = Eigen::Vector3d;
        using Mat = Eigen::Matrix3d;
        using Quaternion = Eigen::Quaterniond;
        using Residual = Eigen::Matrix<double, 6, 1>;
        using Jacobian = Eigen::Matrix<double, 6, Eigen::Dynamic>;
        using RowMatrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

        Vec xyz(const Pose &pose) { return Eigen::Map<const Vec>(pose.data()); }

        Quaternion rotation(const Pose &pose) {
            for (double value : pose)
                if (!std::isfinite(value))
                    throw std::invalid_argument("Pose components must be finite");
            return Eigen::AngleAxisd(pose[3], Vec::UnitX()) *
                   Eigen::AngleAxisd(pose[4], Vec::UnitY()) *
                   Eigen::AngleAxisd(pose[5], Vec::UnitZ());
        }

        Transform transform(const Vec &position, const Mat &orientation) {
            Transform out;
            Eigen::Map<Vec>(out.translation.data()) = position;
            Eigen::Map<RowMatrix>(out.rotation.data()) = orientation;
            return out;
        }

        Mat matrix(const Transform &frame) {
            const Mat m = Eigen::Map<const RowMatrix>(frame.rotation.data());
            if (!Eigen::Map<const Vec>(frame.translation.data()).allFinite() || !m.allFinite() ||
                !m.isUnitary(1e-9) || m.determinant() < 0)
                throw std::invalid_argument("Expected a finite rigid transform");
            return m;
        }

        Pose euler(const Vec &position, const Mat &r) {
            // Extrinsic zyx matches scipy. At gimbal lock set the final X angle to zero.
            const auto cos_y = std::hypot(r(0, 0), r(0, 1));
            const auto y = std::atan2(r(0, 2), cos_y);
            const auto x = cos_y < 1e-7 ? 0.0 : std::atan2(-r(1, 2), r(2, 2));
            const auto z = cos_y < 1e-7 ? std::atan2(r(1, 0), r(1, 1))
                                         : std::atan2(-r(0, 1), r(0, 0));
            return {position.x(), position.y(), position.z(), x, y, z};
        }
    } // namespace

    Transform pose_transform(const Pose &pose) {
        return transform(xyz(pose), rotation(pose).toRotationMatrix());
    }

    Pose transform_pose(const Transform &frame) {
        return euler(Eigen::Map<const Vec>(frame.translation.data()), matrix(frame));
    }

    std::pair<Transform, Transform> calibration_frames(
        const std::array<double, 3> &tcp_offset,
        const std::optional<std::array<double, 3>> &maestro_origin) {
        const Vec tcp = Eigen::Map<const Vec>(tcp_offset.data());
        Vec translation = Vec::Zero();
        Mat world = Mat::Identity();
        if (maestro_origin) {
            world << 0., -1., 0., 1., 0., 0., 0., 0., 1.;
            translation = -world * Eigen::Map<const Vec>(maestro_origin->data());
        }
        if (!tcp.allFinite() || !translation.allFinite())
            throw std::invalid_argument("Expected a finite rigid transform");
        return {transform(translation, world), transform(tcp, world.transpose())};
    }

    void validate_joint_bounds(const JointBounds &bounds, size_t joint_count) {
        if (bounds.size() != joint_count)
            throw std::invalid_argument("Expected one bound per joint");
        for (const auto &[lower, upper] : bounds)
            if (!(lower <= upper))
                throw std::invalid_argument("Lower joint limit must not exceed upper limit");
    }

    bool poses_close(const Pose &a, const Pose &b, double position_tolerance, double rotation_tolerance) {
        const auto [distance, angle] = line_extent(a, b);
        return distance < position_tolerance && angle < rotation_tolerance;
    }

    std::pair<double, double> line_extent(const Pose &from, const Pose &to) {
        const auto length = (xyz(to) - xyz(from)).norm();
        if (!std::isfinite(length))
            throw std::invalid_argument("Cartesian motion distance must be finite");
        return {length, rotation(from).angularDistance(rotation(to))};
    }

    struct Kinematics::Chain {
        struct Axis {
            Vec unit;
            Vec origin;
        };
        std::vector<Axis> axes;
        Mat zero_rotation;
        Vec zero_position;

        Chain(const std::vector<Twist> &twists, const Transform &home)
            : zero_rotation(matrix(home)),
              zero_position(Eigen::Map<const Vec>(home.translation.data())) {
            if (twists.empty())
                throw std::invalid_argument("An arm model needs at least one joint");
            for (const auto &column : twists) {
                const Vec v = Eigen::Map<const Vec>(column.data());
                const Vec w = Eigen::Map<const Vec>(column.data() + 3);
                if (!w.allFinite() || !v.allFinite() || std::abs(w.norm() - 1) > 1e-9 ||
                    std::abs(w.dot(v)) > 1e-9)
                    throw std::invalid_argument("Expected a serial chain of revolute joints");
                axes.push_back({w.normalized(), w.cross(v)});
            }
        }

        void evaluate(const Joints &q, Vec &position, Mat &orientation, Jacobian *jac) const {
            if (q.size() != axes.size())
                throw std::invalid_argument("Unexpected number of joint angles");
            Vec offset = Vec::Zero();
            Mat r = Mat::Identity();
            for (size_t i = 0; i < axes.size(); ++i) {
                if (!std::isfinite(q[i]))
                    throw std::invalid_argument("Joint angles must be finite");
                const auto &axis = axes[i];
                const Vec pivot = offset + r * axis.origin;
                if (jac) {
                    jac->col(i).head<3>() = pivot;
                    jac->col(i).tail<3>() = r * axis.unit;
                }
                r *= Eigen::AngleAxisd(q[i], axis.unit).toRotationMatrix();
                offset = pivot - r * axis.origin;
            }
            position = offset + r * zero_position;
            orientation = r * zero_rotation;
            if (jac) {
                // LOCAL_WORLD_ALIGNED Jacobian at the displaced TCP.
                for (size_t i = 0; i < q.size(); ++i) {
                    const Vec pivot = jac->col(i).head<3>();
                    jac->col(i).head<3>() = jac->col(i).tail<3>().cross(position - pivot);
                }
            }
        }
    };

    Kinematics::Kinematics(std::vector<Twist> axes, const Transform &home)
        : chain_(std::make_shared<const Chain>(axes, home)) {}

    Transform Kinematics::forward(const Joints &angles) const {
        Vec p;
        Mat r;
        chain_->evaluate(angles, p, r, nullptr);
        return transform(p, r);
    }

    std::vector<Twist> Kinematics::jacobian(const Joints &angles) const {
        Vec p;
        Mat r;
        Jacobian jac(6, angles.size());
        chain_->evaluate(angles, p, r, &jac);
        std::vector<Twist> result(angles.size());
        for (size_t i = 0; i < result.size(); ++i)
            std::copy_n(jac.col(i).data(), 6, result[i].data());
        return result;
    }

    void Kinematics::validate_seed(const Joints &seed, const JointBounds &bounds, double tolerance,
                                   bool require_in_bounds) const {
        if (seed.size() != chain_->axes.size() || seed.size() != bounds.size())
            throw std::invalid_argument("Expected one angle and one bound per joint");
        if (!(tolerance > 0 && tolerance <= 1e-4))
            throw std::invalid_argument("IK tolerance must be in (0, 1e-4]");
        for (size_t i = 0; i < seed.size(); ++i) {
            const auto [lo, hi] = bounds[i];
            if (!std::isfinite(seed[i]) || !(lo <= hi) ||
                (require_in_bounds && (seed[i] < lo || seed[i] > hi)))
                throw std::invalid_argument("Invalid seed or joint limits");
        }
    }

    std::optional<Joints> Kinematics::inverse(const Transform &target, const Joints &seed,
                                              const JointBounds &bounds, double tolerance) const {
        validate_seed(seed, bounds, tolerance, false);
        const auto n = seed.size();
        const Mat goal_rotation = matrix(target);
        const Vec goal = Eigen::Map<const Vec>(target.translation.data());
        Joints q(n);
        Jacobian jac(6, n);
        Eigen::VectorXd grad(n);
        const auto restart = [&] {
            for (size_t i = 0; i < n; ++i)
                q[i] = std::clamp(seed[i], bounds[i].first, bounds[i].second);
        };
        restart();
        auto residual = [&](const Joints &angles, Jacobian *derivative) {
            Vec position;
            Mat r;
            chain_->evaluate(angles, position, r, derivative);
            const Eigen::AngleAxisd delta(goal_rotation * r.transpose());
            Residual error;
            error.head<3>() = goal - position;
            error.tail<3>() = delta.axis() * delta.angle();
            return error;
        };
        // On the usual path, avoid joint stops in the null space. A final
        // projected retry uses the same factorization but adapts the damping
        // instead of allowing a blocked joint to dominate near singularities.
        Joints trial(n);
        const auto damped = [&](bool projected) {
            double damping = projected ? 1e-4 : 1e-6;
            for (unsigned iteration = 0; iteration < 100; ++iteration) {
                const auto error = residual(q, &jac);
                if (error.head<3>().norm() < tolerance && error.tail<3>().norm() < tolerance)
                    return true;

                // Damped right inverse with null-space joint-limit avoidance.
                // dq = J+ e + (I - J+ J) g. Solve once instead of forming an inverse.
                grad.setZero();
                for (size_t i = 0; i < n; ++i) {
                    const auto [lo, hi] = bounds[i];
                    if (projected) {
                        const auto slope = jac.col(i).dot(error);
                        if ((q[i] == lo && slope <= 0) || (q[i] == hi && slope >= 0))
                            jac.col(i).setZero();
                        continue;
                    }
                    const auto margin = 0.05 * (hi - lo);
                    if (!(margin > 0 && std::isfinite(margin)))
                        continue;
                    if (q[i] - lo < margin)
                        grad[i] = 0.5 * (margin - (q[i] - lo)) / margin;
                    if (hi - q[i] < margin)
                        grad[i] -= 0.5 * (margin - (hi - q[i])) / margin;
                }
                Eigen::Matrix<double, 6, 6> normal = jac * jac.transpose();
                normal.diagonal().array() += damping;
                const Eigen::VectorXd step = grad + jac.transpose() * normal.ldlt().solve(error - jac * grad);
                if (!step.allFinite())
                    break;
                for (size_t i = 0; i < n; ++i)
                    trial[i] = std::clamp(q[i] + step[i], bounds[i].first, bounds[i].second);
                if (!projected || residual(trial, nullptr).squaredNorm() < error.squaredNorm()) {
                    q.swap(trial);
                    if (projected)
                        damping = std::max(1e-12, damping * .25);
                } else {
                    if (damping >= 1e10) break;
                    damping *= 4.;
                }
            }
            return false;
        };
        if (damped(false)) return q;

        // DLS can stall at a limit because it keeps pushing a blocked joint.
        // Restart at the original seed. Follow a dogleg from steepest descent
        // to Gauss-Newton in a box clipped by the physical joint limits.
        restart();
        double radius = Eigen::Map<const Eigen::VectorXd>(q.data(), n).lpNorm<Eigen::Infinity>();
        if (radius == 0)
            radius = 1;
        for (unsigned iteration = 0; iteration < 100; ++iteration) {
            const auto error = residual(q, &jac);
            const double cost = error.squaredNorm();
            if (cost < std::min(1e-22, tolerance * tolerance))
                return q;
            for (size_t i = 0; i < n; ++i) {
                const double d = jac.col(i).dot(error);
                if ((q[i] == bounds[i].first && d < 0) ||
                    (q[i] == bounds[i].second && d > 0) || bounds[i].first == bounds[i].second)
                    jac.col(i).setZero();
            }
            grad.noalias() = jac.transpose() * error;
            const double slope = (jac * grad).squaredNorm();
            if (!(slope > 0 && std::isfinite(slope)))
                break;
            Eigen::Matrix<double, 6, 6> normal = jac * jac.transpose();
            normal.diagonal().array() += 1e-12;
            const Eigen::VectorXd newton = jac.transpose() * normal.ldlt().solve(error);
            if (!newton.allFinite())
                break;
            auto fraction = [&](const Eigen::VectorXd &start, const Eigen::VectorXd &dir) {
                double factor = 1;
                for (size_t i = 0; i < n; ++i) {
                    if (dir[i] == 0)
                        continue;
                    const auto [lo, hi] = bounds[i];
                    const auto end = dir[i] > 0 ? std::min(radius, hi - q[i])
                                                : std::max(-radius, lo - q[i]);
                    factor = std::min(factor, (end - start[i]) / dir[i]);
                }
                return std::max(0., factor);
            };
            Eigen::VectorXd step = grad * (grad.squaredNorm() / slope);
            step *= fraction(Eigen::VectorXd::Zero(n), step);
            const Eigen::VectorXd direction = newton - step;
            step += fraction(step, direction) * direction;
            const double size = step.lpNorm<Eigen::Infinity>();
            const double predicted = cost - (error - jac * step).squaredNorm();
            if (!(size > 0 && predicted > 0 && step.allFinite()))
                break;
            for (size_t i = 0; i < n; ++i) {
                const auto [lo, hi] = bounds[i];
                trial[i] = std::clamp(q[i] + step[i], lo, hi);
                if (step[i] < 0 && trial[i] - lo < 1e-14)
                    trial[i] = lo;
                if (step[i] > 0 && hi - trial[i] < 1e-14)
                    trial[i] = hi;
            }
            const double next = residual(trial, nullptr).squaredNorm();
            const double ratio = (cost - next) / predicted;
            if (ratio < 0.25)
                radius = 0.25 * size;
            else if (ratio > 0.75 && size >= (1. - 1e-14) * radius)
                radius *= 2;
            if (next < cost)
                q.swap(trial);
        }
        if (residual(q, nullptr).norm() < tolerance)
            return q;

        // A nearly singular Jacobian can drive the Gauss-Newton step into
        // a different local minimum. Restart from the seed with bounded BFGS.
        const auto retry_bfgs = [&](bool project_bounds) {
            restart();
            Eigen::MatrixXd h = Eigen::MatrixXd::Identity(n, n);
            Residual error = residual(q, &jac);
            grad.noalias() = jac.transpose() * error;
            for (unsigned iteration = 0; iteration < 100; ++iteration) {
                const double cost = error.squaredNorm();
                if (cost < std::min(1e-22, tolerance * tolerance))
                    return true;
                Eigen::VectorXd step(n);
                if (project_bounds) {
                    const auto blocked = [&](size_t i) {
                        return (q[i] == bounds[i].first && grad[i] <= 0) ||
                               (q[i] == bounds[i].second && grad[i] >= 0);
                    };
                    Eigen::VectorXd free_grad = grad;
                    for (size_t i = 0; i < n; ++i)
                        if (blocked(i))
                            free_grad[i] = 0;
                    step.noalias() = h * free_grad;
                    for (size_t i = 0; i < n; ++i)
                        if (blocked(i))
                            step[i] = 0;
                } else {
                    step.noalias() = h * grad;
                }
                Eigen::VectorXd delta(n);
                bool accepted = false;
                for (double scale = 1; scale >= 1e-10; scale *= .5) {
                    for (size_t i = 0; i < n; ++i) {
                        trial[i] = std::clamp(q[i] + scale * step[i], bounds[i].first, bounds[i].second);
                        delta[i] = trial[i] - q[i];
                    }
                    const auto gain = grad.dot(delta);
                    if (gain > 0 && residual(trial, nullptr).squaredNorm() <= cost - 2e-4 * gain) {
                        accepted = true;
                        break;
                    }
                }
                if (!accepted)
                    break;
                q.swap(trial);
                error = residual(q, &jac);
                const Eigen::VectorXd next = jac.transpose() * error;
                const Eigen::VectorXd y = grad - next;
                grad = next;
                const double curvature = delta.dot(y);
                if (curvature > 1e-18) {
                    const Eigen::VectorXd hy = h * y;
                    h += ((1 + y.dot(hy) / curvature) * delta * delta.transpose() -
                          hy * delta.transpose() - delta * hy.transpose()) / curvature;
                }
            }
            return error.norm() < tolerance;
        };
        // Preserve the original path first. If it stalls at a limit, retry
        // without letting blocked joints steer the remaining search direction.
        if (retry_bfgs(false) || retry_bfgs(true))
            return q;
        restart();
        if (damped(true)) return q;
        // A seed exactly on a stop can pin the chain on the wrong side of
        // a singularity. Change only the initial guess, never the bounds.
        restart();
        bool at_stop = false;
        for (size_t i = 0; i < n; ++i) {
            const auto [lo, hi] = bounds[i];
            if (!(lo < hi && std::isfinite(hi - lo))) continue;
            at_stop |= (q[i] == lo || q[i] == hi);
            q[i] += .25 * (lo + .5 * (hi - lo) - q[i]);
        }
        if (at_stop && damped(true)) return q;
        return std::nullopt;
    }

    CartesianLine::CartesianLine(Pose from, Pose to, double speed, double acceleration,
                                 double angular_speed, double angular_acceleration, double period)
        : from_(from), to_(to), period_(period),
          translation_((xyz(to) - xyz(from)).norm(), speed, acceleration),
          rotation_(rotation(from).angularDistance(rotation(to)), angular_speed,
                    angular_acceleration) {
        for (double value : {period, speed, acceleration, angular_speed, angular_acceleration})
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument("Motion rates and sampling interval must be finite and positive");
        duration_ = std::max(translation_.duration(), rotation_.duration());
        if (duration_ < 1e-12 || ((xyz(to) - xyz(from)).norm() < 1e-9 &&
                                 rotation(from).angularDistance(rotation(to)) < 1e-9))
            duration_ = 0;
    }

    std::optional<Pose> CartesianLine::next() {
        if (done_)
            return std::nullopt;
        const double next_time = time_ + period_;
        if (next_time <= time_)
            throw std::invalid_argument("waypoint_interval is too small to advance planning time");
        time_ = next_time;
        if (time_ >= duration_) {
            done_ = true;
            return to_;
        }
        return interpolate(translation_.progress(time_), rotation_.progress(time_));
    }

    Pose CartesianLine::interpolate(double linear, double angular) const {
        if (!(linear >= 0 && linear <= 1 && angular >= 0 && angular <= 1))
            throw std::invalid_argument("Cartesian progress must be between zero and one");
        const Vec p = xyz(from_) + linear * (xyz(to_) - xyz(from_));
        const auto a = rotation(from_), b = rotation(to_);
        if (a.angularDistance(b) <= 1e-9)
            return Pose{p.x(), p.y(), p.z(), from_[3], from_[4], from_[5]};
        return euler(p, a.slerp(angular, b).toRotationMatrix());
    }

    std::optional<std::pair<Pose, Joints>> CartesianLine::next_joints(
        const Kinematics &chain, Joints &seed, const JointBounds &bounds, double tolerance) {
        // A stationary path returns the seed itself, not a clamped IK solution.
        if (!done_ && duration_ == 0)
            chain.validate_seed(seed, bounds, tolerance, true);
        const auto pose = next();
        if (!pose)
            return std::nullopt;
        if (duration_ == 0)
            return std::pair{*pose, seed};
        auto solved = chain.inverse(pose_transform(*pose), seed, bounds, tolerance);
        if (!solved)
            return std::pair{*pose, Joints{}};
        seed = *solved;
        return std::pair{*pose, std::move(*solved)};
    }

    std::vector<Joints> CartesianLine::sample_joints(
        const Kinematics &chain, Joints seed, const JointBounds &bounds, double tolerance,
        const std::function<bool()> &cancelled, const Fallback &fallback) const {
        auto cursor = *this;
        std::vector<Joints> result;
        while (!cursor.done_) {
            if (cancelled && result.size() % 8 == 0 && cancelled())
                return {};
            if (result.size() == 100000)
                throw std::invalid_argument("MoveL exceeds the 100000-waypoint planning capacity; no targets sent");
            auto point = cursor.next_joints(chain, seed, bounds, tolerance);
            if (point->second.empty()) {
                if (cancelled && cancelled())
                    return {};
                const auto &pose = point->first;
                if (!fallback)
                    throw std::runtime_error("plan_move_l: IK failed to converge");
                auto solved = fallback(pose, seed, tolerance);
                if (solved.empty() || solved.size() != bounds.size())
                    throw std::runtime_error("plan_move_l: IK failed to converge");
                for (size_t i = 0; i < solved.size(); ++i)
                    if (!std::isfinite(solved[i]) || solved[i] < bounds[i].first ||
                        solved[i] > bounds[i].second)
                        throw std::runtime_error("plan_move_l: invalid fallback joint");
                const auto actual = chain.forward(solved);
                if ((xyz(pose) - Eigen::Map<const Vec>(actual.translation.data())).norm() > tolerance ||
                    rotation(pose).angularDistance(Quaternion(matrix(actual))) > tolerance)
                    throw std::runtime_error("plan_move_l: IK fallback exceeds tolerance");
                seed = std::move(solved);
                point->second = seed;
            }
            result.push_back(std::move(point->second));
        }
        if (cancelled && cancelled())
            return {};
        return result;
    }

    std::optional<LinearPlan> plan_cartesian(
        const Kinematics &chain, const JointBounds &bounds, const Joints &start,
        const Pose &from, const Pose &to, const LineRates &rates, const Profiles &limits,
        double period, const std::function<bool()> &cancelled, const CartesianLine::Fallback &fallback) {
        const auto [distance, angle] = line_extent(from, to);
        return plan_linear(start, distance, angle, rates, limits, period,
            [&](const LineRates &r, double tolerance) {
                CartesianLine line(from, to, r.velocity, r.acceleration,
                                   r.angular_velocity, r.angular_acceleration, period);
                return line.sample_joints(chain, start, bounds, tolerance, cancelled, fallback);
            }, cancelled);
    }
} // namespace linkerbot::arm::planning
