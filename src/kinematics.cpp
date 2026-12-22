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

    std::optional<Joints> Kinematics::inverse(const Transform &target, const Joints &seed,
                                              const JointBounds &bounds, double tolerance) const {
        const auto n = seed.size();
        if (n != chain_->axes.size() || n != bounds.size())
            throw std::invalid_argument("Expected one angle and one bound per joint");
        if (!(tolerance > 0 && tolerance <= 1e-4))
            throw std::invalid_argument("IK tolerance must be in (0, 1e-4]");
        const Mat goal_rotation = matrix(target);
        const Vec goal = Eigen::Map<const Vec>(target.translation.data());
        Joints q(seed);
        Jacobian jac(6, n);
        Eigen::VectorXd grad(n);
        for (size_t i = 0; i < n; ++i) {
            const auto [lo, hi] = bounds[i];
            if (!std::isfinite(q[i]) || !(lo <= hi))
                throw std::invalid_argument("Invalid seed or joint limits");
            q[i] = std::clamp(q[i], lo, hi);
        }
        for (unsigned iteration = 0; iteration < 100; ++iteration) {
            Vec position;
            Mat r;
            chain_->evaluate(q, position, r, &jac);
            const Eigen::AngleAxisd delta(goal_rotation * r.transpose());
            Eigen::Matrix<double, 6, 1> error;
            error.head<3>() = goal - position;
            error.tail<3>() = delta.axis() * delta.angle();
            if (error.head<3>().norm() < tolerance && error.tail<3>().norm() < tolerance)
                return q;

            // Damped right inverse with null-space joint-limit avoidance.
            // dq = J+ e + (I - J+ J) g. Solve once instead of forming an inverse.
            grad.setZero();
            for (size_t i = 0; i < n; ++i) {
                const auto [lo, hi] = bounds[i];
                const auto margin = 0.05 * (hi - lo);
                if (!(margin > 0 && std::isfinite(margin)))
                    continue;
                if (q[i] - lo < margin)
                    grad[i] = 0.5 * (margin - (q[i] - lo)) / margin;
                if (hi - q[i] < margin)
                    grad[i] -= 0.5 * (margin - (hi - q[i])) / margin;
            }
            Eigen::Matrix<double, 6, 6> normal = jac * jac.transpose();
            normal.diagonal().array() += 1e-6;
            const Eigen::VectorXd step = grad + jac.transpose() * normal.ldlt().solve(error - jac * grad);
            if (!step.allFinite())
                return std::nullopt;
            for (size_t i = 0; i < n; ++i)
                q[i] = std::clamp(q[i] + step[i], bounds[i].first, bounds[i].second);
        }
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
        const Vec p = xyz(from_) + translation_.progress(time_) * (xyz(to_) - xyz(from_));
        const auto a = rotation(from_), b = rotation(to_);
        if (a.angularDistance(b) <= 1e-9)
            return Pose{p.x(), p.y(), p.z(), from_[3], from_[4], from_[5]};
        return euler(p, a.slerp(rotation_.progress(time_), b).toRotationMatrix());
    }
} // namespace linkerbot::arm::planning
