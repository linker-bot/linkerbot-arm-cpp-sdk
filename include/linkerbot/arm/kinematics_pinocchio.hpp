#pragma once

// Optional adapter, included only by applications already using Pinocchio.
// Pass a fixed-base Model with the world transform and TCP frame installed.
#include <linkerbot/arm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <algorithm>
#include <stdexcept>

namespace linkerbot::arm::planning {
    inline Kinematics from_pinocchio(const pinocchio::Model &model, pinocchio::FrameIndex tcp,
                                     const Eigen::Matrix3d &tool_rotation = Eigen::Matrix3d::Identity()) {
        if (model.nq != model.nv || !model.nv || tcp >= model.frames.size())
            throw std::invalid_argument("Expected a fixed-base arm and valid TCP frame");
        const Eigen::VectorXd q = Eigen::VectorXd::Zero(model.nq);
        pinocchio::Data data(model);
        Eigen::Matrix<double, 6, Eigen::Dynamic> jac(6, model.nv);
        jac.setZero();
        pinocchio::computeFrameJacobian(model, data, q, tcp, pinocchio::WORLD, jac);
        pinocchio::framesForwardKinematics(model, data, q);
        const auto &frame = data.oMf[tcp];
        std::vector<Twist> axes(model.nv);
        for (int i = 0; i < model.nv; ++i)
            std::copy_n(jac.col(i).data(), 6, axes[i].data());
        Transform home;
        std::copy_n(frame.translation().data(), 3, home.translation.data());
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(home.rotation.data()) =
            frame.rotation() * tool_rotation;
        return Kinematics(std::move(axes), home);
    }
} // namespace linkerbot::arm::planning
