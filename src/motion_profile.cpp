#include <linkerbot/arm/device.hpp>

#include <cmath>

namespace linkerbot::arm {
    void ArmDevice::write_motion_profile(const ArmState::Angles &values, bool velocity,
            transport::Clock::duration send_window, const std::function<void(size_t)> &accepted) {
        if (send_window <= transport::Clock::duration::zero())
            throw can::ValidationError("Profile send window must be positive");

        using namespace protocol;
        std::array<std::optional<can::Message>, 7> settings, braking;
        for (size_t i = 0; i < values.size(); ++i) {
            const auto value = values[i];
            if (!std::isfinite(value) || (velocity ? value < 0 : value <= 0))
                throw can::ValidationError("Invalid motion profile value");

            const auto motor = state_.motor_id(i);
            const auto drive = state_.drive(i);
            if (drive == Drive::A7Lite) {
                settings[i] = lite_register(motor,
                    velocity ? lite::profile_velocity : lite::profile_acceleration, float_word(value));
            } else if (drive == Drive::A7V1) {
                const auto word = float_word(value);
                settings[i] = write(motor, velocity ? v1::write_velocity : v1::write_acceleration, word);
                if (!velocity) braking[i] = write(motor, v1::write_deceleration, word);
            } else if (drive != Drive::P7V2) {
                throw can::ValidationError("Drive does not support temporary PP motion profiles");
            }
        }
        for (size_t i = 0; i < values.size(); ++i) {
            if (settings[i])
                send_lifecycle_frame(*settings[i], transport::Clock::now() + send_window);
            if (accepted) accepted(i);
            if (braking[i])
                send_lifecycle_frame(*braking[i], transport::Clock::now() + send_window);
        }
    }
} // namespace linkerbot::arm
