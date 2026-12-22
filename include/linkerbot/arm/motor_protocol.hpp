#pragma once

#include <linkerbot/can/message.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

namespace linkerbot::arm::protocol {
    // Frame builders do no I/O. Submit their results (including multi-axis
    // batches) through the caller's existing transport::DeviceSession.
    enum class Drive { A7V1, P7V2, H75, A7Lite };
    using Word = std::array<uint8_t, 4>;
    struct RegisterReply {
        uint16_t index;
        Word value;
    };

    // A7 and P7 joints 1..5 share the V1 protocol. H75 shares its request
    // envelope, but the register values are signed, big-endian fixed point.
    can::Message command(uint8_t motor, uint8_t opcode, std::optional<uint8_t> argument = {});
    can::Message write(uint8_t motor, uint8_t opcode, const Word &value);
    Word unsigned_word(uint32_t value);
    uint32_t read_unsigned(const Word &value);
    Word float_word(double value);
    double read_float(const Word &value);
    struct Motion {
        double position, velocity, torque;
    };
    // lower bound and per-count increment, read separately from each drive.
    using Ranges = std::array<std::pair<double, double>, 3>;
    std::optional<Motion> v1_feedback(const can::Message &frame, const Ranges &ranges);

    // P7 joints 6 and 7. Flash replies use a separate CAN ID; never treat
    // their first byte as a drive state or a runtime packet as a Flash ACK.
    can::Message ptm(uint8_t motor, double angle, double velocity, double kp, double kd, double torque);
    can::Message p7_state(uint8_t motor, uint8_t suffix);
    can::Message p7_flash(uint8_t motor, uint8_t index, std::optional<Word> value = {});
    std::optional<RegisterReply> flash_reply(uint8_t motor, const can::Message &frame);
    struct P7Feedback {
        Motion motion;
        uint8_t status, fault, temperature;
    };
    std::optional<P7Feedback> p7_feedback(const can::Message &frame);

    struct H75Feedback {
        double position, velocity, current; // measured amperes, not torque
    };
    struct H75Scale {
        const double gear, rpm, current, velocity_scale;
        H75Scale(double gear, double rpm, double current, double velocity_scale);
        Word position(double angle) const;
        // Returns both the wire value and the effective quantised setting.
        std::pair<Word, double> profile(double value, bool velocity) const;
        double sensor(uint8_t opcode, const uint8_t *data, std::size_t length) const;
        std::optional<H75Feedback> feedback(const can::Message &frame) const;
    };
    Word iq24(double value);
    double read_iq24(const Word &value);

    uint32_t lite_id(uint8_t motor, uint8_t type);
    can::Message lite_command(uint8_t motor, uint8_t type, bool flag = false);
    can::Message lite_register(uint8_t motor, uint16_t index, std::optional<Word> value = {});
    std::optional<RegisterReply> lite_reply(uint8_t motor, const can::Message &frame);
    can::Message mit(uint8_t motor, double angle, double velocity, double kp, double kd, double torque);

    // Read-only identity probes. P7 proximal joints use Drive::A7V1.
    can::Message probe(Drive drive, uint8_t motor);
    bool matches_probe(Drive drive, uint8_t motor, const can::Message &frame);
} // namespace linkerbot::arm::protocol
