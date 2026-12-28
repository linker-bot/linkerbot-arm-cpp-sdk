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
    enum class Maintenance { ResetFault, CalibrateZero, SaveParameters };
    namespace v1 {
        inline constexpr uint8_t handshake = 0x01;
        inline constexpr uint8_t h75_handshake = 0x00;
        inline constexpr uint8_t h75_serial = 0x02;
        inline constexpr uint8_t position = 0x06;
        inline constexpr uint8_t torque = 0x03;
        inline constexpr uint8_t current = 0x04;
        inline constexpr uint8_t velocity = 0x05;
        inline constexpr uint8_t temperature = 0x5f;
        inline constexpr uint8_t read_enabled = 0x2b;
        inline constexpr uint8_t read_mode = 0x55;
        inline constexpr uint8_t read_control_velocity = 0x1c;
        inline constexpr uint8_t read_acceleration = 0x1d;
        inline constexpr uint8_t read_position_kp = 0x19;
        inline constexpr uint8_t read_velocity_kp = 0x17;
        inline constexpr uint8_t read_velocity_ki = 0x18;
        inline constexpr uint8_t write_enabled = 0x2a;
        inline constexpr uint8_t write_mode = 0x07;
        inline constexpr uint8_t write_position = 0x0a;
        inline constexpr uint8_t write_velocity = 0x1f;
        inline constexpr uint8_t write_acceleration = 0x20;
        inline constexpr uint8_t write_deceleration = 0x21;
        inline constexpr uint8_t write_velocity_kp = 0x10;
        inline constexpr uint8_t write_velocity_ki = 0x11;
        inline constexpr uint8_t write_position_kp = 0x12;
        inline constexpr uint8_t zero_current = 0x08;
        inline constexpr uint8_t h75_motion = 0x94;
        inline constexpr uint8_t h75_voltage = 0x45;
        inline constexpr uint8_t h75_current_scale = 0x53;
        inline constexpr uint8_t h75_driver_temperature = 0x60;
        inline constexpr uint8_t h75_alarm = 0xff;
        inline constexpr uint8_t brake = 0xf4;
        inline constexpr uint8_t save = 0x0d;
        inline constexpr uint8_t reset = 0xfe;
        inline constexpr uint8_t calibrate_zero = 0x87;
    } // namespace v1

    namespace lite {
        using MitFields = std::array<double, 5>;
        // Private extended Type 1/2, newer firmware with 12.57 rad endpoints.
        // These are codec ranges, not motion or gain recommendations.
        using MitLimits = std::array<std::pair<double, double>, 5>;
        constexpr MitLimits fields(double v, double kp, double kd, double torque) {
            return {{{-12.57, 12.57}, {-v, v}, {0., kp}, {0., kd}, {-torque, torque}}};
        }
        inline constexpr auto rs03 = fields(20., 5000., 100., 60.);
        inline constexpr auto rs02 = fields(44., 500., 5., 17.);
        inline constexpr auto rs06 = fields(50., 5000., 100., 36.);
        inline constexpr auto rs00 = fields(33., 500., 5., 14.);
        inline constexpr std::array<MitLimits, 7> axis_limits{rs03, rs03, rs02, rs06, rs00, rs00, rs00};
        inline constexpr auto mit_limits = rs00; // legacy binding only
        std::optional<size_t> standard_axis(uint8_t motor);
        // Classify routed frames independently of motor numbering. The cycle,
        // status probes and joint cache must reject the same version replies.
        bool is_feedback(const can::Message &frame) noexcept;
        can::Message encode_mit(uint8_t motor, size_t axis, const MitFields &values);
        inline constexpr std::pair<double, double> hold_gains{20., 1.};
        double quantize(double value, double lo, double hi, double counts);
        void validate_mit(size_t axis, const MitFields &fields);
        std::pair<double, double> hold(double kp, double kd);
        inline constexpr uint16_t mode = 0x7005;
        inline constexpr uint16_t position = 0x7016;
        inline constexpr uint16_t velocity_limit = 0x7017;
        inline constexpr uint16_t position_kp = 0x701e;
        inline constexpr uint16_t velocity_kp = 0x701f;
        inline constexpr uint16_t velocity_ki = 0x7020;
        inline constexpr uint16_t velocity_filter = 0x7021;
        inline constexpr uint16_t profile_velocity = 0x7024;
        inline constexpr uint16_t profile_acceleration = 0x7025;
        inline constexpr uint16_t version = 0x1003;
        inline constexpr uint8_t master_id = 0xfd;
        inline constexpr uint8_t report_off = 24;
    } // namespace lite

    namespace p7 {
        inline constexpr double default_kp = 15., default_kd = 4., default_torque = 0.;
        inline constexpr double default_velocity = 0., default_acceleration = 10.;
        inline constexpr double heartbeat_s = .2, velocity_limit = 10.;
        double feedforward(double delta, double magnitude);
        inline constexpr uint16_t flash_base = 0x600;
        inline constexpr uint8_t save = 0x00;
        inline constexpr uint8_t version = 0x0a;
        inline constexpr uint8_t mode = 0x0b;
        inline constexpr uint8_t current_loop_first = 0x0c;
        inline constexpr uint8_t current_loop_last = 0x0f;
        inline constexpr uint8_t rest_state = 0x00;
        inline constexpr uint8_t query = 0xfa;
        inline constexpr uint8_t enable = 0xfc;
        inline constexpr uint8_t disable = 0xfd;
        inline constexpr uint8_t zero = 0xfe;
    } // namespace p7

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
    // Closed bounds include fixed joints. A custom chain may leave either
    // end unbounded. Axis indices match the zero-based position API.
    void validate_position(size_t axis, double value,
                           const std::pair<double, double> *bounds = nullptr);
    struct Motion {
        double position, velocity, torque;
    };
    // lower bound and per-count increment, read separately from each drive.
    using Ranges = std::array<std::pair<double, double>, 3>;
    // Upper and lower read opcodes, in the same order as Motion.
    inline constexpr std::array<std::pair<uint8_t, uint8_t>, 3> v1_limits{{
        {0xa8, 0xa9}, {0xaa, 0xab}, {0xac, 0xad}
    }};
    std::optional<std::pair<double, double>> v1_range(size_t field, double lower, double upper);
    std::optional<Motion> v1_feedback(const can::Message &frame, const Ranges &ranges);

    // P7 joints 6 and 7. Flash replies use a separate CAN ID; never treat
    // their first byte as a drive state or a runtime packet as a Flash ACK.
    uint32_t quantize(double value, double lo, double hi, unsigned bits);
    double dequantize(uint32_t raw, double lo, double hi, unsigned bits);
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
    struct H75MotorFeedback {
        double turns, velocity_fraction, current_fraction;
    };
    std::optional<H75MotorFeedback> h75_motor_feedback(const can::Message &frame);
    struct H75Scale {
        inline static constexpr std::array<double, 4> defaults{100., 6000., 33., 3.141592653589793};
        const double gear, rpm, current, velocity_scale;
        H75Scale() : H75Scale(defaults[0], defaults[1], defaults[2], defaults[3]) {}
        H75Scale(double gear, double rpm, double current, double velocity_scale);
        static double motor_turns(double radians, double gear);
        static double radians(double turns, double gear);
        static double motor_rpm(double radians_s, double gear);
        static double radians_s(double rpm, double gear);
        static double profile_fraction(double value, double gear, double rpm, double compensation);
        static double profile_value(double fraction, double gear, double rpm, double compensation);
        Word position(double angle) const;
        // Returns both the wire value and the effective quantised setting.
        std::pair<Word, double> profile(double value, bool velocity) const;
        double sensor(uint8_t opcode, const uint8_t *data, std::size_t length) const;
        std::optional<H75Feedback> feedback(const can::Message &frame) const;
    };
    Word iq24(double value);
    Word saturated_iq24(double value);
    double read_iq8(const uint8_t *data, size_t length);
    Word h75_gain(double value);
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
