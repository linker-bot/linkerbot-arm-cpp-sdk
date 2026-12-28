#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace linkerbot::arm::protocol {
    namespace {
        constexpr double kTau = 6.2831853071795864769;
        constexpr double kQ24 = 16777216.0;

        can::Message packet(uint32_t id, uint8_t length, bool extended = false) {
            can::Message frame;
            frame.id = id;
            frame.dlc = length;
            frame.is_extended = extended;
            frame.format = can::FrameFormat::kClassic;
            return frame;
        }

        bool data_frame(const can::Message &frame, bool extended = false) {
            return frame.is_extended == extended && !frame.is_fd && !frame.is_brs &&
                   frame.format != can::FrameFormat::kFd && frame.is_rx.value_or(true) &&
                   frame.id <= (extended ? 0x1fffffffu : 0x7ffu) && frame.dlc <= 8;
        }

        void finite(double value) {
            if (!std::isfinite(value))
                throw can::ValidationError("Motor value must be finite");
        }

        // Python round() uses nearest, ties-to-even; std::round() would
        // change P-T-M and IQ24 setpoints at half-count boundaries.
        int64_t nearest(double value) {
            const auto base = static_cast<int64_t>(std::floor(value));
            const auto part = value - static_cast<double>(base);
            return base + (part > 0.5 || (part == 0.5 && base % 2 != 0));
        }

        uint32_t max_count(double lo, double hi, unsigned bits) {
            if (!bits || bits > 32 || !(lo < hi) || !std::isfinite(hi - lo))
                throw can::ValidationError("Invalid motor field range");
            return static_cast<uint32_t>((uint64_t{1} << bits) - 1);
        }

        int64_t signed_be(const uint8_t *data, size_t length) {
            int64_t value = (data[0] & 0x80) ? -1 : 0;
            for (size_t i = 0; i < length; ++i)
                value = value * 256 + data[i];
            return value;
        }

        std::array<unsigned, 3> counts(const can::Message &frame) {
            const auto &d = frame.data;
            return {d[1] * 256u + d[2], d[3] * 16u + (d[4] >> 4), (d[4] & 15u) * 256u + d[5]};
        }
    } // namespace

    can::Message command(uint8_t motor, uint8_t opcode, std::optional<uint8_t> argument) {
        auto frame = packet(motor, argument ? 2 : 1);
        frame.data[0] = opcode;
        frame.data[1] = argument.value_or(0);
        return frame;
    }

    can::Message write(uint8_t motor, uint8_t opcode, const Word &value) {
        auto frame = packet(motor, 5);
        frame.data[0] = opcode;
        std::copy(value.begin(), value.end(), frame.data.begin() + 1);
        return frame;
    }

    Word unsigned_word(uint32_t bits) {
        return {uint8_t(bits), uint8_t(bits >> 8), uint8_t(bits >> 16), uint8_t(bits >> 24)};
    }

    uint32_t read_unsigned(const Word &value) {
        return value[0] | (value[1] << 8) | (value[2] << 16) | (uint32_t(value[3]) << 24);
    }

    Word float_word(double value) {
        static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
        finite(value);
        if (std::abs(value) > std::numeric_limits<float>::max())
            throw can::ValidationError("Motor value exceeds float32 range");
        const float single = static_cast<float>(value);
        uint32_t bits;
        std::memcpy(&bits, &single, sizeof(bits));
        return unsigned_word(bits);
    }

    double read_float(const Word &value) {
        const auto bits = read_unsigned(value);
        float single;
        std::memcpy(&single, &bits, sizeof(bits));
        // The caller invalidates non-finite measurements before rejecting them.
        return single;
    }

    void validate_position(size_t axis, double value, const std::pair<double, double> *bounds) {
        if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
            throw can::ValidationError("Joint " + std::to_string(axis) +
                                       " angle must be a finite float32 value");
        if (bounds && !(bounds->first <= value && value <= bounds->second)) {
            std::ostringstream message;
            message.imbue(std::locale::classic());
            message << "Joint " << axis << " angle " << std::fixed << std::setprecision(4)
                    << value << " rad out of range [" << bounds->first << ", " << bounds->second << "]";
            throw can::ValidationError(message.str());
        }
    }

    std::optional<std::pair<double, double>> v1_range(size_t field, double lower, double upper) {
        if (field >= v1_limits.size() || !(lower < upper) || !std::isfinite(upper - lower))
            return std::nullopt;
        return std::pair{lower, (upper - lower) / (field == 0 ? 65535. : 4095.)};
    }

    std::optional<Motion> v1_feedback(const can::Message &frame, const Ranges &ranges) {
        if (!data_frame(frame) || frame.id > 0xff || frame.dlc != 8 ||
            (frame.data[0] != v1::zero_current && frame.data[0] != v1::write_position))
            return std::nullopt;
        const auto raw = counts(frame);
        auto field = [&](size_t i) { return ranges[i].first + raw[i] * ranges[i].second; };
        return Motion{field(0), field(1), field(2)};
    }

    uint32_t quantize(double value, double lo, double hi, unsigned bits) {
        finite(value);
        const auto max = max_count(lo, hi, bits);
        return static_cast<uint32_t>(nearest((std::clamp(value, lo, hi) - lo) / (hi - lo) * max));
    }

    double dequantize(uint32_t raw, double lo, double hi, unsigned bits) {
        return lo + (static_cast<double>(raw) / max_count(lo, hi, bits)) * (hi - lo);
    }

    double p7::feedforward(double delta, double magnitude) {
        if (delta == 0. || magnitude == 0.) return 0.;
        return std::clamp(std::copysign(magnitude, delta), -velocity_limit, velocity_limit);
    }

    can::Message ptm(uint8_t motor, double angle, double velocity, double kp, double kd, double torque) {
        const auto p = quantize(angle, -12.5, 12.5, 16);
        const auto v = quantize(velocity, -p7::velocity_limit, p7::velocity_limit, 12);
        const auto k = quantize(kp, 0, 250, 12);
        const auto d = quantize(kd, 0, 50, 12);
        const auto t = quantize(torque, -50, 50, 12);
        auto frame = packet(motor, 8);
        frame.data = {uint8_t(p >> 8), uint8_t(p), uint8_t(v >> 4), uint8_t((v << 4) | (k >> 8)),
                      uint8_t(k), uint8_t(d >> 4), uint8_t((d << 4) | (t >> 8)), uint8_t(t)};
        return frame;
    }

    can::Message p7_state(uint8_t motor, uint8_t suffix) {
        if (suffix != p7::query && suffix != p7::enable && suffix != p7::disable && suffix != p7::zero)
            throw can::ValidationError("Unsupported P7 state command");
        auto frame = packet(motor, 8);
        std::fill_n(frame.data.begin(), 7, 0xff);
        frame.data[7] = suffix;
        return frame;
    }

    can::Message p7_flash(uint8_t motor, uint8_t index, std::optional<Word> value) {
        auto frame = packet(p7::flash_base + motor, 8);
        frame.data[0] = 0x67;
        frame.data[1] = index;
        if (value)
            std::copy(value->begin(), value->end(), frame.data.begin() + 2);
        frame.data[6] = value ? 0x15 : 0x04;
        frame.data[7] = 0x76;
        return frame;
    }

    std::optional<RegisterReply> flash_reply(uint8_t motor, const can::Message &frame) {
        const auto &d = frame.data;
        if (!data_frame(frame) || frame.id != p7::flash_base + motor || frame.dlc != 8 ||
            d[0] != motor || d[6] != 0 || d[7] != 0xff)
            return std::nullopt;
        return RegisterReply{d[1], {d[2], d[3], d[4], d[5]}};
    }

    std::optional<P7Feedback> p7_feedback(const can::Message &frame) {
        if (!data_frame(frame) || frame.id > 0xff || frame.dlc != 8 || frame.data[0] > 5)
            return std::nullopt;
        const auto [p, v, t] = counts(frame);
        return P7Feedback{{dequantize(p, -12.5, 12.5, 16),
                           dequantize(v, -p7::velocity_limit, p7::velocity_limit, 12),
                           dequantize(t, -50, 50, 12)},
                          frame.data[0], frame.data[6], frame.data[7]};
    }

    Word iq24(double value) {
        finite(value);
        if (value < -128.0 || value > 2147483647.0 / kQ24)
            throw can::ValidationError("Value exceeds the signed IQ24 range");
        const auto raw = static_cast<uint32_t>(nearest(value * kQ24));
        return {uint8_t(raw >> 24), uint8_t(raw >> 16), uint8_t(raw >> 8), uint8_t(raw)};
    }

    Word h75_gain(double value) {
        if (!(0 <= value && value <= std::numeric_limits<int32_t>::max() / kQ24))
            throw can::ValidationError("gain exceeds the nonnegative signed IQ24 range");
        return iq24(value);
    }

    double read_iq24(const Word &value) { return signed_be(value.data(), 4) / kQ24; }

    Word saturated_iq24(double value) {
        finite(value);
        return iq24(std::clamp(value, -128., 2147483647. / kQ24));
    }

    double read_iq8(const uint8_t *data, size_t length) {
        if (!data || !length) throw can::ValidationError("IQ8 payload is empty");
        return signed_be(data, length >= 4 ? 4 : length >= 2 ? 2 : 1) / 256.0;
    }

    double H75Scale::motor_turns(double value, double gear) { return value * gear / kTau; }
    double H75Scale::radians(double turns, double gear) { return turns * kTau / gear; }
    double H75Scale::motor_rpm(double value, double gear) { return value * gear * 60. / kTau; }
    double H75Scale::radians_s(double rpm, double gear) { return rpm * kTau / 60. / gear; }

    double H75Scale::profile_fraction(double value, double gear, double rpm, double compensation) {
        return std::clamp(motor_rpm(value * compensation, gear) / rpm, -1., 1.);
    }

    double H75Scale::profile_value(double fraction, double gear, double rpm, double compensation) {
        return radians_s(fraction * rpm, gear) / compensation;
    }

    H75Scale::H75Scale(double gear, double rpm, double current, double velocity_scale)
        : gear(gear), rpm(rpm), current(current), velocity_scale(velocity_scale) {
        for (double n : {gear, rpm, current, velocity_scale, radians_s(rpm, gear),
                         profile_value(1., gear, rpm, velocity_scale)}) {
            if (!(n > 0 && std::isfinite(n)))
                throw can::ValidationError("Invalid H75 motor scale");
        }
    }

    Word H75Scale::position(double angle) const { return iq24(motor_turns(angle, gear)); }

    std::pair<Word, double> H75Scale::profile(double value, bool velocity) const {
        const double compensation = velocity ? velocity_scale : 1;
        const double limit = profile_value(1., gear, rpm, compensation);
        const double minimum = velocity ? 0 : 1e-4;
        if (!(minimum <= value && value <= limit))
            throw can::ValidationError("Invalid H75 profile value");
        auto word = iq24(profile_fraction(value, gear, rpm, compensation));
        auto effective = [&] { return profile_value(read_iq24(word), gear, rpm, compensation); };
        if (!velocity && effective() < minimum)
            word = iq24(read_iq24(word) + 1 / kQ24);
        if (value > 0 && effective() <= 0)
            throw can::ValidationError("profile value is below the IQ24 resolution");
        return {word, effective()};
    }

    double H75Scale::sensor(uint8_t opcode, const uint8_t *data, size_t length) const {
        if (!data || !length || (opcode != v1::temperature && length < 4))
            throw can::ValidationError("Short H75 sensor payload");
        if (opcode == v1::temperature)
            return read_iq8(data, length);
        const double value = signed_be(data, 4) / kQ24;
        switch (opcode) {
        case v1::current: return value * current;
        case v1::velocity: return radians_s(value * rpm, gear);
        case v1::position: return radians(value, gear);
        default: throw can::ValidationError("Unsupported H75 sensor");
        }
    }

    std::optional<H75MotorFeedback> h75_motor_feedback(const can::Message &frame) {
        if (!data_frame(frame) || frame.id > 0xff || frame.dlc != 8 || frame.data[0] != v1::h75_motion)
            return std::nullopt;
        const auto *d = frame.data.data();
        return H75MotorFeedback{signed_be(d + 1, 3) / 65536.0,
                                signed_be(d + 4, 2) / 16384.0,
                                signed_be(d + 6, 2) / 16384.0};
    }

    std::optional<H75Feedback> H75Scale::feedback(const can::Message &frame) const {
        const auto raw = h75_motor_feedback(frame);
        if (!raw) return std::nullopt;
        return H75Feedback{radians(raw->turns, gear),
                           radians_s(raw->velocity_fraction * rpm, gear),
                           raw->current_fraction * current};
    }

    uint32_t lite_id(uint8_t motor, uint8_t type) {
        if (type > 31)
            throw can::ValidationError("Invalid A7 Lite command type");
        return (uint32_t(type) << 24) | (lite::master_id << 8) | motor;
    }

    can::Message lite_command(uint8_t motor, uint8_t type, bool flag) {
        auto frame = packet(lite_id(motor, type), 8, true);
        switch (type) {
        case 3: break;
        case 4: frame.data[0] = flag; break;
        case 6: frame.data[0] = 1; break;
        case 22: frame.data = {1, 2, 3, 4, 5, 6, 7, 8}; break;
        case 24: frame.data = {1, 2, 3, 4, 5, 6, uint8_t(flag), 0}; break;
        default: throw can::ValidationError("Unsupported A7 Lite command");
        }
        return frame;
    }

    can::Message lite_register(uint8_t motor, uint16_t index, std::optional<Word> value) {
        auto frame = packet(lite_id(motor, value ? 18 : 17), 8, true);
        frame.data[0] = uint8_t(index);
        frame.data[1] = uint8_t(index >> 8);
        if (value)
            std::copy(value->begin(), value->end(), frame.data.begin() + 4);
        return frame;
    }

    std::optional<RegisterReply> lite_reply(uint8_t motor, const can::Message &frame) {
        if (!data_frame(frame, true) || frame.dlc != 8 || frame.id != ((0x11000000u | lite::master_id) | (uint32_t(motor) << 8)))
            return std::nullopt;
        const auto &d = frame.data;
        return RegisterReply{uint16_t(d[0] | (d[1] << 8)), {d[4], d[5], d[6], d[7]}};
    }

    // A7 Lite truncates instead of using the P7 nearest-count mapping.
    double lite::quantize(double value, double lo, double hi, double counts) {
        finite(value);
        if (!(lo < hi) || !std::isfinite(hi - lo) || !(counts >= 0) || !std::isfinite(counts))
            throw can::ValidationError("Invalid A7 Lite field range");
        return std::trunc((std::clamp(value, lo, hi) - lo) * counts / (hi - lo));
    }

    std::optional<size_t> lite::standard_axis(uint8_t motor) {
        if (motor >= 51 && motor <= 57) return motor - 51;
        if (motor >= 61 && motor <= 67) return motor - 61;
        return std::nullopt;
    }

    bool lite::is_feedback(const can::Message &frame) noexcept {
        if (!data_frame(frame, true) || frame.dlc != 8) return false;
        const auto type = frame.id >> 24;
        if (type == report_off) return true;
        if (type != 2 || (frame.id & 0xff) != master_id) return false;
        // Firmware version replies also use Type 2, but the reserved
        // prefix lies outside the A7 Lite joint position range.
        return !(frame.data[0] == 0 && frame.data[1] == 0xc4 && frame.data[2] == 0x56);
    }

    void lite::validate_mit(size_t axis, const MitFields &fields) {
        if (axis >= axis_limits.size()) throw can::ValidationError("Unknown A7 Lite joint");
        static constexpr const char *names[] = {"position", "velocity", "kp", "kd", "torque"};
        for (size_t i = 0; i < fields.size(); ++i) {
            const auto [lo, hi] = axis_limits[axis][i];
            if (lo <= fields[i] && fields[i] <= hi) continue;
            std::ostringstream message;
            message.imbue(std::locale::classic());
            message << "Joint " << axis << " MIT " << names[i] << ' ' << fields[i]
                    << " out of range [" << lo << ", " << hi << ']';
            throw can::ValidationError(message.str());
        }
    }

    std::pair<double, double> lite::hold(double kp, double kd) {
        return {std::max(kp, hold_gains.first), std::max(kd, hold_gains.second)};
    }

    can::Message mit(uint8_t motor, double angle, double velocity, double kp, double kd, double torque) {
        const auto axis = lite::standard_axis(motor);
        if (!axis) throw can::ValidationError("Unknown standalone A7 Lite motor ID");
        return lite::encode_mit(motor, *axis, {angle, velocity, kp, kd, torque});
    }

    can::Message lite::encode_mit(uint8_t motor, size_t axis, const MitFields &values) {
        validate_mit(axis, values);
        const auto field = [&](size_t i) {
            const auto [lo, hi] = axis_limits[axis][i];
            return static_cast<uint16_t>(lite::quantize(values[i], lo, hi, 65535.));
        };
        auto frame = packet(0x01000000u | (uint32_t(field(4)) << 8) | motor, 8, true);
        for (size_t i = 0; i < 4; ++i) {
            const auto n = field(i);
            frame.data[i * 2] = uint8_t(n >> 8);
            frame.data[i * 2 + 1] = uint8_t(n);
        }
        return frame;
    }

    can::Message probe(Drive drive, uint8_t motor) {
        switch (drive) {
        case Drive::A7V1: return command(motor, v1::handshake);
        case Drive::P7V2: return p7_flash(motor, p7::version);
        case Drive::H75: return command(motor, v1::h75_serial);
        case Drive::A7Lite: return lite_register(motor, lite::position);
        }
        throw can::ValidationError("Unknown arm drive");
    }

    bool matches_probe(Drive drive, uint8_t motor, const can::Message &frame) {
        if (drive == Drive::A7Lite) {
            const auto reply = lite_reply(motor, frame);
            return reply && reply->index == lite::position;
        }
        if (drive == Drive::P7V2) {
            const auto reply = flash_reply(motor, frame);
            return reply && reply->index == p7::version;
        }
        if (!data_frame(frame) || frame.id != motor)
            return false;
        return (drive == Drive::A7V1 && frame.dlc >= 5 && frame.data[0] == v1::handshake) ||
               (drive == Drive::H75 && frame.dlc >= 7 && frame.data[0] == v1::h75_serial);
    }
} // namespace linkerbot::arm::protocol
