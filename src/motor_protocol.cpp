#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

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

        // A7 Lite uses truncation, not the P7 drive's nearest-count mapping.
        uint16_t mit_field(double value, double lo, double hi) {
            finite(value);
            return static_cast<uint16_t>((std::clamp(value, lo, hi) - lo) * 65535.0 / (hi - lo));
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

    can::Message ptm(uint8_t motor, double angle, double velocity, double kp, double kd, double torque) {
        const auto p = quantize(angle, -12.5, 12.5, 16);
        const auto v = quantize(velocity, -10, 10, 12);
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
        return P7Feedback{{dequantize(p, -12.5, 12.5, 16), dequantize(v, -10, 10, 12),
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

    H75Scale::H75Scale(double gear, double rpm, double current, double velocity_scale)
        : gear(gear), rpm(rpm), current(current), velocity_scale(velocity_scale) {
        for (double n : {gear, rpm, current, velocity_scale, rpm * kTau / 60 / gear,
                         rpm * kTau / 60 / gear / velocity_scale}) {
            if (!(n > 0 && std::isfinite(n)))
                throw can::ValidationError("Invalid H75 motor scale");
        }
    }

    Word H75Scale::position(double angle) const { return iq24(angle * gear / kTau); }

    std::pair<Word, double> H75Scale::profile(double value, bool velocity) const {
        const double compensation = velocity ? velocity_scale : 1;
        const double limit = rpm * kTau / 60 / gear / compensation;
        const double minimum = velocity ? 0 : 1e-4;
        if (!(minimum <= value && value <= limit))
            throw can::ValidationError("Invalid H75 profile value");
        auto word = iq24(std::clamp(value * compensation * gear * 60 / kTau / rpm, 0.0, 1.0));
        auto effective = [&] { return read_iq24(word) * rpm * kTau / 60 / gear / compensation; };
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
            return signed_be(data, length >= 4 ? 4 : length >= 2 ? 2 : 1) / 256.0;
        const double value = signed_be(data, 4) / kQ24;
        switch (opcode) {
        case v1::current: return value * current;
        case v1::velocity: return value * rpm * kTau / 60 / gear;
        case v1::position: return value * kTau / gear;
        default: throw can::ValidationError("Unsupported H75 sensor");
        }
    }

    std::optional<H75Feedback> H75Scale::feedback(const can::Message &frame) const {
        if (!data_frame(frame) || frame.id > 0xff || frame.dlc != 8 || frame.data[0] != v1::h75_motion)
            return std::nullopt;
        const auto *d = frame.data.data();
        return H75Feedback{signed_be(d + 1, 3) / 65536.0 * kTau / gear,
                           signed_be(d + 4, 2) * (rpm / 16384) * kTau / 60 / gear,
                           signed_be(d + 6, 2) * (current / 16384)};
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

    can::Message mit(uint8_t motor, double angle, double velocity, double kp, double kd, double torque) {
        const auto t = mit_field(torque, -14, 14);
        auto frame = packet(0x01000000u | (uint32_t(t) << 8) | motor, 8, true);
        size_t i = 0;
        for (auto n : {mit_field(angle, -12.57, 12.57), mit_field(velocity, -33, 33),
                       mit_field(kp, 0, 500), mit_field(kd, 0, 5)}) {
            frame.data[i++] = uint8_t(n >> 8);
            frame.data[i++] = uint8_t(n);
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
