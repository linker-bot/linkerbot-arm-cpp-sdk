#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace linkerbot;
using namespace linkerbot::arm::protocol;

namespace {
    void check(bool value, const char *message) {
        if (!value)
            throw std::runtime_error(message);
    }

    void payload(const can::Message &frame, std::initializer_list<uint8_t> expected) {
        check(frame.dlc == expected.size() && std::equal(expected.begin(), expected.end(), frame.data.begin()) &&
                  !frame.is_fd && frame.format == can::FrameFormat::kClassic,
              "unexpected classic CAN payload");
    }

    void test_v1() {
        const auto velocity_range = v1_range(1, -2, 2);
        check(velocity_range && velocity_range->first == -2 && velocity_range->second == 4. / 4095.,
              "12-bit velocity range");
        check(!v1_range(0, 2, -2) && !v1_range(1, -2, std::numeric_limits<double>::infinity()),
              "invalid packed calibration");
        auto position = write(51, 0x0a, float_word(-1.25));
        check(position.id == 51 && !position.is_extended, "unexpected V1 address");
        payload(position, {0x0a, 0, 0, 0xa0, 0xbf});
        payload(command(51, 0x2a, 0), {0x2a, 0});
        auto input = command(51, 8);
        input.dlc = 8;
        input.data = {8, 0x01, 0x00, 0x80, 0x0f, 0xff};
        Ranges calibration{{{-1, 0.5}, {-32, 0.125}, {0, 2}}};
        auto sample = v1_feedback(input, calibration);
        check(sample && sample->position == 127 && sample->velocity == 224 &&
                  sample->torque == 8190, "per-axis V1 ranges");
        input.is_rx = false;
        check(!v1_feedback(input, calibration), "V1 accepted a transmit echo");
    }

    void test_p7() {
        payload(ptm(66, 0, 0, 15, 4, 0), {0x80, 0, 0x80, 0, 0xf6, 0x14, 0x88, 0});
        payload(p7_state(66, 0xfa), {255, 255, 255, 255, 255, 255, 255, 0xfa});
        auto reply = probe(Drive::P7V2, 66);
        check(reply.id == 0x642 && !reply.is_extended, "P7 Flash address");
        payload(reply, {0x67, 0x0a, 0, 0, 0, 0, 4, 0x76});
        check(!flash_reply(66, reply), "Flash read request is not its own reply");
        reply.data = {66, 10, 4, 3, 2, 1, 0, 255};
        check(matches_probe(Drive::P7V2, 66, reply) && !matches_probe(Drive::P7V2, 67, reply),
              "P7 Flash correlation");
        reply.id = 66;
        reply.data = {1, 0, 0, 0xff, 0xff, 0xff, 4, 31};
        auto state = p7_feedback(reply);
        check(state && state->motion.position == -12.5 && state->motion.velocity == 10 &&
                  state->motion.torque == 50 && state->fault == 4 && state->temperature == 31, "PTM decode");
        reply.data[0] = 6;
        check(!p7_feedback(reply), "P7 invalid status accepted");
    }

    void test_h75() {
        const H75Scale scale(50, 3000, 22, 2);
        const auto pi = std::acos(-1.0);
        check(scale.position(-pi) == Word{0xe7, 0, 0, 0}, "H75 negative position");
        const auto profile = scale.profile(pi / 2, true);
        check(profile.first == Word{0, 0x80, 0, 0} && std::abs(profile.second - pi / 2) < 1e-12,
              "H75 velocity compensation");
        auto reply = command(61, 0x94);
        reply.dlc = 8;
        reply.data = {0x94, 0xff, 0, 0, 0xe0, 0, 0x40, 0};
        const auto state = scale.feedback(reply);
        check(state && std::abs(state->position + pi / 25) < 1e-12 &&
                  std::abs(state->velocity + pi) < 1e-12 && state->current == 22, "H75 signed 24/16-bit");
        const uint8_t temp[] = {0xf8, 0x80};
        check(scale.sensor(0x5f, temp, 2) == -7.5, "H75 temperature");
        check(iq24(-1.5 / 16777216) == iq24(-2.5 / 16777216), "IQ24 ties must round to even");
    }

    void test_lite() {
        const auto hold = mit(61, 0, 0, 0, 0, 0);
        check(hold.id == 0x017fff3d && hold.is_extended, "Lite torque ID");
        payload(hold, {0x7f, 0xff, 0x7f, 0xff, 0, 0, 0, 0});
        auto reply = probe(Drive::A7Lite, 61);
        check(reply.id == 0x1100fd3d && reply.is_extended, "Lite probe ID");
        reply.id = 0x11003dfd;
        check(matches_probe(Drive::A7Lite, 61, reply), "Lite Type17 register");
        reply.id |= 1 << 16;
        check(!lite_reply(61, reply), "Lite Type17 error status");
        reply.id &= ~(1 << 16);
        reply.is_fd = true;
        check(!lite_reply(61, reply), "Lite accepted FD data");
        try {
            mit(61, std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0);
            check(false, "non-finite target must not be transmitted");
        } catch (const can::ValidationError &) {
        }
    }
} // namespace

int main() {
    test_v1();
    test_p7();
    test_h75();
    test_lite();
}
