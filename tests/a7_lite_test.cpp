#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/transport/runtime.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace linkerbot;
using namespace std::chrono_literals;

namespace {
    void check(bool value, const char *failure) {
        if (!value)
            throw std::runtime_error(failure);
    }

    can::Message feedback(uint32_t id, uint32_t type = 2) {
        can::Message frame;
        frame.is_extended = true;
        frame.id = type << 24 | 0x850000 | (id << 8) | 0xfd;
        frame.dlc = 8;
        frame.data = {0xff, 0xff, 0, 0, 0x80, 0, 0x01, 0x2c};
        return frame;
    }

    void positions() {
        arm::A7LiteState state(arm::Side::kLeft);
        arm::A7LiteState::Limits limits;
        limits.fill({-1.0, 1.0});
        arm::A7LiteState::Angles angles{-1., 0., 0.5, 0., 0., 0., 1.};
        const auto frames = state.encode_positions(angles, limits);
        for (size_t i = 0; i < frames.size(); ++i) {
            const auto &frame = frames[i];
            check(frame.is_extended && !frame.is_fd && frame.dlc == 8 &&
                      frame.id == 0x1200fd3d + i,
                  "left motor addressing");
            check(frame.data[0] == 0x16 && frame.data[1] == 0x70 && !frame.data[2] &&
                      !frame.data[3],
                  "loc_ref register");
        }
        check(frames[0].data[6] == 0x80 && frames[0].data[7] == 0xbf &&
                  frames[2].data[6] == 0 && frames[2].data[7] == 0x3f,
              "IEEE754 little endian");
        const auto invalid = [&] {
            try {
                (void)state.encode_positions(angles, limits);
                throw std::runtime_error("invalid seventh position accepted");
            } catch (const can::ValidationError &) {}
        };
        constexpr auto inf = std::numeric_limits<double>::infinity();
        constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
        limits[6] = {nan, 1};
        invalid();
        limits[6] = {1, -1};
        invalid();
        limits[6] = {1, 1};
        (void)state.encode_positions(angles, limits);
        angles[6] = 1.1;
        invalid();
        limits[6] = {-inf, inf};
        (void)state.encode_positions(angles, limits);
        for (const double value : {nan, inf, 1e100}) {
            angles[6] = value;
            invalid();
        }
    }

    void decoding() {
        arm::A7LiteState state(arm::Side::kRight);
        auto bad = feedback(51);
        bad.id ^= 1;
        check(!state.consume(bad, 1), "foreign Type2");
        bad = feedback(51);
        bad.is_fd = true;
        check(!state.consume(bad, 1), "FD");
        bad = feedback(51);
        bad.is_rx = false;
        check(!state.consume(bad, 1), "TX echo");
        bad = feedback(51);
        bad.dlc = 7;
        check(!state.consume(bad, 1) && !state.consume(feedback(61), 1) &&
                  !state.consume(feedback(51, 17), 1) && !state.latest(51),
              "unknown or malformed frames should not populate the cache");
        const auto first = state.consume(feedback(51), 1).value();
        check(first.type2 && first.type2_count == 1 && first.drive_state == 2 &&
                  first.fault == 5 && first.angle == 12.57 && first.velocity == -33 &&
                  first.temperature == 30 && std::abs(first.torque - 14. / 65535) < 1e-12,
              "Type2 units and state");
        auto report = feedback(51, 24);
        report.id &= ~0xffu;
        report.data[0] = 0;
        const auto sample = state.consume(report, 2).value();
        check(!sample.type2 && !sample.addressed_to_master && sample.type2_count == 1,
              "Type24 must not grant Type2 credit");
        check(!state.consume(feedback(51), 1) && !state.snapshot(), "late or incomplete state");
        for (uint8_t id = 52; id <= 57; ++id)
            state.consume(feedback(id), 3);
        const auto snapshot = state.snapshot().value();
        check(snapshot.sequence == 1 && snapshot.captured_at_s == 2 &&
                  snapshot.joints[0].angle == sample.angle,
              "snapshot oldest reception and most recent value");
        state.consume(feedback(51), 2);
        for (uint8_t id = 52; id <= 57; ++id)
            state.consume(feedback(id), 4);
        check(!state.snapshot(1), "repeated timestamp counted as a new sample");
        state.consume(feedback(51), 5);
        check(state.snapshot(1)->sequence == 2, "fresh complete snapshot");
        state.restart_snapshots();
        check(state.snapshot()->sequence == 1 && state.snapshot()->captured_at_s == 4,
              "lazy snapshot seed");
    }

    void shared_session() {
        transport::TransportRuntime runtime;
        transport::ChannelSpec bus;
        bus.key.backend = "fake";
        bus.key.endpoint = "a7-lite-test";
        bus.configuration_fingerprint = "fake";
        can::FakeTransport *peer = nullptr;
        auto factory = [&] {
            auto fake = std::make_unique<can::FakeTransport>();
            peer = fake.get();
            for (uint32_t id = 51; id <= 57; ++id) {
                fake->on_request(0x1800fd00 | id, [id](const can::Message &) {
                    return std::vector<can::Message>{feedback(id)};
                });
            }
            return fake;
        };
        auto session = runtime.open_device(bus, {"arm", {}}, factory);
        auto hand = runtime.open_device(bus, {"hand", {}}, factory);
        auto inbox = hand->subscribe_routes({{0x28, false}});
        const auto deadline = transport::Clock::now() + 2s;
        {
            arm::A7Lite device(session, arm::Side::kRight);
            check(device.query(deadline).wait_until(deadline).outcome ==
                      transport::SendOutcome::dispatched,
                  "query dispatch");
            const auto writes = peer->sent();
            check(writes.size() == 7, "one query per joint");
            for (const auto &query : writes) {
                check(query.data == decltype(query.data){1, 2, 3, 4, 5, 6, 0, 0},
                      "query must be volatile report OFF");
                check(device.receive_until(deadline).has_value(), "missing reply");
            }
            check(device.state().snapshot().has_value(), "device did not collect all replies");
            check(!device.receive_until(transport::Clock::now()), "duplicate reply");
        }
        auto reclaimed = session->subscribe_rules({{51u << 8, 0xff00, true}});
        session->close_until(deadline);
        can::Message reply;
        reply.id = 0x28;
        peer->inject(reply);
        check(inbox->receive_until(deadline).has_value(), "arm teardown closed the hand");
        hand->close_until(deadline);
        check(runtime.active_devices(bus.key) == 0, "device session leak");
    }
} // namespace

int main() {
    positions();
    decoding();
    shared_session();
}
