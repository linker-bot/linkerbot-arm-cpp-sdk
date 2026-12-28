#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/arm_cycle.hpp>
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
        auto version = feedback(51);
        version.data = {0, 0xc4, 0x56, 0, 3, 1, 21, 7};
        check(!state.consume(version, 1) && !state.latest(51), "version reply is not joint feedback");
        const auto cycle = arm::ArmCycle::wire_protocol("a7_lite");
        auto event = cycle.decode(version);
        check(!event.fault && !event.position, "version response changed the fault guard or earned credit");
        event = cycle.decode(feedback(51));
        check(event.fault == true && event.position, "Type2 missing fault or feedback credit");
        const auto first = state.consume(feedback(51), 1).value();
        check(first.type2 && first.type2_count == 1 && first.drive_state == 2 &&
                  first.fault == 5 && first.angle == 12.57 && first.velocity == -20 &&
                  first.temperature == 30 && std::abs(first.torque - 60. / 65535) < 1e-12,
              "Type2 units and state");
        auto report = feedback(51, 24);
        report.id = 0x18803300; // no fault, but not addressed to our master
        report.data[0] = 0;
        event = cycle.decode(report);
        check(!event.fault && !event.position, "foreign Type24 cleared the fault guard or earned credit");
        const auto sample = state.consume(report, 2).value();
        check(!sample.type2 && !sample.addressed_to_master && sample.type2_count == 1 &&
                  sample.fault == first.fault && sample.angle != first.angle,
              "Type24 must not grant Type2 credit");
        report.id |= arm::protocol::lite::master_id;
        event = cycle.decode(report);
        check(event.fault == false && !event.position, "addressed Type24 is status, not Type2 credit");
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

    void offset_codec() {
        // Motor 65 would be J5 in the default layout, here it is J1.
        arm::A7LiteState state(arm::Side::kLeft, 4);
        arm::A7LiteState::Limits limits;
        limits.fill({-1., 1.});
        arm::A7LiteState::MitTargets targets{};
        targets[0] = {20., 5000., 100., 60.};
        const auto frames = state.encode_targets({}, limits, targets);
        check(frames[0].id == 0x01ffff41 &&
              frames[0].data == decltype(frames[0].data){127, 255, 255, 255, 255, 255, 255, 255},
              "Type1 offset must preserve joint index");
        const double vmax[] = {20, 20, 44, 50, 33, 33, 33};
        const auto cycle = arm::ArmCycle::wire_protocol("a7_lite");
        const auto queries = state.report_off_queries();
        for (unsigned i = 0; i < 7; ++i) {
            const auto id = 65 + i;
            const auto frame = feedback(id);
            const auto v = state.consume(frame, 1);
            check(v && v->velocity == -vmax[i], "Type2 offset map");
            const auto direct = arm::A7LiteState::decode_axis(frame, 1, i);
            check(direct && direct->velocity == v->velocity && direct->torque == v->torque,
                  "standalone offset decoder lost the joint context");
            const auto event = cycle.decode(frame);
            check(event.id == static_cast<int>(id) && event.position && (queries[i].id & 0xff) == id,
                  "offset polling and credit IDs disagree");
            const auto reply = state.consume(feedback(65 + i, 24), 2);
            check(reply && !reply->type2 && reply->velocity == -vmax[i],
                  "Type24 acknowledgement range");
        }
        check(arm::A7LiteState::decode(feedback(65), 1).value().velocity == -33. &&
                  !arm::A7LiteState::decode(feedback(68), 1) &&
                  !arm::A7LiteState::decode_axis(feedback(65), 1, 7),
              "ambiguous and invalid standalone IDs must not guess an offset");
        const auto j4 = arm::protocol::lite::encode_mit(68, 3, {0., 50., 5000., 100., 36.});
        check(j4.id == 0x01ffff44 && j4.data == frames[0].data, "nonstandard Type1 J4 range");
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
        {
            arm::ArmDevice device(session, arm::ArmModel::A7Lite, arm::Side::kRight);
            const auto id = device.state().motor_id(0);
            peer->on_request(device.state().queries().front().id, [id](const auto &) {
                auto version = feedback(id);
                version.data = {0, 0xc4, 0x56, 0, 1, 2, 3, 4};
                return std::vector{version, feedback(id)};
            });
            const auto probe = device.begin_lite_status(0, deadline);
            const auto packet = device.finish_lite_status(*probe, deadline);
            check(packet.message.data == feedback(id).data, "status probe mistook version for feedback");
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
    offset_codec();
    shared_session();
}
