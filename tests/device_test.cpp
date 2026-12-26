#include <linkerbot/arm/arm_cycle.hpp>
#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/trajectory.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/transport/runtime.hpp>

#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace linkerbot;
using namespace std::chrono_literals;
using arm::ArmModel;
using arm::Side;

namespace {
    void check(bool ok, const char *message) {
        if (!ok) throw std::runtime_error(message);
    }

    can::Message reply(ArmModel model, const can::Message &q, bool enabled) {
        auto m = q;
        const auto id = q.id & 0xff;
        if (model == ArmModel::A7Lite) {
            if (q.id >> 24 == 17) {
                m.id = 0x110000fdu | id << 8;
                m.data[4] = 1; // PP
            } else {
                m.id = (enabled ? 0x028000fdu : 0x020000fdu) | id << 8;
                m.data = {0x80, 0, 0x80, 0, 0x80, 0, 1, 44};
            }
        } else if (model == ArmModel::P7 && id % 10 >= 6) {
            if (q.id >= 0x600)
                m.data = {uint8_t(id), 0x0b, 2, 0, 0, 0, 0, 0xff};
            else
                m.data = {uint8_t(enabled), 0x80, 0, 0x80, 0x08, 0, 0, 30};
        } else if (q.data[0] == 0x2b || q.data[0] == 0x55) {
            m.dlc = 2;
            m.data[1] = q.data[0] == 0x2b ? enabled : (model == ArmModel::H75 ? 6 : 5);
        } else if (model == ArmModel::H75) {
            m.dlc = 8;
            m.data = {0x94, 0xff, 0, 0, 0xe0, 0, 0x40, 0};
        } else {
            check(q.data[0] == 6 || q.data[0] == 5 || q.data[0] == 3,
                  "V1 query must be read-only");
            m.dlc = 5;
            m.data[3] = 0x80;
            m.data[4] = 0x3f;
        }
        return m;
    }

    void exercise(ArmModel model, Side side) {
        using namespace transport;
        TransportRuntime runtime;
        ChannelSpec bus;
        bus.key.backend = "fake";
        bus.key.endpoint = "arm-device";
        bus.configuration_fingerprint = "fake";
        can::FakeTransport *peer = nullptr;
        auto session = runtime.open_device(bus, {"arm", {}}, [&] {
            auto fake = std::make_unique<can::FakeTransport>();
            peer = fake.get();
            return fake;
        });
        const auto deadline = Clock::now() + 5s;
        {
            arm::ArmDevice arm(session, model, side);
            auto collect = [&](SendReceipt ticket, size_t count, bool enabled) {
                const auto sent = ticket.wait_until(deadline);
                check(sent.outcome == SendOutcome::dispatched && sent.sent_frames == count,
                      "wrong query/command size");
                const auto batch = peer->sent();
                for (size_t j = batch.size() - count; j < batch.size(); ++j)
                    peer->inject(reply(model, batch[j], enabled));
                for (size_t j = 0; j < count; ++j)
                    check(arm.receive_until(deadline).has_value(), "no valid reply");
            };
            arm::ArmState::Angles target{};
            arm::ArmState::Limits limits;
            limits.fill({-2., 2.});
            const auto blocked = [&] {
                const auto before = peer->sent().size();
                try {
                    (void)arm.set_positions(target, limits, deadline);
                    throw std::runtime_error("unsafe target admitted");
                } catch (const can::FaultedError &) {}
                check(peer->sent().size() == before, "unsafe target was written");
            };
            blocked();
            collect(arm.query(deadline), model == ArmModel::A7 ? 21 : model == ArmModel::P7 ? 17 : 7, false);
            const auto s = arm.state().snapshot().value();
            check(s.sequence == 1 && s.joints[0].motor_id == (side == Side::kLeft ? 61 : 51),
                  "invalid initial sample");
            if (model == ArmModel::H75)
                check(s.joints[6].current == 33. && !s.joints[6].torque &&
                          std::abs(*s.joints[6].angle + 0.06283185307179587) < 1e-9,
                      "wrong H75 units");
            collect(arm.query_status(deadline), 14, false);
            blocked();
            check(arm.request_enable(true, deadline).wait_until(deadline).sent_frames == 7,
                  "enable dispatch");
            blocked(); // Send completion alone isn't enable confirmation.
            collect(arm.query_status(deadline), 14, true);
            if (model == ArmModel::H75) {
                blocked(); // An enable is not permission to move behind closed brakes.
                for (size_t i = 0; i < 2; ++i) {
                    peer->on_request(arm.state().motor_id(i), [model](const can::Message &q) {
                        if (q.data[0] == 0x2b || q.data[0] == 0x55)
                            return std::vector{reply(model, q, true)};
                        if (q.data[0] == 6) {
                            auto measured = q;
                            measured.dlc = 5;
                            measured.data[1] = 1;
                            return std::vector{measured};
                        }
                        return std::vector<can::Message>{};
                    });
                }
                arm.release_h75_brakes(deadline);
                for (size_t i = 0; i < 2; ++i)
                    peer->on_request(arm.state().motor_id(i),
                                     [](const auto &) { return std::vector<can::Message>{}; });
            }
            const auto before = peer->sent().size();
            target[6] = 3;
            try {
                (void)arm.set_positions(target, limits, deadline);
                throw std::runtime_error("joint 7 outside limits");
            } catch (const can::ValidationError &) {}
            check(peer->sent().size() == before, "partial target escaped");
            target[6] = 0;
            check(arm.set_positions(target, limits, deadline).wait_until(deadline).sent_frames == 7,
                  "missing position batch");
            const auto sent = peer->sent();
            check(sent.back().dlc == (model == ArmModel::P7 || model == ArmModel::A7Lite ? 8 : 5),
                  "wrong position format");
            arm::A7LiteState::MitTargets mit;
            if (model == ArmModel::A7Lite) {
                mit[6] = std::array<double, 4>{0.2, 10, 1, 0};
                try {
                    (void)arm.set_positions(target, limits, deadline, 0.5, mit);
                    throw std::runtime_error("MIT command admitted for PP joint");
                } catch (const can::FaultedError &) {}
                check(peer->sent().size() == sent.size(), "partial MIT target escaped");
                const auto id = arm.state().motor_id(6);
                auto mode = reply(model, arm::protocol::lite_register(id, 0x7005), true);
                mode.data[4] = 0;
                peer->inject(mode);
                check(arm.receive_until(deadline).value().mode == 0, "MIT mode confirmation");
                check(arm.set_positions(target, limits, deadline, 0.5, mit)
                              .wait_until(deadline).sent_frames == 7,
                      "missing mixed target");
                const auto mixed = peer->sent();
                check(mixed.back().id >> 24 == 1 && mixed[mixed.size() - 2].id >> 24 == 18,
                      "incorrect MIT and PP mode dispatch");
            }
            const auto prior = peer->sent().size();
            peer->arm_tx_gate();
            try {
                const auto blocker = arm.query_status(deadline);
                check(peer->wait_until_tx_entered(1s), "writer did not enter the barrier");
                const auto first = arm.set_positions(target, limits, deadline, 2, mit);
                const auto second = arm.set_positions(target, limits, deadline, 2, mit);
                const auto disabled = arm.request_enable(false, deadline);
                check(first.result().outcome == SendOutcome::cancelled &&
                          second.result().outcome == SendOutcome::cancelled,
                      "disable must withdraw every unclaimed position batch");
                peer->release_tx_gate();
                check(blocker.wait_until(deadline).sent_frames == 14, "query was interrupted");
                const size_t stop_frames = model == ArmModel::H75 ? 9 : 7;
                check(disabled.wait_until(deadline).sent_frames == stop_frames, "disable dispatch");
                const auto stopped = peer->sent();
                check(stopped.size() == prior + 14 + stop_frames, "position sent after stop request");
                if (model == ArmModel::H75)
                    check(stopped[prior + 14].data[0] == 0xf4 &&
                              stopped[prior + 15].data[0] == 0xf4 &&
                              stopped[prior + 16].data[0] == 0x2a,
                          "brakes must lock before disable");
            } catch (...) {
                peer->release_tx_gate();
                throw;
            }
            blocked();
            for (const auto &frame : arm.state().queries())
                peer->on_request(frame.id, [model](const auto &frame) {
                    return std::vector{reply(model, frame, false)};
                });
            arm.start_polling(0.03);
            const auto until = Clock::now() + (side == Side::kLeft ? 1050ms : 100ms);
            while (Clock::now() < until)
                (void)arm.receive_until(until);
            check(arm.state().snapshot(s.sequence).has_value(), "no periodic feedback");
            arm.stop_polling();
            arm.start_feedback_polling(50., 0., 0.);
            const auto sampled = arm.read_feedback(deadline);
            check(sampled.sequence > s.sequence, "Hz polling did not return a complete fresh sample");
            arm.start_feedback_polling(0., 0., 0.);
            arm.start_polling(0.03); // destructor must release an active plan
        }
        {
            arm::ArmDevice reopened(session, model, side);
            check(reopened.query(deadline).wait_until(deadline).outcome == SendOutcome::dispatched,
                  "route not reusable after arm destruction");
            while (Clock::now() < deadline && !reopened.state().snapshot())
                (void)reopened.receive_until(deadline);
            check(reopened.state().snapshot().has_value(), "second arm failed to drain replies");
        }
        session->close_until(deadline);
        check(runtime.active_devices(bus.key) == 0, "device retained after close");
    }

    void exercise_queued_feedback() {
        using namespace transport;
        TransportRuntime runtime;
        ChannelSpec channel;
        channel.key.backend = "fake";
        channel.key.endpoint = "queued-feedback";
        channel.configuration_fingerprint = "fake";
        can::FakeTransport *peer{};
        auto other = runtime.open_device(channel, {"other", {}}, [&] {
            auto transport = std::make_unique<can::FakeTransport>();
            peer = transport.get();
            return transport;
        });
        auto session = runtime.open_device(channel, {"arm", {}}, [&] {
            throw std::runtime_error("arm must share the existing channel");
            return std::unique_ptr<can::CANTransport>{};
        });
        arm::ArmDevice arm(session, ArmModel::A7Lite, Side::kLeft);
        const auto queries = arm.state().queries();
        for (size_t i = 0; i + 1 < queries.size(); ++i)
            peer->on_request(queries[i].id, [](const auto &query) {
                return std::vector{reply(ArmModel::A7Lite, query, false)};
            });

        const auto deadline = Clock::now() + 1s;
        peer->arm_tx_gate();
        can::Message unrelated;
        unrelated.id = 0x777;
        unrelated.dlc = 1;
        const auto blocker = other->submit({{unrelated}});
        const auto blocked = peer->wait_until_tx_entered(200ms);
        auto read = std::async(std::launch::async, [&] { return arm.read_feedback(deadline); });
        const auto ready_by = Clock::now() + 200ms;
        while (!session->health().pending_fifo && Clock::now() < ready_by)
            std::this_thread::sleep_for(1ms);
        const bool queued = session->health().pending_fifo != 0;
        peer->inject(reply(ArmModel::A7Lite, queries.back(), false));
        while (!arm.inbox()->health().pending && Clock::now() < ready_by)
            std::this_thread::sleep_for(1ms);
        const bool received = arm.inbox()->health().pending == 1;
        peer->release_tx_gate();
        check(blocked && queued && received, "did not stage feedback before the arm send claim");
        check(blocker.wait_until(deadline).sent_frames == 1, "fixture blocker did not send");
        try {
            (void)read.get();
            throw std::runtime_error("an unsolicited pre-claim report filled the missing seventh axis");
        } catch (const can::TimeoutError &) {}

        peer->on_request(queries.back().id, [](const auto &query) {
            return std::vector{reply(ArmModel::A7Lite, query, false)};
        });
        check(arm.read_feedback(Clock::now() + 1s).joints.back().motor_id == 67,
              "fresh seven-axis feedback did not recover");
    }

    void exercise_status_reply_deadline() {
        using namespace transport;
        TransportRuntime runtime;
        ChannelSpec channel;
        channel.key.backend = "fake";
        channel.key.endpoint = "status-deadline";
        channel.configuration_fingerprint = "fake";
        can::FakeTransport *peer{};
        auto session = runtime.open_device(channel, {"arm", {}}, [&] {
            auto fake = std::make_unique<can::FakeTransport>();
            peer = fake.get();
            return fake;
        });
        arm::ArmDevice arm(session, ArmModel::A7Lite, Side::kLeft);
        const auto request = arm.state().queries().front();
        peer->on_request(request.id, [](const auto &query) {
            return std::vector{reply(ArmModel::A7Lite, query, false)};
        });
        const auto deadline = Clock::now() + 1s;

        auto probe = arm.begin_lite_status(0, deadline);
        auto packet = arm.inbox()->receive_until(deadline);
        check(packet.has_value(), "no response staged for the status deadline");
        try {
            // Finishing later is legitimate in an all-axis round, but a
            // buffered response must still have arrived inside its budget.
            (void)arm.finish_lite_status(*probe, packet->received_at - 1ns);
            throw std::runtime_error("a late buffered status was accepted");
        } catch (const can::TimeoutError &) {}

        probe = arm.begin_lite_status(0, deadline);
        packet = arm.inbox()->receive_until(deadline);
        check(packet.has_value(), "no response staged for the next status probe");
        const auto observed = arm.finish_lite_status(*probe, packet->received_at);
        check(observed.received_order == packet->received_order,
              "a buffered response that met the deadline was lost");
    }

    void motion() {
        auto [p, v] = arm::planning::limit_stream_target({0, 0}, {0, 0.4}, {1, -1}, {1, 1}, {1, 1}, 0.1);
        check(std::abs(v[0] - 0.1) < 1e-9 && std::abs(v[1] - 0.3) < 1e-9 && p[1] > 0,
              "target reversal must brake before changing direction");
    }

} // namespace

int main() {
    {
        arm::ArmState h75(ArmModel::H75, Side::kLeft);
        can::Message temperature{};
        temperature.id = 61;
        temperature.data = {0x5f, 25, 0};
        temperature.dlc = 3;
        const auto sample = h75.consume(temperature, 1.);
        check(sample && sample->temperature == 25., "H75 temperature missing");
        temperature.data[1] = 80;
        for (auto dlc : {4, 6, 7}) {
            temperature.dlc = dlc;
            check(!h75.consume(temperature, 2.), "H75 accepted a malformed temperature");
        }
        const auto latest = h75.latest(0);
        check(latest.received_at_s == 1. && latest.temperature == 25., "malformed reply changed H75 state");
    }
    {
        using Plan = arm::FeedbackPlan;
        const auto lite = Plan::from_rates(ArmModel::A7Lite, 100, 0, 200);
        check(lite.combined == .005 && lite.registers.empty(), "Type2 must reuse temperature");
        const auto slow = Plan::from_rates(ArmModel::H75, 200, 100, 1);
        check(slow.separate && slow.registers == Plan::Registers{{0x5f, 1.}},
              "H75 duplicate current poll");
        const arm::ArmState h75(ArmModel::H75, Side::kLeft);
        const auto fast = Plan::from_rates(ArmModel::H75, 200, 400, 0);
        const auto reads = Plan::requests(h75, 67, fast.combined, fast.registers, .005, 1);
        check(reads.size() == 2 && std::get<3>(reads[0]).data[0] == 0x94 &&
                  std::get<3>(reads[1]).data[0] == 0x04 && std::get<1>(reads[1]) == .0025,
              "H75 faster current read must remain independent");
        const arm::ArmState p7(ArmModel::P7, Side::kRight);
        const auto idle = Plan::requests(p7, 57, {}, {}, {}, 1);
        check(idle.size() == 1 && std::get<4>(idle.front()) == transport::axis::Poll::watchdog,
              "idle wrist must not poll FA");
        const auto extra = Plan::requests(p7, 56, .005, {}, .01, 1);
        check(extra.size() == 2 && std::get<1>(extra[1]) == .01 &&
                  std::get<3>(extra[1]).data[7] == 0xfa && !std::get<5>(extra[1]),
              "P7 wrist must poll only the extra FA rate");
    }
    motion();
    exercise_queued_feedback();
    exercise_status_reply_deadline();
    for (auto model : {ArmModel::A7, ArmModel::A7Lite, ArmModel::P7, ArmModel::H75})
        for (auto side : {Side::kLeft, Side::kRight})
            exercise(model, side);
}
