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

    void exercise_pro(Side side) {
        using namespace transport;
        TransportRuntime runtime;
        ChannelSpec bus;
        bus.key.backend = "fake";
        bus.key.endpoint = "h75-pro";
        bus.configuration_fingerprint = "fake";
        bus.scheduling.max_batch_frames = 32; // Matches the Python SDK profile.
        can::FakeTransport *peer{};
        auto session = runtime.open_device(bus, {"arm", {}}, [&] {
            auto fake = std::make_unique<can::FakeTransport>();
            peer = fake.get();
            return fake;
        });
        const auto first = side == Side::kLeft ? 61u : 51u;
        const auto last = first + 6;
        const auto deadline = Clock::now() + 2s;
        {
            arm::ArmDevice pro(session, ArmModel::H75Pro, side);
            for (auto id = first; id <= last; ++id) {
                peer->on_request(id, [last](const can::Message &q) {
                    check(q.dlc == 1 && !q.is_extended && !q.is_fd, "Pro attempted a write");
                    auto r = q;
                    const auto op = q.data[0];
                    r.dlc = 3;
                    switch (op) {
                    case 0x94: r.dlc = 8; r.data = {op, 0xff, 0, 0, 0xe0, 0, 0x20, 0}; break;
                    case 0x2b: r.dlc = 2; r.data[1] = 1; break; // Even externally enabled drives must stay read-only.
                    case 0x55: r.dlc = 2; r.data[1] = 6; break;
                    case 0x53: r.data[1] = q.id == last ? 40 : 45; break;
                    case 0x45: r.data[1] = 192; break;
                    case 0x5f: r.data[1] = 24; break;
                    case 0x60: r.data[1] = 33; break;
                    case 0xff:
                        if (q.id == last) {
                            r.dlc = 5;
                            r.data[3] = 0xab;
                        } else {
                            r.data[2] = 0xcd;
                        }
                        break;
                    default: throw std::runtime_error("unexpected Pro opcode");
                    }
                    return std::vector{r};
                });
            }
            check(peer->sent().empty(), "opening Pro emitted CAN frames");
            const auto initial = pro.read_feedback(deadline);
            const auto &axis = initial.joints.back();
            constexpr double pi = 3.141592653589793;
            const auto j2_zero = side == Side::kLeft ? -29.630126953125 : 29.575881958007812;
            check(axis.motor_id == last && axis.angle && axis.velocity &&
                      std::abs(*axis.angle + 2 * pi / 100.) < 1e-10 &&
                      std::abs(*axis.velocity + pi) < 1e-10 &&
                      initial.joints[1].angle &&
                      std::abs(*initial.joints[1].angle - (-1. - j2_zero) * 2 * pi / 100.) < 1e-10 &&
                      axis.h75_pro->motor_turns == -1. && axis.h75_pro->velocity_fraction == -.5 &&
                      axis.current == 22.5,
                  "Pro read must return calibrated angles and speed while preserving motor units");
            const auto info = pro.read_diagnostics(deadline);
            check(info.front().enabled == true && info.front().mode == 6 &&
                      info.front().temperature == 24. && info.front().h75_pro->driver_temperature_c == 33. &&
                      info.front().h75_pro->bus_voltage_v == 48.,
                  "Pro diagnostics did not preserve the drive state or units");
            check(info.front().h75_pro->alarm_bytes == 2 && info.front().h75_pro->alarm[1] == 0xcd &&
                      info.back().h75_pro->alarm_bytes == 4 && info.back().h75_pro->alarm[2] == 0xab &&
                      !info.front().fault && !info.back().fault,
                  "Do not infer a fault mask from the Pro alarm body");
            const auto ranged = pro.read_feedback(deadline);
            check(ranged.sequence > initial.sequence && ranged.joints.back().current == 20. &&
                      ranged.joints.front().current == 22.5,
                  "Updated current scale must be per axis");
            const auto start = peer->sent().size();
            check(pro.read_h75_pro_temperatures(deadline).back() == 24. &&
                      peer->sent().size() == start + 7,
                  "Reading temperatures should request just one register per joint");
            check(pro.read_h75_pro_currents(deadline).back() == 20. &&
                      std::abs(pro.read_h75_pro_velocities(deadline).front() + pi) < 1e-10,
                  "Pro field reads must preserve current scale and calibrated velocity");

            const auto before = peer->sent().size();
            const auto reject = [](auto command) {
                try {
                    command();
                    throw std::runtime_error("Pro accepted a control call");
                } catch (const can::FaultedError &) {}
            };
            reject([&] { (void)pro.request_enable(true, deadline); });
            reject([&] { (void)pro.request_enable(false, deadline); });
            reject([&] { (void)pro.set_positions({}, {}, deadline); });
            reject([&] { (void)pro.state().encode_positions({}, {}); });
            reject([&] { pro.write_h75_brake(0, true, deadline); });
            reject([&] { pro.write_maintenance(0, arm::protocol::Maintenance::CalibrateZero, 100ms); });
            pro.shutdown_h75_pro(deadline);
            check(peer->sent().size() == before, "a Pro control frame escaped");

            peer->on_request(last, [](const auto &) { return std::vector<can::Message>{}; });
            try {
                (void)pro.read_diagnostics(Clock::now() + 50ms);
                throw std::runtime_error("stale Pro diagnostics returned after an axis stopped replying");
            } catch (const can::TimeoutError &) {}
        }
        session->close_until(deadline);
    }

    void exercise_pro_control(Side side) {
        using namespace transport;
        namespace wire = arm::protocol;
        namespace reg = wire::v1;
        struct Drive {
            bool enabled = false;
            uint8_t mode = 1;
            wire::Word position = wire::iq24(-.1234567);
        };
        std::array<Drive, 7> drives;
        std::atomic<bool> alarm{false};
        std::atomic<bool> lose_enable_at_start{false}, stream_started{false};
        std::atomic<int> alarm_sweeps_to_disable{0};
        std::atomic<uint8_t> mute_during_motion{0};
        TransportRuntime runtime;
        ChannelSpec bus;
        bus.key.backend = "fake";
        bus.key.endpoint = "h75-pro-control";
        bus.configuration_fingerprint = "fake";
        can::FakeTransport *peer = nullptr;
        auto session = runtime.open_device(bus, {"pro", {}}, [&] {
            auto fake = std::make_unique<can::FakeTransport>();
            peer = fake.get();
            return fake;
        });
        {
            arm::ArmDevice pro(session, ArmModel::H75Pro, side);
            const auto deadline = [] { return Clock::now() + 2s; };
            const auto original = drives[0].position;
            for (size_t i = 0; i < drives.size(); ++i)
                peer->on_request(pro.state().motor_id(i), [&, i](const auto &q) {
                    auto &axis = drives[i];
                    const auto op = q.data[0];
                    if (i == 6 && op == mute_during_motion && stream_started)
                        return std::vector<can::Message>{};
                    if (op == reg::position && i == 6 && lose_enable_at_start.exchange(false)) {
                        const auto first = pro.state().motor_id(0);
                        return std::vector{wire::command(first, reg::read_enabled, 0),
                                           wire::command(first, reg::read_enabled, 1),
                                           wire::write(q.id, op, axis.position)};
                    }
                    if (op == reg::position) return std::vector{wire::write(q.id, op, axis.position)};
                    if (op == reg::h75_motion) {
                        auto reply = wire::command(q.id, op);
                        reply.dlc = 8;
                        std::copy_n(axis.position.begin(), 3, reply.data.begin() + 1);
                        return std::vector{reply};
                    }
                    if (op == reg::read_enabled) return std::vector{wire::command(q.id, op, axis.enabled)};
                    if (op == reg::read_mode) return std::vector{wire::command(q.id, op, axis.mode)};
                    if (op == reg::h75_alarm) {
                        auto res = wire::command(q.id, op);
                        res.dlc = 3;
                        if (i == 6) {
                            res.data[1] = alarm.load();
                            if (alarm_sweeps_to_disable > 0 && --alarm_sweeps_to_disable == 0) {
                                drives[0].enabled = false;
                                return std::vector{wire::command(pro.state().motor_id(0), reg::read_enabled, 0), res};
                            }
                        }
                        return std::vector{res};
                    }
                    if (op == reg::write_mode) axis.mode = q.data[1];
                    if (op == reg::write_enabled) axis.enabled = q.data[1] == 1;
                    if (op == reg::write_position) {
                        if (pro.h75_pro_moving()) stream_started = true;
                        if (axis.enabled)
                            axis.position = {q.data[1], q.data[2], q.data[3], q.data[4]};
                        if (side == Side::kLeft) return std::vector{wire::command(q.id, op, 0)};
                    }
                    return std::vector<can::Message>{};
                });
            std::array<arm::ControlMode, 7> pp;
            pp.fill(arm::ControlMode::PP);
            pro.configure_modes(pp, deadline());
            pro.enable_checked(deadline());
            auto writes = [&] {
                auto frames = peer->sent();
                frames.erase(std::remove_if(frames.begin(), frames.end(),
                    [](const auto &m) { return m.dlc == 1; }), frames.end());
                return frames;
            };
            const auto frames = writes();
            const auto check_batch = [&](size_t begin, uint8_t op, uint8_t byte) {
                for (size_t i = 0; i < 7; ++i) {
                    const auto &frame = frames.at(begin + i);
                    check(frame.id == pro.state().motor_id(i) && frame.data[0] == op &&
                              frame.data[1] == byte, "Pro writes are not ordered across all seven axes");
                    if (op == reg::write_position)
                        check(std::equal(original.begin(), original.end(), frame.data.begin() + 1),
                              "Pro hold modified the original IQ24 word");
                }
            };
            check(frames.size() == 49, "unexpected Pro enable writes");
            check_batch(0, reg::write_mode, 6);
            check_batch(7, reg::brake, 0);
            check_batch(14, reg::write_mode, 3);
            check_batch(21, reg::write_position, original[0]);
            check_batch(28, reg::write_enabled, 1);
            check_batch(35, reg::write_position, original[0]);
            check_batch(42, reg::brake, 1);
            auto replies = pro.h75_pro_target_replies();
            check(replies.back() == (side == Side::kLeft ? std::optional<uint8_t>(0) : std::nullopt),
                  "Pro position replies are optional diagnostics");
            try {
                pro.disable_checked(Clock::now() + 120ms);
                throw std::runtime_error("Pro disabled without its brake settling time");
            } catch (const can::TimeoutError &) {}
            check(writes().size() == frames.size(), "short disable issued a partial transition");

            arm::H75ProCalibration calibration;
            calibration.motor_turns_per_joint_turn.fill(-100.);
            calibration.motor_zero_turns.fill(wire::read_iq24(original));
            pro.set_h75_pro_calibration(calibration, deadline());
            check(pro.read_h75_pro_positions(deadline(), true) == arm::ArmState::Angles{},
                  "Pro calibrated zero conversion");
            arm::ArmState::Angles goal{};
            goal[0] = .02;
            arm::ArmState::Limits limits;
            limits.fill({-1, 1});
            alarm = true;
            const auto status = pro.h75_pro_enable_state(true, deadline());
            check(status.first.back().enabled == true && status.first.back().h75_pro->has_alarm(),
                  "Pro refresh lost the independent drive alarm");
            peer->inject(wire::command(pro.state().motor_id(6), reg::read_enabled, 1));
            check(pro.receive_until(deadline()).has_value(), "missing healthy enable reply");
            try {
                (void)pro.set_h75_pro_targets({{7, .01}}, limits, false, deadline());
                throw std::runtime_error("a healthy enable reply cleared the drive alarm");
            } catch (const can::FaultedError &) {}
            alarm = false;
            check(!pro.h75_pro_enable_state(true, deadline()).first.back().h75_pro->has_alarm(),
                  "Pro alarm did not clear after a clean alarm reply");
            lose_enable_at_start = true;
            try {
                pro.move_h75_pro_j(goal, limits, deadline());
                throw std::runtime_error("Pro ignored an enable edge while sampling the motion start");
            } catch (const can::FaultedError &) {}
            check(!stream_started && !pro.h75_pro_moving(), "Pro published a target after losing enable");
            pro.release_h75_brakes(deadline());
            pro.move_h75_pro_j(goal, limits, deadline());
            check(std::abs(pro.read_h75_pro_positions(deadline(), true)[0] - goal[0]) < 1e-7,
                  "Pro MoveJ final angle with negative calibration");
            const auto old_epoch = pro.h75_pro_motion_epoch();
            pro.emergency_stop_h75_pro(deadline());
            check(pro.h75_pro_software_stopped(), "Software stop was not latched");
            const auto held = writes().size();
            try {
                (void)pro.set_h75_pro_targets({{1, .01}}, limits, false, deadline());
                throw std::runtime_error("Software stop accepted a direct target");
            } catch (const can::FaultedError &) {}
            (void)pro.read_feedback(deadline());
            pro.resume_h75_pro(deadline());
            check(!pro.h75_pro_software_stopped() && writes().size() == held, "Resume replayed a command");
            try {
                (void)pro.set_h75_pro_targets({{1, .01}}, limits, false, deadline(), old_epoch);
                throw std::runtime_error("Pre-stop direct target escaped after resume");
            } catch (const can::FaultedError &) {}
            const auto queued = pro.h75_pro_motion_epoch();
            pro.stop_h75_pro_motion(deadline());
            const auto before = writes().size();
            goal[0] = .01;
            try {
                pro.move_h75_pro_j(goal, limits, deadline(), {}, queued);
                throw std::runtime_error("queued MoveJ restarted after a stop");
            } catch (const can::FaultedError &) {}
            namespace planning = arm::planning;
            for (const auto &speed : {planning::Joints{0.}, planning::Joints{1., 1.}, planning::Joints{1e-9},
                                      planning::Joints{.1, .1, .1, .1, .1, .1, 2.1}}) {
                try {
                    pro.move_h75_pro_j(goal, limits, deadline(), {speed, {}, {}});
                    throw std::runtime_error("invalid or unbounded MoveJ accepted");
                } catch (const can::ValidationError &) {}
            }
            check(writes().size() == before && !pro.h75_pro_moving(), "rejected moves sent targets");
            planning::Profiles profiles{planning::Joints(7, .3), {.32}, {.19}};
            profiles[0][0] = .03;
            pro.move_h75_pro_j(goal, limits, deadline(), profiles, pro.h75_pro_motion_epoch());
            const auto moved = writes();
            std::vector<planning::Joints> sent;
            for (size_t i = before; i < moved.size(); ++i) {
                const auto &f = moved[i];
                if (f.data[0] != reg::write_position || f.id != pro.state().motor_id(0)) continue;
                const auto turns = wire::read_iq24({f.data[1], f.data[2], f.data[3], f.data[4]});
                sent.push_back({wire::H75Scale::radians(turns - calibration.motor_zero_turns[0], -100.)});
            }
            check(!sent.empty() && std::abs(sent.back()[0] - .01) < 1e-7, "profiled MoveJ missed its goal");
            const auto peak = planning::peaks({.02}, sent, .025);
            check(peak[0][0] <= .03001 && peak[1][0] <= .3201 && peak[2][0] <= .1901,
                  "MoveJ did not apply joint speed and independent ramp limits");
#ifdef LINKERBOT_ARM_HAS_KINEMATICS
            // Seven coaxial axes allow a pure rotation with a known total angle.
            const planning::Kinematics wrist(
                std::vector<planning::Twist>(7, {0, 0, 0, 0, 0, 1}), planning::pose_transform({}));
            const planning::Pose from{0, 0, 0, 0, 0, .01}, to{0, 0, 0, 0, 0, .035};
            const planning::LineRates rates{.1, .2, .2, .8};
            try {
                pro.move_h75_pro_l(to, wrist, limits, deadline(), rates, {}, from);
                throw std::runtime_error("current_pose without current_angles accepted");
            } catch (const can::ValidationError &) {}
            auto stale = goal;
            stale[0] += .04; // Still within one motor turn, but not a valid physical starting point.
            const auto summary = pro.move_h75_pro_l(to, wrist, limits, deadline(), rates,
                planning::Profiles{{{.008}, {.3}, {}}}, from, stale, pro.h75_pro_motion_epoch());
            check(summary && summary->scale > 1. && summary->angular_velocity < rates.angular_velocity &&
                      summary->measured[0].at(0) <= .008001 && summary->waypoints > 1,
                  "MoveL did not retime the line against its joint limits");
            const auto first = writes().at(moved.size());
            const auto turn = wire::read_iq24({first.data[1], first.data[2], first.data[3], first.data[4]});
            const auto angle = wire::H75Scale::radians(turn - calibration.motor_zero_turns[0], -100.);
            check(std::abs(angle - goal[0]) <= .008 * .025 + 1e-7,
                  "MoveL first point used a stale caller position");
            double rotation = 0;
            for (auto angle : pro.read_h75_pro_positions(deadline(), true)) rotation += angle;
            check(std::abs(rotation - to[5]) < 1e-6, "MoveL did not reach its Cartesian endpoint");
#endif
            pro.start_h75_pro_polling(500, 0, 0);
            pro.lock_h75_pro_brakes(deadline());
            pro.stop_polling();
            check(!pro.inbox()->health().overflow && pro.h75_pro_snapshot(),
                  "polling overflowed during brake settling");
            pro.release_h75_brakes(deadline());

            // Drop only one status channel on J7. Other replies and 0A echoes
            // must not keep a trajectory alive without that channel.
            stream_started = false;
            mute_during_motion = side == Side::kLeft ? reg::read_enabled : reg::h75_alarm;
            auto longer = goal;
            longer[0] = .09;
            try {
                pro.move_h75_pro_j(longer, limits, Clock::now() + 5s, planning::Profiles{{{.04}, {}, {}}});
                throw std::runtime_error("Pro kept moving without J7 status");
            } catch (const can::TimeoutError &e) {
                check(std::string(e.what()).find(std::to_string(pro.state().motor_id(6))) != std::string::npos,
                      "watchdog did not identify the missing axis");
            }
            mute_during_motion = 0;
            const auto locked = writes().back();
            check(locked.data[0] == reg::brake && locked.data[1] == 0,
                  "missing status did not trigger a brake lock");
            pro.release_h75_brakes(deadline());
            const auto running = pro.h75_pro_motion_epoch();
            stream_started = false;
            auto worker = std::async(std::launch::async, [&] {
                arm::ArmState::Angles next{};
                next[0] = .05;
                try {
                    pro.move_h75_pro_j(next, limits, Clock::now() + 5s,
                                       planning::Profiles{{{.02}, {}, {}}}, running);
                } catch (const can::FaultedError &) { return true; }
                return false;
            });
            const auto until = deadline();
            while (!stream_started && Clock::now() < until)
                std::this_thread::sleep_for(1ms);
            check(stream_started && pro.h75_pro_moving(), "cancel test did not reach the active stream");
            pro.shutdown_h75_pro(deadline());
            check(worker.get() && !pro.h75_pro_moving() && pro.h75_pro_motion_epoch() != running,
                  "shutdown did not cancel the stream and invalidate queued motion");
            const auto final = writes();
            for (size_t i = 0; i < 7; ++i) {
                check(final.at(final.size() - 14 + i).data[0] == reg::brake, "brake must precede disable");
                const auto &off = final.at(final.size() - 7 + i);
                check(off.data[0] == reg::write_enabled && off.data[1] == 0, "drive not disabled");
            }
            // J1 loses enable just before J7 completes the final alarm sweep.
            // Its 2B reply is unrelated to the pending FF reply, but invalidates release.
            alarm_sweeps_to_disable = 4;
            try {
                pro.enable_checked(deadline());
                throw std::runtime_error("Pro released brakes after a lost enable");
            } catch (const can::FaultedError &) {}
            const auto rollback = writes();
            check(!alarm_sweeps_to_disable && rollback.size() >= final.size() + 14,
                  "missing enable interruption and rollback");
            for (size_t i = final.size(); i < rollback.size(); ++i)
                check(rollback[i].data[0] != reg::brake || rollback[i].data[1] != 1,
                      "Pro sent a release command despite a lost enable");
            check(rollback.back().data[0] == reg::write_enabled && rollback.back().data[1] == 0,
                  "Pro did not roll back interrupted enable");
        }
        session->close_until(Clock::now() + 1s);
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
    check(arm::model_from_name("h75_pro") == ArmModel::H75Pro, "explicit Pro model missing");
    for (auto side : {Side::kLeft, Side::kRight}) {
        const uint8_t first = side == Side::kLeft ? 61 : 51;
        size_t h75_probes = 0;
        const auto detected = arm::identify(side, [&](std::string_view model, uint8_t) {
            check(model != "h75_pro", "cannot identify Pro with the shared H75 serial reply");
            if (model != "h75") return false;
            ++h75_probes;
            return true;
        });
        check(detected && detected->model == "h75" && detected->problem.empty() &&
                  detected->ids.size() == 7 && detected->ids.front() == first &&
                  detected->ids.back() == first + 6 && h75_probes == 7,
              "H75 probe was duplicated or its behavior changed");
        const auto partial = arm::identify(side, [&](std::string_view model, uint8_t id) {
            return model == "h75" && id == first;
        });
        check(partial && partial->model == "h75" && !partial->problem.empty() &&
                  partial->ids == std::vector<uint8_t>{first},
              "a proximal H75 reply must remain an incomplete H75 hint");
        exercise_pro(side);
        exercise_pro_control(side);
    }
}
