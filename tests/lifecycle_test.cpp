#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/lifecycle.hpp>
#include <linkerbot/can/errors.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/transport/runtime.hpp>

#include <algorithm>
#include <future>
#include <stdexcept>
#include <thread>

using namespace linkerbot;
using namespace std::chrono_literals;

using arm::ArmModel;
using transport::Clock;

namespace {
    void check(bool ok, const char *message) {
        if (!ok) throw std::runtime_error(message);
    }

    template <typename Error, typename Operation>
    void expect(Operation op) {
        try {
            op();
        } catch (const Error &) {
            return;
        }
        throw std::runtime_error("unsafe operation accepted");
    }

    // Synchronous wire emulator. Derive replies from the request bytes, never
    // from the state cache or the device's chosen order of operations.
    struct Rig {
        const ArmModel model;
        transport::TransportRuntime runtime;
        can::FakeTransport *bus = nullptr;
        std::shared_ptr<transport::DeviceSession> session;
        std::array<uint8_t, 7> modes{};
        std::array<bool, 7> powered{};
        std::array<arm::protocol::Word, 16> flash{};
        int refuse = -1;
        int drop_status = -1;
        int drop_when_on = -1;
        int fail_lock = -1;
        bool drop_mode = false;
        bool drop_during_release = false;
        std::unique_ptr<arm::ArmDevice> arm;

        explicit Rig(ArmModel type) : model(type) {
            transport::ChannelSpec spec;
            spec.key.backend = "fake";
            spec.key.endpoint = "arm-maintenance";
            spec.configuration_fingerprint = "fake";
            session = runtime.open_device(spec, {"arm", {}}, [&] {
                auto peer = std::make_unique<can::FakeTransport>();
                bus = peer.get();
                return peer;
            });
            modes.fill(type == ArmModel::H75 ? 6 : type == ArmModel::A7Lite ? 0 : 5);
            flash[11] = {2, 0, 0, 0};
            for (uint32_t id = 61; id <= 67; ++id) {
                auto handler = [this](const can::Message &q) { return reply(q); };
                bus->on_request(id, handler);
                bus->on_request(0x600 + id, handler);
                for (uint32_t kind : {3u, 4u, 17u, 18u, 24u})
                    bus->on_request((kind << 24) | 0xfd00 | id, handler);
            }
            arm = std::make_unique<arm::ArmDevice>(session, type, arm::Side::kLeft);
            check(bus->sent().empty(), "construction must not touch the drives");
        }

        ~Rig() {
            arm.reset();
            session->close_until(Clock::now() + 1s);
        }

        std::vector<can::Message> reply(const can::Message &q) {
            auto msg = q;
            const auto id = uint8_t(q.id);
            const auto i = id - 61;
            auto &on = powered.at(i);
            const auto op = q.data[0];
            const bool status = q.is_extended ? (q.id >> 24) == 24 :
                                model == ArmModel::P7 && i >= 5 ? q.data[7] == 0xfa : op == 0x2b;
            if (status && (i == drop_status || (i == drop_when_on && on))) return {};
            if (q.is_extended) {
                switch (q.id >> 24) {
                case 3: on = i != refuse; return {};
                case 4: on = false; return {};
                case 17:
                    if (drop_mode) return {};
                    msg.id = 0x110000fd | (uint32_t(id) << 8);
                    msg.data[4] = modes[i];
                    return {msg};
                case 18: modes[i] = q.data[4]; return {};
                case 24:
                    msg.id = (on ? 0x028000fd : 0x020000fd) | (uint32_t(id) << 8);
                    return {msg};
                }
            }
            if (q.id >= 0x600) {
                auto &word = flash.at(q.data[1]);
                if (q.data[6] == 0x15) {
                    std::copy_n(q.data.begin() + 2, 4, word.begin());
                    return {};
                }
                msg.data = {id, q.data[1], word[0], word[1], word[2], word[3], 0, 0xff};
                return {msg};
            }
            if (model == ArmModel::P7 && i >= 5) {
                if (q.data[7] == 0xfa) {
                    msg.data = {uint8_t(on), 0x80, 0, 0x80, 0x08, 0, 0, 30};
                    return {msg};
                }
                on = q.data[7] == 0xfc && i != refuse;
                return {};
            }
            switch (op) {
            case 0x55:
                if (drop_mode) return {};
                msg.dlc = 2;
                msg.data[1] = modes[i];
                return {msg};
            case 0x07: modes[i] = q.data[1]; return {};
            case 0xf4:
                if (i == fail_lock && !q.data[1]) throw can::TransportIOError("lost brake command");
                if (drop_during_release && q.data[1]) on = false;
                return {};
            case 0x2a: on = q.data[1] && i != refuse; return {};
            case 0x2b:
                msg.dlc = 2;
                msg.data[1] = on;
                return {msg};
            case 6:
                msg.dlc = 5;
                msg.data[1] = 1;
                return {msg};
            }
            return {};
        }
    };

    void exercise(ArmModel type) {
        Rig rig(type);
        auto &device = *rig.arm;
        const auto by = Clock::now() + 4s;
        if (type == ArmModel::H75) {
            rig.modes.back() = 3;
            expect<can::FaultedError>([&] { device.enable_checked(by); });
            for (const auto &m : rig.bus->sent())
                check(m.data[0] != 0x2a, "mixed H75 mode must not enable any axis");
        }
        std::array<arm::ControlMode, 7> modes;
        modes.fill(arm::ControlMode::PP);
        if (type == ArmModel::A7Lite) modes[0] = arm::ControlMode::MIT;
        if (type == ArmModel::H75) modes.fill(arm::ControlMode::CSP);
        device.start_polling(0.1);
        expect<can::FaultedError>([&] { device.enable_checked(by); });
        device.start_feedback_polling(0., 0., 10.);
        expect<can::FaultedError>([&] { device.enable_checked(by); });
        if (type == ArmModel::H75) {
            device.start_feedback_polling(0., 10., 0.);
            expect<can::FaultedError>([&] { device.enable_checked(by); });
        }
        device.start_feedback_polling(0., 0., 0.);
        device.configure_modes(modes, by);
        rig.refuse = 2;
        expect<can::FaultedError>([&] { device.enable_checked(by); });
        check(std::none_of(rig.powered.begin(), rig.powered.end(), [](bool on) { return on; }),
              "failed group enable did not roll back");
        rig.refuse = -1;
        device.enable_checked(by);
        for (bool on : rig.powered) check(on, "missing enabled drive");
        if (type == ArmModel::H75) {
            rig.drop_during_release = true;
            expect<can::FaultedError>([&] { device.release_h75_brakes(by); });
            auto locked = rig.bus->sent().back();
            check(locked.id == 61 && locked.data[0] == 0xf4 && !locked.data[1],
                  "lost enable must relock the attempted brake");
            rig.drop_during_release = false;
            device.enable_checked(by);
            const auto before = rig.bus->sent().size();
            device.release_h75_brakes(by);
            const auto sent = rig.bus->sent();
            unsigned count = 0, released = 0;
            for (size_t index = before; index < sent.size(); ++index) {
                const auto &m = sent[index];
                if (m.data[0] == 0x0a) {
                    check(m.data[1] == 1, "hold did not use the measured position");
                    ++count;
                }
                if (m.data[0] == 0xf4 && m.data[1]) {
                    check(count > 0, "released brake before hold");
                    --count;
                    ++released;
                }
            }
            check(!count && released == 2, "missing brake release");
        }
        device.disable_checked(by);
        for (bool on : rig.powered) check(!on, "missing disabled drive");
    }

    void flash() {
        Rig rig(ArmModel::P7);
        const auto by = Clock::now() + 5s;
        rig.flash[11] = {};
        auto configure = [&](arm::P7Flash group) { rig.arm->configure_p7_flash(5, group, by); };
        configure(arm::P7Flash::PTM);
        configure(arm::P7Flash::CurrentLoop);
        check(rig.flash[11][0] == 2, "PTM mode missing");
        for (size_t index = 12; index <= 15; ++index)
            check(rig.flash[index] == arm::protocol::float_word(index % 2 == 0 ? 0.3 : 0.01),
                  "incorrect current-loop gains");
        const auto before = rig.bus->sent().size();
        configure(arm::P7Flash::PTM);
        configure(arm::P7Flash::CurrentLoop);
        check(rig.bus->sent().size() == before + 5, "matching flash must not be rewritten");
    }

    void missing_status(ArmModel type) {
        Rig rig(type);
        for (int lost : {0, 3, 6}) {
            rig.powered.fill(true);
            rig.drop_status = lost;
            try {
                rig.arm->disable_checked(Clock::now() + 70ms);
                throw std::runtime_error("missing shutdown confirmation accepted");
            } catch (const can::TimeoutError &error) {
                const std::string detail = error.what();
                for (int i = 0; i < 7; ++i) {
                    check(!rig.powered[i], "silent drive prevented another axis from stopping");
                    const auto expected = "J" + std::to_string(i + 1) +
                                          (i == lost ? "=sent-unconfirmed" : "=off");
                    check(detail.find(expected) != std::string::npos, "incorrect per-axis stop result");
                }
            }
            expect<can::FaultedError>([&] { rig.arm->enable_checked(Clock::now() + 1s); });
            rig.drop_status = -1;
            rig.arm->disable_checked(Clock::now() + 1s);
        }
    }

    void delayed_stop_confirmation() {
        Rig rig(ArmModel::A7);
        rig.powered.fill(true);
        std::promise<can::Message> first_status;
        rig.bus->on_request(61, [&](const can::Message &q) {
            auto replies = rig.reply(q);
            if (q.data[0] == 0x2b) {
                first_status.set_value(replies.at(0));
                replies.clear();
            }
            return replies;
        });
        auto status = first_status.get_future();
        auto stop = std::async(std::launch::async, [&] { rig.arm->disable_checked(Clock::now() + 1s); });
        check(status.wait_for(1s) == std::future_status::ready, "first status request missing");
        // Scalar drives share a one-second confirmation round, unlike Lite.
        std::this_thread::sleep_for(150ms);
        rig.bus->inject(status.get());
        stop.get();
    }

    void lite_stop_retries_only_unconfirmed_read() {
        Rig rig(ArmModel::A7Lite);
        rig.powered.fill(true);
        unsigned query = 0;
        rig.bus->on_request(0x1800fd3d, [&](const auto &request) {
            auto feedback = rig.reply(request);
            if (!query++)
                feedback[0].id |= 2u << 22; // An old enabled Type2 after the stop.
            return feedback;
        });
        rig.arm->disable_checked(Clock::now() + 1s);
        const auto sent = rig.bus->sent();
        check(query == 2 && sent.size() == 15, "Lite must retry only the read for the unconfirmed axis");
        for (size_t i = 0; i < 7; ++i) {
            check(!rig.powered[i], "readback retry left an axis powered");
            check(sent[i].id >> 24 == 4, "all stop writes must precede every status read");
        }
    }

    void interrupted() {
        Rig rig(ArmModel::A7Lite);
        auto &device = *rig.arm;
        // The stop must return under its own deadline without waiting for
        // the blocked writer. Its unconfirmed result must latch admission.
        rig.bus->arm_tx_gate();
        auto worker = std::async(std::launch::async, [&] { device.enable_checked(Clock::now() + 2s); });
        const bool entered = rig.bus->wait_until_tx_entered(1s);
        auto stop = std::async(std::launch::async, [&] { device.disable_checked(Clock::now() + 20ms); });
        const auto stopped = stop.wait_for(120ms);
        rig.bus->release_tx_gate();
        check(entered && stopped == std::future_status::ready, "stop waited on non-interruptible TX");
        expect<can::TimeoutError>([&] { stop.get(); });
        expect<can::FaultedError>([&] { worker.get(); });
        expect<can::FaultedError>([&] { device.enable_checked(Clock::now() + 1s); });
        device.disable_checked(Clock::now() + 1s);
        for (const auto &m : rig.bus->sent()) check(m.id >> 24 != 3, "enable escaped after stop");

        rig.bus->arm_tx_gate();
        stop = std::async(std::launch::async, [&] { device.disable_checked(Clock::now() + 1s); });
        try {
            check(rig.bus->wait_until_tx_entered(1s), "stop did not reach writer");
            // An enable requested during shutdown must be rejected before
            // waiting for admission, not replayed when the stop releases it.
            expect<can::FaultedError>([&] { device.enable_checked(Clock::now() + 20ms); });
            expect<can::FaultedError>([&] {
                (void)device.request_enable(true, Clock::now() + 20ms);
            });
        } catch (...) {
            rig.bus->release_tx_gate();
            throw;
        }
        rig.bus->release_tx_gate();
        stop.get();

        // A second, short-budget caller must not abort an admitted stop.
        rig.powered.fill(true);
        rig.bus->arm_tx_gate();
        stop = std::async(std::launch::async, [&] { device.disable_checked(Clock::now() + 1s); });
        try {
            check(rig.bus->wait_until_tx_entered(1s), "concurrent stop did not reach writer");
            expect<can::TimeoutError>([&] { device.disable_checked(Clock::now() + 20ms); });
        } catch (...) {
            rig.bus->release_tx_gate();
            throw;
        }
        rig.bus->release_tx_gate();
        stop.get();
        for (bool on : rig.powered) check(!on, "short stop interrupted a longer stop");
        // The newer, unconfirmed request still latches admission.
        expect<can::FaultedError>([&] { device.enable_checked(Clock::now() + 1s); });
        device.disable_checked(Clock::now() + 1s);

        // Stop during the reply wait after the first enable. The new stop
        // must supersede rollback and cannot compete with a second reader.
        std::promise<void> pending;
        rig.bus->on_request(0x1800fd3d, [&](const auto &q) {
            if (!rig.powered.front()) return rig.reply(q);
            pending.set_value();
            return std::vector<can::Message>{};
        });
        worker = std::async(std::launch::async, [&] { device.enable_checked(Clock::now() + 1s); });
        check(pending.get_future().wait_for(1s) == std::future_status::ready, "no enable query");
        device.disable_checked(Clock::now() + 70ms);
        expect<can::FaultedError>([&] { worker.get(); });
        for (bool on : rig.powered) check(!on, "lost shutdown during enable rollback");
    }

    void rollback_budget() {
        Rig rig(ArmModel::A7Lite);
        rig.powered[0] = true;
        rig.drop_when_on = 2;
        expect<can::TimeoutError>([&] { rig.arm->enable_checked(Clock::now() + 90ms); });
        check(rig.powered[0], "rollback touched a previously active drive");
        check(!rig.powered[1] && !rig.powered[2], "enable did not reserve rollback time");
        rig.drop_when_on = -1;
        rig.arm->enable_checked(Clock::now() + 1s);
        rig.arm->disable_checked(Clock::now() + 1s);
    }

    void brakes() {
        Rig rig(ArmModel::H75);
        auto &device = *rig.arm;
        const auto by = Clock::now() + 2s;
        device.enable_checked(by);
        device.release_h75_brakes(by);
        arm::ArmState::Limits limits;
        limits.fill({-1., 1.});
        auto feedback = rig.session->observe_rules({{61, 0x7ff, false}}, 2);
        // Both statuses have reached the Session before the caller drains
        // the primary route. Latest enabled=true must not renew permission.
        rig.bus->inject(arm::protocol::command(61, 0x2b, 0));
        rig.bus->inject(arm::protocol::command(61, 0x2b, 1));
        for (int i = 0; i < 2; ++i) check(bool(feedback->receive_until(by)), "missing brake event");
        feedback->close();
        const auto before = rig.bus->sent().size();
        const auto result = device.set_positions({}, limits, by).wait_result_until(by);
        check(result.outcome == transport::SendOutcome::cancelled && !result.claimed_order,
              "new enabled status silently renewed brake permission");
        for (int i = 0; i < 2; ++i) check(bool(device.receive_until(by)), "missing primary status");
        expect<can::FaultedError>([&] { (void)device.set_positions({}, limits, by); });
        check(rig.bus->sent().size() == before, "motion escaped after brake authorization expired");
        device.release_h75_brakes(by);
        check(device.set_positions({}, limits, by, 2.).wait_until(by).sent_frames == 7,
              "explicit brake release did not restore motion");

        rig.fail_lock = 0;
        expect<can::TransportIOError>([&] { device.disable_checked(by); });
        for (size_t i = 0; i < 7; ++i)
            check(rig.powered[i] == (i == 0), "brake failure must only preserve the affected drive");
        rig.fail_lock = -1;
        device.disable_checked(by);
    }

    void maintenance(ArmModel model) {
        using arm::protocol::Maintenance;
        Rig rig(model);
        auto &device = *rig.arm;
        const auto by = Clock::now() + 3s;
        rig.powered[6] = true;
        expect<can::FaultedError>([&] { device.maintain(6, Maintenance::CalibrateZero, by); });
        check(rig.bus->sent().size() == 1, "active drive received a calibration write");
        rig.powered[6] = false;
        device.maintain(6, Maintenance::CalibrateZero, by);
        const auto sent = rig.bus->sent();
        check(sent.size() == 4, "calibration must check status, zero and save once");
        const auto &zero = sent[2], &save = sent[3];
        if (model == ArmModel::A7Lite) {
            check(zero.id == 0x0600fd43 && save.id == 0x1600fd43, "Lite zero/save type or ID");
        } else if (model == ArmModel::P7) {
            check(zero.id == 67 && zero.data[7] == 0xfe && save.id == 0x643 &&
                  save.data[1] == 0 && save.data[6] == 0x15, "P7 zero/save sequence");
        } else {
            check(zero.id == 67 && zero.data[0] == arm::protocol::v1::calibrate_zero &&
                  save.id == 67 && save.data[0] == arm::protocol::v1::save, "V1 zero/save sequence");
        }
        unsigned writes = 0;
        expect<can::TransportIOError>([&] {
            arm::lifecycle::maintain(device.state().drive(6), 67, Maintenance::CalibrateZero,
                                    [&](const auto &) {
                                        ++writes;
                                        throw can::TransportIOError("zero failed");
                                    }, [](double) { throw std::runtime_error("unexpected settle"); });
        });
        check(writes == 1, "zero failure must prevent save");
    }

    void failures() {
        using arm::lifecycle::inspect_active;
        using arm::lifecycle::StateError;
        const auto quiet = [](size_t) -> std::optional<uint32_t> {
            throw std::runtime_error("premature mode query");
        };
        check(!inspect_active(true, 61, {true, {}}, {0, 0}, quiet),
              "unknown drive must not be interpreted as enabled");
        expect<StateError>([&] { inspect_active(true, 61, {false, true}, {0, 2}, quiet); });
        expect<StateError>([&] {
            inspect_active(false, 61, {true, true}, {}, [](size_t i) { return i ? 3 : 6; });
        });
        const auto known = inspect_active(true, 61, {true, true, true}, {0, 0, 0},
            [](size_t i) -> std::optional<uint32_t> {
                if (i == 1) return {};
                return i == 0 ? 0 : 5;
            });
        check(known && *known == arm::lifecycle::Axes({0, 2}), "partial active mode readback");
        Rig rig(ArmModel::A7Lite);
        auto &device = *rig.arm;
        const auto by = Clock::now() + 2s;
        rig.drop_mode = true;
        auto stale = arm::protocol::lite_register(61, 0x7005);
        stale.id = 0x11003dfd;
        rig.bus->inject(stale);
        expect<can::TimeoutError>([&] { device.enable_checked(by); });
        for (const auto &m : rig.bus->sent())
            check(m.id >> 24 != 3, "stale readback admitted enable");
        rig.drop_mode = false;
        rig.bus->arm_tx_gate();
        auto worker = std::async(std::launch::async, [&] { device.enable_checked(by); });
        try {
            check(rig.bus->wait_until_tx_entered(1s), "writer barrier");
            expect<can::FaultedError>([&] { (void)device.receive_until(Clock::now()); });
        } catch (...) {
            rig.bus->release_tx_gate();
            throw;
        }
        rig.bus->release_tx_gate();
        worker.get();
        device.disable_checked(by);
        std::vector<size_t> disabled;
        arm::lifecycle::disable_h75({0, 1, 2}, [](size_t i) { return i != 0; },
                                     [&](size_t i) { disabled.push_back(i); });
        check(disabled == std::vector<size_t>({1, 2}), "failed lock must preserve drive power");
    }
} // namespace

int main() {
    for (const auto type : {ArmModel::A7, ArmModel::P7, ArmModel::A7Lite, ArmModel::H75}) {
        exercise(type);
        missing_status(type);
        maintenance(type);
    }
    delayed_stop_confirmation();
    lite_stop_retries_only_unconfirmed_read();
    interrupted();
    rollback_budget();
    brakes();
    flash();
    failures();
}
