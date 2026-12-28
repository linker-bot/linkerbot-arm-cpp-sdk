// Two independent channels, one A7 Lite and one left L6 per channel.
// Default: in-memory peers. --socketcan: read only, stopped arms, can0/can1.
#include <linkerbot/arm/device.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/can/socketcan_transport.hpp>
#include <linkerbot/hand/hand_cycle.hpp>
#include <linkerbot/transport/runtime.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <iostream>
#include <sstream>

using namespace std::chrono_literals;
using namespace linkerbot;
namespace tr = linkerbot::transport;
constexpr uint32_t hand_id = hand::l6::kLeftArbitrationId;
using Pose = std::array<uint8_t, 6>;

static void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

static std::unique_ptr<can::CANTransport> simulate(unsigned first) {
    auto bus = std::make_unique<can::FakeTransport>();
    for (unsigned id = first; id < first + 7; ++id) {
        auto enabled = std::make_shared<bool>(false);
        for (auto type : {3u, 4u})
            bus->on_request((type << 24) | 0xfd00 | id, [enabled, type](const can::Message &) {
                *enabled = type == 3;
                return std::vector<can::Message>{};
            });
        bus->on_request(0x1100fd00 | id, [id](const can::Message &request) {
            auto reply = request;
            reply.id = 0x110000fd | (id << 8);
            reply.data[4] = 1; // Simulated PP mode.
            reply.is_rx = true;
            return std::vector<can::Message>{reply};
        });
        bus->on_request(0x1800fd00 | id, [id, enabled](const can::Message &request) {
            auto reply = request;
            reply.id = (*enabled ? 0x028000fd : 0x020000fd) | (id << 8);
            reply.data = {0x80, 0, 0x80, 0, 0x80, 0, 1, 44};
            reply.is_rx = true;
            return std::vector<can::Message>{reply};
        });
    }
    bus->on_request(hand_id, [](const can::Message &request) {
        std::vector<can::Message> replies;
        auto response = request;
        response.is_rx = true;
        if (request.data[0] == 1) {
            response.dlc = 7;
            replies.push_back(response);
        } else if (request.data[0] >= 0xb1 && request.data[0] <= 0xb5) {
            response.dlc = 8;
            for (int row = 0; row < 12; ++row) {
                response.data[1] = uint8_t(row << 4);
                replies.push_back(response);
            }
        }
        return replies;
    });
    return bus;
}

static std::string run(bool hardware, const std::string &channel, arm::Side side,
                       std::chrono::seconds duration, const std::optional<Pose> &hold,
                       std::atomic<bool> &failed) {
    const unsigned first = side == arm::Side::kRight ? 51 : 61;
    tr::TransportRuntime runtime;
    tr::ChannelSpec spec;
    spec.key = {hardware ? "socketcan" : "fake", channel, 0, 0, false, 1000000, 0};
    spec.configuration_fingerprint = "classic-1M";
    spec.scheduling.domain_round_robin = spec.scheduling.endpoint_fifo = true;
    spec.scheduling.aging_quantum = 50ms;
    spec.scheduling.tx_capacity = 5000;
    spec.scheduling.max_batch_frames = 32;
    auto opens = std::make_shared<std::atomic<int>>(0);
    auto factory = [=]() -> std::unique_ptr<can::CANTransport> {
        ++*opens;
        if (!hardware)
            return simulate(first);
        return std::make_unique<can::SocketCANTransport>(channel, false);
    };
    // Match the SDK profiles. Two empty domains are the same scheduling
    // domain, so setting domain_round_robin alone would not rotate turns.
    tr::DeviceOptions arm_options;
    arm_options.admission_domain = std::make_shared<tr::AdmissionDomain>(
        tr::AdmissionLimits{2000, 64, tr::CapacityUnit::kFrames});
    arm_options.max_consecutive_send_errors = 10;
    const auto period = arm::layout(arm::ArmModel::A7Lite).socketcan_period_s;
    arm_options.send_period = hardware
        ? std::chrono::ceil<std::chrono::microseconds>(std::chrono::duration<double>(period))
        : 300us;
    auto a = runtime.open_device(spec, {"arm", arm_options, tr::ChannelResetPolicy::kRequireDetach}, factory);
    tr::DeviceOptions hand_options;
    hand_options.admission_domain = std::make_shared<tr::AdmissionDomain>(
        tr::AdmissionLimits{256, 64, tr::CapacityUnit::kBatches});
    hand_options.share_admission_domain = true;
    hand_options.standard_tx_ids = {hand_id};
    auto h = runtime.open_device(spec, {"left-l6", hand_options}, factory);
    require(*opens == 1 && runtime.active_devices(spec.key) == 2 &&
                a->health().channel_instance == h->health().channel_instance,
            "channel was not shared");

    unsigned commands = 0, dispatched = 0, feedback = 0, angles = 0, matrices = 0;
    std::array<unsigned, 7> counts{};
    std::array<uint64_t, 7> max_gap_us{};
    {
        arm::ArmDevice robot(a, arm::ArmModel::A7Lite, side);
        bool simulated_enabled = false;
        std::array<double, 7> baseline{};
        std::array<tr::Deadline, 7> last{};
        auto read_arm = [&](tr::Deadline limit) {
            auto joint = robot.receive_until(limit);
            if (joint) {
                require(joint->enabled == simulated_enabled && joint->fault == 0 && joint->angle,
                        "unexpected drive state");
                auto i = joint->motor_id - first;
                if (!counts.at(i))
                    baseline[i] = *joint->angle;
                require(std::abs(*joint->angle - baseline[i]) <= .01, "arm position changed");
                ++counts[i];
                last[i] = tr::Clock::now();
            }
            return bool(joint);
        };
        auto query = [&] {
            const auto end = tr::Clock::now() + 250ms;
            const auto result = robot.query(end).wait_until(end);
            require(result.sent_frames == 7 && result.outcome == tr::SendOutcome::dispatched,
                    "arm query failed");
            const auto before = counts;
            for (unsigned i = 0; i < 7; ++i)
                read_arm(end);
            for (unsigned i = 0; i < 7; ++i)
                require(counts[i] == before[i] + 1, "missing joint reply");
        };
        query();
        auto inbox = h->subscribe_routes({{hand_id, false}});
        {
            hand::cycle::HandCycle cycle(h, inbox, .010);
            cycle.set_l6_poll("angles", .010, hand_id, .050, .005, true);
            cycle.set_l6_poll("force", .025, hand_id, .050, .010, false);
            cycle.resume({});
            auto fresh = tr::Clock::now();
            auto consume = [&] {
                while (auto event = cycle.take()) {
                    if (event->status == "dispatched") {
                        require(event->token == ++dispatched, "unexpected dispatch receipt");
                        continue; // the drive's feedback must still arrive
                    }
                    if (event->status != "ok" || !event->decoded || !event->decoded->received)
                        throw std::runtime_error(channel + " L6 " + event->key + ": " + event->status);
                    const auto &raw = event->decoded->raw;
                    if (event->key == "force") {
                        require(raw.size() == 360 && event->sent == 5, "incomplete tactile sample");
                        ++matrices;
                        continue;
                    }
                    require(raw.size() == 6, "incomplete hand angles");
                    if (hold)
                        for (size_t i = 0; i < 6; ++i)
                            require(std::abs(int(uint8_t(raw[i])) - int((*hold)[i])) <= 1,
                                    "hand moved from fixed target");
                    fresh = event->completed;
                    if (event->token) {
                        require(event->decoded->feedback && event->token == feedback + 1,
                                "missing hand command feedback");
                        ++feedback;
                    }
                    ++angles;
                }
            };
            const auto ready_by = tr::Clock::now() + 300ms;
            while (!angles || !matrices) {
                require(tr::Clock::now() < ready_by, "hand did not start");
                cycle.wait(.010);
                consume();
            }
            auto simulate_transition = [&](bool enable) {
                require(!hardware, "drive commands require simulated peers");
                auto deadline = tr::Clock::now() + 300ms;
                if (enable)
                    robot.enable_checked(deadline);
                else
                    robot.disable_checked(deadline);
                simulated_enabled = enable;
            };
            if (!hardware)
                simulate_transition(true);
            robot.start_polling(1.0 / 325);
            auto next = tr::Clock::now() + 100ms;
            auto refresh = next + 100ms;
            const auto end = next + duration;
            while (tr::Clock::now() < end) {
                require(!failed, "peer stopped");
                read_arm(tr::Clock::now() + 1ms);
                consume();
                const auto now = tr::Clock::now();
                for (auto t : last)
                    require(now - t < 100ms, "stale arm feedback");
                require(now - fresh < 100ms, "stale hand feedback");
                // Motion polling alone does not renew drive-mode evidence.
                if (simulated_enabled && now >= refresh) {
                    const auto until = now + 50ms;
                    auto sent = robot.query_status(until).wait_until(until);
                    require(sent.sent_frames == 14, "missing simulated status queries");
                    refresh = now + 200ms;
                }
                if (hold && now >= next && commands == feedback) {
                    require(cycle.l6_command(++commands, hand_id, *hold, .050, .005, true),
                            "command rejected");
                    if (!hardware) {
                        arm::ArmState::Limits limits;
                        limits.fill({-2., 2.}); // Fake drives only.
                        const auto until = tr::Clock::now() + 50ms;
                        auto sent = robot.set_positions(baseline, limits, until).wait_until(until);
                        require(sent.sent_frames == 7, "incomplete simulated arm batch");
                    }
                    next = std::max(next + 10ms, now + 9ms);
                }
            }
            const auto drain_by = tr::Clock::now() + 100ms;
            while (feedback != commands && tr::Clock::now() < drain_by) {
                read_arm(tr::Clock::now() + 1ms);
                consume();
            }
            robot.stop_polling();
            const auto stats = robot.poll_stats();
            for (size_t i = 0; i < max_gap_us.size(); ++i)
                max_gap_us[i] = stats.at(first + i).at("max_rx_gap_us");
            if (!hardware) {
                while (read_arm(tr::Clock::now() + 2ms))
                    require(tr::Clock::now() < drain_by, "simulated poll did not stop");
                simulate_transition(false);
            }
            cycle.pause();
            consume();
            require(dispatched == commands && feedback == commands, "pending hand feedback");
            cycle.stop();
        }
        require(!inbox->health().overflow && !inbox->health().pending, "hand route overflow");
        inbox->close();
        h->close_until(tr::Clock::now() + 1s);
        require(runtime.active_devices(spec.key) == 1 && !a->closed(), "hand closed arm");
        const auto deadline = tr::Clock::now() + 100ms;
        while (read_arm(tr::Clock::now() + 10ms))
            require(tr::Clock::now() < deadline, "arm did not drain");
        query();
    }
    a->close_until(tr::Clock::now() + 1s);
    require(!runtime.active_devices(spec.key), "bus still active");
    std::ostringstream summary;
    summary << channel << " opens=" << *opens << " angle=" << angles << " tactile=" << matrices
            << " feedback=" << feedback << " joints=";
    for (auto count : counts) {
        require(count > 2, "no periodic arm feedback");
        summary << count << " ";
    }
    summary << "max_rx_gap_us=";
    for (auto gap : max_gap_us) summary << gap << " ";
    return summary.str();
}

int main(int argc, char **argv) {
    const bool hardware = argc == 2 && std::string(argv[1]) == "--socketcan";
    if (argc != 1 && !hardware)
        return 2;
    std::atomic<bool> failed{false};
    auto pair = [&](const char *name, arm::Side side) {
        try {
            return run(hardware, name, side, 1s,
                       hardware ? std::nullopt : std::optional<Pose>{Pose{}}, failed);
        } catch (...) {
            failed = true;
            throw;
        }
    };
    try {
        auto right = std::async(std::launch::async, pair, "can0", arm::Side::kRight);
        auto left = std::async(std::launch::async, pair, "can1", arm::Side::kLeft);
        std::cout << right.get() << '\n' << left.get() << '\n';
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
