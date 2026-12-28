#pragma once

#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/lifecycle.hpp>
#include <linkerbot/transport/axis_cycle.hpp>

#include <thread>

namespace linkerbot::arm {
    // Explicit packed-feedback requests on a configured drive. This is not
    // ArmDevice::start_polling(): V1 opcode 0x08 writes a current reference,
    // so a caller must first check PP mode and probe the packed-feedback range.
    struct FeedbackPlan {
        using Registers = std::vector<std::pair<uint8_t, double>>;
        std::optional<double> combined, wrist;
        Registers registers;
        bool separate = false, watchdog = false;

        static FeedbackPlan from_rates(ArmModel model, double joint_hz, double current_hz,
                                       double temperature_hz) {
            for (double rate : {joint_hz, current_hz, temperature_hz})
                if (!std::isfinite(rate) || rate < 0 || rate > 500 ||
                    (rate && !std::isfinite(1. / rate)))
                    throw can::ValidationError("Invalid arm feedback rate");
            const auto drive = wrist_drive(model);
            if (current_hz && drive != protocol::Drive::H75)
                throw can::ValidationError("Model does not support polling measured current");
            FeedbackPlan plan;
            plan.separate = drive == protocol::Drive::H75;
            plan.watchdog = drive == protocol::Drive::P7V2;
            const auto full = std::max(joint_hz, temperature_hz);
            if (plan.watchdog && full)
                plan.wrist = 1. / full;
            if (drive == protocol::Drive::A7Lite)
                joint_hz = full;
            if (joint_hz)
                plan.combined = 1. / joint_hz;
            if (current_hz > joint_hz)
                plan.registers.emplace_back(protocol::v1::current, 1. / current_hz);
            if (temperature_hz && drive != protocol::Drive::A7Lite)
                plan.registers.emplace_back(protocol::v1::temperature, 1. / temperature_hz);
            return plan;
        }

        // Type2 has no transaction id. Explicitly disable unsolicited reports,
        // let old feedback drain, then require a second reply from each motor.
        static void configure_report_off(const std::vector<uint8_t> &ids,
                                         const lifecycle::Action &send,
                                         const std::function<uint64_t(size_t)> &samples) {
            using namespace std::chrono_literals;
            if (ids.empty() || !send || !samples)
                throw can::ValidationError("Missing A7 Lite feedback probe");
            std::vector<uint64_t> before(ids.size());
            for (size_t i = 0; i < ids.size(); ++i)
                send(i);
            std::this_thread::sleep_for(15ms);
            for (size_t i = 0; i < ids.size(); ++i)
                before[i] = samples(i);
            std::this_thread::sleep_for(25ms);
            for (size_t i = 0; i < ids.size(); ++i)
                if (samples(i) != before[i])
                    throw lifecycle::StateError("Motor " + std::to_string(ids[i]) +
                                                " continued unsolicited reporting");
            for (size_t i = 0; i < ids.size(); ++i) {
                const auto previous = samples(i);
                send(i);
                const auto deadline = transport::Clock::now() + 100ms;
                while (samples(i) == previous) {
                    if (transport::Clock::now() >= deadline)
                        throw lifecycle::StateError("Motor " + std::to_string(ids[i]) +
                                                    " did not acknowledge repeated report-OFF");
                    std::this_thread::sleep_for(1ms);
                }
            }
        }

        // Build only once at replacement. The transport cycle owns all ticks,
        // fault checks, query/target credits and watchdog scheduling.
        static std::vector<transport::axis::Request> requests(
            const ArmState &state, uint8_t id, std::optional<double> combined,
            const Registers &extra, std::optional<double> grid, double epoch) {
            using protocol::Drive;
            const size_t index = id - state.motor_id(0);
            const auto drive = state.drive(index);
            const bool h75 = drive == Drive::H75;
            std::vector<transport::axis::Request> tasks;
            if (combined)
                transport::axis::period(*combined);
            if (grid)
                transport::axis::period(*grid);
            if (drive == Drive::P7V2) {
                const auto frame = protocol::p7_state(id, protocol::p7::query);
                if (grid)
                    tasks.emplace_back(id, *grid, epoch, frame, transport::axis::Poll::held, true);
                const auto rate = (combined ? 1. / *combined : 0.) - (grid ? 1. / *grid : 0.);
                if (rate > 1e-9)
                    tasks.emplace_back(id, 1. / rate, epoch + grid.value_or(0) * (index + .5) / 7,
                                       frame, transport::axis::Poll::held, false);
                if (!combined || *combined > protocol::p7::heartbeat_s)
                    tasks.emplace_back(id, protocol::p7::heartbeat_s, epoch, frame,
                                       transport::axis::Poll::watchdog, false);
                return tasks;
            }
            if (drive != Drive::A7V1 && !h75)
                throw can::ValidationError("Expected a standard-frame arm drive");
            if (combined) {
                if (h75)
                    epoch = std::floor(epoch / *combined) * *combined;
                const auto frame = h75 ? protocol::command(id, protocol::v1::h75_motion)
                                       : protocol::write(id, protocol::v1::zero_current, {});
                tasks.emplace_back(id, *combined, epoch + *combined * index / 7, frame,
                                   h75 ? transport::axis::Poll::regular : transport::axis::Poll::sample, grid.has_value());
            }
            for (const auto &[reg, period] : extra) {
                transport::axis::period(period);
                const int phase = reg == protocol::v1::position ? 0 : reg == protocol::v1::velocity ? 1 :
                                  reg == (h75 ? protocol::v1::current : protocol::v1::torque) ? 2 : -1;
                if (phase < 0 && reg != protocol::v1::temperature)
                    throw can::ValidationError("Unsupported arm polling register");
                if (combined && phase >= 0 && !(h75 && reg == protocol::v1::current && period < *combined))
                    continue;
                const auto due = epoch + (phase < 0 ? 0. : period * (phase * 7 + index) / 21.);
                tasks.emplace_back(id, period, due, protocol::command(id, reg),
                                   phase >= 0 && !h75 ? transport::axis::Poll::sample : transport::axis::Poll::regular, false);
            }
            return tasks;
        }
    };

    namespace feedback_detail {
        using transport::axis::Feedback;
        using transport::axis::Frame;
        using transport::axis::Protocol;
        inline bool classic_rx(const Frame &msg) noexcept {
            return !msg.is_fd && !msg.is_brs && msg.format != can::FrameFormat::kFd && msg.is_rx.value_or(true);
        }
        inline Feedback register_feedback(const Frame &msg) noexcept {
            Feedback out{static_cast<int>(msg.id), {}, false};
            if (classic_rx(msg)) {
                if (msg.dlc >= 2 && msg.data[0] == protocol::v1::read_enabled)
                    out.fault = msg.data[1] != 1;
                out.position = msg.dlc == 8 && msg.data[0] == protocol::v1::write_position;
            }
            return out;
        }
        inline Feedback pro_feedback(const Frame &msg) noexcept {
            auto out = register_feedback(msg);
            if (!classic_rx(msg))
                return out;
            if (msg.data[0] == protocol::v1::read_enabled && (msg.dlc != 2 || msg.data[1] > 1))
                out.fault.reset();
            // Use the same pre-claim guard for an observed loss of position
            // mode and an alarm. Neither a good mode nor an empty alarm can
            // clear a missing enable; ArmState keeps all three independently.
            if (msg.data[0] == protocol::v1::read_mode && msg.dlc == 2) {
                out.mode = msg.data[1];
                if (msg.data[1] != 3 && msg.data[1] != 6) out.fault = true;
            }
            if (msg.data[0] == protocol::v1::h75_alarm && (msg.dlc == 3 || msg.dlc == 5) &&
                std::any_of(msg.data.begin() + 1, msg.data.begin() + msg.dlc, [](auto v) { return v; }))
                out.fault = true;
            return out;
        }
        inline Feedback extended_feedback(const Frame &msg) noexcept {
            Feedback out{static_cast<int>((msg.id >> 8) & 0xff), {}, false};
            const auto type = msg.id >> 24;
            if (classic_rx(msg) && msg.dlc == 8 && (type == protocol::lite::report_off || (type == 2 && (msg.id & 0xff) == protocol::lite::master_id))) {
                out.fault = ((msg.id >> 16) & 0xff) != 0x80;
                out.position = type == 2;
            }
            return out;
        }
        inline Feedback held_feedback(const Frame &msg) noexcept {
            Feedback out{static_cast<int>(msg.id), {}, false};
            if (classic_rx(msg) && msg.dlc == 8 && msg.data[0] <= 5) {
                out.fault = msg.data[0] == 0 || msg.data[6] != 0;
                out.position = true;
            }
            return out;
        }
        inline constexpr auto no_hold = +[](int) noexcept { return false; };
        inline constexpr Protocol registers{0x7ffu, false, false, register_feedback, no_hold, 0};
        inline constexpr Protocol pro_registers{0x7ffu, false, false, pro_feedback, no_hold, 0};
        inline constexpr Protocol extended{0xff00u, true, true, extended_feedback, no_hold, 0};
        template <bool (*Held)(int) noexcept>
        inline constexpr Protocol mixed{0x7ffu, false, false,
            [](const Frame &msg) noexcept {
                return Held(static_cast<int>(msg.id)) ? held_feedback(msg) : register_feedback(msg);
            }, Held, 2};
    } // namespace feedback_detail

    // Use the same worker and final TX fault interlock as the bound SDK.
    class ArmCycle : public transport::axis::AxisCycle {
        const bool lite_;
        std::mutex direct_mutex_;

      public:
        using Targets = transport::axis::Input;

        void require_mode(int id, unsigned expected, const transport::axis::ModeSnapshot &modes) const {
            const auto stamp = mode_stamp(id);
            const auto mode = static_cast<uint8_t>(stamp);
            if (stamp != (*modes)[id & 7] || mode != expected)
                throw can::FaultedError("H75 Pro position mode changed on axis " + std::to_string(id) +
                                        "; latest mode " + std::to_string(mode));
        }

        static bool held_drive(int id) noexcept { return id % 10 >= 6; }

        static transport::axis::Protocol wire_protocol(std::string_view model) {
            if (model == "h75_pro") return feedback_detail::pro_registers;
            switch (drive_from_name(model)) {
            case protocol::Drive::A7Lite: return feedback_detail::extended;
            case protocol::Drive::P7V2: return feedback_detail::mixed<held_drive>;
            default: return feedback_detail::registers;
            }
        }

        ArmCycle(std::shared_ptr<transport::DeviceSession> device, const std::string &model,
                 const std::vector<uint32_t> &routes)
            : AxisCycle(std::move(device), wire_protocol(model), routes),
              lite_(drive_from_name(model) == protocol::Drive::A7Lite) {}

        static std::vector<transport::axis::Request> query_plan(
            const Targets &frames, double period_s, double start, bool lite, bool grid) {
            transport::axis::period(period_s);
            if (frames.empty())
                throw can::ValidationError("empty arm poll");
            std::vector<transport::axis::Request> tasks;
            for (const auto &[id, frame] : frames)
                tasks.emplace_back(id, period_s, start + period_s * tasks.size() / frames.size(),
                                   frame, lite ? transport::axis::Poll::credited : transport::axis::Poll::regular, grid);
            return tasks;
        }

        void poll(const Targets &frames, double period_s) {
            const double start = std::chrono::duration<double>(
                transport::Clock::now().time_since_epoch()).count();
            const auto tasks = query_plan(frames, period_s, start, lite_, lite_);
            if (lite_) {
                std::vector<int> ids;
                for (const auto &entry : frames)
                    ids.push_back(entry.first);
                grid(start, period_s, ids, false);
            }
            replace(1, tasks);
        }
        void stop_polling() {
            replace(1, {});
        }

        transport::SendReceipt send(const Targets &targets, transport::Deadline deadline,
                                    std::function<bool()> cancelled = {}, bool latest = false,
                                    std::optional<std::chrono::microseconds> age_limit = {}) {
            std::vector<int> ids;
            transport::MessageBatch batch;
            for (const auto &[id, frame] : targets) {
                ids.push_back(id);
                batch.frames.push_back(frame);
            }
            transport::SendOptions options;
            options.cancel_before_claim = std::move(cancelled);
            if (latest) {
                options.policy = transport::SendPolicy::latest;
                options.family = "arm-position";
            }
            options.max_pending_age = age_limit;
            options.deadline = deadline;
            options.deadline_policy = transport::DeadlinePolicy::kDispatchStart;
            transport::SendReceipt ticket;
            std::lock_guard lock(direct_mutex_);
            before_direct();
            try {
                submit_direct(ids, false, ticket, std::move(batch), std::move(options));
            } catch (...) {
                after_direct({}, {});
                throw;
            }
            after_direct(targets, ticket);
            return ticket;
        }
    };
} // namespace linkerbot::arm
