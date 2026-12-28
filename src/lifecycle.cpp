#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/lifecycle.hpp>
#include <linkerbot/arm/arm_cycle.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <thread>

namespace linkerbot::arm::lifecycle {
    namespace {
        bool includes(const Axes &axes, size_t i) {
            return std::find(axes.begin(), axes.end(), i) != axes.end();
        }
    } // namespace

    std::vector<std::pair<size_t, unsigned>> probe_motors(
        size_t count, double deadline_s, const std::function<double()> &now, const Probe &probe) {
        std::vector<std::pair<size_t, unsigned>> pending;
        for (size_t i = 0; i < count; ++i)
            pending.emplace_back(i, 0);
        for (double budget : {0.1, 0.2}) {
            for (auto it = pending.begin(); it != pending.end();) {
                const auto remaining = deadline_s - now();
                if (remaining <= 0) return pending;
                if (probe(it->first, ++it->second, std::min(budget, remaining)))
                    it = pending.erase(it);
                else
                    ++it;
            }
        }
        return pending;
    }

    bool wait_status(const transport::ChangeSignal &signal, double timeout_s, bool interruptible,
                     const std::function<bool()> &ready) {
        using namespace std::chrono;
        using transport::Clock;
        const auto start = Clock::now();
        if (!std::isfinite(timeout_s) || timeout_s >= duration<double>(Clock::time_point::max() - start).count())
            throw can::ValidationError("Invalid drive status timeout");
        const auto deadline = start + duration_cast<Clock::duration>(duration<double>(std::max(0., timeout_s)));
        while (true) {
            // Observe before checking the predicate to close the lost-wakeup
            // window. Only active enable operations need cancellation slices.
            const auto revision = signal.revision();
            if (ready()) return true;
            const auto now = Clock::now();
            if (now >= deadline) return false;
            (void)signal.wait_until(revision, interruptible ? std::min(deadline, now + milliseconds(10)) : deadline);
        }
    }

    std::map<std::string, double> read_parameters(
        protocol::Drive drive, const ReadScalar &read, const std::function<bool()> &enabled) {
        using protocol::Drive;
        namespace lite = protocol::lite;
        namespace reg = protocol::v1;
        if (drive == Drive::A7Lite)
            return {{"target", read(lite::position)}, {"profile_velocity", read(lite::profile_velocity)},
                    {"acceleration", read(lite::profile_acceleration)}, {"position_kp", read(lite::position_kp)},
                    {"velocity_kp", read(lite::velocity_kp)}, {"velocity_ki", read(lite::velocity_ki)},
                    {"velocity_filter", read(lite::velocity_filter)}, {"velocity_limit", read(lite::velocity_limit)}};
        if ((drive != Drive::A7V1 && drive != Drive::H75) || !enabled)
            throw StateError("Drive has no scalar startup sequence");
        std::map<std::string, double> state;
        state["position"] = read(reg::position);
        if (drive == Drive::H75)
            state["current"] = read(reg::current);
        state["velocity"] = read(reg::velocity);
        if (drive == Drive::A7V1)
            state["torque"] = read(reg::torque);
        state["temperature"] = read(reg::temperature);
        state["enabled"] = enabled();
        // H75 does not expose profile velocity/deceleration reads.
        if (drive == Drive::A7V1) {
            state["target"] = read(reg::position);
            state["profile_velocity"] = read(reg::read_control_velocity);
        }
        state["acceleration"] = read(reg::read_acceleration);
        state["position_kp"] = read(reg::read_position_kp);
        state["velocity_kp"] = read(reg::read_velocity_kp);
        state["velocity_ki"] = read(reg::read_velocity_ki);
        return state;
    }

    std::optional<protocol::Ranges> read_ranges(const ReadScalar &read) {
        protocol::Ranges ranges;
        for (size_t i = 0; i < ranges.size(); ++i) {
            const auto [high, low] = protocol::v1_limits[i];
            const auto upper = read(high);
            const auto value = protocol::v1_range(i, read(low), upper);
            if (!value) return {};
            ranges[i] = *value;
        }
        return ranges;
    }

    void maintain(protocol::Drive drive, uint8_t id, protocol::Maintenance operation,
                  const std::function<void(const can::Message &)> &send, const Delay &settle) {
        using protocol::Drive;
        using protocol::Maintenance;
        namespace reg = protocol::v1;
        const bool lite = drive == Drive::A7Lite, wrist = drive == Drive::P7V2;
        if (operation == Maintenance::ResetFault) {
            if (lite) send(protocol::lite_command(id, 4, true));
            else if (wrist) send(protocol::p7_state(id, protocol::p7::disable));
            else send(protocol::command(id, reg::reset));
            return;
        }
        if (operation == Maintenance::CalibrateZero) {
            if (lite) send(protocol::lite_command(id, 6));
            else if (wrist) send(protocol::p7_state(id, protocol::p7::zero));
            else send(protocol::command(id, reg::calibrate_zero));
        } else if (operation != Maintenance::SaveParameters) {
            throw StateError("Unknown drive maintenance operation");
        }
        if (lite) send(protocol::lite_command(id, 22));
        else if (wrist) send(protocol::p7_flash(id, protocol::p7::save, protocol::Word{}));
        else send(protocol::command(id, reg::save));
        if (!lite || operation == Maintenance::CalibrateZero)
            settle(wrist ? 1. : .001);
    }

    void prepare_v1_poll(uint8_t id, const std::function<uint8_t(uint8_t)> &read,
                         const std::function<void()> &set_pp) {
        namespace reg = protocol::v1;
        const auto pp = mode_value(protocol::Drive::A7V1, ControlMode::PP).value();
        const auto mode = read(reg::read_mode);
        if (mode == pp) return;
        const auto prefix = "Motor " + std::to_string(id) + ": ";
        if (read(reg::read_enabled) != 0)
            throw StateError(prefix + "0x08 requires PP (mode " + std::to_string(pp) +
                             "); cannot change mode " + std::to_string(mode) + " while enabled");
        set_pp();
        if (read(reg::read_mode) != pp)
            throw StateError(prefix + "did not enter PP for 0x08");
    }

    std::optional<size_t> initialize(const ArmLayout &profile, const Action &read, const Check &ready,
                                     const std::function<void()> &ptm, const std::function<void()> &patch,
                                     const Action &probe_wrist) {
        using protocol::Drive;
        const auto wrists = profile.watchdog_axes();
        if (!wrists.empty()) {
            ptm();
            patch();
        }
        for (size_t i = 0; i < 7; ++i)
            read(i);
        for (size_t i = 0; i < 7; ++i)
            if (profile.drive(i) != Drive::A7Lite && !ready(i)) return i;
        for (auto i : wrists)
            probe_wrist(i);
        return {};
    }

    std::optional<Mismatch> configure_flash(
        bool current_loop, const std::function<protocol::Word(uint8_t)> &read,
        const std::function<void()> &rest,
        const std::function<void(uint8_t, const protocol::Word &)> &write,
        const std::function<void()> &save) {
        const uint8_t first = current_loop ? protocol::p7::current_loop_first : protocol::p7::mode;
        const uint8_t last = current_loop ? protocol::p7::current_loop_last : protocol::p7::mode;
        const auto expected = [](uint8_t index) {
            if (index == protocol::p7::mode)
                return protocol::unsigned_word(2); // P-T-M
            return protocol::float_word(index % 2 == 0 ? 0.3 : 0.01);
        };
        bool changed = false;
        for (uint8_t i = first; i <= last; ++i)
            changed |= read(i) != expected(i); // Always finish all preflight reads.
        if (!changed)
            return {};
        rest();
        for (uint8_t i = first; i <= last; ++i)
            write(i, expected(i));
        save();
        for (uint8_t i = first; i <= last; ++i) {
            const auto value = read(i);
            if (value != expected(i))
                return Mismatch{i, value, expected(i)};
        }
        return {};
    }

    void configure_modes(bool lite, const Modes &requested, const ModeRead &read,
                         const std::function<bool()> &all_disabled, const Action &write) {
        Axes changes;
        for (size_t i = 0; i < requested.size(); ++i)
            if (!lite || read(i) != requested[i])
                changes.push_back(i);
        if (changes.empty())
            return;
        if (!all_disabled())
            throw StateError(lite ? "Disable A7 Lite before changing control modes"
                                  : "Disable the arm before changing control mode");
        for (auto i : changes)
            write(i);
    }

    std::optional<Axes> inspect_active(bool lite, uint8_t first_id, const States &enabled,
                                       const std::vector<uint8_t> &faults, const ModeRead &read) {
        if (lite && faults.size() != enabled.size())
            throw StateError("Invalid drive fault count");
        for (size_t i = 0; i < faults.size(); ++i) {
            if (!faults[i]) continue;
            std::ostringstream error;
            error << "Motor " << first_id + i << " fault 0x" << std::hex << std::uppercase
                  << std::setw(2) << std::setfill('0') << unsigned(faults[i])
                  << "; disable and reset_error before enabling";
            throw StateError(error.str());
        }
        if (!std::all_of(enabled.begin(), enabled.end(), [](auto on) { return on == true; }))
            return {};
        Axes known;
        std::optional<uint32_t> common;
        bool mixed = false;
        for (size_t i = 0; i < enabled.size(); ++i) {
            const auto mode = read(i);
            if (!mode) continue;
            if (lite && mode != mode_value(protocol::Drive::A7Lite, ControlMode::MIT) &&
                mode != mode_value(protocol::Drive::A7Lite, ControlMode::PP) &&
                mode != mode_value(protocol::Drive::A7Lite, ControlMode::CSP))
                throw StateError("Motor " + std::to_string(first_id + i) +
                                 " reports unsupported run_mode " + std::to_string(*mode));
            if (!lite && common && mode != common) mixed = true;
            common = mode;
            known.push_back(i);
        }
        if (mixed)
            throw StateError("H75 drives report different modes; disable before configuring");
        return known;
    }

    Axes prepare_enable(bool lite, uint8_t first_id, const States &enabled, const Modes &requested,
                        const ModeRead &read, const Action &reset, const Check &write) {
        if (enabled.size() != requested.size())
            throw StateError("Invalid axis mode count");
        Axes ready, changes;
        for (size_t i = 0; i < enabled.size(); ++i) {
            if (!lite && enabled[i] == false) {
                changes.push_back(i);
                continue;
            }
            const auto mode = read(i);
            if (!mode)
                continue;
            if (*mode == requested[i])
                ready.push_back(i);
            else if (enabled[i] == false)
                changes.push_back(i);
            else
                throw StateError("Motor " + std::to_string(first_id + i) +
                                 ": disable before changing control mode" + (lite ? "s" : ""));
        }
        if (!lite)
            for (auto i : changes)
                reset(i);
        for (auto i : changes)
            if (write(i))
                ready.push_back(i);
        std::sort(ready.begin(), ready.end());
        return ready;
    }

    Axes enable(const Axes &ready, const States &enabled, const Action &request,
                const Check &confirm, const Delay &group_delay) {
        Axes confirmed;
        for (auto i : ready) {
            if (enabled.at(i) == true) {
                confirmed.push_back(i);
                continue;
            }
            request(i);
            if (!group_delay && confirm(i))
                confirmed.push_back(i);
        }
        if (group_delay) {
            group_delay(0.1);
            for (auto i : ready)
                if (enabled.at(i) != true && confirm(i))
                    confirmed.push_back(i);
        }
        return confirmed;
    }

    std::pair<std::optional<bool>, std::string> confirm_enable(
        uint8_t id, const std::function<EnableSample(double)> &read) {
        std::pair<std::optional<bool>, std::string> last;
        for (int attempt = 0; attempt < 2; ++attempt) {
            auto [on, fault, reason] = read(0.1);
            if (fault) {
                std::ostringstream error;
                error << "Motor " << unsigned(id) << " fault 0x" << std::hex << std::uppercase
                      << std::setw(2) << std::setfill('0') << unsigned(fault);
                throw StateError(error.str());
            }
            if (on == true) return {true, {}};
            if (reason.empty())
                reason = on == false ? "drive reports disabled" : "unknown drive status";
            last = {on, std::move(reason)};
        }
        return last;
    }

    std::optional<std::string> motion_block(bool fault, std::optional<bool> enabled, bool pending,
                                           std::optional<bool> feedback,
                                           std::optional<std::string> mode, bool position) {
        if (fault) return "faulted";
        if (pending || !enabled || !feedback) return "enable_unconfirmed";
        if (!*enabled || !*feedback) return "disabled";
        if (!mode) return "mode_unknown";
        if (position && *mode != "PP" && *mode != "CSP") return "position_mode_required";
        return {};
    }

    bool release_brakes(const Axes &confirmed, const States &entry, const Check &released,
                        const std::function<bool()> &moving, const Check &hold_and_confirm,
                        const Check &release, const Delay &settle,
                        const std::function<void(const Axes &)> &rollback, std::optional<size_t> brake_count) {
        Axes pending;
        const auto count = brake_count.value_or(layout(ArmModel::H75).brake_count);
        for (size_t i = 0; i < count; ++i)
            if (includes(confirmed, i) && !released(i))
                pending.push_back(i);
        if (pending.empty())
            return false;
        if (moving())
            throw StateError("Cannot release H75 brakes during motion");
        bool sent = false;
        Axes attempted;
        try {
            for (auto i : pending) {
                if (entry.at(i) != false && !hold_and_confirm(i))
                    continue;
                // Newly started drives are covered by the enable rollback.
                // Record attempts before TX: a failed write can still arrive.
                const bool active = entry.at(i) == true;
                if (active) attempted.push_back(i);
                if (release(i)) sent = true;
                else if (active) attempted.pop_back();
            }
            if (sent) settle(0.1);
        } catch (...) {
            if (rollback && !attempted.empty()) rollback(attempted);
            throw;
        }
        return sent;
    }

    Axes disable(const Axes &axes, const Check &lock, const Check &stop, std::optional<size_t> brake_count) {
        Axes failed, sent;
        const auto count = brake_count.value_or(layout(ArmModel::H75).brake_count);
        for (size_t i = 0; i < count; ++i)
            if (lock && includes(axes, i) && !lock(i))
                failed.push_back(i);
        for (auto i : axes)
            if (!includes(failed, i) && stop(i))
                sent.push_back(i);
        return sent;
    }

    void disable_h75(const Axes &axes, const Check &lock, const Action &stop) {
        disable(axes, lock, [&](size_t i) {
            stop(i);
            return true;
        });
    }

    void confirm_stops(const Axes &axes, bool lite, const Check &request,
                       const std::function<bool(size_t, double, bool)> &confirm) {
        using namespace std::chrono;
        Axes pending = axes;
        for (int remaining = lite ? 1 : 0; remaining >= 0 && !pending.empty(); --remaining) {
            Axes sent;
            for (auto i : pending)
                if (request(i)) sent.push_back(i);
            pending.clear();
            const auto until = steady_clock::now() + milliseconds(lite ? 100 : 1000);
            for (auto i : sent) {
                const auto budget = duration<double>(until - steady_clock::now()).count();
                if (!confirm(i, std::max(0.0, budget), remaining == 0))
                    pending.push_back(i);
            }
        }
    }
} // namespace linkerbot::arm::lifecycle

namespace linkerbot::arm {
    std::optional<uint8_t> mode_value(protocol::Drive type, ControlMode mode) {
        using protocol::Drive;
        if (type == Drive::A7Lite) {
            if (mode == ControlMode::PP) return 1;
            if (mode == ControlMode::CSP) return 5;
            if (mode == ControlMode::MIT) return 0;
        } else if (type == Drive::H75) {
            if (mode == ControlMode::PP) return 6;
            if (mode == ControlMode::CSP) return 3;
        } else if (mode == ControlMode::PP) {
            return type == Drive::P7V2 ? 2 : 5;
        }
        return {};
    }

    namespace {
        using namespace std::chrono_literals;
        using transport::Clock;
        using transport::Deadline;
        using protocol::Drive;
        namespace reg = protocol::v1;
        constexpr double pro_period = 1. / 40.;
        constexpr auto pro_brake_settle = 150ms;
        constexpr auto pro_watch_period = 100ms;
        constexpr auto pro_watch_timeout = 3 * pro_watch_period;
        constexpr auto pro_target_freshness = 500ms;
        constexpr double tau = 6.2831853071795864769;
        constexpr uint64_t pro_stream = 1, pro_watch = 2; // Separate from the normal polling owner.

        Deadline pro_lock_deadline(Deadline deadline) {
            if (deadline <= Clock::now() + pro_brake_settle)
                throw can::TimeoutError("Insufficient H75 Pro brake settling time");
            return deadline - pro_brake_settle;
        }

        uint8_t mode_byte(Drive type, ControlMode mode) {
            if (const auto code = mode_value(type, mode)) return *code;
            throw can::ValidationError("Unsupported arm control mode");
        }

        // Both Pro URDFs specify these limits, independent of the gear sign.
        constexpr double pro_velocity_limit(size_t axis) {
            return axis == 2 || axis == 3 ? 1.83 : 3.14;
        }
    } // namespace

    // Checked procedures have exclusive use of the existing arm route. No
    // secondary subscription or read thread. A reply must follow the physical
    // writer's claim, including when two events share one clock tick.
    class ArmDevice::Transition {
        ArmDevice &arm_;
        const uint64_t epoch_;
        const std::shared_ptr<transport::ChangeSignal> changed_;
        std::unique_lock<std::timed_mutex> admission_;
        std::unique_lock<std::mutex> receiver_;
        Deadline deadline_;
        const bool checked_stop_;
        const bool read_only_;
        const double lite_clock_offset_;
        const double standard_clock_offset_;
        bool stopping_ = false;

        void check() const {
            if (Clock::now() >= deadline_)
                throw can::TimeoutError("Arm operation deadline expired");
            // Another stop must interrupt enable/rollback, not an admitted
            // checked stop. The later caller may time out waiting for us.
            if (checked_stop_ ? epoch_ < arm_.resolved_stop_.load() : epoch_ != arm_.stop_epoch_->load())
                throw can::FaultedError("Arm operation interrupted by disable");
        }

      public:
        Transition(ArmDevice &arm, Deadline deadline, std::optional<uint64_t> stop = {},
                   bool read_only = false, double lite_clock_offset = 0, double standard_clock_offset = 0)
            : arm_(arm), epoch_(stop ? *stop : read_only ? arm.stop_epoch_->load() : arm.ready_epoch()),
              changed_(arm.session_->device_notification()), admission_(arm.admit(deadline)),
              receiver_(arm.receiver_, std::try_to_lock), deadline_(deadline),
              checked_stop_(stop.has_value()), read_only_(read_only), lite_clock_offset_(lite_clock_offset),
              standard_clock_offset_(standard_clock_offset),
              stopping_(checked_stop_) {
            const bool pro = arm.state_.model() == ArmModel::H75Pro;
            if (!receiver_ || (!pro && arm_.polling_ != Polling::off))
                throw can::FaultedError("Stop arm polling and external reads before maintenance");
            if (!stopping_) {
                if (pro) arm_.require_pro_connected();
                arm_.check_route();
                if (!read_only_ && (arm_.rollback_pending_ || epoch_ != arm_.resolved_stop_))
                    throw can::FaultedError("Disable confirmation required after failed rollback");
                if (arm_.transition_ && !arm_.transition_->completed())
                    throw can::FaultedError("An arm enable or disable is pending");
            }
            check();
            if (!stopping_ && !pro) arm_.cycle_->cancel_targets(); // Pro uses explicit motion cancellation.
        }

        // Reserve a fraction of the remaining budget before a reversible
        // transition. A missing reply must not spend the cleanup allowance.
        void reserve_rollback(Clock::duration settle) {
            check();
            const auto spare = deadline_ - Clock::now() - settle;
            if (spare <= Clock::duration::zero())
                throw can::TimeoutError("Insufficient arm settling time");
            deadline_ -= std::min<Clock::duration>(100ms, spare / 4);
        }

        void rollback(Deadline deadline) {
            deadline_ = deadline;
            stopping_ = true;
        }

        void reserve_pro_rollback() {
            check();
            const auto spare = deadline_ - Clock::now() - pro_brake_settle;
            if (spare <= Clock::duration::zero())
                throw can::TimeoutError("Insufficient H75 Pro brake settling time");
            deadline_ -= std::min<Clock::duration>(450ms, pro_brake_settle + spare / 2);
        }

        void pro_admit(std::optional<uint64_t> expected_epoch) const {
            if (expected_epoch && *expected_epoch != epoch_)
                throw can::FaultedError("H75 Pro operation was cancelled before it started");
        }

        bool interrupted() const {
            return Clock::now() >= deadline_ || epoch_ != arm_.stop_epoch_->load();
        }

        uint64_t epoch() const noexcept { return epoch_; }

        void wait(double seconds) const {
            const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                                std::chrono::duration<double>(seconds));
            if (until > deadline_)
                throw can::TimeoutError("Insufficient arm settling time");
            while (Clock::now() < until) {
                const auto seen = changed_->revision();
                check();
                // This transition owns both read locks. Polls are still live,
                // so consume feedback here while the background reader cannot.
                if (arm_.state_.model() == ArmModel::H75Pro && arm_.drain_pro_feedback_locked(21))
                    continue;
                (void)changed_->wait_until(seen, until);
            }
            check();
        }

        uint64_t send_batch(std::vector<can::Message> frames, Guard interlock = {},
                            Deadline budget = Deadline::max()) {
            if (frames.empty()) return 0;
            check();
            const auto count = frames.size();
            const auto until = std::min(deadline_, budget);
            // Stops bypass the normal admission epoch, not the explicit
            // drive interlock guarding a measured hold.
            auto ticket = arm_.submit(std::move(frames), until, stopping_,
                                      stopping_ || read_only_ ? std::move(interlock) : arm_.guard(std::move(interlock)));
            try {
                // The same notification wakes on stop, primary RX and TX
                // completion, even if physical I/O is still blocked.
                for (;;) {
                    const auto seen = changed_->revision();
                    check();
                    if (ticket.completed()) break;
                    if (Clock::now() >= until)
                        throw can::TimeoutError("Arm send deadline expired");
                    (void)changed_->wait_until(seen, until);
                }
                const auto result = ticket.result();
                if (result.error && result.outcome != transport::SendOutcome::cancelled)
                    std::rethrow_exception(result.error);
                if (result.outcome == transport::SendOutcome::expired)
                    throw can::TimeoutError("Arm send deadline expired");
                if (result.outcome != transport::SendOutcome::dispatched ||
                    result.sent_frames != count || !result.claimed_order)
                    throw can::FaultedError("Arm command was not dispatched");
                return *result.claimed_order;
            } catch (...) {
                arm_.session_->cancel_pending({ticket});
                throw;
            }
        }

        uint64_t send(const can::Message &frame, Guard interlock = {}) {
            return send_batch({frame}, std::move(interlock));
        }

        template <typename Match>
        can::Message receive(Match match, Deadline budget = Deadline::max(),
                             Clock::duration window = 100ms) {
            const auto until = std::min({deadline_, budget, Clock::now() + window});
            while (Clock::now() < until) {
                const auto seen = changed_->revision();
                check();
                const auto packet = arm_.inbox_->try_receive();
                arm_.check_route();
                if (!packet) {
                    (void)changed_->wait_until(seen, until);
                    continue;
                }
                if (packet->generation != arm_.generation_)
                    throw can::ClosedError("Arm session changed during maintenance");
                const auto &frame = packet->message;
                const auto at = std::chrono::duration<double>(packet->received_at.time_since_epoch());
                const auto sample = arm_.state_.consume_with_lite_offset(
                    frame, at.count() + standard_clock_offset_, lite_clock_offset_);
                if (packet->received_at <= until && match(packet->received_order, frame, sample))
                    return frame;
            }
            throw can::TimeoutError("No matching arm reply");
        }

        template <typename Match>
        can::Message exchange(const can::Message &request, Match match) {
            const auto claim = send(request);
            return receive([&](auto order, const auto &frame, const auto &sample) {
                return order > claim && match(frame, sample);
            });
        }

        protocol::Word flash(size_t i, uint8_t index, Clock::duration window = 100ms) {
            const auto id = arm_.state_.motor_id(i);
            const auto budget = Clock::now() + window;
            const auto claim = send_batch({protocol::p7_flash(id, index)}, {}, budget);
            const auto reply = receive([=](auto order, const auto &f, const auto &) {
                const auto decoded = protocol::flash_reply(id, f);
                return order > claim && decoded && decoded->index == index;
            }, budget, window);
            return protocol::flash_reply(id, reply)->value;
        }

        void p7_startup_state(size_t i, uint8_t command, Clock::duration window) {
            const auto id = arm_.state_.motor_id(i);
            const auto claim = send(protocol::p7_state(id, command));
            receive([=](auto order, const auto &f, const auto &sample) {
                return order > claim && f.id == id && sample && protocol::p7_feedback(f).has_value();
            }, Deadline::max(), window);
        }

        bool status_reply(size_t i, const can::Message &f, const JointFeedback &sample) const {
            const auto id = arm_.state_.motor_id(i);
            if (sample.motor_id != id) return false;
            const auto type = arm_.state_.drive(i);
            if (type == Drive::A7Lite) return (f.id >> 24) == 2 && (f.id & 0xff) == protocol::lite::master_id;
            return f.id == id && (type == Drive::P7V2 || f.data[0] == protocol::v1::read_enabled);
        }

        bool enabled(size_t i, bool allow_fault = false) {
            exchange(arm_.state_.status_request(i), [=](const auto &f, const auto &sample) {
                return sample && status_reply(i, f, *sample);
            });
            const auto state = arm_.state_.latest(i);
            if (!state.enabled || (!stopping_ && !allow_fault && state.fault.value_or(0)))
                throw can::FaultedError("Invalid or faulted drive status");
            return *state.enabled;
        }

        uint32_t mode(size_t i) {
            const auto id = arm_.state_.motor_id(i);
            if (arm_.state_.drive(i) == Drive::P7V2)
                return protocol::read_unsigned(flash(i, protocol::p7::mode));
            const bool lite = arm_.state_.drive(i) == Drive::A7Lite;
            const auto request = lite ? protocol::lite_register(id, protocol::lite::mode) : protocol::command(id, protocol::v1::read_mode);
            exchange(request, [=](const auto &f, auto &sample) {
                if (!sample || sample->motor_id != id) return false;
                if (!lite) return f.id == id && f.data[0] == protocol::v1::read_mode;
                const auto reply = protocol::lite_reply(id, f);
                return reply && reply->index == protocol::lite::mode;
            });
            return arm_.state_.latest(i).mode.value();
        }

        protocol::Word position(size_t i) {
            const auto id = arm_.state_.motor_id(i);
            const auto f = exchange(protocol::command(id, protocol::v1::position), [=](const auto &m, auto &sample) {
                return sample && m.id == id && m.data[0] == protocol::v1::position;
            });
            if (!arm_.state_.latest(i).angle)
                throw can::FaultedError("Invalid drive position");
            return {f.data[1], f.data[2], f.data[3], f.data[4]};
        }

        double lite_read(size_t i, uint16_t index, Clock::duration window) {
            const auto id = arm_.state_.motor_id(i);
            const auto budget = Clock::now() + window;
            const auto claim = send_batch({protocol::lite_register(id, index)}, {}, budget);
            const auto frame = receive([&](auto order, const auto &frame, const auto &) {
                const auto reply = protocol::lite_reply(id, frame);
                return order > claim && reply && reply->index == index &&
                       std::isfinite(protocol::read_float(reply->value));
            }, budget, window);
            return protocol::read_float(protocol::lite_reply(id, frame)->value);
        }

        can::Message scalar_read(size_t i, uint8_t op, Clock::duration window, bool byte_reply = false) {
            const auto id = arm_.state_.motor_id(i);
            const auto h75 = arm_.state_.drive(i) == Drive::H75;
            const auto budget = Clock::now() + window;
            const auto claim = send_batch({protocol::command(id, op)}, {}, budget);
            return receive([&](auto order, const auto &f, const auto &sample) {
                if (order <= claim || f.id != id || f.is_extended || f.is_fd || f.is_brs ||
                    !f.is_rx.value_or(true) || f.format == can::FrameFormat::kFd ||
                    f.dlc < 2 || f.dlc > 8 || f.data[0] != op)
                    return false;
                if (byte_reply) return true;
                if (h75 && op == protocol::v1::temperature)
                    return sample.has_value(); // ArmState validates the variable-width IQ8 reply.
                if (f.dlc < 5) return false;
                return h75 || std::isfinite(protocol::read_float({f.data[1], f.data[2], f.data[3], f.data[4]}));
            }, budget, window);
        }

        void pro_command(uint8_t op, uint8_t value, unsigned mask = 0x7f, Guard interlock = {}) {
            std::vector<can::Message> commands;
            for (size_t i = 0; i < 7; ++i)
                if (mask & (1u << i))
                    commands.push_back(protocol::command(arm_.state_.motor_id(i), op, value));
            const auto until = op == reg::brake && !value ? pro_lock_deadline(deadline_) : deadline_;
            send_batch(std::move(commands), std::move(interlock), until);
        }

        std::array<JointFeedback, 7> pro_read(uint8_t op, unsigned missing = 0x7f) {
            std::array<JointFeedback, 7> axes;
            auto probe = [&] {
                std::vector<can::Message> queries;
                for (size_t i = 0; i < axes.size(); ++i)
                    if (missing & (1u << i))
                        queries.push_back(protocol::command(arm_.state_.motor_id(i), op));
                return send_batch(std::move(queries));
            };
            const auto claim = probe();
            const auto collect = [&](auto window) {
                receive([&](auto order, const auto &f, const auto &sample) {
                    if (order <= claim || !sample || f.data[0] != op) return false;
                    const auto axis = sample->motor_id - arm_.state_.motor_id(0);
                    axes[axis] = *sample;
                    missing &= ~(1u << axis);
                    return missing == 0;
                }, Deadline::max(), window);
            };
            try {
                collect(45ms);
            } catch (const can::TimeoutError &) {
                // Some adapters delay their final replies until the next
                // query. Retry only missing reads, never a state write.
                try {
                    probe();
                    collect(205ms);
                } catch (const can::TimeoutError &error) {
                    std::string ids;
                    for (size_t i = 0; i < axes.size(); ++i)
                        if (missing & (1u << i)) ids += " " + std::to_string(arm_.state_.motor_id(i));
                    throw can::TimeoutError("Missing H75 Pro reply from CAN ID" + ids, error.system_error());
                }
            }
            return axes;
        }

        ArmState::Angles pro_turns() {
            const auto axes = pro_read(reg::position);
            ArmState::Angles turns;
            for (size_t i = 0; i < turns.size(); ++i)
                turns[i] = *axes[i].h75_pro->motor_turns;
            return turns;
        }

        void pro_hold(Guard interlock = {}, unsigned expected_mode = 0,
                      const transport::axis::ModeSnapshot &modes = {}) {
            const auto check_mode = [&] {
                if (modes)
                    for (size_t i = 0; i < 7; ++i)
                        arm_.cycle_->require_mode(arm_.state_.motor_id(i), expected_mode, modes);
            };
            const auto turns = pro_turns();
            check_mode();
            std::vector<can::Message> frames;
            for (size_t i = 0; i < turns.size(); ++i) {
                // A status change can arrive with the position reads. The
                // pre-enable reference is intentionally sent while disabled.
                if (expected_mode) {
                    const auto axis = arm_.state_.latest(i);
                    if (axis.mode != expected_mode || axis.pro_target_valid_until() <= Clock::now())
                        throw can::FaultedError("H75 Pro hold not confirmed on CAN ID " +
                                                std::to_string(axis.motor_id));
                }
                // IQ24 words are exactly representable in double, so this
                // preserves every bit of the 0x06 response.
                frames.push_back(protocol::write(arm_.state_.motor_id(i), reg::write_position,
                                                protocol::iq24(turns[i])));
            }
            try {
                send_batch(std::move(frames), std::move(interlock));
            } catch (const can::FaultedError &) {
                check_mode(); // Report the axis if the TX claim guard vetoed this hold.
                throw;
            }
            check_mode();
        }

        void pro_check_alarm() {
            for (const auto &axis : pro_read(reg::h75_alarm))
                if (axis.h75_pro->has_alarm())
                    throw can::FaultedError("H75 Pro drive alarm on CAN ID " + std::to_string(axis.motor_id));
        }

        void pro_reset_error() {
            std::vector<can::Message> frames;
            for (size_t i = 0; i < 7; ++i)
                lifecycle::maintain(arm_.state_.drive(i), arm_.state_.motor_id(i), protocol::Maintenance::ResetFault,
                                    [&](const auto &frame) { frames.push_back(frame); },
                                    [&](double delay) { wait(delay); });
            send_batch(std::move(frames));
            pro_check_alarm();
        }

        unsigned pro_enabled() {
            unsigned mask = 0;
            const auto axes = pro_read(reg::read_enabled);
            for (size_t i = 0; i < axes.size(); ++i)
                if (axes[i].enabled == true) mask |= 1u << i;
            return mask;
        }

        void pro_confirm_enabled(bool enabled) {
            const unsigned wanted = enabled ? 0x7f : 0;
            for (int attempt = 0; attempt < 4; ++attempt) {
                if (pro_enabled() == wanted) return;
                if (attempt < 3) wait(.02);
            }
            throw can::FaultedError(enabled ? "H75 Pro enable readback failed" :
                                             "H75 Pro disable readback failed");
        }

        void pro_set_mode(uint8_t mode) {
            const auto modes = pro_read(reg::read_mode);
            unsigned changed = 0;
            for (size_t i = 0; i < modes.size(); ++i)
                if (modes[i].mode != mode) changed |= 1u << i;
            if (!changed) return;
            pro_command(reg::write_mode, mode, changed);
            for (int attempt = 0; attempt < 4; ++attempt) {
                const auto axes = pro_read(reg::read_mode);
                if (std::all_of(axes.begin(), axes.end(), [=](const auto &a) { return a.mode == mode; }))
                    return;
                if (attempt < 3) wait(.02);
            }
            throw can::FaultedError("H75 Pro mode readback failed");
        }

        unsigned pro_check_position_mode(uint8_t expected = 0) {
            const auto axes = pro_read(reg::read_mode);
            const auto mode = axes[0].mode;
            for (const auto &axis : axes) {
                if ((axis.mode != 3 && axis.mode != 6) || (expected && axis.mode != expected))
                    throw can::FaultedError("H75 Pro position mode not confirmed on CAN ID " +
                                            std::to_string(axis.motor_id));
                if (axis.mode != mode)
                    throw can::FaultedError("H75 Pro requires all drives in one PP or CSP mode; CAN ID " +
                                            std::to_string(axes[0].motor_id) + " differs from CAN ID " +
                                            std::to_string(axis.motor_id));
            }
            return *mode;
        }

        void disable(const lifecycle::Axes &axes) {
            stopping_ = true;
            arm_.stopped_ = true;
            arm_.rollback_pending_ = true;
            std::array<bool, 7> sent{}, confirmed{};
            std::array<uint64_t, 7> claims{};
            std::exception_ptr failure;
            const auto lock = [&](size_t i) {
                arm_.brake_revisions_[i].reset();
                arm_.brake_guards_[i] = {};
                try {
                    send(protocol::command(arm_.state_.motor_id(i), protocol::v1::brake, 0));
                    return true;
                } catch (...) {
                    if (!failure) failure = std::current_exception();
                    return false;
                }
            };
            const auto stop = [&](size_t i) {
                try {
                    send(arm_.state_.enable_request(i, false));
                    sent[i] = true;
                } catch (...) {
                    if (!failure) failure = std::current_exception();
                }
                return sent[i];
            };
            const auto stopped = lifecycle::disable(
                axes, lock, stop, layout(arm_.state_.model()).brake_count);

            // Both SDKs confirm stops in rounds. Only Lite retries a stale
            // reply, using a fresh claim and without repeating the stop write.
            std::array<std::optional<bool>, 7> replies{};
            lifecycle::confirm_stops(
                stopped, arm_.state_.drive(0) == protocol::Drive::A7Lite,
                [&](size_t i) {
                    replies[i].reset();
                    try {
                        claims[i] = send(arm_.state_.status_request(i));
                        return true;
                    } catch (...) {
                        claims[i] = 0;
                        if (!failure) failure = std::current_exception();
                        return false;
                    }
                },
                [&](size_t i, double budget, bool last) {
                    std::exception_ptr timeout;
                    if (!replies[i]) {
                        try {
                            // Packets for other axes are retained in this
                            // round even if they arrived ahead of this axis.
                            const auto window = std::chrono::duration_cast<Clock::duration>(
                                std::chrono::duration<double>(budget));
                            receive([&](uint64_t order, const auto &frame, const auto &sample) {
                                if (!sample) return false;
                                const size_t axis = sample->motor_id - arm_.state_.motor_id(0);
                                if (axis >= claims.size() || !claims[axis] || order <= claims[axis] ||
                                    !status_reply(axis, frame, *sample)) return false;
                                claims[axis] = 0;
                                replies[axis] = sample->enabled == false;
                                return axis == i;
                            }, Clock::now() + window, window);
                        } catch (const can::TimeoutError &) {
                            timeout = std::current_exception();
                        } catch (...) {
                            if (!failure) failure = std::current_exception();
                            return true;
                        }
                    }
                    confirmed[i] = replies[i] == true;
                    if (!confirmed[i] && last && !failure)
                        failure = timeout ? timeout :
                            std::make_exception_ptr(can::FaultedError("Drive not disabled"));
                    return confirmed[i];
                });
            if (failure) {
                std::ostringstream detail;
                for (auto i : axes)
                    detail << " J" << i + 1 << '='
                           << (confirmed[i] ? "off" : sent[i] ? "sent-unconfirmed" : "tx-unconfirmed");
                try {
                    std::rethrow_exception(failure);
                } catch (const can::TimeoutError &e) {
                    throw can::TimeoutError(e.what() + detail.str(), e.system_error());
                } catch (const can::TransportIOError &e) {
                    throw can::TransportIOError(e.what() + detail.str(), e.system_error(), e.native_status());
                } catch (const can::FaultedError &e) {
                    throw can::FaultedError(e.what() + detail.str());
                }
            }
            arm_.rollback_pending_ = false;
            arm_.transition_.reset();
        }
    };

    LiteStartup ArmDevice::read_lite_startup(Deadline deadline, double lite_clock_offset) {
        if (state_.drive(0) != Drive::A7Lite)
            throw can::ValidationError("This startup procedure requires an A7 Lite drive");
        Transition io(*this, deadline, {}, true, lite_clock_offset);
        const auto now = [] {
            return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        };
        const auto started = now();
        const auto probe_deadline = std::min(
            started + lifecycle::startup_timeout_s,
            std::chrono::duration<double>(deadline.time_since_epoch()).count());
        LiteStartup result;
        result.missing = lifecycle::probe_motors(result.parameters.size(), probe_deadline, now,
            [&](size_t i, unsigned, double timeout) {
                try {
                    (void)io.lite_read(i, protocol::lite::position,
                        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout)));
                    return true;
                } catch (const can::TimeoutError &) {
                    return false;
                }
            });
        result.discovery_elapsed_s = now() - started;
        if (result.missing.empty()) {
            for (size_t i = 0; i < result.parameters.size(); ++i) {
                result.parameters[i] = lifecycle::read_parameters(Drive::A7Lite,
                    [&](uint16_t index) { return io.lite_read(i, index, 1s); }, {});
            }
        }
        return result;
    }

    ScalarStartup ArmDevice::read_scalar_startup(Deadline deadline, double clock_offset,
                                                const std::function<void()> &prepare_p7_wrists) {
        using namespace protocol::v1;
        const auto drive = state_.drive(0);
        const bool p7 = state_.drive(6) == Drive::P7V2;
        if ((drive != Drive::A7V1 && drive != Drive::H75) || state_.model() == ArmModel::H75Pro ||
            (p7 != static_cast<bool>(prepare_p7_wrists)))
            throw can::ValidationError("Standard startup needs scalar drives and explicit P7 wrist preparation");
        Transition io(*this, deadline, {}, true, 0, clock_offset);
        const auto now = [] {
            return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        };
        const auto started = now();
        const auto probe_deadline = std::min(
            started + lifecycle::startup_timeout_s,
            std::chrono::duration<double>(deadline.time_since_epoch()).count());
        ScalarStartup result;
        const bool h75 = drive == Drive::H75;
        result.missing = lifecycle::probe_motors(result.parameters.size(), probe_deadline, now,
            [&](size_t i, unsigned, double timeout) {
                try {
                    const auto window = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout));
                    if (state_.drive(i) == Drive::P7V2) io.flash(i, protocol::p7::mode, window);
                    else io.scalar_read(i, h75 ? h75_handshake : handshake, window, true);
                    return true;
                } catch (const can::TimeoutError &) {
                    return false;
                }
            });
        result.discovery_elapsed_s = now() - started;
        if (!result.missing.empty()) return result;

        if (p7) prepare_p7_wrists();

        for (size_t i = 0; i < result.parameters.size(); ++i) {
            if (state_.drive(i) == Drive::P7V2) {
                try {
                    io.p7_startup_state(i, protocol::p7::disable, 1s);
                } catch (const can::TimeoutError &) {
                    throw can::TimeoutError("Motor " + std::to_string(state_.motor_id(i)) +
                                            " did not return initial P7 feedback within 1.0s");
                }
                result.parameters[i]["target"] = state_.latest(i).angle.value();
                continue;
            }
            const auto read = [&](uint16_t index, Clock::duration window) {
                const auto f = io.scalar_read(i, static_cast<uint8_t>(index), window);
                const protocol::Word word{f.data[1], f.data[2], f.data[3], f.data[4]};
                if (!h75) return protocol::read_float(word);
                if (index == position || index == current || index == velocity || index == temperature)
                    return state_.scales_[i]->sensor(static_cast<uint8_t>(index), f.data.data() + 1, f.dlc - 1);
                return protocol::read_iq24(word);
            };
            result.parameters[i] = lifecycle::read_parameters(drive,
                [&](uint16_t index) { return read(index, 1s); }, [&] {
                    const auto reply = io.scalar_read(i, read_enabled, 1s, true);
                    if (reply.data[1] > 1)
                        throw lifecycle::StateError("Motor " + std::to_string(state_.motor_id(i)) +
                            " returned invalid enable state " + std::to_string(reply.data[1]));
                    return reply.data[1] != 0;
                });
            if (!h75) {
                try {
                    result.ranges[i] = lifecycle::read_ranges([&](uint16_t index) { return read(index, 20ms); });
                } catch (const can::TimeoutError &) {
                    // Old drives need not implement the optional packed ranges.
                }
                state_.set_ranges(i, result.ranges[i]);
            }
        }
        for (size_t i = 0; i < result.feedback.size(); ++i) {
            if (state_.drive(i) != Drive::P7V2) continue;
            try {
                io.p7_startup_state(i, protocol::p7::query, 100ms);
            } catch (const can::TimeoutError &) {
                throw lifecycle::StateError("Motor " + std::to_string(state_.motor_id(i)) + ": no complete FA feedback");
            }
        }
        // Reading another axis can also deliver a newer sample for this one.
        // Project all axes only once the last startup exchange has completed.
        for (size_t i = 0; i < result.feedback.size(); ++i) {
            const auto sample = state_.latest(i);
            if (!sample.angle || !sample.velocity || (!sample.current && !sample.torque) ||
                !sample.temperature || !sample.enabled.has_value())
                throw lifecycle::StateError("Motor " + std::to_string(state_.motor_id(i)) +
                                            " has incomplete startup feedback");
            result.feedback[i] = sample;
        }
        return result;
    }

    protocol::Word ArmDevice::read_lite_register(size_t i, uint16_t index, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        const auto id = state_.motor_id(i);
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("This register read requires an A7 Lite drive");
        const auto reply_id = 0x11000000u | protocol::lite::master_id | (uint32_t(id) << 8);
        return read_observed_register(protocol::lite_register(id, index),
            {reply_id, 0x1fffffffu, true}, index, deadline,
            [id](const auto &frame) { return protocol::lite_reply(id, frame); },
            enable_io_guard(enable_revision));
    }

    protocol::Word ArmDevice::read_p7_flash(size_t i, uint8_t index, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        const auto id = state_.motor_id(i);
        if (state_.drive(i) != Drive::P7V2)
            throw can::ValidationError("This Flash read requires a P7 wrist");
        const auto request = protocol::p7_flash(id, index);
        return read_observed_register(request, {request.id, 0x7ffu, false}, index, deadline,
            [id](const auto &frame) { return protocol::flash_reply(id, frame); },
            enable_io_guard(enable_revision));
    }

    void ArmDevice::write_p7_flash(size_t i, uint8_t index, const protocol::Word &value, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::P7V2)
            throw can::ValidationError("This Flash write requires a P7 wrist");
        send_lifecycle_frame(protocol::p7_flash(state_.motor_id(i), index, value), deadline,
                             enable_io_guard(enable_revision));
    }

    can::Message ArmDevice::read_scalar_diagnostic(size_t i, uint8_t opcode, Deadline deadline) {
        const auto id = state_.motor_id(i);
        const auto drive = state_.drive(i);
        const bool version = drive == Drive::A7V1 && opcode == protocol::v1::handshake;
        const bool serial = drive == Drive::H75 && opcode == protocol::v1::h75_serial;
        if (!version && !serial)
            throw can::ValidationError("Unsupported scalar drive diagnostic");
        // Preserve short replies that the caller reports as state errors.
        const auto min_dlc = version ? 2 : 5;
        return exchange_observed(protocol::command(id, opcode), {id, 0x7ffu, false}, deadline,
            Clock::duration::max(), [=](const auto &f) {
                return f.id == id && !f.is_extended && !f.is_fd && !f.is_brs &&
                    f.is_rx.value_or(true) && f.format != can::FrameFormat::kFd &&
                    f.dlc >= min_dlc && f.dlc <= 8 && f.data[0] == opcode;
            }).message;
    }

    transport::RoutedMessage ArmDevice::read_scalar_state(size_t i, uint8_t opcode,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        return finish_scalar_state(*begin_scalar_state(i, opcode, deadline, enable_revision), deadline);
    }

    std::shared_ptr<ArmDevice::StatusProbe> ArmDevice::begin_scalar_state(size_t i, uint8_t opcode,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        const auto drive = state_.drive(i);
        const bool position = drive == Drive::H75 && opcode == reg::position;
        if ((drive != Drive::A7V1 && drive != Drive::H75) ||
            (opcode != reg::read_enabled && opcode != reg::read_mode && !position))
            throw can::ValidationError("Unsupported scalar drive state query");
        const auto id = state_.motor_id(i);
        const auto closed = lifecycle_writes_.token();
        const auto interrupted = enable_io_guard(enable_revision);
        if (closed.cancelled()) throw can::ClosedError("Arm register observation closed");
        if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
        auto probe = std::make_shared<StatusProbe>();
        probe->owner_ = this;
        probe->session_ = session_;
        probe->inbox_ = session_->observe_rules({{id, 0x7ffu, false}}, 64);
        probe->opcode_ = opcode;
        probe->revision_ = enable_revision;
        probe->ticket_ = submit({protocol::command(id, opcode)}, deadline, false, [closed, interrupted] {
            return closed.cancelled() || (interrupted && interrupted());
        });
        return probe;
    }

    transport::RoutedMessage ArmDevice::finish_scalar_state(const StatusProbe &probe, Deadline deadline) {
        if (probe.owner_ != this || !probe.ticket_)
            throw can::ValidationError("Scalar state probe belongs to a different operation");
        struct CloseObservation {
            transport::RouteInbox &inbox;
            ~CloseObservation() { inbox.close(); }
        } close{*probe.inbox_};
        const auto interrupted = enable_io_guard(probe.revision_);
        const auto claim = wait_for_observed_send(*probe.ticket_, deadline, interrupted);
        return receive_observed(*probe.inbox_, claim, deadline, [opcode = probe.opcode_](const auto &f) {
            return !f.is_extended && !f.is_fd && !f.is_brs && f.is_rx.value_or(true) &&
                f.format != can::FrameFormat::kFd && f.dlc >= (opcode == reg::position ? 5 : 2) &&
                f.dlc <= 8 && f.data[0] == opcode;
        }, interrupted);
    }

    ArmDevice::Guard ArmDevice::enable_io_guard(std::optional<uint64_t> revision) const {
        if (!revision) return {};
        return [epoch = enable_io_epoch_, expected = *revision] { return epoch->load() != expected; };
    }

    void ArmDevice::interrupt_enable_io() {
        ++*enable_io_epoch_;
        session_->notification()->notify();
    }

    protocol::Word ArmDevice::read_observed_register(const can::Message &request,
            const transport::RouteRule &route, uint32_t index, Deadline deadline,
            const std::function<std::optional<protocol::RegisterReply>(const can::Message &)> &decode,
            Guard interrupted) {
        return decode(exchange_observed(request, route, deadline, Clock::duration::max(),
            [&](const auto &frame) {
                const auto reply = decode(frame);
                return reply && reply->index == index;
            }, std::move(interrupted)).message)->value;
    }

    transport::RoutedMessage ArmDevice::exchange_observed(const can::Message &request,
            const transport::RouteRule &route, Deadline deadline, Clock::duration reply_window,
            const std::function<bool(const can::Message &)> &matches, Guard interrupted) {
        // Own only the temporary observation. The primary still delivers the
        // same frame to callbacks and to the ordinary state consumer.
        const auto closed = lifecycle_writes_.token();
        const auto check = [&] {
            if (closed.cancelled()) throw can::ClosedError("Arm register observation closed");
            if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
        };
        check();
        auto inbox = session_->observe_rules({route}, 64);
        struct CloseObservation {
            transport::RouteInbox &inbox;
            ~CloseObservation() { inbox.close(); }
        } close{*inbox}; // DeviceSession retains an inbox reference until it is closed.
        const auto ticket = submit({request}, deadline, false, [closed, interrupted] {
            return closed.cancelled() || (interrupted && interrupted());
        });
        try {
            const auto claim = wait_for_observed_send(ticket, deadline, interrupted);
            const auto now = Clock::now();
            const auto until = deadline - now < reply_window ? deadline : now + reply_window;
            return receive_observed(*inbox, claim, until, matches, interrupted);
        } catch (...) {
            cancel_unclaimed(ticket);
            throw;
        }
    }

    uint64_t ArmDevice::wait_for_observed_send(const transport::SendReceipt &ticket, Deadline deadline,
            const Guard &interrupted) {
        const auto closed = lifecycle_writes_.token();
        const auto changed = session_->notification();
        while (true) {
            const auto seen = changed->revision();
            if (closed.cancelled()) throw can::ClosedError("Arm register observation closed");
            if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
            if (ticket.completed()) return wait_for_send(ticket, deadline);
            if (Clock::now() >= deadline) throw can::TimeoutError("Arm read request timed out");
            if (!session_->health().accepting) throw can::ClosedError("Arm register observation closed");
            (void)changed->wait_until(seen, deadline);
        }
    }

    void ArmDevice::cancel_unclaimed(const transport::SendReceipt &ticket) noexcept {
        try {
            session_->cancel_pending({ticket});
        } catch (...) {
            // Preserve the causal timeout, cancellation or transport error.
        }
    }

    transport::RoutedMessage ArmDevice::receive_observed(transport::RouteInbox &inbox, uint64_t claim,
            Deadline deadline, const std::function<bool(const can::Message &)> &matches,
            const Guard &interrupted) {
        const auto closed = lifecycle_writes_.token();
        const auto changed = session_->notification();
        // An expired shared readback round may already have an on-time reply
        // buffered. Drain only the initial queued messages after the deadline.
        auto buffered = inbox.health().pending;
        while (true) {
            const auto seen = changed->revision();
            if (closed.cancelled()) throw can::ClosedError("Arm register observation closed");
            if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
            const auto health = inbox.health();
            if (health.closed || health.generation != generation_)
                throw can::ClosedError("Arm register observation closed");
            if (health.overflow) throw can::FaultedError("Arm register observation overflowed");
            if (Clock::now() >= deadline && buffered == 0) break;
            if (const auto packet = inbox.try_receive()) {
                if (buffered) --buffered;
                if (packet->received_order > claim && packet->received_at <= deadline && matches(packet->message))
                    return *packet;
            } else {
                if (Clock::now() >= deadline) break;
                (void)changed->wait_until(seen, deadline);
            }
        }
        throw can::TimeoutError("No matching arm register reply");
    }

    ArmDevice::StatusProbe::~StatusProbe() {
        if (inbox_) inbox_->close();
        if (ticket_ && !ticket_->completed()) {
            try {
                session_->cancel_pending({*ticket_});
            } catch (...) {
                // Device close has already invalidated the receipt.
            }
        }
    }

    std::shared_ptr<ArmDevice::LiteStatusProbe> ArmDevice::begin_lite_status(size_t i,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("Status request requires A7 Lite drives");
        const auto id = state_.motor_id(i);
        return begin_feedback_status(state_.status_request(i),
            {uint32_t(id) << 8 | protocol::lite::master_id, 0xffffu, true}, false, deadline, enable_revision);
    }

    std::shared_ptr<ArmDevice::StatusProbe> ArmDevice::begin_p7_status(size_t i, bool rest,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::P7V2)
            throw can::ValidationError("Status request requires P7 wrist drives");
        const auto id = state_.motor_id(i);
        return begin_feedback_status(rest ? state_.enable_request(i, false) : state_.status_request(i),
            {id, 0x7ffu, false}, true, deadline, enable_revision);
    }

    std::shared_ptr<ArmDevice::StatusProbe> ArmDevice::begin_feedback_status(
            const can::Message &request, const transport::RouteRule &route, bool p7,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        auto probe = std::make_shared<StatusProbe>();
        probe->owner_ = this;
        probe->inbox_ = session_->observe_rules({route}, 64);
        probe->p7_ = p7;
        probe->revision_ = enable_revision;
        probe->claim_ = send_lifecycle_frame(request, deadline, enable_io_guard(enable_revision));
        return probe;
    }

    transport::RoutedMessage ArmDevice::finish_lite_status(const LiteStatusProbe &probe, Deadline deadline) {
        return finish_feedback_status(probe, false, deadline);
    }

    transport::RoutedMessage ArmDevice::finish_p7_status(const StatusProbe &probe, Deadline deadline) {
        return finish_feedback_status(probe, true, deadline);
    }

    transport::RoutedMessage ArmDevice::finish_feedback_status(const StatusProbe &probe, bool p7, Deadline deadline) {
        if (probe.owner_ != this || !probe.inbox_ || probe.ticket_ || probe.p7_ != p7)
            throw can::ValidationError("Status probe belongs to a different arm");
        struct CloseObservation {
            transport::RouteInbox &inbox;
            ~CloseObservation() { inbox.close(); }
        } close{*probe.inbox_};
        return receive_observed(*probe.inbox_, probe.claim_, deadline,
            [p7](const auto &frame) {
                return p7 ? protocol::p7_feedback(frame).has_value() : protocol::lite::is_feedback(frame);
            },
            enable_io_guard(probe.revision_));
    }

    void ArmDevice::cancel_lifecycle_writes() {
        lifecycle_writes_.cancel();
        session_->notification()->notify();
    }

    uint64_t ArmDevice::send_lifecycle_frame(const can::Message &frame, Deadline deadline, Guard interrupted,
            bool *claimed) {
        const auto cancelled = lifecycle_writes_.token();
        if (cancelled.cancelled())
            throw can::ClosedError("Arm lifecycle writes are closed");
        if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
        transport::SendOptions options;
        options.deadline = deadline;
        options.deadline_policy = transport::DeadlinePolicy::kDispatchStart;
        options.expected_generation = generation_;
        options.cancellation = cancelled;
        options.cancel_before_claim = interrupted;
        const auto changed = session_->notification();
        const auto ticket = session_->submit({{frame}}, options);
        try {
            for (;;) {
                const auto seen = changed->revision();
                if (cancelled.cancelled())
                    throw can::ClosedError("Arm lifecycle writes are closed");
                if (interrupted && interrupted()) throw transport::CancelledError("Enable interrupted");
                const auto result = ticket.result();
                if (result.error) std::rethrow_exception(result.error);
                if (result.outcome == transport::SendOutcome::dispatched && result.claimed_order)
                    return *result.claimed_order;
                if (result.outcome == transport::SendOutcome::expired)
                    throw can::TimeoutError("physical backend did not complete");
                if (result.outcome != transport::SendOutcome::pending)
                    throw can::FaultedError("Lifecycle frame was not dispatched");
                if (!session_->health().accepting)
                    throw can::ClosedError("Arm transport stopped accepting writes");
                if (Clock::now() >= deadline)
                    throw can::TimeoutError("physical backend did not complete");
                (void)changed->wait_until(seen, deadline);
            }
        } catch (...) {
            // An already claimed physical write cannot be retracted.
            cancel_unclaimed(ticket);
            if (claimed) *claimed = ticket.result().claimed_order.has_value();
            throw;
        }
    }

    void ArmDevice::write_lite_stop(size_t i, Deadline deadline) {
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("Stop request requires A7 Lite drives");
        send_lifecycle_frame(state_.enable_request(i, false), deadline);
    }

    std::optional<bool> ArmDevice::write_lite_enable(size_t i, bool enabled, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("Enable write requires A7 Lite drives");
        return write_drive_enable(i, enabled, deadline, enable_revision);
    }

    std::optional<bool> ArmDevice::write_drive_enable(size_t i, bool enabled, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        if (state_.model() == ArmModel::H75Pro)
            throw can::ValidationError("H75 Pro requires its own enable transaction");
        const auto interrupted = enable_io_guard(enable_revision);
        bool claimed = false;
        try {
            send_lifecycle_frame(state_.enable_request(i, enabled), deadline, interrupted, &claimed);
        } catch (const transport::CancelledError &) {
            if (interrupted && interrupted()) return claimed;
            throw;
        }
        return std::nullopt;
    }

    void ArmDevice::write_scalar_mode(size_t i, uint8_t mode, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        const auto drive = state_.drive(i);
        if (state_.model() == ArmModel::H75Pro ||
                (drive != Drive::A7V1 && drive != Drive::H75) ||
                (mode != mode_value(drive, ControlMode::PP) && mode != mode_value(drive, ControlMode::CSP)))
            throw can::ValidationError("Unsupported scalar drive mode");
        send_lifecycle_frame(protocol::command(state_.motor_id(i), reg::write_mode, mode), deadline,
                             enable_io_guard(enable_revision));
    }

    void ArmDevice::write_lite_register(size_t i, uint16_t index, const protocol::Word &value,
            Deadline deadline, std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("This register write requires an A7 Lite drive");
        send_lifecycle_frame(protocol::lite_register(state_.motor_id(i), index, value), deadline,
                             enable_io_guard(enable_revision));
    }

    void ArmDevice::write_lite_reporting(size_t i, bool enabled, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        if (state_.drive(i) != Drive::A7Lite)
            throw can::ValidationError("This reporting write requires an A7 Lite drive");
        send_lifecycle_frame(protocol::lite_command(state_.motor_id(i), protocol::lite::report_off, enabled),
                             deadline, enable_io_guard(enable_revision));
    }

    void ArmDevice::write_h75_hold(size_t i, const protocol::Word &value, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        if (state_.model() != ArmModel::H75)
            throw can::ValidationError("This held-position write requires a standard H75");
        send_lifecycle_frame(protocol::write(state_.motor_id(i), reg::write_position, value), deadline,
                             enable_io_guard(enable_revision));
    }

    void ArmDevice::write_h75_brake(size_t i, bool release, Deadline deadline,
            std::optional<uint64_t> enable_revision) {
        state_.require_control();
        if (state_.drive(i) != Drive::H75)
            throw can::ValidationError("Brake frame requires H75 drives");
        // The group release/lock policy selects J1/J2. A standalone H75 motor
        // keeps the existing raw brake method without acquiring group control.
        send_lifecycle_frame(protocol::command(state_.motor_id(i), reg::brake, release ? 1 : 0),
                             deadline, enable_io_guard(enable_revision));
    }

    void ArmDevice::write_maintenance(size_t i, protocol::Maintenance operation,
            Clock::duration send_window, std::optional<uint64_t> enable_revision) {
        state_.require_control();
        const auto interrupted = enable_io_guard(enable_revision);
        lifecycle::maintain(state_.drive(i), state_.motor_id(i), operation,
            [&](const auto &frame) {
                (void)send_lifecycle_frame(frame, Clock::now() + send_window, interrupted);
            }, [](double delay) { std::this_thread::sleep_for(std::chrono::duration<double>(delay)); });
    }

    void ArmDevice::configure_lite_modes(const std::array<ControlMode, 7> &modes, bool moving,
            const std::function<void(size_t, std::optional<uint8_t>)> &mode_observed, Deadline deadline) {
        if (!lite_state()) throw can::ValidationError("This mode transaction requires A7 Lite drives");
        const auto admission = admit(deadline);
        lifecycle::Modes requested;
        for (const auto mode : modes) requested.push_back(mode_byte(Drive::A7Lite, mode));
        const auto read_mode = [&](size_t i) -> std::optional<uint32_t> {
            try {
                const auto value = read_lite_register(i, protocol::lite::mode, std::min(deadline, Clock::now() + 100ms));
                if (mode_observed) mode_observed(i, value[0]);
                return value[0];
            } catch (const can::TimeoutError &error) {
                if (mode_observed) mode_observed(i, std::nullopt);
                throw can::TimeoutError("Motor " + std::to_string(state_.motor_id(i)) +
                    " run_mode read timed out", error.system_error());
            } catch (...) {
                if (mode_observed) mode_observed(i, std::nullopt);
                throw;
            }
        };
        lifecycle::configure_modes(true, requested, read_mode, [&] {
            bool all_stopped = true;
            for (size_t i = 0; i < modes.size(); ++i) {
                const auto id = state_.motor_id(i);
                const auto frame = exchange_observed(state_.status_request(i),
                    {uint32_t(id) << 8 | protocol::lite::master_id, 0xffffu, true},
                    std::min(deadline, Clock::now() + 1100ms), 100ms, protocol::lite::is_feedback).message;
                const auto q = A7LiteState::decode_axis(frame, 0, i).value();
                if (q.drive_state != 0 && q.drive_state != 2)
                    throw lifecycle::StateError("Motor " + std::to_string(id) + " drive state " +
                        std::to_string(q.drive_state) + " is not stopped or enabled");
                all_stopped &= q.drive_state == 0;
            }
            return !moving && all_stopped;
        }, [&](size_t i) {
            if (mode_observed) mode_observed(i, std::nullopt);
            const auto id = state_.motor_id(i);
            const auto until = std::min(deadline, Clock::now() + 1s);
            send_lifecycle_frame(protocol::lite_register(id, protocol::lite::mode,
                                                          protocol::unsigned_word(requested[i])), until);
            if (read_mode(i) != requested[i])
                throw lifecycle::StateError("Motor " + std::to_string(id) + " did not confirm run_mode");
        });
    }

    void ArmDevice::maintain(size_t i, protocol::Maintenance operation, Deadline deadline) {
        using protocol::Maintenance;
        state_.require_control();
        const auto drive = state_.drive(i);
        Transition io(*this, deadline);
        const bool reset = operation == Maintenance::ResetFault;
        if ((operation == Maintenance::CalibrateZero || (drive == Drive::A7Lite && reset)) &&
            io.enabled(i, reset))
            throw can::FaultedError("Disable the joint before calibration or a stop-based reset");
        if (operation != Maintenance::ResetFault &&
            deadline - Clock::now() <= (drive == Drive::P7V2 ? 1000ms : 1ms))
            throw can::TimeoutError("Not enough time for drive parameter save");
        if (operation != Maintenance::SaveParameters) stopped_ = true;
        lifecycle::maintain(drive, state_.motor_id(i), operation,
                            [&](const auto &frame) { io.send(frame); },
                            [&](double delay) { io.wait(delay); });
        if (drive == Drive::A7Lite && reset && io.enabled(i))
            throw can::FaultedError("A7 Lite reset did not confirm a stopped drive");
    }

    void ArmDevice::configure_p7_flash(size_t i, P7Flash group, Deadline deadline) {
        if (state_.drive(i) != Drive::P7V2 ||
            (group != P7Flash::PTM && group != P7Flash::CurrentLoop))
            throw can::ValidationError("Flash configuration requires a P7 wrist and parameter group");
        Transition io(*this, deadline);
        const auto id = state_.motor_id(i);
        const auto reserve_save = [&] {
            if (deadline - Clock::now() <= 1100ms)
                throw can::TimeoutError("Not enough time for P7 Flash save and readback");
        };
        const auto mismatch = lifecycle::configure_flash(
            group == P7Flash::CurrentLoop, [&](uint8_t index) { return io.flash(i, index); },
            [&] {
                reserve_save();
                if (io.enabled(i))
                    throw can::FaultedError("Disable the P7 wrist before configuring Flash");
                io.send(state_.enable_request(i, false));
                if (io.enabled(i)) throw can::FaultedError("P7 wrist is not in rest");
            },
            [&](uint8_t index, const protocol::Word &value) {
                reserve_save();
                io.send(protocol::p7_flash(id, index, value));
            },
            [&] {
                reserve_save();
                lifecycle::maintain(Drive::P7V2, id, protocol::Maintenance::SaveParameters,
                                    [&](const auto &frame) { io.send(frame); },
                                    [&](double delay) { io.wait(delay); });
            });
        if (mismatch)
            throw can::FaultedError("P7 Flash readback mismatch on motor " + std::to_string(id) +
                                    " index " + std::to_string(mismatch->index));
    }

    void ArmDevice::configure_modes(const std::array<ControlMode, 7> &modes, Deadline deadline) {
        if (state_.model() == ArmModel::H75Pro) {
            if (!std::all_of(modes.begin(), modes.end(), [&](auto mode) { return mode == modes[0]; }))
                throw can::ValidationError("H75 Pro requires a common control mode");
            return configure_pro_mode(modes[0], deadline);
        }
        state_.require_control();
        if (state_.drive(0) == protocol::Drive::H75 &&
            !std::all_of(modes.begin(), modes.end(), [&](auto mode) { return mode == modes[0]; }))
            throw can::ValidationError("H75 requires a common control mode");
        lifecycle::Modes requested;
        for (size_t i = 0; i < modes.size(); ++i)
            requested.push_back(mode_byte(state_.drive(i), modes[i]));
        Transition io(*this, deadline);
        const bool lite = state_.drive(0) == protocol::Drive::A7Lite;
        if (state_.drive(5) == protocol::Drive::P7V2)
            for (size_t i : {5u, 6u})
                if (io.mode(i) != requested[i])
                    throw can::FaultedError("Use configure_p7_flash to select P-T-M explicitly");
        lifecycle::configure_modes(
            lite, requested, [&](size_t i) { return io.mode(i); },
            [&] {
                for (size_t i = 0; i < modes.size(); ++i)
                    if (io.enabled(i)) return false;
                return true;
            },
            [&](size_t i) {
                if (state_.drive(i) == Drive::P7V2) return;
                const auto id = state_.motor_id(i);
                io.send(lite ? protocol::lite_register(id, protocol::lite::mode, protocol::unsigned_word(requested[i]))
                             : protocol::command(id, protocol::v1::write_mode, requested[i]));
                if (io.mode(i) != requested[i])
                    throw can::FaultedError("Drive did not confirm requested mode");
            });
    }

    void ArmDevice::enable_checked(Deadline deadline) {
        if (state_.model() == ArmModel::H75Pro) return enable_pro(deadline);
        state_.require_control();
        Transition io(*this, deadline);
        stopped_ = true;
        lifecycle::States enabled;
        lifecycle::Axes ready, attempted;
        for (size_t i = 0; i < 7; ++i) {
            enabled.push_back(io.enabled(i));
            const auto mode = io.mode(i);
            const auto drive = state_.drive(i);
            if (mode != mode_value(drive, ControlMode::PP) &&
                mode != mode_value(drive, ControlMode::MIT) &&
                mode != mode_value(drive, ControlMode::CSP))
                throw can::FaultedError("Configure a supported drive mode before enabling");
            if (drive == Drive::H75 && mode != state_.latest(0).mode)
                throw can::FaultedError("H75 requires a common control mode");
            if (drive == Drive::H75 || drive == Drive::A7V1)
                (void)io.position(i);
            ready.push_back(i);
        }
        const bool group = state_.drive(0) == protocol::Drive::A7V1;
        lifecycle::Delay settle;
        if (group) settle = [&](double delay) { io.wait(delay); };
        try {
            lifecycle::enable(
                ready, enabled, [&](size_t i) {
                    if (attempted.empty()) io.reserve_rollback(group ? 100ms : 0ms);
                    attempted.push_back(i);
                    if (i < layout(state_.model()).brake_count) {
                        brake_revisions_[i].reset();
                        brake_guards_[i] = {};
                    }
                    io.send(state_.enable_request(i, true));
                },
                [&](size_t i) {
                    if (!io.enabled(i))
                        throw can::FaultedError("Drive did not confirm enable");
                    return true;
                }, settle);
            transition_.reset();
            stopped_ = false;
        } catch (...) {
            io.rollback(deadline);
            io.disable(attempted); // Never disable a drive that was already active.
            throw;
        }
    }

    void ArmDevice::release_h75_brakes(Deadline deadline) {
        if (state_.model() == ArmModel::H75Pro) return release_pro(deadline);
        state_.require_control();
        if (state_.drive(0) != protocol::Drive::H75)
            throw can::ValidationError("Brake release requires H75");
        Transition io(*this, deadline);
        if (stopped_) throw can::FaultedError("Arm is stopped");
        lifecycle::Axes brakes;
        for (size_t i = 0; i < layout(state_.model()).brake_count; ++i)
            brakes.push_back(i);
        std::array<Guard, 2> release;
        for (auto i : brakes) {
            // Snapshot before preflight, so a disable/re-enable between
            // status, hold and release invalidates the entire permission.
            release[i] = cycle_->motion_guard(1u << (state_.motor_id(i) & 7));
            const auto mode = io.mode(i);
            if ((mode != mode_value(Drive::H75, ControlMode::PP) &&
                 mode != mode_value(Drive::H75, ControlMode::CSP)) ||
                mode != state_.latest(0).mode || !io.enabled(i))
                throw can::FaultedError("Confirm H75 mode and enable before brake release");
        }
        bool reserved = false;
        lifecycle::release_brakes(
            brakes, lifecycle::States(brakes.size(), true),
            [&](size_t i) { return brake_revisions_[i] == state_.latest(i).disabled_revision; },
            [] { return false; }, // Exclusive maintenance: periodic work has stopped.
            [&](size_t i) {
                if (!reserved) io.reserve_rollback(100ms);
                reserved = true;
                brake_revisions_[i].reset();
                brake_guards_[i] = std::move(release[i]);
                const auto measured = io.position(i);
                io.send(protocol::write(state_.motor_id(i), protocol::v1::write_position, measured), brake_guards_[i]);
                if (!io.enabled(i)) throw can::FaultedError("Drive disabled during position hold");
                return true;
            },
            [&](size_t i) {
                if (deadline - Clock::now() <= 100ms)
                    throw can::TimeoutError("Insufficient brake settling time");
                const auto revision = state_.latest(i).disabled_revision;
                io.send(protocol::command(state_.motor_id(i), protocol::v1::brake, 1), brake_guards_[i]);
                if (!io.enabled(i) || state_.latest(i).disabled_revision != revision)
                    throw can::FaultedError("Drive lost enable during brake release");
                brake_revisions_[i] = revision;
                return true;
            },
            [&](double delay) { io.wait(delay); },
            [&](const lifecycle::Axes &attempted) {
                // These drives were already active. Relock only the brakes this
                // call attempted; never power down a previously enabled drive.
                io.rollback(deadline);
                for (auto i : attempted) {
                    brake_revisions_[i].reset();
                    brake_guards_[i] = {};
                    try {
                        io.send(protocol::command(state_.motor_id(i), protocol::v1::brake, 0));
                    } catch (...) {
                        stopped_ = true;
                        rollback_pending_ = true;
                    }
                }
                if (rollback_pending_)
                    throw can::FaultedError("H75 brake rollback unconfirmed; call disable_checked");
            }, brakes.size());
    }

    void ArmDevice::disable_checked(Deadline deadline) {
        if (state_.model() == ArmModel::H75Pro) {
            (void)pro_lock_deadline(deadline);
            const auto epoch = begin_pro_stop();
            Transition io(*this, deadline, epoch);
            disable_pro(io);
            resolved_stop_ = epoch;
            return;
        }
        state_.require_control();
        const auto epoch = begin_stop();
        Transition io(*this, deadline, epoch);
        if (transition_ && !stopped_) session_->cancel_pending({*transition_});
        io.disable({0, 1, 2, 3, 4, 5, 6});
        resolved_stop_ = epoch;
    }

    void ArmDevice::configure_pro_mode(ControlMode mode, Deadline deadline, std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        const auto code = mode == ControlMode::Current ? uint8_t{1} : mode_byte(Drive::H75, mode);
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        if (io.pro_enabled())
            throw can::FaultedError("Disable H75 Pro before switching mode");
        io.pro_check_alarm();
        io.pro_set_mode(code);
    }

    bool ArmDevice::pro_brakes_released() const {
        if (pro_brakes_ != ProBrake::Released) return false;
        if (pro_brake_revisions_) {
            const std::lock_guard lock(state_.mutex_);
            for (size_t i = 0; i < pro_brake_revisions_->size(); ++i)
                if (state_.joints_[i].disabled_revision != (*pro_brake_revisions_)[i]) return false;
        }
        return true;
    }

    void ArmDevice::send_pro_brake(Transition &io, bool release, Guard interlock) {
        pro_brakes_ = ProBrake::Unknown;
        pro_brake_revisions_.reset();
        if (release) pro_needs_stop_ = true;
        if (interlock) {
            auto &revisions = pro_brake_revisions_.emplace();
            for (size_t i = 0; i < revisions.size(); ++i) revisions[i] = state_.latest(i).disabled_revision;
        }
        io.pro_command(reg::brake, release ? 1 : 0, 0x7f, std::move(interlock));
        // The verified adapter delivered lock replies up to 132 ms later.
        // Leave the same settling interval before changing drive power.
        if (!release) io.wait(std::chrono::duration<double>(pro_brake_settle).count());
        pro_brakes_ = release ? ProBrake::Released : ProBrake::Locked;
        if (pro_brake_revisions_) {
            io.pro_confirm_enabled(true);
            if (!pro_brakes_released())
                throw can::FaultedError("H75 Pro drive lost enable during brake release");
        }
    }

    void ArmDevice::enable_pro(Deadline deadline, std::optional<uint64_t> expected_epoch) {
        enable_pro_mode(ControlMode::CSP, deadline, expected_epoch);
    }

    void ArmDevice::enable_pro_mode(ControlMode mode, Deadline deadline, std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        const auto code = mode_byte(Drive::H75, mode);
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        if (io.pro_enabled()) throw can::FaultedError("Disable H75 Pro before enabling");
        io.pro_check_alarm();
        io.reserve_pro_rollback();
        pro_needs_stop_ = true;
        try {
            send_pro_brake(io, false);
            io.pro_set_mode(code);
            io.pro_confirm_enabled(false);
            io.pro_check_alarm();
            io.pro_hold();
            io.pro_command(reg::write_enabled, 1);
            io.pro_confirm_enabled(true);
            io.pro_check_position_mode(code);
            io.pro_check_alarm();
            const auto modes = cycle_->mode_snapshot();
            auto guard = cycle_->motion_guard(0xff, modes);
            io.pro_hold(guard, code, modes);
            io.pro_confirm_enabled(true);
            io.pro_check_position_mode(code);
            io.pro_check_alarm();
            send_pro_brake(io, true, std::move(guard));
        } catch (...) {
            const auto failure = std::current_exception();
            io.rollback(deadline);
            try {
                disable_pro(io);
            } catch (const std::exception &e) {
                std::throw_with_nested(can::FaultedError("H75 Pro enable failed and stop was not confirmed: " +
                                                        std::string(e.what())));
            }
            std::rethrow_exception(failure);
        }
    }

    void ArmDevice::write_pro_profile(H75Profile profile, const ArmState::Angles &values, Deadline deadline,
                                      std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        if (pro_moving_) throw can::FaultedError("Cannot change H75 Pro settings during a trajectory");
        const bool velocity = profile == H75Profile::Velocity;
        if (!velocity && profile != H75Profile::Acceleration && profile != H75Profile::Deceleration)
            throw can::ValidationError("Unknown H75 Pro profile");

        // Validate and encode the entire group before the first drive write.
        // As on H75, the acceleration setter also sets braking on each axis.
        using Scale = protocol::H75Scale;
        std::vector<can::Message> frames;
        frames.reserve(profile == H75Profile::Acceleration ? 14 : 7);
        for (size_t i = 0; i < values.size(); ++i) {
            if (velocity && values[i] > pro_velocity_limit(i))
                throw can::ValidationError("H75 Pro velocity exceeds URDF limit on J" + std::to_string(i + 1));
            const Scale scale(std::abs(pro_calibration_->motor_turns_per_joint_turn[i]),
                              Scale::defaults[1], Scale::defaults[2], Scale::defaults[3]);
            const auto word = scale.profile(values[i], velocity).first;
            const auto id = state_.motor_id(i);
            if (profile == H75Profile::Acceleration)
                frames.push_back(protocol::write(id, reg::write_acceleration, word));
            frames.push_back(protocol::write(id, velocity ? reg::write_velocity : reg::write_deceleration, word));
        }
        wait_pro_targets(deadline);
        const auto pp = mode_byte(Drive::H75, ControlMode::PP);
        io.pro_check_position_mode(pp);
        const auto modes = cycle_->mode_snapshot();
        for (size_t i = 0; i < values.size(); ++i)
            cycle_->require_mode(state_.motor_id(i), pp, modes);
        io.send_batch(std::move(frames), cycle_->motion_guard(0xff, modes));
    }

    void ArmDevice::reset_pro_error(Deadline deadline, std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        if (pro_moving_) throw can::FaultedError("Cannot reset H75 Pro during a trajectory");
        wait_pro_targets(deadline);
        io.pro_reset_error();
    }

    void ArmDevice::calibrate_pro_zero(Deadline deadline, std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        if (pro_moving_ || pro_brakes_ != ProBrake::Locked || io.pro_enabled())
            throw can::FaultedError("Disable H75 Pro and lock all seven brakes before zero calibration");
        wait_pro_targets(deadline);
        // Two stability checks, seven SAVE delays, and the post-write wait.
        if (deadline <= Clock::now() + 507ms)
            throw can::TimeoutError("Insufficient time for H75 Pro zero calibration");
        io.pro_reset_error();
        const auto stable_turns = [&] {
            const auto before = io.pro_turns();
            io.wait(.1);
            const auto after = io.pro_turns();
            for (size_t i = 0; i < after.size(); ++i)
                if (std::abs(after[i] - before[i]) > .001)
                    throw can::FaultedError("H75 Pro position changed on J" + std::to_string(i + 1));
            io.pro_check_alarm();
            if (io.pro_enabled())
                throw can::FaultedError("H75 Pro zero calibration requires all drives disabled");
            return after;
        };
        (void)stable_turns();
        if (deadline <= Clock::now() + 407ms)
            throw can::TimeoutError("Insufficient time to verify H75 Pro drive zero");
        try {
            // Match the deployed H75 procedure: one-byte HOME then SAVE.
            // Do not retry either write, even if the receipt is missing.
            for (size_t i = 0; i < 7; ++i)
                lifecycle::maintain(state_.drive(i), state_.motor_id(i), protocol::Maintenance::CalibrateZero,
                                    [&](const auto &frame) { io.send(frame); },
                                    [&](double delay) { io.wait(delay); });
            io.wait(.3);
            const auto turns = stable_turns();
            constexpr double tolerance = .02;
            for (size_t i = 0; i < turns.size(); ++i)
                if (std::abs(turns[i]) > tolerance)
                    throw can::FaultedError("nonzero position on J" + std::to_string(i + 1));

            // Never reproject a pre-write motion sample using the new zero.
            // 0x94 omits the lowest IQ24 byte; allow one IQ16 count of truncation.
            const auto motion = io.pro_read(reg::h75_motion);
            for (size_t i = 0; i < motion.size(); ++i)
                if (std::abs(*motion[i].h75_pro->motor_turns) > tolerance + 1. / 65536.)
                    throw can::FaultedError("nonzero 0x94 position on J" + std::to_string(i + 1));
            const std::lock_guard publish(pro_publish_);
            if (io.interrupted()) throw can::FaultedError("calibration interrupted");
            auto calibration = *pro_calibration_;
            calibration.motor_zero_turns.fill(0.);
            apply_pro_calibration(calibration);
        } catch (const std::exception &error) {
            std::throw_with_nested(can::FaultedError(
                "H75 Pro drive zero unconfirmed; do not retry: " + std::string(error.what())));
        }
    }

    void ArmDevice::release_pro(Deadline deadline, std::optional<uint64_t> expected_epoch) {
        require_h75_pro();
        Transition io(*this, deadline);
        io.pro_admit(expected_epoch);
        const auto enabled = io.pro_enabled();
        io.pro_check_alarm();
        unsigned mode = 0;
        if (enabled) {
            if (enabled != 0x7f)
                throw can::FaultedError("H75 Pro enable states differ between axes");
            mode = io.pro_check_position_mode();
        }
        if (pro_brakes_released()) return;
        io.reserve_pro_rollback();
        try {
            Guard guard;
            if (enabled) {
                if (pro_brakes_ != ProBrake::Locked) send_pro_brake(io, false);
                const auto modes = cycle_->mode_snapshot();
                guard = cycle_->motion_guard(0xff, modes);
                io.pro_hold(guard, mode, modes);
                io.pro_confirm_enabled(true);
                io.pro_check_position_mode();
                io.pro_check_alarm();
            }
            send_pro_brake(io, true, std::move(guard));
        } catch (...) {
            const auto failure = std::current_exception();
            io.rollback(deadline);
            try {
                send_pro_brake(io, false);
            } catch (const std::exception &e) {
                std::throw_with_nested(can::FaultedError("H75 Pro release failed and the lock send was not confirmed: " +
                                                        std::string(e.what())));
            }
            std::rethrow_exception(failure);
        }
    }

    void ArmDevice::disable_pro(Transition &io) {
        rollback_pending_ = true;
        pro_needs_stop_ = true;
        // As on H75, do not remove power when the lock transaction failed.
        send_pro_brake(io, false);
        io.pro_command(reg::write_enabled, 0);
        io.pro_confirm_enabled(false);
        rollback_pending_ = false;
        pro_needs_stop_ = false;
    }

    uint64_t ArmDevice::begin_pro_stop(bool latch) {
        const std::lock_guard publish(pro_publish_);
        require_pro_connected();
        if (latch) pro_halted_ = true;
        return begin_stop();
    }

    void ArmDevice::lock_h75_pro_brakes(Deadline deadline) {
        require_h75_pro();
        // An impossible budget is not a stop attempt. Keep the release
        // evidence and epoch intact so a subsequent stop can still hold.
        (void)pro_lock_deadline(deadline);
        const auto epoch = begin_pro_stop();
        Transition io(*this, deadline, epoch);
        send_pro_brake(io, false);
        if (resolved_stop_ + 1 == epoch) resolved_stop_ = epoch;
    }

    void ArmDevice::stop_h75_pro_motion(Deadline deadline) {
        stop_pro_motion(deadline, false);
    }

    void ArmDevice::emergency_stop_h75_pro(Deadline deadline) {
        stop_pro_motion(deadline, true);
    }

    void ArmDevice::stop_pro_motion(Deadline deadline, bool latch) {
        require_h75_pro();
        const auto epoch = begin_pro_stop(latch);
        Transition io(*this, deadline, epoch);
        if (pro_brakes_ == ProBrake::Unknown && pro_needs_stop_) {
            // A partially dispatched transition is not evidence of a lock.
            // Do not take over a session that has only performed reads.
            send_pro_brake(io, false);
        } else if (pro_brakes_ == ProBrake::Released) {
            io.reserve_pro_rollback();
            bool lock = false;
            try {
                const auto enabled = io.pro_enabled();
                if (enabled) {
                    for (size_t i = 0; i < 7; ++i)
                        if (!(enabled & (1u << i)))
                            throw can::FaultedError("H75 Pro cannot hold disabled CAN ID " +
                                                    std::to_string(state_.motor_id(i)));
                    const auto modes = cycle_->mode_snapshot();
                    auto guard = cycle_->motion_guard(0xff, modes);
                    const auto mode = io.pro_check_position_mode();
                    io.pro_check_alarm();
                    io.pro_hold(std::move(guard), mode, modes);
                } else lock = latch; // Preserve an ordinary, disabled manual release.
            } catch (...) {
                const auto failure = std::current_exception();
                io.rollback(deadline);
                try {
                    send_pro_brake(io, false);
                } catch (const std::exception &e) {
                    try {
                        std::rethrow_exception(failure);
                    } catch (const std::exception &hold) {
                        std::throw_with_nested(can::FaultedError(
                            std::string(hold.what()) + "; H75 Pro brake lock failed: " + e.what()));
                    }
                }
                if (resolved_stop_ + 1 == epoch) resolved_stop_ = epoch;
                throw;
            }
            if (lock) {
                io.rollback(deadline);
                send_pro_brake(io, false);
            }
        }
        if (resolved_stop_ + 1 == epoch) resolved_stop_ = epoch;
    }

    void ArmDevice::resume_h75_pro(Deadline deadline) {
        require_h75_pro();
        if (!pro_halted_) return;
        Transition io(*this, deadline);
        if (pro_moving_) throw can::FaultedError("Resume requires an idle arm");
        io.pro_confirm_enabled(true);
        io.pro_check_position_mode();
        io.pro_check_alarm();
        const auto sample = state_.snapshot();
        const auto now = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        if (!sample || now - sample->captured_at_s > .5 || !pro_brakes_released())
            throw can::FaultedError("Resume requires fresh feedback and released brakes");
        // A newer stop wins even when it arrives during the last query.
        const std::lock_guard publish(pro_publish_);
        if (io.interrupted()) throw can::FaultedError("H75 Pro resume interrupted");
        pro_halted_ = false;
    }

    void ArmDevice::shutdown_h75_pro(Deadline deadline) {
        require_h75_pro();
        // Invalidate queued work before waiting behind a planner. A read-only
        // session still shuts down without issuing any motor command.
        // Only this cleanup path can issue a stop once the owner has detached.
        std::unique_lock publish(pro_publish_);
        const auto epoch = begin_stop();
        publish.unlock();
        Transition io(*this, deadline, epoch);
        if (pro_needs_stop_) disable_pro(io);
        resolved_stop_ = epoch;
    }

    std::pair<std::array<JointFeedback, 7>, bool>
    ArmDevice::h75_pro_enable_state(bool refresh, Deadline deadline) {
        require_h75_pro();
        Transition io(*this, deadline, {}, true);
        if (refresh) {
            (void)io.pro_read(reg::read_enabled);
            (void)io.pro_read(reg::h75_alarm);
            (void)io.pro_read(reg::read_mode);
        }
        std::array<JointFeedback, 7> axes;
        for (size_t i = 0; i < axes.size(); ++i) axes[i] = state_.latest(i);
        return {axes, pro_brakes_released()};
    }

    void ArmDevice::set_h75_pro_calibration(const H75ProCalibration &calibration, Deadline deadline) {
        set_h75_pro_calibration(calibration.motor_turns_per_joint_turn, calibration.motor_zero_turns, deadline);
    }

    void ArmDevice::set_h75_pro_calibration(std::optional<ArmState::Angles> ratios,
                                            std::optional<ArmState::Angles> zeros, Deadline deadline) {
        require_h75_pro();
        if (!ratios && !zeros) throw can::ValidationError("Pass ratios, zero offsets or both");
        const auto admission = admit(deadline);
        require_pro_connected();
        H75ProCalibration calibration = *pro_calibration_;
        if (ratios) calibration.motor_turns_per_joint_turn = *ratios;
        if (zeros) calibration.motor_zero_turns = *zeros;
        for (size_t i = 0; i < 7; ++i) {
            const auto ratio = calibration.motor_turns_per_joint_turn[i];
            if (!std::isfinite(ratio) || ratio == 0 || !std::isfinite(tau / ratio))
                throw can::ValidationError("H75 Pro gear ratio must be finite and nonzero");
            (void)protocol::iq24(calibration.motor_zero_turns[i]);
        }
        if (pro_moving_) throw can::FaultedError("Stop H75 Pro before changing calibration");
        wait_pro_targets(deadline);
        apply_pro_calibration(calibration);
    }

    ArmState::Angles ArmDevice::read_h75_pro_currents(Deadline deadline) {
        return read_pro_field(reg::current, deadline);
    }

    ArmState::Angles ArmDevice::read_h75_pro_velocities(Deadline deadline) {
        return read_pro_field(reg::velocity, deadline);
    }

    ArmState::Angles ArmDevice::read_h75_pro_temperatures(Deadline deadline) {
        return read_pro_field(reg::temperature, deadline);
    }

    ArmState::Angles ArmDevice::read_pro_field(uint8_t op, Deadline deadline) {
        require_h75_pro();
        Transition io(*this, deadline, {}, true);
        const bool temperature = op == reg::temperature, current = op == reg::current;
        const bool polled = polling_ != Polling::off &&
            (temperature ? poll_temperature_ : current ? poll_current_ : polling_ == Polling::motion);
        unsigned missing = 0x7f;
        if (polled) {
            // Auxiliary samples must not wait for a complete joint-state snapshot.
            drain_pro_feedback_locked();
            const auto cutoff = std::chrono::duration<double>(Clock::now().time_since_epoch()).count() - .5;
            for (size_t i = 0; i < 7; ++i) {
                const auto axis = state_.latest(i);
                const auto stamp = temperature ? axis.h75_pro->temperature_at_s
                                               : axis.motion_at_s[current ? 2 : 1].value_or(0.);
                if (stamp > 0 && stamp >= cutoff) missing &= ~(1u << i);
            }
        }
        if (missing) {
            const auto request = temperature ? reg::temperature :
                current && polled && polling_ == Polling::auxiliary ? reg::current : reg::h75_motion;
            (void)io.pro_read(request, missing);
        }
        ArmState::Angles result;
        for (size_t i = 0; i < result.size(); ++i) {
            const auto axis = state_.latest(i);
            using Scale = protocol::H75Scale;
            if (temperature) result[i] = axis.temperature.value();
            else if (current) result[i] = axis.current.value();
            else result[i] = Scale::radians_s(axis.h75_pro->velocity_fraction.value() * Scale::defaults[1],
                                               pro_calibration_->motor_turns_per_joint_turn[i]);
            if (!std::isfinite(result[i])) throw can::ValidationError("Invalid H75 Pro sensor value");
        }
        return result;
    }

    ArmState::Angles ArmDevice::read_h75_pro_positions(Deadline deadline, bool joint_angles) {
        require_h75_pro();
        Transition io(*this, deadline, {}, true);
        if (joint_angles && !pro_calibration_) throw can::ValidationError("Configure H75 Pro calibration first");
        auto angles = io.pro_turns();
        if (joint_angles)
            for (size_t i = 0; i < angles.size(); ++i) {
                angles[i] = (angles[i] - pro_calibration_->motor_zero_turns[i]) *
                            (tau / pro_calibration_->motor_turns_per_joint_turn[i]);
                if (!std::isfinite(angles[i])) throw can::ValidationError("H75 Pro angle overflows calibration");
            }
        return angles;
    }

    namespace {
        planning::Joints joints(const ArmState::Angles &angles) { return {angles.begin(), angles.end()}; }

        void resolve_pro_profiles(planning::Profiles &profiles, const H75ProCalibration &calibration) {
            using Scale = protocol::H75Scale;
            if (profiles[2].empty()) profiles[2] = profiles[1];
            constexpr double defaults[]{.45, .8, .8};
            planning::Joints maxima(7);
            for (size_t i = 0; i < profiles.size(); ++i) {
                // H75 applies compensation only to the velocity bound. A
                // negative calibration reverses direction, never the limit.
                const auto compensation = i == 0 ? Scale::defaults[3] : 1.;
                for (size_t j = 0; j < maxima.size(); ++j) {
                    maxima[j] = Scale::profile_value(1., std::abs(calibration.motor_turns_per_joint_turn[j]),
                                                   Scale::defaults[1], compensation);
                    if (i == 0) maxima[j] = std::min(maxima[j], pro_velocity_limit(j));
                }
                auto &row = profiles[i];
                if (row.empty()) {
                    for (const auto cap : maxima) row.push_back(std::min(cap, defaults[i]));
                } else if (row.size() == 1) row.resize(7, row.front());
                if (!planning::valid_profile(row, maxima))
                    throw can::ValidationError("H75 Pro joint rates require one or seven positive finite values "
                                               "within motor configuration bounds");
            }
        }
    }

    uint64_t ArmDevice::h75_pro_motion_epoch() const {
        require_h75_pro();
        return ready_epoch();
    }

    void ArmDevice::move_h75_pro_j(const ArmState::Angles &goal, const ArmState::Limits &limits,
                                  Deadline deadline, planning::Profiles profiles,
                                  std::optional<uint64_t> expected_epoch) {
        for (size_t i = 0; i < goal.size(); ++i)
            if (!std::isfinite(goal[i]) || !(limits[i].first <= goal[i] && goal[i] <= limits[i].second))
                throw can::ValidationError("H75 Pro goal is outside joint limits");
        move_pro(deadline, limits, profiles, expected_epoch, {}, [&](const auto &start, const auto &) {
            // Keep a small planning reserve for recovery after a late tick.
            // Actual progress is constrained by the full elapsed-time profile.
            auto planning_limits = profiles;
            for (auto &braking : planning_limits[2]) braking *= .98;
            auto trajectory = planning::JointTrajectory::synchronized(start, joints(goal), planning_limits, pro_period);
            constexpr size_t max_points = 100000;
            const auto budget = std::chrono::duration<double>(deadline - Clock::now()).count();
            // Preserve single-step moves and fall back to the original plan
            // when the extra samples would consume the caller's budget.
            if (trajectory.size() == 2 || trajectory.size() > max_points || trajectory.size() * pro_period > budget)
                trajectory = planning::JointTrajectory::synchronized(start, joints(goal), profiles, pro_period);
            // Keep preflight bounded, including an unbounded deadline. Sample
            // again on demand rather than retaining every seven-axis waypoint.
            if (trajectory.size() > max_points)
                throw can::ValidationError("MoveJ exceeds the 100000-waypoint planning capacity; no targets sent");
            if (trajectory.duration() > std::chrono::duration<double>(deadline - Clock::now()).count())
                throw can::TimeoutError("H75 Pro MoveJ cannot finish before its deadline");
            return ProPath{trajectory.size(), [path = std::move(trajectory)](size_t i) { return path.point(i); }, true};
        });
    }

#ifdef LINKERBOT_ARM_HAS_KINEMATICS
    std::optional<H75ProLinearSummary> ArmDevice::move_h75_pro_l(
        const planning::Pose &goal, const planning::Kinematics &chain, const ArmState::Limits &limits,
        Deadline deadline, planning::LineRates rates, planning::Profiles profiles,
        std::optional<planning::Pose> current_pose, std::optional<ArmState::Angles> current_angles,
        std::optional<uint64_t> expected_epoch) {
        if (planning::invalid_move_l_rate(rates))
            throw can::ValidationError("Invalid H75 Pro MoveL velocity or acceleration");
        if (current_pose && !current_angles)
            throw can::ValidationError("current_angles must be provided when current_pose is specified");
        std::optional<H75ProLinearSummary> summary;
        move_pro(deadline, limits, profiles, expected_epoch, current_angles,
                 [&](const auto &start, const auto &cancelled) {
            const auto fk = planning::transform_pose(chain.forward(start));
            const auto &from = current_pose && planning::poses_close(fk, *current_pose) ? *current_pose : fk;
            if (planning::line_extent(from, goal).first > 1.5)
                throw can::ValidationError("H75 Pro MoveL exceeds the validated planning workspace");
            auto line = planning::plan_cartesian(chain, {limits.begin(), limits.end()}, start, from, goal,
                                                 rates, profiles, pro_period, cancelled);
            if (!line) return ProPath{};
            summary.emplace(H75ProLinearSummary{line->points.size(), std::move(line->measured),
                                               line->scale, line->duration, line->velocity, line->angular_velocity});
            return ProPath{line->points.size(), [points = std::move(line->points)](size_t i) { return points[i]; }};
        });
        return summary;
    }
#endif

    void ArmDevice::move_pro(
        Deadline deadline, const ArmState::Limits &limits,
        planning::Profiles &profiles, std::optional<uint64_t> expected_epoch,
        const std::optional<ArmState::Angles> &current_angles,
        const std::function<ProPath(
            const planning::Joints &, const std::function<bool()> &)> &plan) {
        require_h75_pro();
        uint64_t epoch;
        Deadline watch_start;
        unsigned position_mode;
        transport::axis::ModeSnapshot modes;
        // Both PP and CSP are valid in isolation. A trajectory must keep
        // the same mode on all seven axes, even if a new mode is also valid.
        const auto check_mode = [&] {
            for (size_t i = 0; i < 7; ++i)
                cycle_->require_mode(state_.motor_id(i), position_mode, modes);
        };
        struct ResetMoving {
            std::atomic<bool> *flag = nullptr;
            ~ResetMoving() { if (flag) *flag = false; }
        } reset;
        {
            Transition io(*this, deadline);
            io.pro_admit(expected_epoch);
            require_pro_motion();
            if (!pro_calibration_) throw can::ValidationError("Configure H75 Pro calibration first");
            if (pro_moving_ || !pro_brakes_released())
                throw can::FaultedError("H75 Pro motion requires a brake release and an idle trajectory");
            pro_moving_ = true;
            reset.flag = &pro_moving_;
            resolve_pro_profiles(profiles, *pro_calibration_);
            wait_pro_targets(deadline);
            io.pro_confirm_enabled(true);
            position_mode = io.pro_check_position_mode();
            modes = cycle_->mode_snapshot();
            check_mode();
            io.pro_check_alarm();
            const auto calibration = *pro_calibration_;
            auto previous = io.pro_turns();
            ArmState::Angles start;
            std::array<uint8_t, 7> ids;
            for (size_t i = 0; i < ids.size(); ++i) {
                start[i] = (previous[i] - calibration.motor_zero_turns[i]) *
                           (tau / calibration.motor_turns_per_joint_turn[i]);
                ids[i] = state_.motor_id(i);
            }
            if (current_angles) {
                for (size_t i = 0; i < ids.size(); ++i) {
                    const auto value = current_angles->at(i);
                    if (!std::isfinite(value) || !(limits[i].first <= value && value <= limits[i].second))
                        throw can::ValidationError("H75 Pro current angle is outside joint limits");
                }
                // A caller's estimate can be stale. Always use the measured
                // position for both planning and the first velocity bound.
            }
            const auto start_joints = joints(start);
            auto service = Clock::now();
            auto cancelled = [&] {
                if (io.interrupted()) return true;
                if (polling_ != Polling::off && Clock::now() >= service) {
                    (void)drain_pro_feedback_locked();
                    service = Clock::now() + 5ms;
                }
                return false;
            };
            auto [count, point_at, straight_joints] = plan(start_joints, cancelled);
            auto to_turns = [calibration](size_t i, double angle) {
                return calibration.motor_zero_turns[i] + angle * calibration.motor_turns_per_joint_turn[i] / tau;
            };
            for (size_t n = 0; n < count; ++n) {
                const auto point = point_at(n);
                for (size_t i = 0; i < ids.size(); ++i) {
                    if (!(limits[i].first <= point[i] && point[i] <= limits[i].second))
                        throw can::ValidationError("H75 Pro waypoint is outside joint limits");
                    const auto turns = to_turns(i, point[i]);
                    (void)protocol::iq24(turns);
                    if (std::abs(turns - previous[i]) > 1.)
                        throw can::ValidationError("H75 Pro adjacent targets differ by more than one motor turn");
                    previous[i] = turns;
                }
                if (cancelled()) break;
            }
            // IK may outlast several polling cycles. Recheck observed state
            // before publishing without holding up a concurrent stop.
            (void)drain_pro_feedback_locked();
            check_mode();
            if (!pro_brakes_released())
                throw can::FaultedError("H75 Pro lost enable during planning");
            for (size_t i = 0; i < ids.size(); ++i)
                if (state_.latest(i).h75_pro->has_alarm())
                    throw can::FaultedError("H75 Pro drive alarm on CAN ID " + std::to_string(ids[i]));
            const std::lock_guard publish(pro_publish_);
            if (io.epoch() != stop_epoch_->load())
                throw MotionStopped("H75 Pro motion cancelled during planning");
            if (Clock::now() >= deadline)
                throw can::TimeoutError("H75 Pro planning deadline expired");
            if (!count) return;
            const auto now = Clock::now();
            if ((count - 1) * pro_period > std::chrono::duration<double>(deadline - now).count())
                throw can::TimeoutError("H75 Pro motion cannot finish before its deadline");
            const auto seconds = std::chrono::duration<double>(now.time_since_epoch()).count();
            const auto period = std::chrono::duration<double>(pro_watch_period).count();
            std::vector<transport::axis::Request> status;
            // One 100 ms sweep spread over 21 slots, not three simultaneous
            // requests per axis. Some drives return mode only on request.
            constexpr std::array registers{reg::read_enabled, reg::h75_alarm, reg::read_mode};
            const auto slots = registers.size() * ids.size();
            status.reserve(slots);
            for (const uint8_t op : registers)
                for (size_t i = 0; i < ids.size(); ++i)
                    status.emplace_back(ids[i], period, seconds + status.size() * period / slots,
                                        protocol::command(ids[i], op), transport::axis::Poll::regular, false);
            cycle_->replace(pro_watch, status);
            watch_start = now;
            try {
                (void)cycle_->drain();
                const auto encode = [ids, to_turns](const auto &point) {
                    ArmCycle::Targets target;
                    target.reserve(ids.size());
                    for (size_t i = 0; i < ids.size(); ++i)
                        target.emplace_back(ids[i], protocol::write(ids[i], reg::write_position,
                                                                    protocol::iq24(to_turns(i, point[i]))));
                    return target;
                };
                // Do not turn a late wake into a multi-period stall. Only
                // MoveJ has one common monotone progress parameter; a MoveL
                // point belongs to the preflighted IK solution and is exact.
                // A stop increments its epoch before waiting for the cycle
                // lock. Keep the shared epoch alive through the writer claim.
                transport::axis::StreamPolicy policy{modes, transport::axis::period(pro_period) / 2, {}, guard()};
                if (straight_joints)
                    policy.reencode = [encode, to_turns](const auto &from, const auto &to) {
                        for (size_t i = 0; i < to.size(); ++i)
                            if (std::abs(to_turns(i, to[i]) - to_turns(i, from[i])) > 1.)
                                throw can::ValidationError("H75 Pro retiming exceeds one motor turn");
                        return encode(to);
                    };
                cycle_->stream_source(pro_stream, count, [sample = std::move(point_at), encode](size_t n) {
                    auto point = sample(n);
                    auto target = encode(point);
                    return transport::axis::Waypoint{std::move(target), std::move(point)};
                }, pro_period, {start_joints, profiles[0], profiles[1], profiles[2]}, std::move(policy));
            } catch (...) {
                cycle_->replace(pro_watch, {});
                throw;
            }
            epoch = io.epoch();
        }

        std::exception_ptr failure;
        const auto check_stop = [&] {
            if (stop_epoch_->load() != epoch) throw MotionStopped("H75 Pro motion stopped");
        };
        try {
            const auto changed = session_->device_notification();
            bool done = false;
            auto next_watch = watch_start + pro_watch_timeout;
            std::vector<transport::SendReceipt> pending;
            for (;;) {
                const auto seen = changed->revision();
                {
                    const std::unique_lock admission(admission_, std::try_to_lock);
                    if (admission) (void)drain_pro_feedback();
                }
                check_mode();
                for (auto &[key, point, axis, receipt, result] : cycle_->drain()) {
                    if (key != pro_stream) continue;
                    if (receipt) {
                        record_pro_target(*receipt);
                        pending.push_back(std::move(*receipt));
                    } else if (result == "done") done = true;
                    else if (result != "cancel" || stop_epoch_->load() == epoch)
                        throw can::FaultedError(result);
                }
                pending.erase(std::remove_if(pending.begin(), pending.end(), [&](const auto &ticket) {
                    if (!ticket.completed()) return false;
                    if (stop_epoch_->load() != epoch) {
                        const auto result = ticket.result();
                        if (result.outcome == transport::SendOutcome::cancelled && !result.claimed_order)
                            return true;
                    }
                    wait_for_send(ticket, deadline);
                    return true;
                }), pending.end());
                // Preserve concurrent device failures. Only an explicit
                // cancellation in a superseded generation is a normal stop.
                check_stop();
                if (Clock::now() >= deadline) throw can::TimeoutError("H75 Pro motion timed out");
                if (Clock::now() >= next_watch) {
                    // Do not age the replies during IK. Once the stream starts,
                    // enable, mode and alarm on every axis must keep reporting.
                    // A 0A echo or a fresh position cannot substitute for them.
                    const std::lock_guard lock(state_.mutex_);
                    const auto now = Clock::now();
                    next_watch = now + pro_watch_timeout;
                    for (const auto &axis : state_.joints_) {
                        const auto oldest = std::min({axis.status_at_s.value_or(0.), axis.mode_at_s.value_or(0.),
                                                      axis.h75_pro->alarm_at_s});
                        const auto expires = Deadline(std::chrono::duration_cast<Clock::duration>(
                            std::chrono::duration<double>(oldest))) + pro_watch_timeout;
                        if (now >= expires)
                            throw can::TimeoutError("H75 Pro status timeout on CAN ID " + std::to_string(axis.motor_id));
                        next_watch = std::min(next_watch, expires);
                    }
                }
                if (done && pending.empty()) {
                    check_mode(); // The primary inbox may still be owned by diagnostics.
                    break;
                }
                (void)changed->wait_until(seen, std::min(deadline, next_watch));
            }
        } catch (...) {
            failure = std::current_exception();
        }
        try {
            cycle_->replace(pro_watch, {});
            if (!failure) {
                check_mode();
                check_stop();
            }
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
        if (failure) {
            std::optional<uint64_t> stop;
            {
                const std::lock_guard publish(pro_publish_);
                if (stop_epoch_->load() == epoch) stop = begin_stop();
            }
            if (stop) {
                try {
                    Transition io(*this, Clock::now() + 500ms, *stop);
                    send_pro_brake(io, false);
                    resolved_stop_ = *stop;
                } catch (const std::exception &e) {
                    std::throw_with_nested(can::FaultedError("H75 Pro motion stopped but the lock send was not confirmed: " +
                                                            std::string(e.what())));
                }
            }
        }
        if (failure) std::rethrow_exception(failure);
    }
    // Observe the existing transport receipts; the writer and ownership of
    // unclaimed targets stay in AxisCycle, including stop and supersession.
    void ArmDevice::collect_pro_results() {
        using transport::SendOutcome;
        auto &health = pro_target_health_;
        pro_pending_.erase(std::remove_if(pro_pending_.begin(), pro_pending_.end(), [&](const auto &ticket) {
            if (!ticket.completed()) return false;
            switch (ticket.result().outcome) {
            case SendOutcome::dispatched: ++health.dispatched; break;
            case SendOutcome::superseded: ++health.superseded; break;
            case SendOutcome::expired: ++health.expired; break;
            default: ++health.failed; break;
            }
            return true;
        }), pro_pending_.end());
    }

    void ArmDevice::record_pro_target(const transport::SendReceipt &ticket) {
        const std::lock_guard lock(pro_targets_mutex_);
        collect_pro_results();
        pro_pending_.push_back(ticket);
        ++pro_target_health_.accepted;
        pro_target_health_.last = ticket;
    }

    ArmDevice::TargetHealth ArmDevice::h75_pro_target_health() {
        require_h75_pro();
        const std::lock_guard lock(pro_targets_mutex_);
        collect_pro_results();
        return pro_target_health_;
    }

    void ArmDevice::wait_pro_targets(Deadline deadline) {
        std::vector<transport::SendReceipt> tickets;
        {
            const std::lock_guard lock(pro_targets_mutex_);
            collect_pro_results();
            tickets = pro_pending_;
        }
        for (const auto &ticket : tickets)
            wait_for_send(ticket, deadline);
    }

    void ArmDevice::set_h75_pro_target_age(std::optional<int64_t> us) {
        require_h75_pro();
        if (us && *us <= 0) throw can::ValidationError("Target age must be positive");
        const std::lock_guard lock(admission_);
        cycle_->age(us);
        pro_target_age_us_ = us.value_or(0);
    }

    Deadline JointFeedback::pro_target_valid_until() const {
        if (!h75_pro || !status_at_s || !mode_at_s || !h75_pro->alarm_bytes ||
            enabled != true || (mode != 3 && mode != 6) || h75_pro->has_alarm()) return {};
        const auto oldest = std::min({*status_at_s, *mode_at_s, h75_pro->alarm_at_s});
        return Deadline(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(oldest))) +
               pro_target_freshness;
    }

    transport::SendReceipt ArmDevice::set_h75_pro_targets(const std::map<size_t, double> &angles,
            const ArmState::Limits &limits, bool latest, Deadline deadline, std::optional<uint64_t> expected_epoch) {
        const auto started = Clock::now();
        require_h75_pro();
        if (angles.empty() || (latest && angles.size() != limits.size()))
            throw can::ValidationError("Expected a nonempty target or seven joints for latest");
        std::optional<std::chrono::microseconds> age;
        if (const auto us = pro_target_age_us_.load()) {
            age = std::chrono::microseconds(us);
            if (*age < std::chrono::duration_cast<std::chrono::microseconds>(Deadline::max() - started))
                deadline = std::min(deadline, started + *age);
        }
        Transition io(*this, deadline);
        const auto epoch = io.epoch();
        require_pro_motion();
        io.pro_admit(expected_epoch);
        // Preserve the observer epoch across the primary-inbox drain: a
        // subsequent healthy enable reply must never erase a drive alarm.
        auto interlock = cycle_->motion_guard(0xff);
        // Consume any position echoes even without a periodic reader.
        (void)drain_pro_feedback_locked();
        if (pro_moving_ || !pro_brakes_released() || !pro_calibration_)
            throw can::FaultedError("H75 Pro targets require released brakes and an idle trajectory");
        const auto &cal = *pro_calibration_;
        ArmCycle::Targets frames;
        for (const auto &[joint, angle] : angles) {
            if (joint < 1 || joint > limits.size()) throw can::ValidationError("Expected J1 through J7");
            const auto i = joint - 1;
            if (!std::isfinite(angle) || !(limits[i].first <= angle && angle <= limits[i].second))
                throw can::ValidationError("H75 Pro target outside joint limits");
            const auto turns = cal.motor_zero_turns[i] +
                protocol::H75Scale::motor_turns(angle, cal.motor_turns_per_joint_turn[i]);
            const auto id = state_.motor_id(i);
            frames.emplace_back(id, protocol::write(id, reg::write_position, protocol::iq24(turns)));
        }
        // Another register may expire while a read is in flight. Recheck
        // under this transition's deadline, refreshing each field at most once.
        constexpr std::array<uint8_t, 3> ops{reg::read_enabled, reg::read_mode, reg::h75_alarm};
        std::array<unsigned, 3> refreshed{};
        for (;;) {
            const auto cutoff = std::chrono::duration<double>(
                (Clock::now() - pro_target_freshness).time_since_epoch()).count();
            std::array<unsigned, 3> missing{};
            for (const auto &target : angles) {
                const auto i = target.first - 1;
                const auto axis = state_.latest(i);
                if (!axis.status_at_s || *axis.status_at_s <= cutoff) missing[0] |= 1u << i;
                if (!axis.mode_at_s || *axis.mode_at_s <= cutoff) missing[1] |= 1u << i;
                if (!axis.h75_pro->alarm_bytes || axis.h75_pro->alarm_at_s <= cutoff) missing[2] |= 1u << i;
            }
            if (!(missing[0] | missing[1] | missing[2])) break;
            for (size_t k = 0; k < ops.size(); ++k) {
                if (!missing[k]) continue;
                if (refreshed[k] & missing[k])
                    throw can::TimeoutError("H75 Pro target or drive status expired");
                (void)io.pro_read(ops[k], missing[k]);
                refreshed[k] |= missing[k];
            }
        }
        if (!pro_brakes_released()) throw can::FaultedError("H75 Pro lost enable before target submission");
        for (const auto &target : angles) {
            const auto axis = state_.latest(target.first - 1);
            if (axis.h75_pro->has_alarm())
                throw can::FaultedError("H75 Pro drive alarm on CAN ID " + std::to_string(axis.motor_id));
            const auto expires = axis.pro_target_valid_until();
            if (expires == Deadline{}) throw can::FaultedError("H75 Pro targets require enabled PP or CSP axes");
            deadline = std::min(deadline, expires);
        }
        const std::lock_guard publish(pro_publish_);
        if (epoch != ready_epoch()) throw can::FaultedError("Target cancelled by stop");
        if (Clock::now() >= deadline) throw can::TimeoutError("H75 Pro target or drive status expired");
        auto ticket = cycle_->send(frames, deadline, guard(std::move(interlock)), latest, age);
        record_pro_target(ticket);
        return ticket;
    }
} // namespace linkerbot::arm
