#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/lifecycle.hpp>
#include <linkerbot/arm/arm_cycle.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace linkerbot::arm::lifecycle {
    namespace {
        bool includes(const Axes &axes, size_t i) {
            return std::find(axes.begin(), axes.end(), i) != axes.end();
        }
    } // namespace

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
                        const std::function<void(const Axes &)> &rollback) {
        Axes pending;
        for (size_t i = 0; i < 2; ++i)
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

    Axes disable(const Axes &axes, const Check &lock, const Check &stop) {
        Axes failed, sent;
        for (size_t i = 0; i < 2; ++i)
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

        uint8_t mode_byte(Drive type, ControlMode mode) {
            if (const auto code = mode_value(type, mode)) return *code;
            throw can::ValidationError("Unsupported arm control mode");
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
        Transition(ArmDevice &arm, Deadline deadline, std::optional<uint64_t> stop = {})
            : arm_(arm), epoch_(stop ? *stop : arm.ready_epoch()),
              changed_(arm.session_->device_notification()), admission_(arm.admit(deadline)),
              receiver_(arm.receiver_, std::try_to_lock), deadline_(deadline),
              checked_stop_(stop.has_value()), stopping_(checked_stop_) {
            if (!receiver_ || arm_.polling_)
                throw can::FaultedError("Stop arm polling and external reads before maintenance");
            if (!stopping_) {
                arm_.check_route();
                if (arm_.rollback_pending_ || epoch_ != arm_.resolved_stop_)
                    throw can::FaultedError("Disable confirmation required after failed rollback");
                if (arm_.transition_ && !arm_.transition_->completed())
                    throw can::FaultedError("An arm enable or disable is pending");
            }
            check();
            if (!stopping_) arm_.cycle_->cancel_targets(); // begin_stop already cancelled motion.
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

        void wait(double seconds) const {
            const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                                std::chrono::duration<double>(seconds));
            if (until > deadline_)
                throw can::TimeoutError("Insufficient arm settling time");
            while (Clock::now() < until) {
                const auto seen = changed_->revision();
                check();
                (void)changed_->wait_until(seen, until);
            }
            check();
        }

        uint64_t send(const can::Message &frame, Guard interlock = {}) {
            check();
            auto ticket = arm_.submit({frame}, deadline_, stopping_,
                                      stopping_ ? Guard{} : arm_.guard(std::move(interlock)));
            try {
                // The same notification wakes on stop, primary RX and TX
                // completion, even if physical I/O is still blocked.
                for (;;) {
                    const auto seen = changed_->revision();
                    check();
                    if (ticket.completed()) break;
                    (void)changed_->wait_until(seen, deadline_);
                }
                const auto result = ticket.result();
                if (result.error && result.outcome != transport::SendOutcome::cancelled)
                    std::rethrow_exception(result.error);
                if (result.outcome != transport::SendOutcome::dispatched ||
                    result.sent_frames != 1 || !result.claimed_order)
                    throw can::FaultedError("Arm command was not dispatched");
                return *result.claimed_order;
            } catch (...) {
                arm_.session_->cancel_pending({ticket});
                throw;
            }
        }

        template <typename Match>
        can::Message receive(Match match, Deadline budget = Deadline::max()) {
            const auto until = std::min({deadline_, budget, Clock::now() + 100ms});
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
                const auto sample = arm_.state_.consume(frame, at.count());
                if (match(packet->received_order, frame, sample))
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

        protocol::Word flash(size_t i, uint8_t index) {
            const auto id = arm_.state_.motor_id(i);
            const auto reply = exchange(protocol::p7_flash(id, index), [=](const auto &f, auto &) {
                const auto decoded = protocol::flash_reply(id, f);
                return decoded && decoded->index == index;
            });
            return protocol::flash_reply(id, reply)->value;
        }

        bool status_reply(size_t i, const can::Message &f, const JointFeedback &sample) const {
            const auto id = arm_.state_.motor_id(i);
            if (sample.motor_id != id) return false;
            const auto type = arm_.state_.drive(i);
            if (type == Drive::A7Lite) return (f.id >> 24) == 2 && (f.id & 0xff) == protocol::lite::master_id;
            return f.id == id && (type == Drive::P7V2 || f.data[0] == protocol::v1::read_enabled);
        }

        bool enabled(size_t i) {
            exchange(arm_.state_.status_request(i), [=](const auto &f, const auto &sample) {
                return sample && status_reply(i, f, *sample);
            });
            const auto state = arm_.state_.latest(i);
            if (!state.enabled || (!stopping_ && state.fault.value_or(0)))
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
                axes, arm_.state_.drive(0) == protocol::Drive::H75 ? lifecycle::Check(lock) : nullptr, stop);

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
                            const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                std::chrono::duration<double>(budget));
                            receive([&](uint64_t order, const auto &frame, const auto &sample) {
                                if (!sample) return false;
                                const size_t axis = sample->motor_id - arm_.state_.motor_id(0);
                                if (axis >= claims.size() || !claims[axis] || order <= claims[axis] ||
                                    !status_reply(axis, frame, *sample)) return false;
                                claims[axis] = 0;
                                replies[axis] = sample->enabled == false;
                                return axis == i;
                            }, until);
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
                io.send(protocol::p7_flash(id, protocol::p7::save, protocol::Word{}));
                io.wait(1.0);
            });
        if (mismatch)
            throw can::FaultedError("P7 Flash readback mismatch on motor " + std::to_string(id) +
                                    " index " + std::to_string(mismatch->index));
    }

    void ArmDevice::configure_modes(const std::array<ControlMode, 7> &modes, Deadline deadline) {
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
                    if (state_.drive(0) == protocol::Drive::H75 && i < 2) {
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
        if (state_.drive(0) != protocol::Drive::H75)
            throw can::ValidationError("Brake release requires H75");
        Transition io(*this, deadline);
        if (stopped_) throw can::FaultedError("Arm is stopped");
        const lifecycle::Axes brakes{0, 1};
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
            brakes, {true, true},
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
            });
    }

    void ArmDevice::disable_checked(Deadline deadline) {
        const auto epoch = begin_stop();
        Transition io(*this, deadline, epoch);
        if (transition_ && !stopped_) session_->cancel_pending({*transition_});
        io.disable({0, 1, 2, 3, 4, 5, 6});
        resolved_stop_ = epoch;
    }
} // namespace linkerbot::arm
