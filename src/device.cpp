#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/arm_cycle.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace linkerbot::arm {
    namespace {
        using protocol::Drive;
        using transport::Deadline;
        using transport::SendReceipt;
        constexpr size_t kJoints = 7;
        // Discovery needs the distal protocol first: A7 and P7 share J1–J5.
        constexpr ArmLayout layouts[] = {
            {ArmModel::A7Lite, "a7_lite", "a7lite", Drive::A7Lite, Drive::A7Lite, .0001, "A7lite", 0, "a7_lite"},
            {ArmModel::P7, "p7", "p7", Drive::A7V1, Drive::P7V2, .0001, "P7", 0, "p7"},
            {ArmModel::A7, "a7", "a7", Drive::A7V1, Drive::A7V1, .0001, "A7", 0, "a7"},
            {ArmModel::H75, "h75", "h75", Drive::H75, Drive::H75, .0002, "H75", 2, "h75"},
        };

        double seconds(Deadline stamp) {
            return std::chrono::duration<double>(stamp.time_since_epoch()).count();
        }

    } // namespace

    const ArmLayout &layout(ArmModel model) {
        for (const auto &item : layouts)
            if (item.model == model) return item;
        throw can::ValidationError("Invalid arm model");
    }

    ArmModel model_from_name(std::string_view key) {
        for (const auto &item : layouts)
            if (item.key == key || (item.discovery && item.discovery == key)) return item.model;
        throw can::ValidationError("Unknown arm model");
    }

    std::vector<std::string_view> arm_models() {
        // Public order follows the existing enum, independently of probe order.
        auto ordered = std::vector<ArmLayout>(std::begin(layouts), std::end(layouts));
        std::sort(ordered.begin(), ordered.end(), [](const auto &a, const auto &b) { return a.model < b.model; });
        std::vector<std::string_view> names;
        names.reserve(ordered.size());
        for (const auto &item : ordered)
            names.push_back(item.discovery ? item.discovery : item.key);
        return names;
    }

    Drive wrist_drive(ArmModel model) {
        return layout(model).wrist;
    }

    Drive drive_from_name(std::string_view key) {
        return wrist_drive(model_from_name(key));
    }

    std::string_view drive_name(Drive type) {
        for (const auto &item : layouts)
            if (item.wrist == type && item.discovery) return item.discovery;
        throw can::ValidationError("Unknown arm drive");
    }

    std::optional<Identification> identify(
        Side side, const std::function<bool(std::string_view, uint8_t)> &check) {
        Identification result;
        const uint8_t first = first_motor(side);
        const ArmLayout *found = nullptr;
        std::string conflicts;
        for (const auto &item : layouts) {
            if (!item.discovery) continue; // Pro is selected explicitly; the probe cannot distinguish it.
            bool hit = false;
            for (size_t i : {5u, 6u}) {
                const auto id = static_cast<uint8_t>(first + i);
                if (!check(item.discovery, id)) continue;
                hit = true;
                result.ids.push_back(id);
            }
            if (!hit) continue;
            if (found) {
                if (conflicts.empty()) conflicts = found->discovery;
                conflicts += std::string(", ") + item.discovery;
            }
            found = &item;
        }
        if (!conflicts.empty())
            return Identification{{}, {}, "conflicting responses from J6/J7: " + conflicts};
        if (!found) {
            // A proximal response can only be a hint, never a complete arm.
            size_t hints = 0;
            for (const auto &item : layouts) {
                if (!item.discovery || item.proximal != item.wrist || !check(item.discovery, first)) continue;
                result.model = item.discovery;
                for (const auto &other : layouts)
                    if (other.discovery && other.proximal == item.proximal) ++hints;
            }
            if (!hints) return {};
            if (hints > 1) result.model.reset();
            result.ids = {first};
            result.problem = "no identification response from J6 or J7";
            return result;
        }
        result.model = found->discovery;
        std::vector<uint8_t> hits;
        for (size_t i = 0; i < kJoints; ++i) {
            const auto id = static_cast<uint8_t>(first + i);
            if (i < 5 ? check(drive_name(found->proximal), id)
                      : std::find(result.ids.begin(), result.ids.end(), id) != result.ids.end())
                hits.push_back(id);
            else {
                result.problem += result.problem.empty() ? "missing responses: J" : ", J";
                result.problem += std::to_string(i + 1);
            }
        }
        result.ids = std::move(hits);
        return result;
    }

    std::optional<Identification> identify_bus(
        Side side, double response_s, double deadline_s,
        const ProbeWrite &send, const ProbeRead &receive, const std::function<double()> &now) {
        if (!std::isfinite(response_s) || response_s <= 0 || !std::isfinite(deadline_s))
            throw can::ValidationError("Invalid arm discovery timeout");
        return identify(side, [&](std::string_view name, uint8_t id) {
            const auto drive = drive_from_name(name);
            // A matching packet already waiting in the socket is not a
            // response to the probe. The total deadline bounds this drain
            // even on a channel that never goes quiet.
            for (;;) {
                if (now() >= deadline_s) throw can::TimeoutError("scan timed out before sending a probe");
                if (!receive(0)) break;
            }
            const auto remaining = deadline_s - now();
            if (remaining <= 0) throw can::TimeoutError("scan timed out before sending a probe");
            send(protocol::probe(drive, id), std::min(response_s, remaining));
            const auto until = std::min(deadline_s, now() + response_s);
            for (;;) {
                const auto wait = until - now();
                if (wait <= 0) break;
                const auto packet = receive(wait);
                if (!packet) break;
                if (now() >= deadline_s) break;
                if (protocol::matches_probe(drive, id, *packet)) return true;
            }
            if (now() >= deadline_s)
                throw can::TimeoutError("scan timed out while waiting for an identity response");
            return false;
        });
    }

    ArmState::ArmState(ArmModel model, Side side)
        : model_(model), first_id_(first_motor(side) + layout(model).id_offset) {
        if (first_motor(side) + layout(model).id_offset + 6 > 255 || layout(model).brake_count > BrakeRevisions{}.size())
            throw can::ValidationError("Invalid arm layout");
        if (drive(0) == Drive::A7Lite)
            lite_.emplace(side, layout(model).id_offset);
        for (size_t i = 0; i < kJoints; ++i) {
            joints_[i].motor_id = motor_id(i);
            if (drive(i) == Drive::H75)
                scales_[i].emplace();
        }
    }

    uint8_t ArmState::motor_id(size_t i) const {
        if (i >= kJoints)
            throw can::ValidationError("Invalid joint index");
        return static_cast<uint8_t>(first_id_ + i);
    }

    Drive ArmState::drive(size_t i) const {
        (void)motor_id(i);
        return layout(model_).drive(i);
    }

    double ArmState::socketcan_period_s() const {
        return layout(model_).socketcan_period_s;
    }

    std::vector<transport::RouteRule> ArmState::routes() const {
        std::vector<transport::RouteRule> rules;
        for (size_t i = 0; i < kJoints; ++i) {
            const uint32_t id = motor_id(i);
            const bool lite = drive(i) == Drive::A7Lite;
            rules.push_back({lite ? id << 8 : id, lite ? 0xff00u : 0x7ffu, lite});
        }
        for (size_t i = 0; i < kJoints; ++i)
            if (drive(i) == Drive::P7V2)
                rules.push_back({uint32_t{protocol::p7::flash_base} + motor_id(i), 0x7ff, false});
        return rules;
    }

    void ArmState::set_scale(size_t i, const protocol::H75Scale &scale) {
        if (drive(i) != Drive::H75)
            throw can::ValidationError("Motor scale requires an H75 joint");
        std::lock_guard lock(mutex_);
        if (joints_[i].angle || joints_[i].velocity || joints_[i].current)
            throw can::ValidationError("Configure H75 scales before the first motion sample");
        scales_[i].emplace(scale);
    }

    void ArmState::set_ranges(size_t i, std::optional<protocol::Ranges> ranges) {
        if (drive(i) != Drive::A7V1)
            throw can::ValidationError("Packed ranges require a V1 joint");
        if (ranges) {
            for (size_t field = 0; field < ranges->size(); ++field) {
                const auto [lo, step] = ranges->at(field);
                if (!std::isfinite(lo) || !(step > 0) ||
                    !std::isfinite(lo + step * (field == 0 ? 65535 : 4095)))
                    throw can::ValidationError("Invalid joint feedback range");
            }
        }
        std::lock_guard lock(mutex_);
        ranges_[i] = ranges;
    }

    void ArmState::set_wrist(size_t i, double kp, double kd, double torque) {
        if (drive(i) != Drive::P7V2 || !std::isfinite(kp) || !std::isfinite(kd) ||
            !std::isfinite(torque))
            throw can::ValidationError("Invalid P7 wrist parameters");
        std::lock_guard lock(mutex_);
        wrists_[i - 5] = {kp, kd, torque};
    }

    ArmState::Frames ArmState::encode_positions(const Angles &angles, const Limits &limits,
                                               const A7LiteState::MitTargets &mit) const {
        if (lite_)
            return lite_->encode_targets(angles, limits, mit);
        if (std::any_of(mit.begin(), mit.end(), [](const auto &entry) { return entry.has_value(); }))
            throw can::ValidationError("MIT target requires an A7 Lite");
        Frames result;
        std::lock_guard lock(mutex_);
        for (size_t i = 0; i < kJoints; ++i) {
            const double angle = angles[i];
            protocol::validate_position(i, angle, &limits[i]);
            const auto id = motor_id(i);
            if (drive(i) == Drive::P7V2) {
                const auto &w = wrists_[i - 5];
                result[i] = protocol::ptm(id, angle, 0, w.kp, w.kd, w.torque);
            } else {
                auto word = scales_[i] ? scales_[i]->position(angle) : protocol::float_word(angle);
                result[i] = protocol::write(id, protocol::v1::write_position, word);
            }
        }
        return result;
    }

    std::vector<can::Message> ArmState::queries() const {
        std::vector<can::Message> result;
        // Spread register reads over the cycle; never queue three consecutive
        // requests to one V1 motor ahead of the remaining joints.
        for (size_t i = 0; i < kJoints; ++i) {
            const auto id = motor_id(i);
            switch (drive(i)) {
            case Drive::A7V1:
                // 0x08 writes a current reference. Use read-only registers
                // without assuming PP mode or a factory packed range.
                result.push_back(protocol::command(id, protocol::v1::position));
                break;
            case Drive::A7Lite: result.push_back(protocol::lite_command(id, protocol::lite::report_off)); break;
            case Drive::P7V2: result.push_back(protocol::p7_state(id, protocol::p7::query)); break;
            case Drive::H75: result.push_back(protocol::command(id, protocol::v1::h75_motion)); break;
            }
        }
        for (uint8_t op : {protocol::v1::velocity, protocol::v1::torque})
            for (size_t i = 0; i < kJoints && drive(i) == Drive::A7V1; ++i)
                result.push_back(protocol::command(motor_id(i), op));
        return result;
    }

    can::Message ArmState::status_request(size_t i) const {
        const auto id = motor_id(i);
        switch (drive(i)) {
        case Drive::A7Lite: return protocol::lite_command(id, protocol::lite::report_off);
        case Drive::P7V2: return protocol::p7_state(id, protocol::p7::query);
        default: return protocol::command(id, protocol::v1::read_enabled);
        }
    }

    std::vector<can::Message> ArmState::status_queries() const {
        std::vector<can::Message> result;
        for (size_t i = 0; i < kJoints; ++i) {
            const auto id = motor_id(i);
            if (drive(i) == Drive::P7V2)
                result.push_back(protocol::p7_flash(id, protocol::p7::mode));
            else if (lite_)
                result.push_back(protocol::lite_register(id, protocol::lite::mode));
            else
                result.push_back(protocol::command(id, protocol::v1::read_mode));
            result.push_back(status_request(i));
        }
        return result;
    }

    can::Message ArmState::enable_request(size_t i, bool enabled) const {
        const auto id = motor_id(i);
        switch (drive(i)) {
        case Drive::A7Lite: return protocol::lite_command(id, enabled ? 3 : 4);
        case Drive::P7V2: return protocol::p7_state(id, enabled ? protocol::p7::enable : protocol::p7::disable);
        default: return protocol::command(id, protocol::v1::write_enabled, enabled ? 1 : 0);
        }
    }

    std::optional<JointFeedback> ArmState::consume(const can::Message &f, double at) {
        return consume_with_lite_offset(f, at, 0);
    }

    std::optional<JointFeedback> ArmState::consume_with_lite_offset(
        const can::Message &f, double at, double lite_clock_offset) {
        if (!std::isfinite(at) || f.is_extended != lite_.has_value() || f.is_fd || f.is_brs ||
            f.format == can::FrameFormat::kFd || !f.is_rx.value_or(true) || f.dlc > 8 ||
            f.dlc < 2 || f.id > (lite_ ? 0x1fffffffu : 0x7ffu))
            return {};
        const auto id = static_cast<uint8_t>(lite_ ? f.id >> 8 : f.id);
        if (id < first_id_ || id >= first_id_ + kJoints)
            return {};
        const size_t i = id - first_id_;
        const auto type = drive(i);
        std::lock_guard lock(mutex_);
        auto &joint = joints_[i];
        auto &stamps = joint.motion_at_s;
        if (at < joint.received_at_s)
            return {};
        if (lite_) {
            if (auto r = protocol::lite_reply(id, f); r && r->index == protocol::lite::mode) {
                joint.mode = r->value[0];
                joint.mode_at_s = at;
            } else if (auto q = lite_->consume(f, at + lite_clock_offset)) {
                joint.angle = q->angle;
                joint.velocity = q->velocity;
                joint.torque = q->torque;
                joint.temperature = q->temperature;
                if (q->addressed_to_master) {
                    joint.enabled = q->drive_state == 2;
                    if (q->drive_state != 0 && q->drive_state != 2)
                        joint.enabled.reset();
                    joint.fault = q->fault;
                    joint.status_at_s = at;
                }
                stamps.fill(at);
            } else return {};
        } else if (type == Drive::P7V2) {
            if (auto r = protocol::flash_reply(id, f); r && r->index == protocol::p7::mode) {
                joint.mode = protocol::read_unsigned(r->value);
                joint.mode_at_s = at;
            } else if (auto q = protocol::p7_feedback(f); q && f.id == id) {
                joint.angle = q->motion.position;
                joint.velocity = q->motion.velocity;
                joint.torque = q->motion.torque;
                joint.temperature = q->temperature;
                joint.enabled = q->status != protocol::p7::rest_state;
                joint.fault = q->fault;
                joint.status_at_s = at;
                stamps.fill(at);
            } else return {};
        } else if (f.id != id) {
            return {};
        } else if (f.data[0] == protocol::v1::read_enabled) {
            joint.enabled = f.data[1] == 1;
            if (f.data[1] > 1)
                joint.enabled.reset();
            if (type == Drive::H75 && joint.enabled != true)
                ++joint.disabled_revision;
            joint.status_at_s = at;
        } else if (f.data[0] == protocol::v1::read_mode) {
            joint.mode = f.data[1];
            joint.mode_at_s = at;
        } else if (type == Drive::H75 && f.data[0] == protocol::v1::h75_motion) {
            const auto q = scales_[i]->feedback(f);
            if (!q) return {};
            joint.angle = q->position;
            joint.velocity = q->velocity;
            joint.current = q->current;
            stamps.fill(at);
        } else if (ranges_[i] && (f.data[0] == protocol::v1::zero_current || f.data[0] == protocol::v1::write_position)) {
            const auto q = protocol::v1_feedback(f, *ranges_[i]);
            if (!q) return {};
            joint.angle = q->position;
            joint.velocity = q->velocity;
            joint.torque = q->torque;
            stamps.fill(at);
        } else {
            const auto op = f.data[0];
            if (op != protocol::v1::position && op != protocol::v1::velocity && op != (scales_[i] ? protocol::v1::current : protocol::v1::torque) && op != protocol::v1::temperature)
                return {};
            if (scales_[i] && op == protocol::v1::temperature) {
                if (f.dlc != 2 && f.dlc != 3 && f.dlc != 5 && f.dlc != 8)
                    return {};
            } else if (f.dlc < 5) {
                return {};
            }
            const double value = scales_[i] ? scales_[i]->sensor(op, f.data.data() + 1, f.dlc - 1)
                : protocol::read_float({f.data[1], f.data[2], f.data[3], f.data[4]});
            auto &field = op == protocol::v1::position ? joint.angle : op == protocol::v1::velocity ? joint.velocity :
                          op == protocol::v1::temperature ? joint.temperature : scales_[i] ? joint.current : joint.torque;
            if (std::isfinite(value)) field = value;
            else field.reset(); // Invalidate stale telemetry after a non-finite measurement.
            if (op != protocol::v1::temperature)
                stamps[op == protocol::v1::position ? 0 : op == protocol::v1::velocity ? 1 : 2] = at;
        }
        joint.received_at_s = at;
        publish_if_complete();
        return joint;
    }

    void ArmState::publish_if_complete() {
        double oldest = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < kJoints; ++i) {
            const auto &joint = joints_[i];
            if (!joint.angle || !joint.velocity || (!joint.current && !joint.torque))
                return;
            for (size_t field = 0; field < 3; ++field) {
                const auto stamp = joint.motion_at_s[field];
                if (!stamp || stamp <= complete_.joints[i].motion_at_s[field])
                    return;
                oldest = std::min(oldest, *stamp);
            }
        }
        complete_.joints = joints_;
        complete_.captured_at_s = oldest;
        ++complete_.sequence;
    }

    void ArmState::restart_snapshots() {
        std::lock_guard lock(mutex_);
        complete_ = {};
        publish_if_complete();
    }

    std::optional<ArmSnapshot> ArmState::snapshot(uint64_t after) const {
        std::lock_guard lock(mutex_);
        if (complete_.sequence <= after)
            return {};
        return complete_;
    }

    JointFeedback ArmState::latest(size_t i) const {
        std::lock_guard lock(mutex_);
        return joints_.at(i);
    }

    void ArmState::require_ready(double now, double age, bool require_enabled, double after,
                                 const A7LiteState::MitTargets &mit, const BrakeRevisions *brakes) const {
        if (!(age > 0 && std::isfinite(age) && std::isfinite(now)))
            throw can::ValidationError("Invalid feedback age");
        auto fresh = [=](std::optional<double> stamp) {
            return stamp && *stamp <= now && now - *stamp <= age;
        };
        std::lock_guard lock(mutex_);
        for (size_t i = 0; i < kJoints; ++i) {
            const auto &j = joints_[i];
            if (brakes && i < layout(model_).brake_count && (*brakes)[i] != j.disabled_revision)
                throw can::FaultedError("H75 brake release has not been sent");
            if (!j.angle || !fresh(j.motion_at_s[0]) || !fresh(j.status_at_s) ||
                !fresh(j.mode_at_s) || j.status_at_s < after || j.mode_at_s < after ||
                !j.enabled || *j.enabled != require_enabled || j.fault.value_or(0))
                throw can::FaultedError("Arm needs fresh, fault-free position and drive state");
            const auto mode = j.mode;
            const auto type = drive(i);
            const bool position = mode == mode_value(type, ControlMode::PP) ||
                                  mode == mode_value(type, ControlMode::CSP);
            const bool impedance = mode == mode_value(type, ControlMode::MIT);
            const bool valid = (position && !mit[i]) || (impedance && (!require_enabled || mit[i]));
            if (!mode || !valid || (type == Drive::H75 && mode != joints_[0].mode))
                throw can::FaultedError("Arm position mode not confirmed");
        }
    }

    ArmDevice::ArmDevice(std::shared_ptr<transport::DeviceSession> session, ArmModel model, Side side)
        : session_(std::move(session)), state_(model, side) {
        if (!session_)
            throw can::ValidationError("Arm requires a device session");
        generation_ = session_->generation();
        const auto rules = state_.routes();
        std::vector<uint32_t> ids;
        for (size_t i = 0; i < kJoints; ++i)
            ids.push_back(rules[i].value);
        inbox_ = session_->subscribe_rules(rules);
        try {
            cycle_ = std::make_unique<ArmCycle>(session_, layout(model).key, ids);
            std::vector<uint32_t> standard_tx_ids;
            for (const auto &rule : rules)
                if (!rule.extended)
                    standard_tx_ids.push_back(rule.value);
            session_->require_channel(std::move(standard_tx_ids),
                                      transport::ChannelResetPolicy::kRequireDetach);
        } catch (...) {
            // The session retains a strong reference to primary routes.
            inbox_->close();
            throw;
        }
    }

    ArmDevice::~ArmDevice() {
        lifetime_.cancel();
        cycle_->stop();
        inbox_->close();
    }

    void ArmDevice::set_scale(size_t i, const protocol::H75Scale &scale) {
        state_.set_scale(i, scale);
    }

    void ArmDevice::set_ranges(size_t i, std::optional<protocol::Ranges> ranges) {
        state_.set_ranges(i, ranges);
    }

    void ArmDevice::set_wrist(size_t i, double kp, double kd, double torque) {
        state_.set_wrist(i, kp, kd, torque);
    }

    void ArmDevice::check_route() const {
        const auto health = inbox_->health();
        if (health.closed || health.generation != generation_)
            throw can::ClosedError("Arm route closed or generation changed");
        if (health.overflow)
            throw can::FaultedError("Arm feedback queue overflowed");
    }

    std::unique_lock<std::timed_mutex> ArmDevice::admit(Deadline deadline) {
        std::unique_lock lock(admission_, std::defer_lock);
        if (deadline == Deadline::max())
            lock.lock();
        else if (!lock.try_lock_until(deadline))
            throw can::TimeoutError("Arm admission timed out");
        return lock;
    }

    uint64_t ArmDevice::begin_stop() {
        const auto epoch = ++*stop_epoch_;
        session_->device_notification()->notify();
        cycle_->cancel_targets();
        return epoch;
    }

    uint64_t ArmDevice::ready_epoch() const {
        // A concurrent enable cannot wait behind a stop and then silently
        // re-enable the arm. Recheck the epoch after acquiring admission.
        const auto epoch = resolved_stop_.load();
        if (epoch != stop_epoch_->load())
            throw can::FaultedError("Disable pending or unconfirmed; call disable_checked");
        return epoch;
    }

    ArmDevice::Guard ArmDevice::guard(Guard interlock) const {
        return [epoch = stop_epoch_, expected = ready_epoch(), lock = std::move(interlock)] {
            return epoch->load() != expected || (lock && lock());
        };
    }

    SendReceipt ArmDevice::submit(std::vector<can::Message> frames, Deadline deadline, bool disable,
                                  Guard cancelled) {
        transport::SendOptions options;
        options.cancel_before_claim = std::move(cancelled);
        if (!disable) {
            check_route();
            options.cancellation = lifetime_.token();
        }
        options.deadline = deadline;
        options.expected_generation = generation_;
        return session_->submit({std::move(frames)}, options);
    }

    SendReceipt ArmDevice::query(Deadline deadline) {
        const auto lock = admit(deadline);
        return submit(state_.queries(), deadline);
    }

    SendReceipt ArmDevice::query_status(Deadline deadline) {
        const auto lock = admit(deadline);
        return submit(state_.status_queries(), deadline);
    }

    std::optional<JointFeedback> ArmDevice::receive_until(Deadline deadline) {
        const auto reader = lock_reader();
        return receive_feedback(deadline);
    }

    std::unique_lock<std::mutex> ArmDevice::lock_reader() {
        std::unique_lock reader(receiver_, std::try_to_lock);
        if (!reader)
            throw can::FaultedError("Arm feedback already has a reader");
        return reader;
    }

    std::optional<JointFeedback> ArmDevice::receive_feedback(
        Deadline deadline, std::optional<uint64_t> after_claim) {
        do {
            const auto item = inbox_->receive_until(deadline);
            check_route();
            if (!item)
                break;
            if (item->generation != generation_)
                throw can::ClosedError("Arm feedback from another generation");
            if (after_claim && item->received_order <= *after_claim)
                continue;
            if (auto value = state_.consume(item->message, seconds(item->received_at))) {
                return value;
            }
        } while (transport::Clock::now() < deadline);
        return {};
    }

    uint64_t ArmDevice::wait_for_send(const SendReceipt &ticket, Deadline deadline) {
        const auto result = ticket.wait_until(deadline);
        if (result.error) std::rethrow_exception(result.error);
        if (result.outcome == transport::SendOutcome::expired ||
            result.outcome == transport::SendOutcome::pending)
            throw can::TimeoutError("Arm read request timed out");
        if (result.outcome != transport::SendOutcome::dispatched || !result.claimed_order)
            throw can::FaultedError("Arm read request was not dispatched");
        return *result.claimed_order;
    }

    ArmSnapshot ArmDevice::read_feedback(Deadline deadline) {
        const auto admission = admit(deadline);
        const auto reader = lock_reader();
        const auto since = seconds(transport::Clock::now());
        std::optional<uint64_t> after_claim;
        for (int attempt = 0; attempt < 2 && transport::Clock::now() < deadline; ++attempt) {
            if (polling_ != Polling::motion) {
                const auto claim = wait_for_send(submit(state_.queries(), deadline), deadline);
                // An asynchronous report can enter the inbox while our query
                // waits behind another sender. Only the explicit sweep fences
                // those reports; a periodic read still follows its own stream.
                if (!after_claim) after_claim = claim;
            }
            const auto until = polling_ == Polling::motion || attempt ? deadline :
                std::min(deadline, transport::Clock::now() + std::chrono::milliseconds(45));
            while (transport::Clock::now() < until && receive_feedback(until, after_claim)) {
                if (const auto sample = state_.snapshot(); sample && sample->captured_at_s >= since)
                    return *sample;
            }
        }
        throw can::TimeoutError("Arm did not return motion feedback from all seven axes");
    }

    void ArmDevice::start_polling(double period_s) {
        std::lock_guard lock(admission_);
        check_route();
        ArmCycle::Targets tasks;
        for (const auto &frame : state_.queries())
            tasks.emplace_back(frame.id & 0xff, frame);
        cycle_->poll(tasks, period_s);
        polling_ = Polling::motion;
    }

    void ArmDevice::configure_lite_report_off(Deadline deadline) {
        using namespace std::chrono_literals;
        const auto lock = admit(deadline);
        auto *lite = lite_state();
        if (!lite)
            throw can::ValidationError("Report-OFF configuration requires an A7 Lite drive");
        const auto frames = lite->report_off_queries();
        std::vector<uint8_t> ids;
        for (size_t i = 0; i < frames.size(); ++i)
            ids.push_back(state_.motor_id(i));
        FeedbackPlan::configure_report_off(ids, [&](size_t i) {
            const auto until = std::min(deadline, transport::Clock::now() + 1s);
            auto ticket = submit({frames[i]}, until);
            try {
                (void)wait_for_send(ticket, until);
            } catch (...) {
                session_->cancel_pending({ticket});
                throw;
            }
        }, [&](size_t i) {
            check_route();
            if (transport::Clock::now() >= deadline)
                throw can::TimeoutError("A7 Lite report-OFF deadline expired");
            const auto sample = lite->latest(ids[i]);
            return sample ? sample->type2_count : uint64_t{0};
        });
    }

    void ArmDevice::start_feedback_polling(double joint_hz, double current_hz, double temperature_hz) {
        const auto plan = FeedbackPlan::from_rates(state_.model(), joint_hz, current_hz, temperature_hz);
        if (state_.drive(0) == Drive::A7Lite) {
            if (plan.combined) start_polling(*plan.combined);
            else stop_polling();
            return;
        }
        std::lock_guard lock(admission_);
        check_route();
        const auto start = seconds(transport::Clock::now());
        std::vector<transport::axis::Request> tasks;
        for (size_t i = 0; i < kJoints; ++i) {
            const auto id = state_.motor_id(i);
            if (state_.drive(i) == Drive::P7V2) {
                // No implicit watchdog hold or target replay on a reader.
                if (plan.wrist)
                    tasks.emplace_back(id, *plan.wrist, start + *plan.wrist * i / kJoints,
                                       protocol::p7_state(id, protocol::p7::query),
                                       transport::axis::Poll::regular, false);
                continue;
            }
            auto combined = plan.combined;
            auto registers = plan.registers;
            if (combined && state_.drive(i) == Drive::A7V1) {
                for (uint8_t op : {protocol::v1::position, protocol::v1::velocity, protocol::v1::torque})
                    registers.emplace_back(op, *combined);
                combined.reset();
            }
            auto axis = FeedbackPlan::requests(state_, id, combined, registers, {}, start);
            tasks.insert(tasks.end(), axis.begin(), axis.end());
        }
        cycle_->replace(1, tasks);
        // A current/temperature-only plan still needs a separate motion sweep.
        polling_ = tasks.empty() ? Polling::off : plan.combined ? Polling::motion : Polling::auxiliary;
    }

    void ArmDevice::stop_polling() {
        std::lock_guard lock(admission_);
        cycle_->stop_polling();
        polling_ = Polling::off;
    }

    std::map<int, std::map<std::string, uint64_t>> ArmDevice::poll_stats() const {
        return cycle_->poll_stats();
    }

    SendReceipt ArmDevice::request_enable(bool enabled, Deadline deadline) {
        const auto epoch = enabled ? ready_epoch() : begin_stop();
        const auto lock = admit(deadline);
        if (enabled) {
            if (epoch != stop_epoch_->load() || epoch != resolved_stop_)
                throw can::FaultedError("Enable interrupted by disable");
            if (rollback_pending_)
                throw can::FaultedError("Disable confirmation required after failed rollback");
            double after = 0;
            if (transition_) {
                const auto result = transition_->result();
                if (!result.completed_at)
                    throw can::FaultedError("Previous arm transition has not completed");
                after = seconds(*result.completed_at);
            }
            state_.require_ready(seconds(transport::Clock::now()), 0.5, false, after);
        } else {
            // A disable must also work when RX overflow blocks ordinary commands.
            // Latch first, even if cancellation or disable submission fails.
            const bool enabling = transition_ && !stopped_;
            stopped_ = true;
            if (enabling)
                session_->cancel_pending({*transition_});
        }
        brake_revisions_ = {};
        brake_guards_ = {};
        std::vector<can::Message> commands;
        if (!enabled && state_.drive(0) == Drive::H75) {
            // The low-level asynchronous stop has one ordered receipt. The
            // checked stop instead verifies each lock before powering down.
            for (size_t i = 0; i < layout(state_.model()).brake_count; ++i)
                commands.push_back(protocol::command(state_.motor_id(i), protocol::v1::brake, 0));
        }
        for (size_t i = 0; i < kJoints; ++i)
            commands.push_back(state_.enable_request(i, enabled));
        stopped_ = true;
        transition_ = submit(std::move(commands), deadline, !enabled, enabled ? guard() : Guard{});
        if (!enabled && resolved_stop_ + 1 == epoch)
            resolved_stop_ = epoch;
        stopped_ = !enabled;
        return *transition_;
    }

    SendReceipt ArmDevice::set_positions(const ArmState::Angles &angles,
                                         const ArmState::Limits &limits, Deadline deadline,
                                         double max_age_s, const A7LiteState::MitTargets &mit) {
        const auto epoch = ready_epoch();
        const auto lock = admit(deadline);
        check_route();
        if (stopped_ || epoch != resolved_stop_)
            throw can::FaultedError("Arm was stopped");
        double after = 0;
        if (transition_) {
            const auto result = transition_->result();
            if (result.outcome != transport::SendOutcome::dispatched || !result.completed_at)
                throw can::FaultedError("Arm enable has not been dispatched");
            after = seconds(*result.completed_at);
        }
        const auto frames = state_.encode_positions(angles, limits, mit);
        ArmCycle::Targets targets;
        for (size_t i = 0; i < frames.size(); ++i)
            targets.emplace_back(state_.motor_id(i), frames[i]);
        const bool h75 = state_.drive(0) == Drive::H75;
        state_.require_ready(seconds(transport::Clock::now()), max_age_s, true, after, mit,
                             h75 ? &brake_revisions_ : nullptr);
        Guard brakes;
        if (h75)
            brakes = [checks = brake_guards_, count = layout(state_.model()).brake_count] {
                for (size_t i = 0; i < count; ++i)
                    if (!checks[i] || checks[i]()) return true;
                return false;
            };
        return cycle_->send(targets, deadline, guard(std::move(brakes)));
    }
} // namespace linkerbot::arm
