#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace linkerbot::arm {
    namespace {
        constexpr uint8_t kAllJoints = 0x7f;

    } // namespace

    uint8_t first_motor(Side side) {
        if (side == Side::kLeft) return 61;
        if (side == Side::kRight) return 51;
        throw can::ValidationError("Invalid arm side");
    }

    A7LiteState::A7LiteState(Side side, uint8_t id_offset) : first_id_(first_motor(side) + id_offset) {
        if (first_motor(side) + id_offset + 6 > 255)
            throw can::ValidationError("Invalid A7 Lite axis address range");
    }

    A7LiteState::Frames A7LiteState::encode_positions(const Angles &angles,
                                                     const Limits &limits) const {
        return encode_targets(angles, limits, {});
    }

    A7LiteState::Frames A7LiteState::encode_targets(const Angles &angles, const Limits &limits,
                                                   const MitTargets &mit) const {
        Frames frames;
        for (size_t i = 0; i < frames.size(); ++i) {
            const double value = angles[i];
            protocol::validate_position(i, value, &limits[i]);
            if (!mit[i]) {
                frames[i] = protocol::lite_register(first_id_ + i, protocol::lite::position, protocol::float_word(value));
                continue;
            }
            const auto [velocity, kp, kd, torque] = *mit[i];
            frames[i] = protocol::lite::encode_mit(first_id_ + i, i, {value, velocity, kp, kd, torque});
        }
        return frames;
    }

    A7LiteState::Frames A7LiteState::report_off_queries() const {
        Frames frames;
        for (size_t i = 0; i < frames.size(); ++i)
            frames[i] = protocol::lite_command(first_id_ + i, protocol::lite::report_off);
        return frames;
    }

    std::optional<A7LiteFeedback> A7LiteState::decode(const can::Message &frame,
                                                      double received_at_s) {
        const auto axis = protocol::lite::standard_axis(static_cast<uint8_t>(frame.id >> 8));
        if (!axis) return std::nullopt;
        return decode_axis(frame, received_at_s, *axis);
    }

    std::optional<A7LiteFeedback> A7LiteState::decode_axis(const can::Message &frame,
                                                          double received_at_s, size_t axis) {
        if (axis >= protocol::lite::axis_limits.size() || !std::isfinite(received_at_s) ||
            !protocol::lite::is_feedback(frame))
            return std::nullopt;
        const auto type = frame.id >> 24;
        const auto id = static_cast<uint8_t>(frame.id >> 8);
        const bool master = (frame.id & 0xff) == protocol::lite::master_id;

        const auto word = [&](size_t i) { return (frame.data[i] << 8) | frame.data[i + 1]; };
        A7LiteFeedback sample;
        sample.motor_id = id;
        sample.drive_state = (frame.id >> 22) & 3;
        sample.fault = (frame.id >> 16) & 63;
        sample.type2 = type == 2;
        sample.addressed_to_master = master;
        sample.type2_count += sample.type2;
        sample.received_at_s = received_at_s;
        const auto field = [&](size_t offset, size_t index) {
            // The 261023 manuals use the same per-joint scale for Type 2
            // and Type 24. The latter never earns Type 2 feedback credit.
            const auto [lo, hi] = protocol::lite::axis_limits[axis][index];
            return word(offset) / 65535.0 * (hi - lo) + lo;
        };
        sample.angle = field(0, 0);
        sample.velocity = field(2, 1);
        sample.torque = field(4, 4);
        sample.temperature = word(6) / 10.0;
        return sample;
    }

    std::optional<A7LiteFeedback> A7LiteState::consume(const can::Message &frame,
                                                       double received_at_s) {
        const auto id = static_cast<uint8_t>(frame.id >> 8);
        if (id < first_id_ || id >= first_id_ + 7) return std::nullopt;
        const size_t index = id - first_id_;
        auto sample = decode_axis(frame, received_at_s, index);
        if (!sample) return std::nullopt;
        std::lock_guard lock(mutex_);
        auto &previous = latest_[index];
        if (previous.motor_id && received_at_s < previous.received_at_s)
            return std::nullopt;
        // A Type24 report for a different master updates measurements only.
        if (!sample->addressed_to_master) {
            sample->drive_state = previous.drive_state;
            sample->fault = previous.fault;
        }
        sample->type2_count += previous.type2_count;
        previous = *sample;
        if (!complete_.sequence || received_at_s > complete_.joints[index].received_at_s)
            pending_ |= 1u << index;
        publish_if_complete();
        return sample;
    }

    std::optional<A7LiteFeedback> A7LiteState::latest(uint8_t id) const {
        if (id < first_id_ || id >= first_id_ + 7)
            return std::nullopt;
        std::lock_guard lock(mutex_);
        const auto &sample = latest_[id - first_id_];
        if (!sample.motor_id)
            return std::nullopt;
        return sample;
    }

    void A7LiteState::publish_if_complete() {
        if (pending_ != kAllJoints)
            return;
        complete_.captured_at_s = latest_[0].received_at_s;
        for (const auto &sample : latest_)
            complete_.captured_at_s = std::min(complete_.captured_at_s, sample.received_at_s);
        complete_.joints = latest_;
        ++complete_.sequence;
        pending_ = 0;
    }

    std::optional<A7LiteSnapshot> A7LiteState::snapshot(uint64_t after) const {
        std::lock_guard lock(mutex_);
        if (complete_.sequence <= after)
            return std::nullopt;
        return complete_;
    }

    void A7LiteState::restart_snapshots() {
        std::lock_guard lock(mutex_);
        complete_ = {};
        pending_ = 0;
        for (size_t i = 0; i < latest_.size(); ++i)
            if (latest_[i].motor_id)
                pending_ |= 1u << i;
        publish_if_complete();
    }

    A7Lite::A7Lite(std::shared_ptr<transport::DeviceSession> session, Side side)
        : session_(std::move(session)), state_(side) {
        if (!session_)
            throw can::ValidationError("A7 Lite requires a device session");
        generation_ = session_->generation();
        std::vector<transport::RouteRule> rules;
        const uint32_t first = first_motor(side);
        for (uint32_t id = first; id < first + 7; ++id)
            rules.push_back({id << 8, 0xff00, true});
        inbox_ = session_->subscribe_rules(rules);
    }

    A7Lite::~A7Lite() { inbox_->close(); }

    void A7Lite::check_route() const {
        const auto health = inbox_->health();
        if (health.closed || health.generation != generation_)
            throw can::ClosedError("A7 Lite route closed or generation changed");
        if (health.overflow)
            throw can::FaultedError("A7 Lite feedback queue overflowed");
    }

    transport::SendReceipt A7Lite::query(transport::Deadline deadline) {
        check_route();
        transport::SendOptions options;
        options.deadline = deadline;
        options.expected_generation = generation_;
        const auto frames = state_.report_off_queries();
        return session_->submit({{frames.begin(), frames.end()}}, options);
    }

    std::optional<A7LiteFeedback> A7Lite::receive_until(transport::Deadline deadline) {
        do {
            const auto item = inbox_->receive_until(deadline);
            check_route();
            if (!item)
                return std::nullopt;
            if (item->generation != generation_)
                throw can::ClosedError("A7 Lite feedback from another generation");
            const std::chrono::duration<double> received = item->received_at.time_since_epoch();
            if (auto sample = state_.consume(item->message, received.count()))
                return sample;
        } while (transport::Clock::now() < deadline);
        return std::nullopt;
    }
} // namespace linkerbot::arm
