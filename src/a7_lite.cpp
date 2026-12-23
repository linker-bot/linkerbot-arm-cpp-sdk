#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/can/errors.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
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

    A7LiteState::A7LiteState(Side side) : first_id_(first_motor(side)) {}

    A7LiteState::Frames A7LiteState::encode_positions(const Angles &angles,
                                                     const Limits &limits) const {
        return encode_targets(angles, limits, {});
    }

    A7LiteState::Frames A7LiteState::encode_targets(const Angles &angles, const Limits &limits,
                                                   const MitTargets &mit) const {
        static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
        Frames frames;
        for (size_t i = 0; i < frames.size(); ++i) {
            const auto [lo, hi] = limits[i];
            const double value = angles[i];
            // Match the SDK's closed bounds (including fixed joints). A custom
            // kinematic model may use +/-infinity, but never NaN, as a bound.
            if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max() ||
                !(lo <= value && value <= hi))
                throw can::ValidationError("Invalid A7 Lite joint position or limit");
            if (!mit[i]) {
                frames[i] = protocol::lite_register(first_id_ + i, protocol::lite::position, protocol::float_word(value));
                continue;
            }
            const auto [velocity, kp, kd, torque] = *mit[i];
            if (!(std::abs(value) <= 12.57 && std::abs(velocity) <= 33 && kp >= 0 &&
                  kp <= 500 && kd >= 0 && kd <= 5 && std::abs(torque) <= 14))
                throw can::ValidationError("Invalid A7 Lite MIT target");
            frames[i] = protocol::mit(first_id_ + i, value, velocity, kp, kd, torque);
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
        const auto type = frame.id >> 24;
        const auto id = static_cast<uint8_t>(frame.id >> 8);
        const bool master = (frame.id & 0xff) == protocol::lite::master_id;
        if (!frame.is_extended || frame.is_fd || frame.is_brs || frame.dlc != 8 ||
            frame.format == can::FrameFormat::kFd || !frame.is_rx.value_or(true) ||
            !std::isfinite(received_at_s) ||
            !((type == 2 && master) || type == protocol::lite::report_off))
            return std::nullopt;

        const auto word = [&](size_t i) { return (frame.data[i] << 8) | frame.data[i + 1]; };
        A7LiteFeedback sample;
        sample.motor_id = id;
        sample.drive_state = (frame.id >> 22) & 3;
        sample.fault = (frame.id >> 16) & 63;
        sample.type2 = type == 2;
        sample.addressed_to_master = master;
        sample.type2_count += sample.type2;
        sample.received_at_s = received_at_s;
        sample.angle = word(0) / 65535.0 * 25.14 - 12.57;
        sample.velocity = word(2) / 65535.0 * 66.0 - 33.0;
        sample.torque = word(4) / 65535.0 * 28.0 - 14.0;
        sample.temperature = word(6) / 10.0;
        return sample;
    }

    std::optional<A7LiteFeedback> A7LiteState::consume(const can::Message &frame,
                                                       double received_at_s) {
        auto sample = decode(frame, received_at_s);
        if (!sample || sample->motor_id < first_id_ || sample->motor_id >= first_id_ + 7)
            return std::nullopt;
        const size_t index = sample->motor_id - first_id_;
        std::lock_guard lock(mutex_);
        auto &previous = latest_[index];
        if (previous.motor_id && received_at_s < previous.received_at_s)
            return std::nullopt;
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
