#pragma once

#include <linkerbot/transport/session.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace linkerbot::arm {
    enum class Side { kLeft, kRight };
    [[nodiscard]] uint8_t first_motor(Side side);

    struct A7LiteFeedback {
        uint8_t motor_id = 0;
        uint8_t drive_state = 0;
        uint8_t fault = 0;
        bool type2 = false;
        bool addressed_to_master = false;
        uint64_t type2_count = 0;
        double received_at_s = 0; // Host monotonic clock.
        double angle = 0;         // rad
        double velocity = 0;      // rad/s
        double torque = 0;        // N m
        double temperature = 0;   // degrees Celsius
    };

    struct A7LiteSnapshot {
        uint64_t sequence = 0;
        double captured_at_s = 0; // Oldest included reception.
        std::array<A7LiteFeedback, 7> joints{};
    };

    // One state per connection. Existing route owners can feed it directly,
    // without a second subscription, thread or transmit scheduler.
    class A7LiteState {
      public:
        using Angles = std::array<double, 7>;
        using Limits = std::array<std::pair<double, double>, 7>;
        using Frames = std::array<can::Message, 7>;
        // Per-joint velocity, kp, kd, feedforward torque. An empty entry
        // denotes a register (PP/CSP) target rather than MIT impedance.
        using MitTargets = std::array<std::optional<std::array<double, 4>>, 7>;

        explicit A7LiteState(Side side, uint8_t id_offset = 0);

        // Wire encoder only. The motion controller checks drive mode, enable
        // state, feedback age and admission before submitting a position batch.
        [[nodiscard]] Frames encode_positions(const Angles &angles, const Limits &limits) const;
        [[nodiscard]] Frames encode_targets(const Angles &angles, const Limits &limits,
                                            const MitTargets &mit) const;
        [[nodiscard]] Frames report_off_queries() const;

        // Standalone decode infers J1..J7 from the standard IDs. With an
        // offset route supply the zero-based joint index explicitly.
        static std::optional<A7LiteFeedback> decode(const can::Message &frame, double received_at_s);
        static std::optional<A7LiteFeedback> decode_axis(const can::Message &frame,
                                                        double received_at_s, size_t axis);
        std::optional<A7LiteFeedback> consume(const can::Message &frame, double received_at_s);
        [[nodiscard]] std::optional<A7LiteFeedback> latest(uint8_t motor_id) const;
        [[nodiscard]] std::optional<A7LiteSnapshot> snapshot(uint64_t after = 0) const;
        // Seed a lazy consumer with the latest measurements, starting at sequence 1.
        void restart_snapshots();

      private:
        void publish_if_complete();
        uint8_t first_id_;
        mutable std::mutex mutex_;
        std::array<A7LiteFeedback, 7> latest_{};
        A7LiteSnapshot complete_{};
        uint8_t pending_ = 0;
    };

    // Owns only the arm's route on a shared device session. The caller keeps
    // responsibility for closing the session and draining query receipts.
    class A7Lite {
      public:
        explicit A7Lite(std::shared_ptr<transport::DeviceSession> session, Side side);
        ~A7Lite();
        [[nodiscard]] transport::SendReceipt query(transport::Deadline deadline);
        [[nodiscard]] std::optional<A7LiteFeedback> receive_until(transport::Deadline deadline);
        [[nodiscard]] const A7LiteState &state() const noexcept { return state_; }

      private:
        void check_route() const;
        std::shared_ptr<transport::DeviceSession> session_;
        std::shared_ptr<transport::RouteInbox> inbox_;
        uint64_t generation_;
        A7LiteState state_;
    };
} // namespace linkerbot::arm
