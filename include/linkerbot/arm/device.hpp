#pragma once

#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/motor_protocol.hpp>

#include <atomic>
#include <functional>
#include <map>
#include <string_view>
#include <vector>

namespace linkerbot::arm {
    enum class ArmModel { A7, A7Lite, P7, H75 };
    enum class ControlMode { PP, MIT, CSP };
    enum class P7Flash { PTM, CurrentLoop };
    class ArmCycle;

    ArmModel model_from_name(std::string_view name);
    [[nodiscard]] std::vector<std::string_view> arm_models();
    protocol::Drive wrist_drive(ArmModel model);
    protocol::Drive drive_from_name(std::string_view name);
    std::string_view drive_name(protocol::Drive drive);
    std::optional<uint8_t> mode_value(protocol::Drive type, ControlMode mode);
    struct Identification {
        std::optional<std::string> model;
        std::vector<uint8_t> ids;
        std::string problem;
    };
    // Probe through the caller's existing read-only connection.
    std::optional<Identification> identify(
        Side side, const std::function<bool(std::string_view, uint8_t)> &check);

    struct JointFeedback {
        uint8_t motor_id = 0;
        std::optional<double> angle, velocity, torque, current, temperature;
        std::optional<bool> enabled;
        std::optional<uint8_t> fault;
        std::optional<uint32_t> mode;
        // Separate timestamps keep a status or temperature read from making
        // an old motion field look current. Order: angle, velocity, effort.
        std::array<std::optional<double>, 3> motion_at_s{};
        std::optional<double> status_at_s, mode_at_s;
        uint64_t disabled_revision = 0; // Invalidates earlier H75 brake-release sends.
        double received_at_s = 0; // Last accepted packet of any kind.
    };

    struct ArmSnapshot {
        uint64_t sequence = 0;
        double captured_at_s = 0; // Oldest of the 21 included motion fields.
        std::array<JointFeedback, 7> joints{};
    };

    // A single cache can be fed directly by an existing dispatcher. No transport
    // ownership, callbacks or worker thread. Axis indexes are zero based.
    class ArmState {
      public:
        using Angles = A7LiteState::Angles;
        using Limits = A7LiteState::Limits;
        using Frames = A7LiteState::Frames;
        using BrakeRevisions = std::array<std::optional<uint64_t>, 2>;

        ArmState(ArmModel model, Side side);
        void set_scale(size_t axis, const protocol::H75Scale &scale);
        void set_ranges(size_t axis, std::optional<protocol::Ranges> ranges);
        void set_wrist(size_t axis, double kp, double kd, double torque);
        [[nodiscard]] Frames encode_positions(const Angles &angles, const Limits &limits,
                                              const A7LiteState::MitTargets &mit = {}) const;
        [[nodiscard]] std::vector<can::Message> queries() const;
        [[nodiscard]] std::vector<can::Message> status_queries() const;
        [[nodiscard]] std::vector<transport::RouteRule> routes() const;
        [[nodiscard]] double socketcan_period_s() const;
        [[nodiscard]] can::Message enable_request(size_t axis, bool enabled) const;
        [[nodiscard]] uint8_t motor_id(size_t axis) const;
        [[nodiscard]] protocol::Drive drive(size_t axis) const;
        [[nodiscard]] ArmModel model() const noexcept { return model_; }
        std::optional<JointFeedback> consume(const can::Message &frame, double received_at_s);
        [[nodiscard]] JointFeedback latest(size_t axis) const;
        [[nodiscard]] std::optional<ArmSnapshot> snapshot(uint64_t after = 0) const;
        void restart_snapshots();
        void require_ready(double now_s, double max_age_s, bool require_enabled, double after_s = 0,
                           const A7LiteState::MitTargets &mit = {},
                           const BrakeRevisions *brakes = nullptr) const;

      private:
        friend class ArmDevice;
        [[nodiscard]] can::Message status_request(size_t axis) const;
        struct Wrist {
            double kp = 15, kd = 4, torque = 0;
        };
        void publish_if_complete();
        const ArmModel model_;
        const uint8_t first_id_;
        std::optional<A7LiteState> lite_;
        std::array<std::optional<protocol::Ranges>, 7> ranges_;
        std::array<std::optional<protocol::H75Scale>, 7> scales_;
        std::array<Wrist, 2> wrists_;
        mutable std::mutex mutex_;
        std::array<JointFeedback, 7> joints_{};
        ArmSnapshot complete_{};
    };

    // One logical endpoint of an existing shared transport. The application
    // drains receive_until() while polling, and closes the session after use.
    class ArmDevice {
      public:
        ArmDevice(std::shared_ptr<transport::DeviceSession> session, ArmModel model, Side side);
        ~ArmDevice();
        const ArmState &state() const noexcept { return state_; }
        void set_scale(size_t axis, const protocol::H75Scale &scale);
        void set_ranges(size_t axis, std::optional<protocol::Ranges> ranges);
        void set_wrist(size_t axis, double kp, double kd, double torque);

        [[nodiscard]] transport::SendReceipt query(transport::Deadline deadline);
        [[nodiscard]] transport::SendReceipt query_status(transport::Deadline deadline);
        [[nodiscard]] std::optional<JointFeedback> receive_until(transport::Deadline deadline);
        void start_polling(double period_s);
        void stop_polling();
        [[nodiscard]] std::map<int, std::map<std::string, uint64_t>> poll_stats() const;
        // Exclusive maintenance operations: stop periodic polling and drain
        // pending receipts first. No operation is called implicitly on open.
        void configure_p7_flash(size_t axis, P7Flash group, transport::Deadline deadline);
        void configure_modes(const std::array<ControlMode, 7> &modes, transport::Deadline deadline);
        void enable_checked(transport::Deadline deadline);
        void release_h75_brakes(transport::Deadline deadline);
        void disable_checked(transport::Deadline deadline);
        // Request only: a send receipt is not proof of physical drive state.
        // Confirm every transition via fresh query_status() replies.
        [[nodiscard]] transport::SendReceipt request_enable(bool enabled, transport::Deadline deadline);
        [[nodiscard]] transport::SendReceipt set_positions(
            const ArmState::Angles &angles, const ArmState::Limits &limits,
            transport::Deadline deadline, double max_age_s = 0.5,
            const A7LiteState::MitTargets &mit = {});

      private:
        class Transition;
        using Guard = std::function<bool()>;
        std::unique_lock<std::timed_mutex> admit(transport::Deadline deadline);
        uint64_t begin_stop();
        uint64_t ready_epoch() const;
        Guard guard(Guard interlock = {}) const;
        void check_route() const;
        transport::SendReceipt submit(std::vector<can::Message> frames, transport::Deadline deadline,
                                      bool disable = false, Guard cancelled = {});
        std::shared_ptr<transport::DeviceSession> session_;
        std::shared_ptr<transport::RouteInbox> inbox_;
        uint64_t generation_;
        ArmState state_;
        std::unique_ptr<ArmCycle> cycle_;
        transport::CancellationSource lifetime_;
        std::timed_mutex admission_;
        std::mutex receiver_;
        // The writer can outlive this object. Its claim checks read only the
        // shared epoch, never an ArmDevice or a language-runtime object.
        const std::shared_ptr<std::atomic<uint64_t>> stop_epoch_ =
            std::make_shared<std::atomic<uint64_t>>(0);
        std::atomic<uint64_t> resolved_stop_{0}; // Also checked before waiting for admission.
        std::optional<transport::SendReceipt> transition_;
        ArmState::BrakeRevisions brake_revisions_{};
        std::array<Guard, 2> brake_guards_{};
        bool stopped_ = false, polling_ = false, rollback_pending_ = false;
    };
} // namespace linkerbot::arm
