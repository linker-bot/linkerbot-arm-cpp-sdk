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

    // Wire, discovery and resource names are deliberately independent. A null
    // discovery name marks variants whose probe is indistinguishable.
    struct ArmLayout {
        ArmModel model;
        const char *key, *discovery;
        protocol::Drive proximal, wrist;
        double socketcan_period_s;
        const char *class_name;
        uint8_t brake_count;
        const char *urdf;
        uint8_t id_offset = 0;
        [[nodiscard]] protocol::Drive drive(size_t i) const { return i < 5 ? proximal : wrist; }
        [[nodiscard]] std::vector<size_t> watchdog_axes() const {
            std::vector<size_t> axes;
            for (size_t i = 0; i < 7; ++i)
                if (drive(i) == protocol::Drive::P7V2) axes.push_back(i);
            return axes;
        }
    };
    [[nodiscard]] const ArmLayout &layout(ArmModel model);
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
    // Both calls borrow the existing bus and take a timeout in seconds. No
    // channel ownership or control commands are involved in identification.
    using ProbeWrite = std::function<void(const can::Message &, double)>;
    using ProbeRead = std::function<std::optional<can::Message>(double)>;
    std::optional<Identification> identify_bus(
        Side side, double response_s, double deadline_s,
        const ProbeWrite &send, const ProbeRead &receive, const std::function<double()> &now);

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

    struct LiteStartup {
        std::vector<std::pair<size_t, unsigned>> missing;
        std::array<std::map<std::string, double>, 7> parameters;
        double discovery_elapsed_s = 0;
    };

    struct ScalarStartup : LiteStartup {
        std::array<JointFeedback, 7> feedback;
        std::array<std::optional<protocol::Ranges>, 7> ranges;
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
        std::optional<JointFeedback> consume_with_lite_offset(
            const can::Message &frame, double received_at_s, double lite_clock_offset);
        [[nodiscard]] can::Message status_request(size_t axis) const;
        struct Wrist {
            double kp = protocol::p7::default_kp, kd = protocol::p7::default_kd,
                   torque = protocol::p7::default_torque;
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
        // An existing event loop may drain the primary inbox instead of using
        // receive_until(). These views never create another route or worker.
        [[nodiscard]] std::shared_ptr<transport::RouteInbox> inbox() const { return inbox_; }
        [[nodiscard]] ArmCycle &cycle() noexcept { return *cycle_; }
        [[nodiscard]] ArmState &feedback_state() noexcept { return state_; }
        [[nodiscard]] A7LiteState *lite_state() noexcept {
            return state_.lite_ ? &*state_.lite_ : nullptr;
        }
        void set_scale(size_t axis, const protocol::H75Scale &scale);
        void set_ranges(size_t axis, std::optional<protocol::Ranges> ranges);
        void set_wrist(size_t axis, double kp, double kd, double torque);

        [[nodiscard]] transport::SendReceipt query(transport::Deadline deadline);
        [[nodiscard]] transport::SendReceipt query_status(transport::Deadline deadline);
        [[nodiscard]] std::optional<JointFeedback> receive_until(transport::Deadline deadline);
        // Only data observed during this bounded read. Never race the external
        // event loop: callers must choose one reader for this endpoint.
        [[nodiscard]] ArmSnapshot read_feedback(transport::Deadline deadline);
        // Read only. Call before starting an external reader of this inbox.
        [[nodiscard]] LiteStartup read_lite_startup(
            transport::Deadline deadline, double lite_clock_offset = 0);
        // Read-only V1 or IQ24 startup while this device is the sole reader.
        // The optional P7 callback explicitly requests wrist preparation;
        // it runs after read-only probes and before any Rest/FA requests.
        [[nodiscard]] ScalarStartup read_scalar_startup(
            transport::Deadline deadline, double clock_offset = 0,
            const std::function<void()> &prepare_p7_wrists = {});
        // Observe a register reply alongside the existing primary reader.
        // An external caller serializes reads of the same axis and register.
        [[nodiscard]] protocol::Word read_lite_register(
            size_t axis, uint16_t index, transport::Deadline deadline,
            std::optional<uint64_t> enable_revision = {});
        void configure_lite_modes(const std::array<ControlMode, 7> &modes,
            bool moving, const std::function<void(size_t, std::optional<uint8_t>)> &mode_observed,
            transport::Deadline deadline);
        // Send one stop request without status queries or a feedback prerequisite.
        void write_lite_stop(size_t axis, transport::Deadline deadline);
        // Empty on success; on enable interruption, report if the backend
        // had already claimed the write and delivery may be uncertain.
        [[nodiscard]] std::optional<bool> write_lite_enable(size_t axis, bool enabled,
            transport::Deadline deadline, std::optional<uint64_t> enable_revision = {});
        [[nodiscard]] std::optional<bool> write_drive_enable(size_t axis, bool enabled,
            transport::Deadline deadline, std::optional<uint64_t> enable_revision = {});
        void write_scalar_mode(size_t axis, uint8_t mode, transport::Deadline deadline,
            std::optional<uint64_t> enable_revision = {});
        void write_lite_register(size_t axis, uint16_t index, const protocol::Word &value,
            transport::Deadline deadline, std::optional<uint64_t> enable_revision = {});
        void write_lite_reporting(size_t axis, bool enabled, transport::Deadline deadline,
            std::optional<uint64_t> enable_revision = {});
        void write_h75_hold(size_t axis, const protocol::Word &value, transport::Deadline deadline,
            std::optional<uint64_t> enable_revision = {});
        // A caller closing its endpoint may still be draining in-flight I/O.
        // Wake its checked write waiters before that drain, without retrying.
        void cancel_lifecycle_writes();
        [[nodiscard]] protocol::Word read_p7_flash(
            size_t axis, uint8_t index, transport::Deadline deadline,
            std::optional<uint64_t> enable_revision = {});
        // Explicit checked write. Use configure_p7_flash for the full native
        // transaction, or this frame when adapting an existing lifecycle.
        void write_p7_flash(size_t axis, uint8_t index, const protocol::Word &value,
                            transport::Deadline deadline, std::optional<uint64_t> enable_revision = {});
        // A7 version and H75 serial replies have different payload lengths.
        [[nodiscard]] can::Message read_scalar_diagnostic(
            size_t axis, uint8_t opcode, transport::Deadline deadline);
        [[nodiscard]] transport::RoutedMessage read_scalar_state(size_t axis, uint8_t opcode,
            transport::Deadline deadline, std::optional<uint64_t> enable_revision = {});
        [[nodiscard]] uint64_t enable_io_revision() const noexcept { return enable_io_epoch_->load(); }
        void interrupt_enable_io();
        class StatusProbe {
          public:
            StatusProbe() = default;
            StatusProbe(const StatusProbe &) = delete;
            StatusProbe &operator=(const StatusProbe &) = delete;
            ~StatusProbe();
          private:
            friend class ArmDevice;
            const ArmDevice *owner_ = nullptr;
            std::shared_ptr<transport::RouteInbox> inbox_;
            std::shared_ptr<transport::DeviceSession> session_;
            std::optional<transport::SendReceipt> ticket_;
            uint64_t claim_ = 0;
            uint8_t opcode_ = 0;
            bool p7_ = false;
            std::optional<uint64_t> revision_;
        };
        using LiteStatusProbe = StatusProbe;
        // Split the send from reply collection for an all-axis readback round.
        [[nodiscard]] std::shared_ptr<StatusProbe> begin_scalar_state(size_t axis, uint8_t opcode,
            transport::Deadline send_deadline, std::optional<uint64_t> enable_revision = {});
        [[nodiscard]] transport::RoutedMessage finish_scalar_state(const StatusProbe &probe,
            transport::Deadline reply_deadline);
        [[nodiscard]] std::shared_ptr<LiteStatusProbe> begin_lite_status(size_t axis,
            transport::Deadline send_deadline, std::optional<uint64_t> enable_revision = {});
        [[nodiscard]] transport::RoutedMessage finish_lite_status(const LiteStatusProbe &probe,
            transport::Deadline reply_deadline);
        [[nodiscard]] std::shared_ptr<StatusProbe> begin_p7_status(size_t axis, bool rest,
            transport::Deadline send_deadline, std::optional<uint64_t> enable_revision = {});
        [[nodiscard]] transport::RoutedMessage finish_p7_status(const StatusProbe &probe,
            transport::Deadline reply_deadline);
        void write_h75_brake(size_t axis, bool release, transport::Deadline deadline,
                             std::optional<uint64_t> enable_revision = {});
        // Caller applies its existing maintenance admission and cache policy.
        void write_maintenance(size_t axis, protocol::Maintenance operation,
                               transport::Clock::duration send_window,
                               std::optional<uint64_t> enable_revision = {});
        // Use the existing receive loop to fill the Lite cache; this probe
        // submits only report-OFF and never claims or drains the primary inbox.
        void configure_lite_report_off(transport::Deadline deadline);
        // Rate-based read polling. V1 uses separate read-only registers;
        // combined 0x08 polling requires the explicit mode/range preflight.
        void start_feedback_polling(double joint_hz, double current_hz, double temperature_hz);
        void start_polling(double period_s);
        void stop_polling();
        [[nodiscard]] std::map<int, std::map<std::string, uint64_t>> poll_stats() const;
        // Exclusive maintenance operations: stop periodic polling and drain
        // pending receipts first. No operation is called implicitly on open.
        void configure_p7_flash(size_t axis, P7Flash group, transport::Deadline deadline);
        void maintain(size_t axis, protocol::Maintenance operation, transport::Deadline deadline);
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
        // Temporary PP settings for V1/Lite drives. V1 writes acceleration
        // and then braking on each axis; P7 wrist settings are cache-only.
        // Publish each completed velocity/acceleration before continuing so
        // that callers can project partial success and restore it on failure.
        void write_motion_profile(const ArmState::Angles &values, bool velocity,
            transport::Clock::duration send_window, const std::function<void(size_t)> &accepted = {});

      private:
        class Transition;
        using Guard = std::function<bool()>;
        std::unique_lock<std::timed_mutex> admit(transport::Deadline deadline);
        uint64_t begin_stop();
        uint64_t ready_epoch() const;
        Guard guard(Guard interlock = {}) const;
        void check_route() const;
        std::unique_lock<std::mutex> lock_reader();
        std::optional<JointFeedback> receive_feedback(transport::Deadline deadline,
            std::optional<uint64_t> after_claim = {});
        uint64_t wait_for_send(const transport::SendReceipt &ticket, transport::Deadline deadline);
        uint64_t wait_for_observed_send(const transport::SendReceipt &ticket,
            transport::Deadline deadline, const Guard &interrupted);
        [[nodiscard]] std::shared_ptr<StatusProbe> begin_feedback_status(
            const can::Message &request, const transport::RouteRule &route, bool p7,
            transport::Deadline deadline, std::optional<uint64_t> enable_revision);
        [[nodiscard]] transport::RoutedMessage finish_feedback_status(const StatusProbe &probe,
            bool p7, transport::Deadline deadline);
        void cancel_unclaimed(const transport::SendReceipt &ticket) noexcept;
        uint64_t send_lifecycle_frame(const can::Message &frame, transport::Deadline deadline,
                                      Guard interrupted = {}, bool *claimed = nullptr);
        Guard enable_io_guard(std::optional<uint64_t> revision) const;
        transport::RoutedMessage receive_observed(transport::RouteInbox &inbox, uint64_t claim,
            transport::Deadline deadline, const std::function<bool(const can::Message &)> &matches,
            const Guard &interrupted);
        protocol::Word read_observed_register(const can::Message &request,
            const transport::RouteRule &route, uint32_t index, transport::Deadline deadline,
            const std::function<std::optional<protocol::RegisterReply>(const can::Message &)> &decode,
            Guard interrupted = {});
        transport::SendReceipt submit(std::vector<can::Message> frames, transport::Deadline deadline,
                                      bool disable = false, Guard cancelled = {});
        transport::RoutedMessage exchange_observed(const can::Message &request, const transport::RouteRule &route,
            transport::Deadline deadline, transport::Clock::duration reply_window,
            const std::function<bool(const can::Message &)> &matches, Guard interrupted = {});
        std::shared_ptr<transport::DeviceSession> session_;
        std::shared_ptr<transport::RouteInbox> inbox_;
        uint64_t generation_;
        ArmState state_;
        std::unique_ptr<ArmCycle> cycle_;
        transport::CancellationSource lifetime_;
        transport::CancellationSource lifecycle_writes_;
        std::timed_mutex admission_;
        std::mutex receiver_;
        // The writer can outlive this object. Its claim checks read only the
        // shared epoch, never an ArmDevice or a language-runtime object.
        const std::shared_ptr<std::atomic<uint64_t>> stop_epoch_ =
            std::make_shared<std::atomic<uint64_t>>(0);
        const std::shared_ptr<std::atomic<uint64_t>> enable_io_epoch_ =
            std::make_shared<std::atomic<uint64_t>>(0);
        std::atomic<uint64_t> resolved_stop_{0}; // Also checked before waiting for admission.
        std::optional<transport::SendReceipt> transition_;
        ArmState::BrakeRevisions brake_revisions_{};
        std::array<Guard, 2> brake_guards_{};
        enum class Polling { off, auxiliary, motion };
        Polling polling_ = Polling::off;
        bool stopped_ = false, rollback_pending_ = false;
    };
} // namespace linkerbot::arm
