#pragma once

#define LINKERBOT_ARM_HAS_H75_PRO_PROFILE 1
#define LINKERBOT_ARM_HAS_H75_PRO_ZERO 1

#include <linkerbot/arm/a7_lite.hpp>
#include <linkerbot/arm/motor_protocol.hpp>
#include <linkerbot/arm/kinematics.hpp>
#include <linkerbot/can/errors.hpp>

#include <atomic>
#include <exception>
#include <functional>
#include <map>
#include <string_view>
#include <thread>
#include <vector>

namespace linkerbot::arm {
    enum class ArmModel { A7, A7Lite, P7, H75, H75Pro };
    enum class ControlMode { PP, MIT, CSP, Current };
    enum class H75Profile { Velocity, Acceleration, Deceleration };
    enum class P7Flash { PTM, CurrentLoop };
    class ArmCycle;

    // Preserve existing FaultedError handlers while distinguishing a requested
    // cancellation from a drive alarm or an unconfirmed brake operation.
    struct MotionStopped : can::FaultedError {
        using can::FaultedError::FaultedError;
    };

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

    struct H75ProFeedback {
        std::optional<double> motor_turns, velocity_fraction;
        // The measured Pro defaults to 45 A until a per-axis range is read.
        double current_full_scale_a = 45.;
        double temperature_at_s = 0.;
        std::optional<double> bus_voltage_v, driver_temperature_c;
        // Keep the original body; a five-byte reply has no verified mask layout.
        std::array<uint8_t, 4> alarm{};
        uint8_t alarm_bytes = 0;
        double alarm_at_s = 0;
        [[nodiscard]] bool has_alarm() const noexcept { return alarm != std::array<uint8_t, 4>{}; }
        std::optional<uint8_t> target_reply; // 0x0A status byte; diagnostic only.
    };

    struct H75ProCalibration {
        std::array<double, 7> motor_turns_per_joint_turn;
        std::array<double, 7> motor_zero_turns;
    };

    struct H75ProLinearSummary {
        size_t waypoints;
        planning::Profiles measured;
        double scale, duration, velocity, angular_velocity;
    };

    struct JointFeedback {
        uint8_t motor_id = 0;
        std::optional<double> angle, velocity, torque, current, temperature;
        std::optional<bool> enabled;
        std::optional<uint8_t> fault;
        std::optional<uint32_t> mode;
        // Separate timestamps keep a status or temperature read from making
        // an old motion field look current. Order: position, velocity, effort.
        std::array<std::optional<double>, 3> motion_at_s{};
        std::optional<double> status_at_s, mode_at_s;
        uint64_t disabled_revision = 0; // Invalidates earlier H75 brake-release sends.
        double received_at_s = 0; // Last accepted packet of any kind.
        // The motor-side Pro position and normalized speed are not joint angles.
        std::optional<H75ProFeedback> h75_pro;
        // Earliest expiry across the three independent Pro position permits.
        [[nodiscard]] transport::Deadline pro_target_valid_until() const;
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
        void require_control() const;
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
        // Pro snapshots can also be published by synchronous reads and
        // checked transitions, independently of the polling reader.
        std::shared_ptr<transport::ChangeSignal> pro_changed_;
    };

    // One logical endpoint of an existing shared transport. Pro polling drains
    // its own route. Other models let the caller use receive_until() while
    // polling. The application closes the session after use.
    class ArmDevice {
      public:
        ArmDevice(std::shared_ptr<transport::DeviceSession> session, ArmModel model, Side side);
        ~ArmDevice();
        const ArmState &state() const noexcept { return state_; }
        // An existing event loop may drain the primary inbox instead of using
        // receive_until(). Do not drain it externally during Pro polling.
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
        [[nodiscard]] std::array<JointFeedback, 7> read_diagnostics(transport::Deadline deadline);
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
        void start_h75_pro_polling(double joint_hz, double current_hz, double temperature_hz);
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
        // Both cache calls are read-only: no requests and no sample until
        // all seven axes are fresh. Timeouts and disconnects return nullopt.
        [[nodiscard]] std::optional<ArmSnapshot> h75_pro_snapshot(uint64_t after = 0) const;
        [[nodiscard]] std::optional<ArmSnapshot> wait_h75_pro_snapshot(
            uint64_t after, transport::Deadline deadline) const;
        void disconnect_h75_pro_snapshots() noexcept;
        // H75 Pro uses all seven brakes and defaults to CSP. Gear ratios
        // default to +100 with no extra motor zero on either side.
        [[nodiscard]] H75ProCalibration h75_pro_calibration() const;
        [[nodiscard]] std::pair<std::array<JointFeedback, 7>, bool>
            h75_pro_enable_state(bool refresh, transport::Deadline deadline);
        void set_h75_pro_calibration(const H75ProCalibration &calibration, transport::Deadline deadline);
        void set_h75_pro_calibration(std::optional<ArmState::Angles> ratios,
                                     std::optional<ArmState::Angles> zeros, transport::Deadline deadline);
        [[nodiscard]] ArmState::Angles read_h75_pro_positions(transport::Deadline deadline, bool joint_angles);
        [[nodiscard]] ArmState::Angles read_h75_pro_currents(transport::Deadline deadline);
        [[nodiscard]] ArmState::Angles read_h75_pro_velocities(transport::Deadline deadline);
        [[nodiscard]] ArmState::Angles read_h75_pro_temperatures(transport::Deadline deadline);
        // Drain already received feedback if the route is idle. Never send or
        // wait behind an active exchange; these echoes are diagnostic only.
        [[nodiscard]] std::array<std::optional<uint8_t>, 7> h75_pro_target_replies() const;
        // Reserve more than 150 ms for a brake lock. A stop retries an
        // uncertain write, but a rejected budget leaves the prior state intact.
        void lock_h75_pro_brakes(transport::Deadline deadline);
        void stop_h75_pro_motion(transport::Deadline deadline);
        void emergency_stop_h75_pro(transport::Deadline deadline);
        void resume_h75_pro(transport::Deadline deadline);
        [[nodiscard]] bool h75_pro_software_stopped() const noexcept { return pro_halted_.load(); }
        [[nodiscard]] bool h75_pro_stop_pending() const noexcept {
            return resolved_stop_.load() != stop_epoch_->load();
        }
        void shutdown_h75_pro(transport::Deadline deadline);
        [[nodiscard]] bool h75_pro_moving() const noexcept { return pro_moving_.load(); }
        // Capture before queuing work. A stop invalidates even commands which
        // have not reached the device thread yet.
        [[nodiscard]] uint64_t h75_pro_motion_epoch() const;
        void configure_pro_mode(ControlMode mode, transport::Deadline deadline,
                                std::optional<uint64_t> expected_epoch = {});
        void enable_pro(transport::Deadline deadline, std::optional<uint64_t> expected_epoch = {});
        void enable_pro_mode(ControlMode mode, transport::Deadline deadline,
                             std::optional<uint64_t> expected_epoch = {});
        // PP drive settings, J1..J7 in rad/s or rad/s². The receipt confirms
        // physical transmission, not application by the drive.
        void write_pro_profile(H75Profile profile, const ArmState::Angles &values,
                               transport::Deadline deadline, std::optional<uint64_t> expected_epoch = {});
        void reset_pro_error(transport::Deadline deadline, std::optional<uint64_t> expected_epoch = {});
        // Explicit drive write after locking brakes and disabling all axes.
        // Live position readback cannot establish persistence after power loss.
        void calibrate_pro_zero(transport::Deadline deadline, std::optional<uint64_t> expected_epoch = {});
        void release_pro(transport::Deadline deadline, std::optional<uint64_t> expected_epoch = {});
        // Keys are joint numbers J1..J7. Only full batches replace pending
        // full batches; partial updates preserve the order of the FIFO.
        // Refresh missing/expired enable, mode and alarm data for addressed
        // drives only. No target can start after that evidence expires (500 ms).
        transport::SendReceipt set_h75_pro_targets(const std::map<size_t, double> &angles,
            const ArmState::Limits &limits, bool latest, transport::Deadline deadline,
            std::optional<uint64_t> expected_epoch = {});
        // Maximum age from the target call, including admission and reads.
        // nullopt removes this extra budget, not the drive-status requirement.
        void set_h75_pro_target_age(std::optional<int64_t> microseconds);
        struct TargetHealth {
            size_t accepted = 0, dispatched = 0, superseded = 0, failed = 0, expired = 0;
            std::optional<transport::SendReceipt> last;
        };
        [[nodiscard]] TargetHealth h75_pro_target_health();
        // Profiles contain joint speed, acceleration and braking. Each row
        // accepts one common value, seven axis values, or no override.
        // Velocity must meet the motor and URDF limits (J3/J4: 1.83 rad/s,
        // remaining axes: 3.14 rad/s) on both sides and for either gear sign.
        void move_h75_pro_j(const ArmState::Angles &goal, const ArmState::Limits &limits,
                            transport::Deadline deadline, planning::Profiles profiles = {},
                            std::optional<uint64_t> expected_epoch = {});
#ifdef LINKERBOT_ARM_HAS_KINEMATICS
        std::optional<H75ProLinearSummary> move_h75_pro_l(
            const planning::Pose &goal, const planning::Kinematics &chain,
            const ArmState::Limits &limits, transport::Deadline deadline,
            planning::LineRates rates = planning::move_l_defaults, planning::Profiles profiles = {},
            std::optional<planning::Pose> current_pose = {},
            std::optional<ArmState::Angles> current_angles = {},
            std::optional<uint64_t> expected_epoch = {});
#endif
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
        size_t check_route() const;
        void require_h75_pro() const;
        void require_pro_connected() const;
        void require_pro_motion() const;
        ArmState::Angles read_pro_field(uint8_t op, transport::Deadline deadline);
        uint64_t send_read(std::vector<can::Message> frames, transport::Deadline deadline, uint64_t epoch);
        void apply_pro_calibration(const H75ProCalibration &calibration);
        // Requires admission_. A zero budget drains only the current backlog.
        bool drain_pro_feedback(size_t budget = 0);
        bool drain_pro_feedback_locked(size_t budget = 0) const;
        void update_pro_reader();
        void stop_pro_reader();
        void run_pro_reader();
        std::unique_lock<std::mutex> lock_reader();
        std::optional<JointFeedback> receive_feedback(transport::Deadline deadline,
            uint64_t epoch, uint8_t *opcode = nullptr, std::optional<uint64_t> after_claim = {});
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
        enum class ProBrake { Unknown, Locked, Released };
        void disable_pro(Transition &io);
        void send_pro_brake(Transition &io, bool release, Guard interlock = {});
        bool pro_brakes_released() const;
        uint64_t begin_pro_stop(bool latch = false);
        void stop_pro_motion(transport::Deadline deadline, bool latch);
        struct ProPath {
            size_t count = 0;
            std::function<planning::Joints(size_t)> point;
            bool straight_joints = false;
        };
        void move_pro(transport::Deadline deadline, const ArmState::Limits &limits,
                      planning::Profiles &profiles, std::optional<uint64_t> expected_epoch,
                      const std::optional<ArmState::Angles> &current_angles,
                      const std::function<ProPath(
                          const planning::Joints &, const std::function<bool()> &)> &plan);
        transport::SendReceipt submit(std::vector<can::Message> frames, transport::Deadline deadline,
                                      bool disable = false, Guard cancelled = {});
        transport::RoutedMessage exchange_observed(const can::Message &request, const transport::RouteRule &route,
            transport::Deadline deadline, transport::Clock::duration reply_window,
            const std::function<bool(const can::Message &)> &matches, Guard interrupted = {});
        std::shared_ptr<transport::DeviceSession> session_;
        std::shared_ptr<transport::RouteInbox> inbox_;
        uint64_t generation_;
        mutable ArmState state_; // A const diagnostic read may refresh the feedback cache.
        std::unique_ptr<ArmCycle> cycle_;
        transport::CancellationSource lifetime_;
        transport::CancellationSource lifecycle_writes_;
        mutable std::timed_mutex admission_;
        mutable std::mutex receiver_;
        void record_pro_target(const transport::SendReceipt &receipt);
        void wait_pro_targets(transport::Deadline deadline);
        void collect_pro_results();
        std::mutex pro_targets_mutex_;
        // Read before acquiring admission so waiting for another call counts.
        std::atomic<int64_t> pro_target_age_us_{0};
        TargetHealth pro_target_health_;
        std::vector<transport::SendReceipt> pro_pending_;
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
        bool poll_current_ = false, poll_temperature_ = false;
        bool stopped_ = false, rollback_pending_ = false;
        // Serialize stream publication against stop, without holding this
        // mutex across any receive, planning, or transport wait.
        std::mutex pro_publish_;
        std::atomic<bool> pro_moving_{false};
        std::optional<H75ProCalibration> pro_calibration_;
        std::thread pro_reader_;
        std::atomic<bool> pro_reader_stop_{false}, pro_disconnected_{false};
        std::atomic<bool> pro_halted_{false};
        std::exception_ptr pro_reader_failure_;
        ProBrake pro_brakes_ = ProBrake::Unknown;
        std::optional<std::array<uint64_t, 7>> pro_brake_revisions_;
        bool pro_needs_stop_ = false;
    };
} // namespace linkerbot::arm
