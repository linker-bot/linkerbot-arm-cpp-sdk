#pragma once

#include <linkerbot/arm/motor_protocol.hpp>

#include <functional>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace linkerbot::transport { class ChangeSignal; }
namespace linkerbot::arm { struct ArmLayout; }

namespace linkerbot::arm::lifecycle {
    // A single synchronous sequence shared by ArmDevice and existing route
    // owners. I/O is supplied by the owner; callbacks are never retained.
    using Axes = std::vector<size_t>;
    using States = std::vector<std::optional<bool>>;
    using Modes = std::vector<uint8_t>;
    using Action = std::function<void(size_t)>;
    using Check = std::function<bool(size_t)>;
    using ModeRead = std::function<std::optional<uint32_t>(size_t)>;
    using Delay = std::function<void(double)>;

    struct StateError : std::runtime_error {
        using std::runtime_error::runtime_error;
    };

    // Return only silent axes with their attempt counts. An I/O error must
    // propagate; it is not evidence that a probe should be retried.
    inline constexpr double startup_timeout_s = 2.5;
    using Probe = std::function<bool(size_t, unsigned, double)>;
    std::vector<std::pair<size_t, unsigned>> probe_motors(
        size_t count, double deadline_s, const std::function<double()> &now, const Probe &probe);
    bool wait_status(const transport::ChangeSignal &signal, double timeout_s, bool interruptible,
                     const std::function<bool()> &ready);
    using ReadScalar = std::function<double(uint16_t)>;
    // Drive-specific reads share the existing single-motor register relays.
    // Only fields actually reported by that drive are present.
    std::map<std::string, double> read_parameters(
        protocol::Drive drive, const ReadScalar &read, const std::function<bool()> &enabled = {});
    std::optional<protocol::Ranges> read_ranges(const ReadScalar &read);
    // These writes are never part of discovery. A failed zero command must
    // prevent the subsequent persistent write.
    void maintain(protocol::Drive drive, uint8_t id, protocol::Maintenance operation,
                  const std::function<void(const can::Message &)> &send, const Delay &settle);
    void prepare_v1_poll(uint8_t id, const std::function<uint8_t(uint8_t)> &read,
                         const std::function<void()> &set_pp);
    // Explicit SDK startup after discovery. P7 preflights all wrists before
    // any optional current-loop patch; no device constructor invokes this.
    std::optional<size_t> initialize(const ArmLayout &layout, const Action &read, const Check &ready,
                                     const std::function<void()> &ptm, const std::function<void()> &patch,
                                     const Action &probe_wrist);

    // Read all affected words first. On a mismatch, enter rest, write one
    // coherent parameter group, save once and check every word after reboot.
    struct Mismatch {
        uint8_t index;
        protocol::Word actual, expected;
    };
    std::optional<Mismatch> configure_flash(
        bool current_loop, const std::function<protocol::Word(uint8_t)> &read,
        const std::function<void()> &rest,
        const std::function<void(uint8_t, const protocol::Word &)> &write,
        const std::function<void()> &save);

    // Explicit mode changes: A7 Lite touches only changed axes. H75 requires
    // all drives disabled even if the requested mode already matches.
    void configure_modes(bool lite, const Modes &requested, const ModeRead &read,
                         const std::function<bool()> &all_disabled, const Action &write);

    // An already-powered arm is read-only during mode reconciliation. Return
    // the axes with known modes, or nullopt if an enable sequence is needed.
    std::optional<Axes> inspect_active(bool lite, uint8_t first_id, const States &enabled,
                                       const std::vector<uint8_t> &faults, const ModeRead &read);

    // Validate the mode of every active/unknown axis before any actuator write.
    // Missing readback is not confirmation, nor is it permission to rewrite.
    Axes prepare_enable(bool lite, uint8_t first_id, const States &enabled, const Modes &requested,
                        const ModeRead &read, const Action &reset, const Check &write);
    Axes enable(const Axes &ready, const States &enabled, const Action &request,
                const Check &confirm, const Delay &group_delay = {});
    // SDK enable tolerates missing status replies, but not drive faults.
    using EnableSample = std::tuple<std::optional<bool>, uint8_t, std::string>;
    std::pair<std::optional<bool>, std::string> confirm_enable(
        uint8_t id, const std::function<EnableSample(double)> &read);
    std::optional<std::string> motion_block(bool fault, std::optional<bool> enabled,
                                           bool pending, std::optional<bool> feedback,
                                           std::optional<std::string> mode, bool position);

    bool release_brakes(const Axes &confirmed, const States &entry, const Check &released,
                        const std::function<bool()> &moving, const Check &hold_and_confirm,
                        const Check &release, const Delay &settle,
                        const std::function<void(const Axes &)> &rollback = {},
                        std::optional<size_t> brake_count = {});
    // Lock brakes before any stop, return only axes whose stop was sent.
    // A failed axis must not postpone or suppress stops on other axes.
    Axes disable(const Axes &axes, const Check &lock, const Check &stop,
                 std::optional<size_t> brake_count = {});
    void disable_h75(const Axes &axes, const Check &lock, const Action &disable);
    // Route owners that expose individual replies use one deadline per
    // readback round. A7 Lite can retry a stale Type2 once, without rewriting.
    void confirm_stops(const Axes &axes, bool lite, const Check &request,
                       const std::function<bool(size_t, double, bool)> &confirm);
} // namespace linkerbot::arm::lifecycle
