#pragma once

#include <linkerbot/arm/motor_protocol.hpp>

#include <functional>
#include <stdexcept>
#include <tuple>
#include <vector>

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
                        const std::function<void(const Axes &)> &rollback = {});
    // Lock brakes before any stop, return only axes whose stop was sent.
    // A failed axis must not postpone or suppress stops on other axes.
    Axes disable(const Axes &axes, const Check &lock, const Check &stop);
    void disable_h75(const Axes &axes, const Check &lock, const Action &disable);
    // Route owners that expose individual replies use one deadline per
    // readback round. A7 Lite can retry a stale Type2 once, without rewriting.
    void confirm_stops(const Axes &axes, bool lite, const Check &request,
                       const std::function<bool(size_t, double, bool)> &confirm);
} // namespace linkerbot::arm::lifecycle
