#include <linkerbot/arm/arm_cycle.hpp>
#include <linkerbot/arm/device.hpp>
#include <linkerbot/arm/trajectory.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/transport/axis_cycle.hpp>
#include <linkerbot/transport/runtime.hpp>

#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace linkerbot::arm::planning;

namespace {
    void check(bool ok, const char *msg) {
        if (!ok)
            throw std::runtime_error(msg);
    }

    void check_release_admission() {
        using namespace linkerbot;
        using namespace std::chrono_literals;
        transport::TransportRuntime runtime;
        transport::ChannelSpec channel;
        channel.key.backend = "fake";
        channel.key.endpoint = "release-admission";
        channel.configuration_fingerprint = "fake";
        auto session = runtime.open_device(channel, {"arm", {}}, [] {
            return std::make_unique<can::FakeTransport>();
        });
        auto device = std::make_shared<arm::ArmDevice>(session, arm::ArmModel::A7, arm::Side::kLeft);
        auto cycle = std::shared_ptr<transport::axis::AxisCycle>(device, &device->cycle());
        arm::ArmState::Limits limits;
        limits.fill({-1., 1.});
        const auto frame = device->state().encode_positions({}, limits)[0];
        std::promise<void> reached, proceed;
        auto reached_future = reached.get_future();
        auto gate = proceed.get_future();
        MotionClock clock;
        check(clock.reserve(), "could not reserve the stream");
        check(clock.submit_stream(cycle, 1, [&] {
            cycle->stream_source(1, 2, [&](size_t index) -> transport::axis::Waypoint {
                if (index) {
                    reached.set_value();
                    gate.wait(); // Hold the cycle lock until the release is pending.
                }
                return {{{61, frame}}, {0.}};
            }, .05, {});
        }), "initial stream was rejected");
        if (reached_future.wait_for(2s) != std::future_status::ready) {
            proceed.set_value();
            clock.release();
            throw std::runtime_error("cycle did not sample the second point");
        }
        auto release = std::async(std::launch::async, [&] { clock.release(); });
        // Probe without changing the tracked key on builds that still let
        // the admission callback enter while an earlier stream is retiring.
        struct UnexpectedAdmission {};
        bool rejected = false;
        const auto limit = transport::Clock::now() + 500ms;
        while (!rejected && transport::Clock::now() < limit) {
            try {
                rejected = !clock.submit_stream(cycle, 2, [] { throw UnexpectedAdmission{}; });
            } catch (const UnexpectedAdmission &) {
                std::this_thread::sleep_for(1ms);
            }
        }
        proceed.set_value();
        release.get();
        check(rejected, "release allowed a second stream to replace its cancellation key");
        check(clock.wait_released(0.), "release did not return ownership");
    }
}

int main() {
    check_release_admission();
    MotionClock motion;
    check(motion.done(), "a new clock must be idle");
    check(motion.reserve(), "cannot reserve idle planner");
    check(!motion.wait_done(0.), "an owned stream must wait for completion");
    motion.request_cancel();
    check(motion.wait_cancelled(.1) && !motion.done(), "cancellation skipped stream cleanup");
    motion.finish();
    check(!motion.reserve(), "cancelled worker still owns cleanup");
    check(!motion.wait_released(0.), "cancelled worker released cleanup too early");
    motion.release();
    check(motion.wait_released(0.), "cleanup wait did not notice release");
    check(motion.reserve(), "cleanup did not release the planner");
    motion.handoff(10.);
    motion.release();
    check(!motion.done() && !motion.reserve(), "lost point deadline at handoff");
    motion.finish();
    check(motion.reserve(), "cannot reserve after finish");
    motion.handoff(10.);
    motion.request_cancel();
    motion.release();
    check(motion.done() && !motion.reserved(), "revived cancelled point at handoff");
    motion.start(2.);
    check(!motion.cancelled() && !motion.done(), "new point inherited stale cancellation");
    motion.start(.002);
    check(motion.wait_done(.5) && !motion.cancelled(), "expiry was confused with cancellation");
    motion.notify_delivery();
    check(!motion.wait_cancelled(.01, true), "receipt was confused with cancellation");
    check(!invalid_move_l_rate(move_l_defaults) && !invalid_move_l_rate(move_l_maxima) &&
          invalid_move_l_rate({.4, 1., 3.01, 1.}) == 1 &&
          invalid_move_l_rate({.4, NAN, 3., 1.}) == 2, "MoveL limits changed");
    check(csp_start_matches({0.}, {.01}) && !csp_start_matches({0.}, {.010001}),
          "CSP start tolerance");
    const Profiles bounds{Joints{0.5, 2}, Joints{1, 4}, Joints{2, 2}};
    check(constrain_profiles(bounds, {Joints{1, 1}, Joints{3, 2}, Joints{4, 1}}) ==
              Profiles{Joints{.5, 1}, Joints{1, 2}, Joints{2, 1}}, "MoveL loosened drive bounds");
    check(valid_profile({0, 2}, bounds[0], 0) && !valid_profile({0, 2}, bounds[0]),
          "controller and CSP bounds must differ at zero");
    check(!valid_profile({NAN, 1}, bounds[0]) && !valid_profile({1}, bounds[0]) &&
          !valid_profile({.2, 2.1}, bounds[0]), "invalid motion profile accepted");
    const auto csp = JointTrajectory::synchronized({0, 1}, {1, -1}, bounds, 0.01);
    check(csp.size() == 250, "unexpected acceleration, cruise or braking time");
    check(csp.point(csp.size() - 1) == Joints{1, -1}, "final point");
    std::vector<Joints> points;
    for (size_t i = 0; i < csp.size(); ++i) {
        auto sample = csp.point(i);
        check(std::abs(1 - 2 * sample[0] - sample[1]) < 1e-12, "axes are not synchronized");
        points.push_back(sample);
    }
    check(required_scale(peaks({0, 1}, points, 0.01), bounds) < 1 + 1e-9,
          "CSP samples exceed configured bounds");
    check(JointTrajectory::synchronized({0, 1}, {0, 1}, bounds, 0.01).size() == 0,
          "stationary CSP target");

    // A streaming client can keep a bounded window even for a very slow
    // trajectory. Reading the endpoint first must not advance a hidden cursor.
    const auto slow = JointTrajectory::synchronized(
        Joints(7, 0), Joints(7, 1), {Joints(7, 0.0001), Joints(7, 1), Joints(7, 1)}, 0.01);
    check(slow.size() == 1000001, "slow trajectory truncated");
    check(slow.point(slow.size() - 1) == Joints(7, 1), "slow trajectory endpoint");
    const auto mid = slow.size() / 2;
    const auto before = slow.point(mid - 1)[0];
    const auto after = slow.point(mid)[0];
    check(before < 0.5 && after > 0.5 && after - before <= 1e-6,
          "discontinuous window boundary");
    check(slow.point(0)[0] < before, "trajectory indexing must be independent");

    const auto p7 = JointTrajectory::independent({0, 0}, {1, 1}, {1, 10}, {2, 1}, 0.01);
    check(JointTrajectory::independent({0}, {0.5}, {1}, {0.5}, 0.01).size() == 200,
          "roundoff added a trailing sample");
    check(p7.size() == 200, "P7 slowest duration");
    const auto quarter = p7.point(49);
    check(std::abs(quarter[0] - 0.140625) < 1e-12 && std::abs(quarter[1] - 0.125) < 1e-12,
          "individual trapezoids");
    unsigned attempts = 0;
    auto sample = [&](const LineRates &rates, double tolerance) {
        check(tolerance > 0 && tolerance <= 1e-8, "invalid IK tolerance");
        ++attempts;
        return std::vector<Joints>{{rates.velocity}};
    };
    const auto plan = plan_linear({0}, 1, 0, {1, 2, 1, 2},
                                  {Joints{0.5}, Joints{}, Joints{}}, 1, sample);
    check(attempts == 2 && plan && plan->scale > 2 && plan->measured[0][0] <= 0.5,
          "bounded line did not re-solve");
    check(!plan_linear({0}, 1, 0, {1, 2, 1, 2}, {}, 1, sample, [] { return true; }),
          "cancelled plan published");
    try {
        (void)plan_linear({0}, 1, 0, {1e-9, 1, 1, 1}, {}, 0.01, sample);
        throw std::runtime_error("unbounded line accepted");
    } catch (const std::invalid_argument &) {}
    check(attempts == 2, "cancelled or over-capacity plan reached IK");

    ProfileChange change;
    int restored = 0;
    try {
        change.apply([] {}, [] { throw std::runtime_error("partial write"); }, {});
        throw std::logic_error("lost setup failure");
    } catch (const std::runtime_error &) {}
    try {
        change.restore([&] { ++restored; throw std::runtime_error("restore failed"); },
                       [&] { ++restored; }, [&] { ++restored; });
        throw std::logic_error("lost restore failure");
    } catch (const std::runtime_error &) {}
    check(restored == 3, "one restore error suppressed the other rows");

    const auto reversal = peaks({0}, {{1}, {-2}}, 1);
    check(reversal == Profiles{Joints{3}, Joints{4}, Joints{4}}, "reversal must count both ramps");
    check(required_scale(reversal, {Joints{}, Joints{1}, Joints{4}}) == 2, "quadratic scaling");
    try {
        (void)JointTrajectory::synchronized({0, 0}, {0, NAN}, bounds, 0.01);
        throw std::runtime_error("nonfinite position accepted");
    } catch (const std::invalid_argument &) {}
}
