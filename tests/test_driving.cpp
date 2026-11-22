// Driver controls and tyre forces.
//
// Establishes:
//   - the smoothed throttle and brake reach full value in the expected time and return to zero;
//   - steering turns in the held direction, returns to centre when released, and cancels when both keys are held;
//   - the tyre opposes sliding, saturates at the friction limit, and the friction circle limits the total grip;
//   - with no load there is no horizontal force.
// Does NOT establish: that the rates match a real driver or pedal.

#include <cmath>

#include "driving/DriverControls.h"
#include "vehicle/Tyre.h"
#include "TestSupport.h"

namespace {

using driving::DriverControls;
using driving::KeyState;

void checkControls(testing::Reporter& report) {
    DriverControls controls;
    KeyState throttle;
    throttle.throttle = true;
    const double dt = 0.001;

    // Full throttle takes 0.4 s (rate 2.5 per second) to reach 1.0.
    for (int n = 0; n < 200; ++n) {
        controls.update(throttle, dt);
    }
    report.expectNear(controls.input().throttle, 0.5, 1e-9, "throttle is half way after 0.2 s");
    for (int n = 0; n < 300; ++n) {
        controls.update(throttle, dt);
    }
    report.expectNear(controls.input().throttle, 1.0, 1e-9, "throttle is fully open after 0.5 s and does not overshoot");

    // Releasing the throttle falls back at 5 per second.
    KeyState none;
    for (int n = 0; n < 100; ++n) {
        controls.update(none, dt);
    }
    report.expectNear(controls.input().throttle, 0.5, 1e-9, "throttle falls back at its release rate");

    // Steering: hold left for 0.5 s, then release for long enough to return to centre.
    controls.reset();
    KeyState left;
    left.steerLeft = true;
    for (int n = 0; n < 500; ++n) {
        controls.update(left, dt);
    }
    report.expectTrue(controls.input().steer > 0.8, "holding left steers left (positive)");
    report.expectNear(controls.input().steer, 0.9, 1e-9, "steering reaches 0.9 after 0.5 s at the turn-in rate");
    for (int n = 0; n < 2000; ++n) {
        controls.update(none, dt);
    }
    report.expectNear(controls.input().steer, 0.0, 1e-9, "steering returns to centre when released");

    // Both steering keys cancel.
    controls.reset();
    KeyState both;
    both.steerLeft = true;
    both.steerRight = true;
    for (int n = 0; n < 500; ++n) {
        controls.update(both, dt);
    }
    report.expectNear(controls.input().steer, 0.0, 1e-9, "left and right together give no steering");

    // Right steers negative.
    controls.reset();
    KeyState right;
    right.steerRight = true;
    for (int n = 0; n < 500; ++n) {
        controls.update(right, dt);
    }
    report.expectTrue(controls.input().steer < -0.8, "holding right steers right (negative)");
}

void checkApproach(testing::Reporter& report) {
    report.expectNear(driving::approach(0.0, 1.0, 0.3), 0.3, 1e-12, "approach moves by the maximum step");
    report.expectNear(driving::approach(0.9, 1.0, 0.3), 1.0, 1e-12, "approach stops at the target");
    report.expectNear(driving::approach(0.5, 0.0, 0.2), 0.3, 1e-12, "approach moves down towards a lower target");
    report.expectNear(driving::approach(0.1, 0.0, 0.3), 0.0, 1e-12, "approach stops at a lower target");
}

void checkTyre(testing::Reporter& report) {
    vehicle::TyreInput in;
    in.normalForce = 4000.0;
    in.cornerStiffness = 70000.0;
    in.slipStiffness = 20000.0;
    in.gripCoefficient = 1.0;

    // Sliding to the left (positive lateral speed) gives a force to the right (negative).
    in.longitudinalSpeed = 15.0;
    in.lateralSpeed = 0.2;
    const vehicle::TyreOutput small = vehicle::computeTyreForces(in);
    report.expectTrue(small.lateralForce < 0.0, "lateral force opposes the sliding direction");

    // Small slip: the forces are the linear slopes Cα·α and Cκ·κ.
    vehicle::TyreInput gentle = in;
    gentle.lateralSpeed = 0.001;
    gentle.longitudinalSpeed = 10.0;
    gentle.slipRatio = 0.001;
    const vehicle::TyreOutput linear = vehicle::computeTyreForces(gentle);
    report.expectNear(linear.lateralForce, -70000.0 * linear.slipAngle, 0.5, "small lateral slip gives the linear Cα·α force");
    report.expectNear(linear.longitudinalForce, 20000.0 * 0.001, 0.5, "small longitudinal slip gives the linear Cκ·κ force");

    // Large lateral slip saturates at μ·Fz.
    in.lateralSpeed = 10.0;
    const vehicle::TyreOutput large = vehicle::computeTyreForces(in);
    report.expectTrue(std::fabs(large.lateralForce) <= 4000.0 + 1e-6, "lateral force never exceeds μ·Fz");
    report.expectTrue(std::fabs(large.lateralForce) > 3990.0, "large lateral slip saturates at μ·Fz");

    // Large longitudinal slip (wheel spinning or locked) saturates at μ·Fz.
    vehicle::TyreInput spin = in;
    spin.lateralSpeed = 0.0;
    spin.slipRatio = 1.0;
    const vehicle::TyreOutput spinning = vehicle::computeTyreForces(spin);
    report.expectTrue(spinning.longitudinalForce > 3990.0 && spinning.longitudinalForce <= 4000.0 + 1e-6,
                      "a spinning wheel gives the friction limit μ·Fz");
    report.expectNear(spinning.lateralForce, 0.0, 1e-9, "no lateral force without lateral slip");

    // Combined slip stays inside the friction circle.
    vehicle::TyreInput both = in;
    both.lateralSpeed = 6.0;
    both.slipRatio = 0.5;
    const vehicle::TyreOutput combined = vehicle::computeTyreForces(both);
    const double total = std::sqrt(combined.lateralForce * combined.lateralForce + combined.longitudinalForce * combined.longitudinalForce);
    report.expectTrue(total <= 4000.0 + 1e-6, "combined force stays inside the friction circle");
    report.expectTrue(std::fabs(combined.lateralForce) > 0.0 && combined.longitudinalForce > 0.0,
                      "combined slip gives both forces");

    // No load, no force.
    in.normalForce = 0.0;
    const vehicle::TyreOutput unloaded = vehicle::computeTyreForces(in);
    report.expectNear(unloaded.lateralForce, 0.0, 0.0, "a wheel in the air produces no lateral force");
    report.expectNear(unloaded.longitudinalForce, 0.0, 0.0, "a wheel in the air produces no longitudinal force");

    // Standing still with no slip: no force.
    in.normalForce = 4000.0;
    in.longitudinalSpeed = 0.0;
    in.lateralSpeed = 0.0;
    in.slipRatio = 0.0;
    const vehicle::TyreOutput still = vehicle::computeTyreForces(in);
    report.expectNear(still.slipAngle, 0.0, 0.0, "no slip angle when stationary");
    report.expectNear(still.lateralForce, 0.0, 0.0, "no lateral force when stationary");
    report.expectNear(still.longitudinalForce, 0.0, 0.0, "no longitudinal force without slip");
}

}  // namespace

int main() {
    testing::Reporter report;
    checkControls(report);
    checkApproach(report);
    checkTyre(report);
    return report.finish("test_driving");
}
