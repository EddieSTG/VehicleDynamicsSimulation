// Engine, gearbox and the MX-5 parameter set.
//
// Establishes:
//   - the torque curve interpolates its points, and is zero above the redline;
//   - the car shifts up through the gears under full throttle, and reaches fifth gear;
//   - the drive force is the engine torque times the gear, final drive and efficiency, divided by the radius;
//   - the MX-5 preset is valid, and its published numbers are used (mass range, wheelbase, track, tyre radius);
//   - the simulated car reproduces the published 0–60 mph, braking, top speed and turning-radius values within
//     their ranges (the manoeuvres are the same ones the benchmark program runs).
// Does NOT establish: that the estimated values (suspension, tyres, inertia) are measured; that the car matches a
// particular real car; or the behaviour in conditions other than the ones tested.

#include <cmath>

#include "Mx5Benchmark.h"
#include "vehicle/Parameters.h"
#include "vehicle/VehicleModel.h"
#include "TestSupport.h"

namespace {

// Torque at the engine's idle speed, full throttle: the value the first-gear launch uses.
double engineTorqueAtIdle(const vehicle::VehicleParams& p) {
    return vehicle::engineTorque(p.powertrain, p.powertrain.idleRpm);
}

}  // namespace

int main() {
    testing::Reporter report;

    // Torque curve.
    vehicle::Powertrain pt;
    report.expectNear(vehicle::engineTorque(pt, 5000.0), 130.0, 1e-9, "torque curve passes through its 5000 rpm point");
    report.expectNear(vehicle::engineTorque(pt, 3750.0), 125.0, 1e-9, "torque curve interpolates between points");
    report.expectNear(vehicle::engineTorque(pt, 7000.0), 0.0, 0.0, "no torque at the redline");

    // The MX-5 preset.
    const vehicle::VehicleParams mx5 = vehicle::mazdaMx5Na1993();
    report.expectTrue(mx5.powertrain.enabled, "the MX-5 preset uses the engine and gearbox");
    report.expectTrue(mx5.mass >= 955.0 && mx5.mass <= 1100.0, "mass is the published kerb weight plus a driver");
    report.expectNear(mx5.distanceToFrontAxle + mx5.distanceToRearAxle, 2.265, 0.002, "wheelbase is 2265 mm");
    report.expectNear(2.0 * mx5.halfTrack, 1.419, 0.005, "track is the mean of 1410 and 1428 mm");
    report.expectNear(mx5.front.wheelRadius, 0.285, 0.005, "tyre radius for 185/60 R14");
    report.expectNear(mx5.powertrain.finalDrive, 4.300, 1e-9, "final drive ratio");
    report.expectTrue(mx5.powertrain.gearRatios[0] > mx5.powertrain.gearRatios[1] &&
                      mx5.powertrain.gearRatios[3] > mx5.powertrain.gearRatios[4], "gear ratios fall with each gear");

    // Gear selection: a full-throttle run up the straight should shift up through the gears.
    {
        const vehicle::Road road = vehicle::Road::flatStraight(2000.0);
        vehicle::VehicleModel car(mx5, road, 0.0, 0.0, 0.0);
        vehicle::DriverInput throttle;
        throttle.throttle = 1.0;
        int highest = 1;
        for (int n = 0; n < 40000; ++n) {
            car.step(throttle);
            if (car.gear() > highest) highest = car.gear();
        }
        report.expectTrue(highest == 5, "full throttle reaches fifth gear");
        report.expectTrue(car.telemetry().engineRpm <= mx5.powertrain.redlineRpm + 1.0, "engine speed stays at or below the redline");
    }

    // Drive force relation at standstill, first gear, full throttle.
    {
        const vehicle::Road road = vehicle::Road::flatStraight(200.0);
        vehicle::VehicleModel car(mx5, road, 0.0, 0.0, 0.0);
        vehicle::DriverInput throttle;
        throttle.throttle = 1.0;
        car.step(throttle);
        const double expected = engineTorqueAtIdle(mx5) * mx5.powertrain.gearRatios[0] * mx5.powertrain.finalDrive *
                                mx5.powertrain.driveEfficiency / mx5.rear.wheelRadius;
        report.expectNear(car.telemetry().driveForce, expected, 1.0, "drive force = torque x gear x final drive x efficiency / radius");
    }

    // Published-value comparisons, using the same manoeuvres as the benchmark program.
    const auto results = benchmark::runMx5Benchmark(mx5);
    for (const auto& r : results) {
        if (r.reference.unit == "s" && r.reference.high > 1e8) {
            continue;  // informational only
        }
        report.expectTrue(r.passed, r.reference.name + ": simulated " + std::to_string(r.simulated) + " " + r.reference.unit +
                                        " within [" + std::to_string(r.reference.low) + ", " + std::to_string(r.reference.high) + "]");
    }

    return report.finish("test_powertrain");
}
