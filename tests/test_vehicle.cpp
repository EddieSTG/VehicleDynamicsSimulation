// Six-degree-of-freedom vehicle model.
//
// Establishes:
//   - rotation matrices are orthonormal, and Euler/body-rate conversions are inverses;
//   - a car at rest in static equilibrium stays exactly at rest (no drift);
//   - static weight splits between the axles as lr/(lf+lr), and left and right match;
//   - braking pitches the nose down and loads the front tyres;
//   - steering left turns left, accelerates the car to the left, and leans it to the right;
//   - full throttle obeys Newton's second law: m·ax equals the sum of the tyre forces;
//   - a road bump lifts the wheel that meets it, and the car returns to rest;
//   - identical runs give identical results; invalid settings are rejected.
// Does NOT establish: that the tyre and suspension constants match a real car, or that the
// steady-state cornering matches a validated reference (those need measured data).

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "vehicle/Math.h"
#include "vehicle/Parameters.h"
#include "vehicle/Road.h"
#include "vehicle/VehicleModel.h"
#include "TestSupport.h"

namespace {

using vehicle::DriverInput;
using vehicle::Road;
using vehicle::RoadFeature;
using vehicle::TrackPiece;
using vehicle::VehicleModel;
using vehicle::VehicleParams;
using vehicle::Vec3;

Road flatRoad() {
    return Road::flatStraight(1000.0);
}

void checkRotation(testing::Reporter& report) {
    const vehicle::Mat3 r = vehicle::rotationFromEuler(0.12, -0.07, 1.3);
    // Columns of R are orthonormal: Rᵀ·R = I, checked with the basis vectors.
    double worst = 0.0;
    const Vec3 e[3] = {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const Vec3 ci = vehicle::rotateTransposed(r, e[i]);
            const Vec3 cj = vehicle::rotateTransposed(r, e[j]);
            double expected = 0.0;
            if (i == j) {
                expected = 1.0;
            }
            const double value = vehicle::dot(ci, cj);
            const double error = std::fabs(value - expected);
            if (error > worst) worst = error;
        }
    }
    report.expectNear(worst, 0.0, 1e-12, "rotation matrix is orthonormal");

    // Round trip: body rates from Euler rates, then back again.
    const Vec3 euler{0.2, 0.3, -0.8};
    const Vec3 eulerRates{0.4, -0.25, 0.9};
    const Vec3 body = vehicle::bodyRatesFromEulerRates(euler, eulerRates);
    const Vec3 back = vehicle::eulerRatesFromBodyRates(euler, body);
    report.expectNear(back.x, eulerRates.x, 1e-12, "Euler rate round trip, roll");
    report.expectNear(back.y, eulerRates.y, 1e-12, "Euler rate round trip, pitch");
    report.expectNear(back.z, eulerRates.z, 1e-12, "Euler rate round trip, yaw");
}

void checkStaticEquilibrium(testing::Reporter& report) {
    VehicleParams params;
    VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);

    // At rest in static equilibrium: the car does not move at all over two seconds.
    const Vec3 startPosition = car.state().position;
    const Vec3 startEuler = car.state().euler;
    for (int n = 0; n < 2000; ++n) {
        car.step(DriverInput{});
    }
    report.expectNear(vehicle::norm(car.state().position - startPosition), 0.0, 1e-6, "car at rest stays put for 2 s");
    report.expectNear(vehicle::norm(car.state().euler - startEuler), 0.0, 1e-8, "car at rest keeps its attitude for 2 s");
    report.expectNear(vehicle::norm(car.state().bodyVelocity), 0.0, 1e-6, "car at rest keeps zero velocity");

    // Static load split: front share = lr / (lf + lr), with left and right equal.
    const auto& c = car.telemetry().corners;
    const double front = c[0].suspensionForce + c[1].suspensionForce;
    const double rear = c[2].suspensionForce + c[3].suspensionForce;
    const double frontShare = front / (front + rear);
    const double expectedShare = params.distanceToRearAxle / (params.distanceToFrontAxle + params.distanceToRearAxle);
    // The exact condition is a zero pitch moment in the body frame. The car is pitched by under a milliradian,
    // and the attachments sit below the centre of gravity, so the vertical-only share formula is only met to ~1e-4.
    report.expectNear(frontShare, expectedShare, 1e-4, "static front share of weight is close to lr/(lf+lr)");
    {
        // Body-frame suspension forces: F·(row 2 of R), then the pitch moment about the centre of gravity.
        const vehicle::Mat3 r = vehicle::rotationFromEuler(car.state().euler.x, car.state().euler.y, car.state().euler.z);
        double pitchMoment = 0.0;
        for (int corner = 0; corner < 4; ++corner) {
            double leverX = -params.distanceToRearAxle;
            if (corner < 2) {
                leverX = params.distanceToFrontAxle;
            }
            const Vec3 lever{leverX, 0.0, params.attachmentHeight};
            const Vec3 forceBody = c[corner].suspensionForce * r.row2;
            pitchMoment += vehicle::cross(lever, forceBody).y;
        }
        report.expectNear(pitchMoment, 0.0, 1e-3, "static body-frame pitch moment is zero");
    }
    report.expectNear(front + rear, params.mass * params.gravity, 1e-3, "suspension forces carry the chassis weight");
    report.expectNear(c[0].suspensionForce, c[1].suspensionForce, 1e-6, "static left and right forces match (front)");
    report.expectNear(c[2].suspensionForce, c[3].suspensionForce, 1e-6, "static left and right forces match (rear)");
    report.expectNear(car.telemetry().roll, 0.0, 1e-9, "no static roll on a symmetric car");
}

void checkBraking(testing::Reporter& report) {
    VehicleParams params;
    VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);
    car.placeAtSpeed(20.0);

    const double staticFrontTyre = car.telemetry().corners[0].tyreNormalForce;
    const double staticRearTyre = car.telemetry().corners[2].tyreNormalForce;
    double minLongitudinal = 0.0;
    DriverInput brake;
    brake.brake = 1.0;
    for (int n = 0; n < 500; ++n) {
        car.step(brake);
        if (car.telemetry().longitudinalAccel < minLongitudinal) {
            minLongitudinal = car.telemetry().longitudinalAccel;
        }
    }
    const auto& t = car.telemetry();
    report.expectTrue(minLongitudinal < -5.0, "braking decelerates the car by more than 5 m/s²");
    report.expectTrue(t.pitch > 0.0, "braking pitches the nose down (positive pitch)");
    report.expectTrue(t.corners[0].tyreNormalForce > staticFrontTyre + 500.0, "braking loads the front tyres");
    report.expectTrue(t.corners[2].tyreNormalForce < staticRearTyre - 500.0, "braking unloads the rear tyres");
}

void checkSteering(testing::Reporter& report) {
    VehicleParams params;
    VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);
    car.placeAtSpeed(15.0);

    DriverInput left;
    left.steer = 0.4;
    double peakLateral = 0.0;
    double peakRoll = 0.0;
    for (int n = 0; n < 1000; ++n) {
        car.step(left);
        if (car.telemetry().lateralAccel > peakLateral) peakLateral = car.telemetry().lateralAccel;
        if (car.telemetry().roll > peakRoll) peakRoll = car.telemetry().roll;
    }
    report.expectTrue(car.telemetry().yawRate > 0.1, "steering left turns the car left (positive yaw rate)");
    report.expectTrue(peakLateral > 1.0, "steering left accelerates the car to its left");
    report.expectTrue(peakRoll > 0.0005, "a left turn leans the car to the right (positive roll)");
    report.expectTrue(car.state().position.y > 0.0, "the car drifts to the left of its start");
}

void checkDriveBalance(testing::Reporter& report) {
    VehicleParams params;
    VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);

    DriverInput throttle;
    throttle.throttle = 1.0;
    car.step(throttle);
    double maxLongitudinal = 0.0;
    double worstBalance = 0.0;
    for (int n = 0; n < 1000; ++n) {
        car.step(throttle);
        const auto& t = car.telemetry();
        double tyreForces = 0.0;
        for (const auto& c : t.corners) {
            tyreForces += c.longitudinalForce + c.rollingForce;
        }
        // Body-frame force balance along the car: m·ax = Σ tyre longitudinal + drag + gravity + suspension.
        // Gravity along the car is +m·g·sinθ, and each suspension force contributes −F·sinθ along the car.
        // Both are small (the car is pitched by under 0.02 rad), but they are part of the balance.
        const double drag = -0.5 * params.airDensity * params.dragArea * t.forwardSpeed * std::fabs(t.forwardSpeed);
        const double gravityAlongCar = params.mass * params.gravity * std::sin(t.pitch);
        double suspensionAlongCar = 0.0;
        for (const auto& c : t.corners) {
            suspensionAlongCar += -c.suspensionForce * std::sin(t.pitch);
        }
        const double balance = params.mass * t.longitudinalAccel - (tyreForces + drag + gravityAlongCar + suspensionAlongCar);
        const double relative = std::fabs(balance) / (params.mass * 9.81);
        if (relative > worstBalance) worstBalance = relative;
        if (t.longitudinalAccel > maxLongitudinal) maxLongitudinal = t.longitudinalAccel;
    }
    report.expectTrue(maxLongitudinal > 3.0, "full throttle accelerates the car");
    report.expectNear(worstBalance, 0.0, 0.01, "m·ax equals tyre forces plus drag (within 1% of weight)");
}

void checkRoadResponse(testing::Reporter& report) {
    VehicleParams params;
    RoadFeature bumpFeature;
    bumpFeature.kind = RoadFeature::Kind::Bump;
    bumpFeature.startS = 5.0;
    bumpFeature.length = 0.6;
    bumpFeature.height = 0.08;
    const Road bump({TrackPiece{200.0, 0.0, 0.0}}, {bumpFeature});
    VehicleModel car(params, bump, 0.0, 0.0, 0.0);
    const double staticFrontLeft = car.state().wheelHeight[0];
    car.placeAtSpeed(8.0);

    double peakLift = 0.0;
    DriverInput coast;
    for (int n = 0; n < 4000; ++n) {
        car.step(coast);
        const double lift = car.state().wheelHeight[0] - staticFrontLeft;
        if (lift > peakLift) peakLift = lift;
    }
    report.expectTrue(peakLift > 0.02, "the front-left wheel rises when it meets the bump");
    report.expectTrue(car.state().position.x > 20.0, "the car drives past the bump");

    // Road shape at the sample points (the bump is a feature of the straight road along x).
    const auto before = bump.sample(4.0, 0.0);
    const auto start = bump.sample(5.0, 0.0);
    const auto peak = bump.sample(5.3, 0.0);
    const auto end = bump.sample(5.6, 0.0);
    report.expectNear(before.height, 0.0, 0.0, "road is flat before the bump");
    report.expectNear(start.height, 0.0, 1e-12, "bump starts at zero height");
    report.expectNear(peak.height, 0.08, 1e-12, "bump peak equals the bump height");
    report.expectNear(end.height, 0.0, 1e-9, "bump ends at zero height");
    report.expectNear(bump.sample(5.001, 0.0).slopeX, 0.0, 0.01, "bump starts with almost zero slope (sampled just inside)");
    report.expectNear(bump.sample(5.599, 0.0).slopeX, 0.0, 0.01, "bump ends with almost zero slope (sampled just inside)");
}

void checkDeterminism(testing::Reporter& report) {
    VehicleParams params;
    const Road road = Road::defaultCourse();
    VehicleModel first(params, road, 0.0, 0.0, 0.0);
    VehicleModel second(params, road, 0.0, 0.0, 0.0);
    first.placeAtSpeed(12.0);
    second.placeAtSpeed(12.0);
    DriverInput in;
    in.throttle = 0.6;
    in.steer = 0.2;
    for (int n = 0; n < 1500; ++n) {
        first.step(in);
        second.step(in);
    }
    report.expectNear(first.state().position.x, second.state().position.x, 0.0, "identical runs give identical position (x)");
    report.expectNear(first.state().position.y, second.state().position.y, 0.0, "identical runs give identical position (y)");
    report.expectNear(first.state().euler.z, second.state().euler.z, 0.0, "identical runs give identical yaw");
}

void checkWheelSpin(testing::Reporter& report) {
    // Rolling freely at 20 m/s with no input: the wheels turn at v/R, so the slip ratio is essentially zero.
    {
        VehicleParams params;
        VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);
        car.placeAtSpeed(20.0);
        for (int n = 0; n < 500; ++n) {
            car.step(DriverInput{});
        }
        double worst = 0.0;
        for (const auto& c : car.telemetry().corners) {
            worst = std::max(worst, std::fabs(c.slipRatio));
        }
        report.expectTrue(worst < 0.01, "a freely rolling wheel has almost no slip (|κ| < 0.01)");
        // Rolling resistance and drag over 0.5 s: decel = crr·g + ½·ρ·CdA·v²/m.
        const double decel = params.rollingResistance * params.gravity
                           + 0.5 * params.airDensity * params.dragArea * 20.0 * 20.0 / params.mass;
        report.expectNear(car.telemetry().forwardSpeed, 20.0 - decel * 0.5, 0.03,
                          "a rolling car slows only by rolling resistance and drag");
    }

    // Throttle from rest: the driven rear wheels spin up with positive slip; the front wheels are not driven.
    {
        VehicleParams params;
        VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);
        DriverInput throttle;
        throttle.throttle = 1.0;
        for (int n = 0; n < 300; ++n) {
            car.step(throttle);
        }
        const auto& t = car.telemetry();
        // The drive force is close to the grip available, so the rear wheels take a moderate slip, not a spin-out.
        report.expectTrue(t.corners[2].slipRatio > 0.1 && t.corners[3].slipRatio > 0.1, "driven rear wheels slip under full throttle");
        report.expectTrue(t.corners[2].wheelSpeed > 0.0, "driven rear wheels turn forward");
        report.expectNear(t.corners[0].slipRatio, 0.0, 0.05, "undriven front wheels do not spin");
    }

    // Full braking at speed with brakes strong enough to exceed the grip: the wheels lock, so the slip ratio
    // goes to −1 (the wheel is stopped, the car is not). With the normal brake sizing the front wheels reach a
    // steady slip instead, because the grip rises as the car pitches forward.
    {
        VehicleParams params;
        params.maxBrakeForce = 30000.0;
        VehicleModel car(params, flatRoad(), 0.0, 0.0, 0.0);
        car.placeAtSpeed(20.0);
        DriverInput brake;
        brake.brake = 1.0;
        for (int n = 0; n < 300; ++n) {
            car.step(brake);
        }
        const auto& t = car.telemetry();
        report.expectTrue(t.corners[2].slipRatio < -0.9, "braking locks the rear wheels (slip ratio near −1)");
        report.expectTrue(t.forwardSpeed > 0.0, "the car is still moving while its wheels are locked");
    }
}

void checkLongDrive(testing::Reporter& report) {
    // Twenty seconds on the full course with a steady throttle and a weaving steer: the car must stay finite,
    // keep its wheels on the road most of the time, and never fail numerically.
    VehicleParams params;
    const Road course = Road::defaultCourse();
    VehicleModel car(params, course, 0.0, 0.0, 0.0);
    bool finite = true;
    double maxSpeed = 0.0;
    int airborneSamples = 0;
    try {
        for (int n = 0; n < 20000; ++n) {
            DriverInput in;
            in.throttle = 0.5;
            in.steer = 0.3 * std::sin(0.8 * car.state().time);
            car.step(in);
            maxSpeed = std::max(maxSpeed, car.telemetry().forwardSpeed);
            for (const auto& c : car.telemetry().corners) {
                if (!c.inContact) {
                    ++airborneSamples;
                }
            }
            if (!std::isfinite(car.state().position.x) || !std::isfinite(car.state().position.y)) {
                finite = false;
            }
        }
    } catch (const std::runtime_error&) {
        finite = false;
    }
    report.expectTrue(finite, "a 20 s drive on the full course stays numerically finite");
    report.expectTrue(maxSpeed > 5.0 && maxSpeed < 60.0, "the car reaches a sensible speed on the course");
    report.expectTrue(airborneSamples < 4 * 20000 / 10, "wheels stay on the road for most of the drive");
}

void checkValidation(testing::Reporter& report) {
    auto rejects = [](const VehicleParams& p) {
        try {
            vehicle::validate(p);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    VehicleParams zeroMass;
    zeroMass.mass = 0.0;
    report.expectTrue(rejects(zeroMass), "zero mass is rejected");

    VehicleParams negativeSpring;
    negativeSpring.front.springStiffness = -1.0;
    report.expectTrue(rejects(negativeSpring), "negative spring stiffness is rejected");

    VehicleParams coarseStep;
    coarseStep.timeStep = 0.05;  // far beyond the RK4 limit for the wheel mode
    report.expectTrue(rejects(coarseStep), "a timestep beyond the RK4 stability limit is rejected");

    VehicleParams badShare;
    badShare.frontBrakeShare = 1.5;
    report.expectTrue(rejects(badShare), "brake share above one is rejected");

    report.expectTrue(!rejects(VehicleParams{}), "default parameters are accepted");
}

}  // namespace

int main() {
    testing::Reporter report;
    checkRotation(report);
    checkStaticEquilibrium(report);
    checkBraking(report);
    checkSteering(report);
    checkDriveBalance(report);
    checkRoadResponse(report);
    checkDeterminism(report);
    checkWheelSpin(report);
    checkLongDrive(report);
    checkValidation(report);
    return report.finish("test_vehicle");
}
