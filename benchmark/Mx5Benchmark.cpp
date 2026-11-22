#include "Mx5Benchmark.h"

#include <cmath>

#include "vehicle/VehicleModel.h"

namespace benchmark {
namespace {

using vehicle::DriverInput;
using vehicle::Road;
using vehicle::VehicleModel;
using vehicle::VehicleParams;

constexpr double kMphToMs = 0.44704;
constexpr double kStep = 0.001;

// Full throttle from rest on a long flat straight. Returns the time and distance when the speed first
// reaches `targetSpeed` (m/s), or the time to `distanceLimit` if the speed is never reached.
struct Sprint {
    double time = 0.0;
    double distance = 0.0;
    double speed = 0.0;
    int topGear = 1;
};

Sprint sprintTo(const VehicleParams& params, double targetSpeed, double distanceLimit, double timeLimit) {
    const Road road = Road::flatStraight(5000.0);
    VehicleModel car(params, road, 0.0, 0.0, 0.0);
    DriverInput throttle;
    throttle.throttle = 1.0;
    Sprint result;
    while (car.state().time < timeLimit) {
        car.step(throttle);
        result.topGear = std::max(result.topGear, car.gear());
        result.speed = car.telemetry().forwardSpeed;
        result.distance = car.state().position.x;
        if (result.speed >= targetSpeed || result.distance >= distanceLimit) {
            break;
        }
    }
    result.time = car.state().time;
    return result;
}

// Full brake from `speed` in a straight line. Returns the distance until the car is stopped.
double brakingDistance(const VehicleParams& params, double speed) {
    const Road road = Road::flatStraight(500.0);
    VehicleModel car(params, road, 0.0, 0.0, 0.0);
    car.placeAtSpeed(speed);
    DriverInput brake;
    brake.brake = 1.0;
    while (car.telemetry().forwardSpeed > 0.2 && car.state().time < 30.0) {
        car.step(brake);
    }
    return car.state().position.x;
}

// Full throttle is not used here: a 2.5 s run with full lock at 60 mph. Returns the peak lateral acceleration.
double peakLateralAcceleration(const VehicleParams& params) {
    const Road road = Road::flatStraight(500.0);
    VehicleModel car(params, road, 0.0, 0.0, 0.0);
    car.placeAtSpeed(60.0 * kMphToMs);
    DriverInput steer;
    steer.steer = 1.0;
    double peak = 0.0;
    for (int n = 0; n < 2500; ++n) {
        car.step(steer);
        peak = std::max(peak, std::fabs(car.telemetry().lateralAccel));
    }
    return peak / params.gravity;
}

// Steady turn at full lock at walking pace. Returns the radius from speed over yaw rate, after the turn settles.
double turningRadius(const VehicleParams& params) {
    const Road road = Road::flatStraight(500.0);
    VehicleModel car(params, road, 0.0, 0.0, 0.0);
    car.placeAtSpeed(3.0);
    DriverInput fullLock;
    fullLock.steer = 1.0;
    for (int n = 0; n < 6000; ++n) {
        car.step(fullLock);
    }
    double yawRateSum = 0.0;
    double speedSum = 0.0;
    const int samples = 1000;
    for (int n = 0; n < samples; ++n) {
        car.step(fullLock);
        yawRateSum += car.telemetry().yawRate;
        speedSum += car.telemetry().forwardSpeed;
    }
    const double yawRate = yawRateSum / samples;
    const double speed = speedSum / samples;
    return speed / std::fabs(yawRate);
}

Result make(const std::string& name, const std::string& unit, double low, double high, const std::string& source, double value) {
    Result r;
    r.reference = Reference{name, unit, low, high, source};
    r.simulated = value;
    r.passed = value >= low && value <= high;
    return r;
}

}  // namespace

std::vector<Result> runMx5Benchmark(const VehicleParams& params) {
    std::vector<Result> results;

    // 0–60 mph: 8.9 s (Motor Trend), 9.2 s (Car and Driver), 8.6 s (Mazda's claim). The accepted range is the
    // span of the published values, not widened to suit the model.
    const Sprint to60 = sprintTo(params, 60.0 * kMphToMs, 5000.0, 60.0);
    results.push_back(make("0-60 mph", "s", 8.6, 9.2, "Motor Trend 8.9 s; Car and Driver 9.2 s; Mazda 8.6 s", to60.time));

    // 0–100 km/h: no published figure gathered here, so it is reported without a pass or fail.
    const Sprint to100 = sprintTo(params, 100.0 / 3.6, 5000.0, 60.0);
    results.push_back(make("0-100 km/h (info)", "s", 0.0, 1e9, "no reference gathered", to100.time));

    // Quarter mile: 16.0 s (Forza wiki, from Car and Driver) to 17.1 s (Hotcars). Accept 15.8–17.4 s.
    const Sprint quarter = sprintTo(params, 1e9, 402.336, 60.0);
    results.push_back(make("Quarter mile", "s", 15.8, 17.4, "16.0 s (Car and Driver via Forza wiki); 17.1 s (Hotcars)", quarter.time));

    // Top speed: 116–117 mph (188 km/h) per Car and Driver and Mazda. Accept 180–192 km/h.
    const Sprint top = sprintTo(params, 1e9, 4000.0, 90.0);
    results.push_back(make("Top speed", "km/h", 180.0, 192.0, "116–117 mph (Car and Driver, Mazda)", top.speed * 3.6));

    // 60–0 mph braking, without ABS (none in 1993): 134.9 ft (41.1 m). Accept 37–45 m.
    results.push_back(make("Braking 60-0 mph", "m", 37.0, 45.0, "134.9 ft = 41.1 m (Car and Driver via Forza wiki)",
                           brakingDistance(params, 60.0 * kMphToMs)));

    // Peak lateral acceleration under full lock at 60 mph: about 1.0 g (Car and Driver). Accept 0.85–1.1 g.
    results.push_back(make("Peak lateral g at 60 mph", "g", 0.85, 1.1, "1.05 g at 60 mph (Car and Driver via Forza wiki)",
                           peakLateralAcceleration(params)));

    // Turning radius at full lock: 9.14 m turning circle, so about 4.6 m to the outside wheel. The centre of
    // gravity sits about 0.7 m inside that, so accept 3.5–4.3 m.
    results.push_back(make("Turning radius (centre) at full lock", "m", 3.5, 4.3, "9.14 m turning circle (CarsGuide)",
                           turningRadius(params)));

    return results;
}

}  // namespace benchmark
