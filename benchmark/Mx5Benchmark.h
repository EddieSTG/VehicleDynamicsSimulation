#pragma once

#include <string>
#include <vector>

#include "vehicle/Parameters.h"

namespace benchmark {

// One published reference value, with the range it is compared against.
struct Reference {
    std::string name;
    std::string unit;
    double low = 0.0;      // lowest acceptable simulated value
    double high = 0.0;     // highest acceptable simulated value
    std::string source;    // where the reference comes from
};

// Result of one manoeuvre, compared with its reference.
struct Result {
    Reference reference;
    double simulated = 0.0;
    bool passed = false;
};

// Runs the manoeuvres on a flat road and compares each with the published range.
// Manoeuvres: 0–60 mph, 0–100 km/h, quarter mile, top speed, 60–0 mph braking, peak lateral g,
// and turning radius at full lock.
std::vector<Result> runMx5Benchmark(const vehicle::VehicleParams& params);

}  // namespace benchmark
