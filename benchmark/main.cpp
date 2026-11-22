// Runs the MX-5 reference comparison and prints a table of simulated results against published values.
#include <cstdio>

#include "Mx5Benchmark.h"
#include "vehicle/Parameters.h"

int main() {
    const auto results = benchmark::runMx5Benchmark(vehicle::mazdaMx5Na1993());
    std::printf("%-36s %12s %16s  %-6s  %s\n", "Manoeuvre", "Simulated", "Accepted range", "Result", "Reference");
    int failed = 0;
    for (const auto& r : results) {
        const char* verdict = "FAIL";
        if (r.passed) {
            verdict = "PASS";
        } else {
            ++failed;
        }
        std::printf("%-36s %9.2f %-3s %6.1f – %-6.1f %-6s  %s\n", r.reference.name.c_str(), r.simulated, r.reference.unit.c_str(),
                    r.reference.low, r.reference.high, verdict, r.reference.source.c_str());
    }
    std::printf("%d of %zu comparisons within their published ranges\n", static_cast<int>(results.size()) - failed, results.size());
    if (failed == 0) {
        return 0;
    }
    return 1;
}
