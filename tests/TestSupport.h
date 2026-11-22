#pragma once

#include <cmath>
#include <iostream>
#include <string>

namespace testing {

// Minimal check helper with no external framework.
class Reporter {
public:
    void expectNear(double actual, double expected, double tolerance, const std::string& what) {
        ++checks_;
        const double error = std::fabs(actual - expected);
        if (!(error <= tolerance)) {  // also fails on NaN
            ++failures_;
            std::cerr << "FAIL: " << what << " — actual " << actual << ", expected " << expected
                      << ", |error| " << error << " > " << tolerance << "\n";
        }
    }

    void expectTrue(bool condition, const std::string& what) {
        ++checks_;
        if (!condition) {
            ++failures_;
            std::cerr << "FAIL: " << what << "\n";
        }
    }

    // Prints a summary and returns the process exit code (0 when every check passed).
    int finish(const std::string& suite) const {
        std::cout << suite << ": " << (checks_ - failures_) << "/" << checks_ << " checks passed\n";
        if (failures_ == 0) {
            return 0;
        }
        return 1;
    }

private:
    int checks_ = 0;
    int failures_ = 0;
};

}  // namespace testing
