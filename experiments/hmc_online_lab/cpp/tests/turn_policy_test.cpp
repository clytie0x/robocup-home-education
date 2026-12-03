#include "hmc_turn_policy.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace {
struct Example {
    const char* name;
    int policy;
    double linear;
    double angular;
    double deadzone;
    double expected;
};
}

int main() {
    const double infinity = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Example examples[] = {
        {"legacy positive", HMC_LEGACY, 0.0, 0.03, 0.1, 0.03},
        {"legacy negative", HMC_LEGACY, 0.0, -0.04, 0.1, -0.04},
        {"suppress positive", HMC_SUPPRESS, 0.0, 0.03, 0.1, 0.0},
        {"suppress negative", HMC_SUPPRESS, 0.0, -0.04, 0.1, 0.0},
        {"floor positive", HMC_FLOOR, 0.0, 0.03, 0.1, 0.1},
        {"floor negative", HMC_FLOOR, 0.0, -0.04, 0.1, -0.1},
        {"linear boundary", HMC_FLOOR, 1e-12, 0.03, 0.1, 0.1},
        {"above linear boundary", HMC_FLOOR, std::nextafter(1e-12, 1.0), 0.03, 0.1, 0.03},
        {"reverse translation", HMC_SUPPRESS, -0.02, -0.04, 0.1, -0.04},
        {"on yaw deadzone", HMC_SUPPRESS, 0.0, 0.1, 0.1, 0.1},
        {"above yaw deadzone", HMC_FLOOR, 0.0, -0.11, 0.1, -0.11},
        {"neutral", HMC_FLOOR, 0.0, 0.0, 0.1, 0.0},
        {"signed neutral", HMC_FLOOR, -0.0, -0.0, 0.1, -0.0},
        {"zero deadzone", HMC_SUPPRESS, 0.0, 0.03, 0.0, 0.03},
        {"invalid mode", -1, 0.0, 0.03, 0.1, nan},
        {"infinite linear", HMC_LEGACY, infinity, 0.03, 0.1, nan},
        {"invalid angular", HMC_SUPPRESS, 0.0, nan, 0.1, nan},
        {"infinite deadzone", HMC_FLOOR, 0.0, 0.03, infinity, nan},
        {"negative deadzone", HMC_FLOOR, 0.0, 0.03, -0.1, nan},
    };
    for (const auto& example : examples) {
        const double result = hmc_turn_policy(
            example.policy, example.linear, example.angular, example.deadzone);
        const bool matched = std::isnan(example.expected) ? std::isnan(result) :
            result == example.expected && std::signbit(result) == std::signbit(example.expected);
        if (!matched) {
            std::cerr << example.name << ": expected " << example.expected
                      << ", got " << result << '\n';
            return 1;
        }
    }
    std::cout << sizeof(examples) / sizeof(examples[0]) << " native cases passed\n";
}
