#include "hmc_turn_policy.h"

#include <cmath>
#include <limits>

double hmc_turn_policy(int policy, double linear, double angular, double deadzone) {
    if ((policy != HMC_LEGACY && policy != HMC_SUPPRESS && policy != HMC_FLOOR) ||
        !std::isfinite(linear) || !std::isfinite(angular) || !std::isfinite(deadzone) ||
        deadzone < 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    constexpr double linear_epsilon = 1e-12;
    const double speed = std::abs(angular);
    if (std::abs(linear) <= linear_epsilon && speed > 0.0 && speed < deadzone) {
        if (policy == HMC_SUPPRESS) {
            return 0.0;
        }
        if (policy == HMC_FLOOR) {
            return std::copysign(deadzone, angular);
        }
    }
    return angular;
}
