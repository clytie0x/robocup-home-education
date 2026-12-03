#ifndef HMC_TURN_POLICY_H
#define HMC_TURN_POLICY_H

#if defined(_WIN32)
    #if defined(HMC_TURN_POLICY_BUILD)
        #define HMC_TURN_POLICY_API __declspec(dllexport)
    #else
        #define HMC_TURN_POLICY_API __declspec(dllimport)
    #endif
#elif defined(__GNUC__) || defined(__clang__)
    #define HMC_TURN_POLICY_API __attribute__((visibility("default")))
#else
    #define HMC_TURN_POLICY_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum hmc_turn_policy_mode {
    HMC_LEGACY = 0,
    HMC_SUPPRESS = 1,
    HMC_FLOOR = 2
};

/*
 * Simulation-only comparison of low-speed in-place turn policies. The input
 * linear velocity is in m/s; angular velocity, deadzone, and result are rad/s.
 * At abs(linear) <= 1e-12 and 0 < abs(angular) < deadzone, SUPPRESS returns
 * zero and FLOOR returns the signed deadzone. Otherwise the angular input is
 * unchanged. A zero deadzone disables this adjustment. Non-finite arguments,
 * a negative deadzone, or an unknown policy return NaN.
 */
HMC_TURN_POLICY_API double hmc_turn_policy(int policy, double linear, double angular, double deadzone);

#ifdef __cplusplus
}
#endif

#endif
