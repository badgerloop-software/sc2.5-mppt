/**
 * @file    mppt.h
 * @brief   Outer control loop: selects the operating voltage of each string.
 */

#ifndef __MPPT_H__
#define __MPPT_H__

#include "const.h"
#include "IOManagement.h"
#include "STM32TimerInterrupt_Generic.h"

// =============================================================================
// Types
// =============================================================================

/// Charge algorithms available to the outer loop.
enum class MpptAlgo : uint8_t {
    PerturbObserve,  ///< Perturb and Observe with battery limiting
    SafeCharge       ///< Incremental conductance with battery limiting
};

// =============================================================================
// Shared state
// =============================================================================

/// Voltage target of each string while tracking. [V]
extern volatile float targetVoltage[NUM_ARRAYS];

/// Voltage target of each string in P&O constant-current mode. [V]
extern volatile float targetVoltage_C[NUM_ARRAYS];

/// Algorithm currently in use. Change it with setMpptAlgo().
extern volatile MpptAlgo activeAlgo;

// =============================================================================
// Functions
// =============================================================================

/**
 * @brief   Switches the charge algorithm and clears every PID integrator.
 * @param   algo  Algorithm to run from the next outer-loop update.
 */
void setMpptAlgo(MpptAlgo algo);

/**
 * @brief   Initializes the voltage targets and starts the outer-loop timer.
 * @note    Call after initData().
 */
void initMPPT();

#endif  // __MPPT_H__
