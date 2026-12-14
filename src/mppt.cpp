/**
 * @file    mppt.cpp
 * @brief   Outer control loop: charge algorithms and their dispatcher.
 *
 * The outer loop chooses a voltage target for each string. The inner loop in
 * IOManagement.cpp then adjusts the converter duty cycle to reach that target.
 */

#include "mppt.h"
#include <math.h>

void mpptUpdate();

// =============================================================================
// State
// =============================================================================

STM32Timer mpptUpdater(TIM6);  ///< Outer-loop timer

volatile float targetVoltage[NUM_ARRAYS] = {0};
volatile float targetVoltage_C[NUM_ARRAYS] = {0};

volatile MpptAlgo activeAlgo = (DEFAULT_MPPT_ALGO == MPPT_ALGO_SAFE_CHARGE)
                                   ? MpptAlgo::SafeCharge
                                   : MpptAlgo::PerturbObserve;

// =============================================================================
// Battery limits
// =============================================================================

/**
 * @brief   Reports whether the battery needs less charging power.
 *
 * True at V_BATT_CV or at the charge current limit, which is the lower of the
 * BMS limit and I_CHG_MAX_FUSE.
 *
 * @warning The current limit is compared with the output of this board only.
 *          Two boards charging one pack can together exceed the BMS limit.
 */
static bool atBatteryLimit() {
    float iLimit = fminf(packChargeCurrentLimit, I_CHG_MAX_FUSE);
    return battVolt >= V_BATT_CV || outputCurrent >= iLimit;
}

// =============================================================================
// Perturb and Observe
// =============================================================================

/**
 * @brief   Runs one Perturb and Observe update for every string.
 *
 * Steps the voltage of each string and reverses direction when power falls. A
 * string held at a duty cycle limit is moved away by MOVE_VOLTAGE.
 *
 * At a battery limit, every string is stepped toward open circuit instead,
 * which reduces the power delivered. updateData() holds the converters off
 * while batteryCutoff is set and by state of charge.
 */
static void mpptUpdatePO() {
    static float oldPower[NUM_ARRAYS] = {0};
    static float stepSize[NUM_ARRAYS];
    static float stepSize_C[NUM_ARRAYS];
    static int zeroDutyCounter[NUM_ARRAYS] = {0};
    static int maxDutyCounter[NUM_ARRAYS] = {0};
    static bool stepsSeeded = false;

    if (!stepsSeeded) {
        for (int i = 0; i < NUM_ARRAYS; i++) {
            stepSize[i] = INIT_VOLT_STEP;
            stepSize_C[i] = INIT_VOLT_STEP;
        }
        stepsSeeded = true;
    }

    // Constant-current mode. The targets computed here have no effect at
    // present, because updateData() holds the converters off in this mode.
    if (chargeMode == ChargeMode::CONST_CURR) {
        bool decreasePower = (packCurrent >= packChargeCurrentLimit);
        for (int i = 0; i < NUM_ARRAYS; i++) {
            // Reverse if the last step moved power in the wrong direction.
            if ((decreasePower && oldPower[i] < arrayData[i].curPower)
                || (oldPower[i] > arrayData[i].curPower)) {
                stepSize_C[i] *= -1;
            }

            targetVoltage_C[i] = arrayData[i].voltage + stepSize_C[i];
            if (targetVoltage_C[i] <= 0) targetVoltage_C[i] = 0.01;
            setArrayVoltOut(targetVoltage_C[i], i);

            oldPower[i] = arrayData[i].curPower;
        }
        return;
    }

    if (atBatteryLimit()) {
        for (int i = 0; i < NUM_ARRAYS; i++) {
            targetVoltage[i] = arrayData[i].voltage + CC_CV_BACKOFF_STEP;
            setArrayVoltOut(targetVoltage[i], i);

            // Resume by stepping down, toward more power. Low duty is expected
            // here, so it must not count as stuck.
            stepSize[i] = INIT_VOLT_STEP;
            oldPower[i] = 0;
            zeroDutyCounter[i] = 0;
            maxDutyCounter[i] = 0;
        }
        return;
    }

    for (int i = 0; i < NUM_ARRAYS; i++) {
        // Step from the measured voltage, not from the previous target.
        targetVoltage[i] = arrayData[i].voltage;

        // Stuck at minimum duty: move to a lower voltage.
        if (arrayData[i].dutyCycle < PWM_DUTY_MIN * 100 + DUTY_STUCK_MARGIN) {
            zeroDutyCounter[i]++;
            if (zeroDutyCounter[i] > MAX_STUCK_CYCLES) {
                zeroDutyCounter[i] = 0;
                targetVoltage[i] = arrayData[i].voltage - MOVE_VOLTAGE;
                resetArrayPID(i);
            }
        } else {
            zeroDutyCounter[i] = 0;
        }

        // Stuck at maximum duty: move to a higher voltage.
        if (arrayData[i].dutyCycle > PWM_DUTY_MAX * 100 - DUTY_STUCK_MARGIN) {
            maxDutyCounter[i]++;
            if (maxDutyCounter[i] > MAX_STUCK_CYCLES) {
                maxDutyCounter[i] = 0;
                targetVoltage[i] = arrayData[i].voltage + MOVE_VOLTAGE;
                resetArrayPID(i);
            }
        } else {
            maxDutyCounter[i] = 0;
        }

        // Reverse direction if the last step reduced power.
        if (arrayData[i].curPower < oldPower[i]) {
            stepSize[i] *= -1;
        }

        targetVoltage[i] += stepSize[i];
        if (targetVoltage[i] <= 0) targetVoltage[i] = 0.01;
        setArrayVoltOut(targetVoltage[i], i);

        oldPower[i] = arrayData[i].curPower;
    }
}

// =============================================================================
// SafeCharge
// =============================================================================

/**
 * @brief   Chooses the next tracking step by incremental conductance.
 *
 * At maximum power, dI/dV = -I/V. The sum dI/dV + I/V is therefore positive
 * below the maximum power voltage and negative above it.
 *
 * @param   V   Measured string voltage. [V]
 * @param   I   Measured string current. [A]
 * @param   dV  Voltage change since the previous update. [V]
 * @param   dI  Current change since the previous update. [A]
 * @return  Voltage step to apply to the target. [V]
 */
static float incCondStep(float V, float I, float dV, float dI) {
    // Open circuit lies above the maximum power voltage. The slope is zero
    // here, so without this check the string would appear to be at its peak.
    if (I < OPEN_CIRCUIT_CURRENT) return -INCCOND_STEP;

    // Constant voltage: a change in current indicates a change in sunlight.
    if (fabsf(dV) < INCCOND_MIN_DV) {
        if (fabsf(dI) < INCCOND_MIN_DI) return 0.0f;
        return (dI > 0.0f) ? INCCOND_STEP : -INCCOND_STEP;
    }

    float cond = I / V;
    float error = dI / dV + cond;
    float deadband = INCCOND_DEADBAND_FRAC * cond;

    if (error > deadband) return INCCOND_STEP;
    if (error < -deadband) return -INCCOND_STEP;
    return 0.0f;
}

/**
 * @brief   Runs one SafeCharge update for every string.
 *
 * Tracks maximum power until a battery limit is reached:
 *   - At V_BATT_CV or the charge current limit, the string voltage is raised
 *     toward open circuit, which reduces the power delivered.
 *   - While batteryCutoff is set, or with boost disabled, the converters
 *     are held off.
 *
 * atBatteryLimit() defines the taper and current limits.
 */
static void mpptUpdateSafeCharge() {
    static float prevV[NUM_ARRAYS] = {0};
    static float prevI[NUM_ARRAYS] = {0};

    // updateData() forces zero duty while the mode is CONST_CURR.
    if (!boostEnabled || batteryCutoff) {
        chargeMode = ChargeMode::CONST_CURR;
        return;
    }
    chargeMode = ChargeMode::MPPT;

    bool limiting = atBatteryLimit();

    for (int i = 0; i < NUM_ARRAYS; i++) {
        float V = arrayData[i].voltage;
        float I = arrayData[i].current;

        float step = limiting ? CC_CV_BACKOFF_STEP
                              : incCondStep(V, I, V - prevV[i], I - prevI[i]);
        float target = targetVoltage[i] + step;

        // Keep the target close to the measured voltage. Otherwise it drifts
        // away while the string cannot follow, which delays later recovery.
        target = fminf(target, V + TARGET_LEAD_MAX);
        target = fmaxf(target, V - TARGET_LEAD_MAX);
        target = fminf(target, V_TARGET_MAX);
        target = fmaxf(target, 0.01f);

        targetVoltage[i] = target;
        setArrayVoltOut(target, i);

        prevV[i] = V;
        prevI[i] = I;
    }
}

// =============================================================================
// Dispatch and initialization
// =============================================================================

/**
 * @brief   Runs the selected algorithm. Called from the outer-loop timer.
 */
void mpptUpdate() {
    switch (activeAlgo) {
        case MpptAlgo::SafeCharge:
            mpptUpdateSafeCharge();
            break;
        case MpptAlgo::PerturbObserve:
        default:
            mpptUpdatePO();
            break;
    }
}

void setMpptAlgo(MpptAlgo algo) {
    activeAlgo = algo;
    resetPID();
}

void initMPPT() {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        targetVoltage[i] = INIT_VOLT;
        targetVoltage_C[i] = INIT_VOLT;
    }

    if (mpptUpdater.attachInterruptInterval(MPPT_UPDATE_PERIOD, mpptUpdate)) {
        printf("starting MPPT timer\n");
    } else {
        printf("ERROR: couldn't start MPPT timer\n");
    }
}
