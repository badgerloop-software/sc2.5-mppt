/**
 * @file    IOManagement.cpp
 * @brief   Inner control loop: sensor inputs, PID voltage control and PWM.
 *
 * Each string has a boost converter whose output is held near the battery
 * voltage. Raising the duty cycle therefore lowers the string voltage:
 *
 *     V_string = V_battery * (1 - duty)
 */

#include "IOManagement.h"
#include "mppt.h"

void completeOVFaultReset();

// =============================================================================
// Hardware resources
// =============================================================================

/// Hardware and controller assigned to one string.
struct ArrayPins {
    uint32_t voltChannel;     ///< ADC channel for string voltage
    INA281Driver currPin;     ///< Current sense amplifier
    PID pidController;        ///< String voltage controller
    PinName pwmPin;           ///< PWM output pin
    uint32_t channel;         ///< Timer channel, set by initData()
    HardwareTimer* pwmTimer;  ///< PWM timer, set by initData()
};

/// One entry per string. NUM_ARRAYS selects how many are compiled in.
ArrayPins arrayPins[NUM_ARRAYS] = {
    {
        VOLT_CHANNEL_1,
        INA281Driver(CURR_PIN_1, INA_SHUNT_R),
        PID(P_TERM, I_TERM, D_TERM, PID_UPDATE_PERIOD),
        PWM_OUT_1,
    },
#if NUM_ARRAYS >= 2
    {
        VOLT_CHANNEL_2,
        INA281Driver(CURR_PIN_2, INA_SHUNT_R),
        PID(P_TERM, I_TERM, D_TERM, PID_UPDATE_PERIOD),
        PWM_OUT_2,
    },
#endif
#if NUM_ARRAYS >= 3
    {
        VOLT_CHANNEL_3,
        INA281Driver(CURR_PIN_3, INA_SHUNT_R),
        PID(P_TERM, I_TERM, D_TERM, PID_UPDATE_PERIOD),
        PWM_OUT_3,
    }
#endif
};

STM32TimerInterrupt dataUpdater(TIM2);          ///< Inner-loop timer
STM32TimerInterrupt ovFaultResetDelayer(TIM7);  ///< Fault reset pulse timer

// =============================================================================
// State
// =============================================================================

volatile ArrayData arrayData[NUM_ARRAYS];
volatile float battVolt;
volatile bool boostEnabled;
volatile ChargeMode chargeMode = ChargeMode::CONST_CURR;

// Values used until the first BMS message arrives. The state of charge starts
// below the P&O cutoff so that a board without CAN still tracks. Change it to
// 100 to keep P&O off until the BMS reports.
volatile float packSOC = 50;
volatile float packChargeCurrentLimit = 10;
volatile float packCurrent = 0;
volatile float outputCurrent = 0;
volatile uint32_t packStatusTime = 0;
volatile uint32_t chargeLimitTime = 0;
volatile bool batteryCutoff = false;

// =============================================================================
// Local helpers
// =============================================================================

/**
 * @brief   Reads an ADC channel and averages ADC_AVG_SAMPLES samples.
 * @param   channel  ADC channel.
 * @return  Average reading, 0 to 1 of full scale. [fraction]
 */
static float readAveraged(uint32_t channel) {
    float sum = 0;
    for (int n = 0; n < ADC_AVG_SAMPLES; n++) {
        sum += readADC(channel);
    }
    return sum / ADC_AVG_SAMPLES;
}

/**
 * @brief   Reads a current amplifier and averages ADC_AVG_SAMPLES samples.
 * @param   sensor  Current amplifier.
 * @return  Average current. [A]
 */
static float readAveraged(INA281Driver& sensor) {
    float sum = 0;
    for (int n = 0; n < ADC_AVG_SAMPLES; n++) {
        sum += sensor.readCurrent();
    }
    return sum / ADC_AVG_SAMPLES;
}

/**
 * @brief   Mirrors a voltage within the PID input range.
 *
 * More duty lowers the string voltage, so the loop is reverse acting. The PID
 * library prevents integrator windup only when the gain is positive. Mirroring
 * both the target and the measurement reverses the action while keeping a
 * positive gain. Every voltage passed to the PID must go through this function.
 *
 * @param   voltage  Target or measured string voltage. [V]
 * @return  Mirrored value for the PID. [V]
 */
static float pidMirror(float voltage) {
    return PID_IN_MIN + PID_IN_MAX - voltage;
}

/**
 * @brief   Sets the converter duty cycle of one string.
 *
 * HardwareTimer::setPWM() accepts whole percentages only, and 1 percent moves
 * the string by more than 1 V. Writing the compare value directly gives the
 * full timer resolution, 0.125 percent at 80 MHz and 100 kHz.
 *
 * @param   array    String index, 0 to NUM_ARRAYS - 1.
 * @param   percent  Duty cycle. [percent]
 */
static void setDutyCycle(uint8_t array, float percent) {
    uint32_t compare = (uint32_t)(percent / 100.0f * 65535.0f);
    arrayPins[array].pwmTimer->setCaptureCompare(
        arrayPins[array].channel, compare, RESOLUTION_16B_COMPARE_FORMAT);
}

/**
 * @brief   Reports whether a BMS message has stopped arriving.
 *
 * A message that has never arrived is not late, so that a board without CAN
 * still runs on the bench.
 *
 * @param   lastTime  Arrival time of the last message, or zero if none. [ms]
 */
static bool isBmsMessageLate(uint32_t lastTime) {
    return lastTime != 0 && millis() - lastTime > BMS_TIMEOUT;
}

/**
 * @brief   Updates batteryCutoff from the battery voltage and the BMS.
 *
 * Charging stops at V_BATT_MAX and stays off until V_BATT_RESUME. It also
 * stops while the BMS limit is zero or while BMS messages are late.
 */
static void updateBatteryCutoff() {
    static bool overVoltage = false;

    if (battVolt >= V_BATT_MAX) {
        overVoltage = true;
    } else if (battVolt < V_BATT_RESUME) {
        overVoltage = false;
    }

    batteryCutoff = overVoltage || packChargeCurrentLimit < CHG_LIMIT_OFF
                    || isBmsMessageLate(packStatusTime)
                    || isBmsMessageLate(chargeLimitTime);
}

// =============================================================================
// Inner loop
// =============================================================================

/**
 * @brief   Reads every sensor and updates every converter.
 *
 * Called from the inner-loop timer every IO_UPDATE_PERIOD.
 */
void updateData() {
    static bool lastRunning = false;
    float totalPower = 0;

    for (int i = 0; i < NUM_ARRAYS; i++) {
        arrayData[i].voltage = readAveraged(arrayPins[i].voltChannel) * V_SCALE;
        arrayData[i].current = readAveraged(arrayPins[i].currPin);
        arrayData[i].curPower = arrayData[i].voltage * arrayData[i].current;
        totalPower += arrayData[i].curPower;
    }

    battVolt = readAveraged(BATTERY_VOLT_CHANNEL) * BATT_V_SCALE;

    // Ignore very low battery readings, which would give a false current.
    float estimated = (battVolt > 2.0f) ? totalPower / battVolt : 0.0f;

    // Use the higher value, so that a failed sensor cannot hide a high current.
    float sensorVolt = readAveraged(BATTERY_CURR_CHANNEL) * ADC_VREF;
    float measured = (sensorVolt - BATT_I_ZERO) * BATT_I_SCALE;
    outputCurrent = fmaxf(measured, estimated);

    boostEnabled = digitalRead(BOOST_ENABLED_PIN);
    updateBatteryCutoff();

    // P&O stops charging by state of charge. SafeCharge sets the mode itself.
    if (activeAlgo == MpptAlgo::PerturbObserve) {
        chargeMode = (packSOC < 98 && !batteryCutoff) ? ChargeMode::MPPT
                                                      : ChargeMode::CONST_CURR;
    }

    bool running =
        boostEnabled && !batteryCutoff && chargeMode == ChargeMode::MPPT;

    // Soft start: begin just below the present voltage to limit inrush current.
    if (running && !lastRunning) {
        for (int i = 0; i < NUM_ARRAYS; i++) {
            targetVoltage[i] = arrayData[i].voltage - 0.5f;
            setArrayVoltOut(targetVoltage[i], i);
            resetArrayPID(i);
        }
    }
    lastRunning = running;

    for (int i = 0; i < NUM_ARRAYS; i++) {
        if (!running || arrayData[i].voltage > V_MAX) {
            // dutyCycle keeps its last value, so telemetry does not show 0.
            setDutyCycle(i, 0);
        } else {
            PID& pid = arrayPins[i].pidController;
            pid.setProcessValue(pidMirror(arrayData[i].voltage));
            arrayData[i].dutyCycle = pid.compute() * 100;
            setDutyCycle(i, arrayData[i].dutyCycle);
        }
    }
}

// =============================================================================
// Initialization
// =============================================================================

void initData() {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        PID& pid = arrayPins[i].pidController;
        pid.setInputLimits(PID_IN_MIN, PID_IN_MAX);
        pid.setOutputLimits(PWM_DUTY_MIN, PWM_DUTY_MAX);
        pid.setMode(AUTO_MODE);
        pid.setSetPoint(pidMirror(INIT_VOLT));

        // Start the PWM at zero duty. Only the compare value changes later.
        PinName pin = arrayPins[i].pwmPin;
        TIM_TypeDef* timer = (TIM_TypeDef*)pinmap_peripheral(pin, PinMap_PWM);
        uint32_t function = pinmap_function(pin, PinMap_PWM);
        arrayPins[i].pwmTimer = new HardwareTimer(timer);
        arrayPins[i].channel = STM_PIN_CHANNEL(function);
        arrayPins[i].pwmTimer->setPWM(arrayPins[i].channel, pin, PWM_FREQ, 0);
    }

    pinMode(BOOST_ENABLED_PIN, INPUT);
    pinMode(OV_FAULT_RST_PIN, OUTPUT);
    pinMode(DISCHARGE_CAPS_PIN, OUTPUT);
    digitalWrite(OV_FAULT_RST_PIN, LOW);
    digitalWrite(DISCHARGE_CAPS_PIN, DISCHARGE_CAPS_OFF);

    if (dataUpdater.attachInterruptInterval(IO_UPDATE_PERIOD, updateData)) {
        printf("starting dataUpdater timer\n");
    } else {
        printf("problem starting dataUpdater timer\n");
    }
}

// =============================================================================
// PID control
// =============================================================================

void resetPID() {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        resetArrayPID(i);
    }
}

void resetArrayPID(uint8_t array) {
    arrayPins[array].pidController.reset();
}

void setVoltOut(float voltage) {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        setArrayVoltOut(voltage, i);
    }
}

void setArrayVoltOut(float voltage, uint8_t array) {
    if (voltage > V_TARGET_MAX) voltage = V_TARGET_MAX;
    arrayPins[array].pidController.setSetPoint(pidMirror(voltage));
}

// =============================================================================
// CAN-commanded outputs
// =============================================================================

/**
 * @brief   Ends the fault reset pulse. Called from the pulse timer.
 */
void completeOVFaultReset() {
    digitalWrite(OV_FAULT_RST_PIN, LOW);
    ovFaultResetDelayer.stopTimer();
}

void clearOVFaultReset(uint8_t value) {
    digitalWrite(OV_FAULT_RST_PIN, value);
    ovFaultResetDelayer.attachInterruptInterval(OV_FAULT_RST_PERIOD,
                                                completeOVFaultReset);
}

void setCapDischarge(uint8_t value) {
    digitalWrite(DISCHARGE_CAPS_PIN, value);
}
