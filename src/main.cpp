/**
 * @file    main.cpp
 * @brief   Firmware entry point: startup sequence, CAN traffic, debug output.
 *
 * Converter control does not run here. Both control loops run from timer
 * interrupts, started by initData() and initMPPT().
 */

#include <Arduino.h>

#include "canMppt.h"
#include "const.h"
#include "IOManagement.h"
#include "mppt.h"
#include "adc.h"

// =============================================================================
// State
// =============================================================================

int counter;                ///< Main-loop passes since the last dashboard print
CANMPPT canBus(CAN1, DEF);  ///< CAN interface

// =============================================================================
// Debug output
// =============================================================================

#if DEBUG_PRINT == 1
/**
 * @brief   Prints a dashboard of every string and the battery.
 */
void debugPrint() {
    printf("\033[2J\033[1;1H");
    for (int i = 0; i < NUM_ARRAYS; i++) {
        printf("Array %i\nVoltage %5.2fV\t\tCurrent %5.2fA\n"
               "Power %5.2fW\t\tDuty Cycle %.4f\n",
               i + 1, arrayData[i].voltage, arrayData[i].current,
               arrayData[i].curPower, arrayData[i].dutyCycle);
    }
    printf("Boost enable: %i\nBattery Voltage: %5.2f\n", boostEnabled,
           battVolt);
    printf("Mode: %s\n", (bool)chargeMode ? "MPPT" : "Current");
    printf("Current Limit: %f\n", packChargeCurrentLimit);
    printf("Target Voltage: %f\n", targetVoltage[0]);
    printf("Output Current: %f\n", outputCurrent);
}
#elif DEBUG_PRINT == 2
/**
 * @brief   Prints one CSV row. The column header is printed by setup().
 */
void debugPrint() {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        printf("%5.2f,%5.2f,", arrayData[i].voltage, arrayData[i].current);
    }
    printf("%5.2f,%5.2f\n", battVolt, targetVoltage[0]);
}
#elif DEBUG_PRINT == 3
/**
 * @brief   Prints one status line for each string.
 */
void debugPrint() {
    for (int i = 0; i < NUM_ARRAYS; i++) {
        printf("Arr %d -> V: %5.2f || targetV_C: %5.2f || I: %5.2f || "
               "Out_I: %5.2f || P: %5.2f || PWM: %5.2f || targetV: %5.2f || "
               "BoostEn: %i || battV: %5.2f || Mode: %s || errorV: %5.2f\n",
               i + 1, arrayData[i].voltage, targetVoltage_C[i],
               arrayData[i].current, outputCurrent, arrayData[i].curPower,
               arrayData[i].dutyCycle, targetVoltage[i], boostEnabled, battVolt,
               (bool)chargeMode ? "MPPT" : "Current",
               targetVoltage[i] - arrayData[i].voltage);
    }
    printf("-----------------------------------------------------"
           "-----------------------------------------------------\n");
}
#endif

// =============================================================================
// Arduino entry points
// =============================================================================

/**
 * @brief   Runs once at power-up.
 */
void setup() {
    // Drive the PWM pins low before anything else. A floating gate-drive input
    // can hold a converter switch on and saturate its inductor.
    pinMode(PWM_OUT_1, OUTPUT);
    digitalWrite(PWM_OUT_1, LOW);
    pinMode(PWM_OUT_2, OUTPUT);
    digitalWrite(PWM_OUT_2, LOW);
    pinMode(PWM_OUT_3, OUTPUT);
    digitalWrite(PWM_OUT_3, LOW);

    pinMode(DISCHARGE_CAPS_PIN, OUTPUT);
    digitalWrite(DISCHARGE_CAPS_PIN, DISCHARGE_CAPS_OFF);
    pinMode(OV_FAULT_RST_PIN, OUTPUT);
    digitalWrite(OV_FAULT_RST_PIN, LOW);

#if DEBUG_PRINT == 2
    for (int i = 0; i < NUM_ARRAYS; i++) {
        printf("voltage%d,current%d,", i, i);
    }
    printf("battVolt,targVolt\n");
#endif

    // Order matters: the inner loop needs the ADC, and the outer loop needs the
    // inner loop.
    Serial.begin(115200);
    initADC(ADC1);
    initData();
    initMPPT();
}

/**
 * @brief   Runs repeatedly: prints debug output and services the CAN bus.
 */
void loop() {
#if DEBUG_PRINT == 3
    debugPrint();
#elif DEBUG_PRINT == 1
    // Refresh the dashboard about every 200 ms.
    if (counter >= (200 / DATA_SEND_PERIOD)) {
        debugPrint();
        counter = 0;
    }
    counter++;
#endif

    canBus.sendMPPTData();
    canBus.runQueue(DATA_SEND_PERIOD);
}
