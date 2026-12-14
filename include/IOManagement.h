/**
 * @file    IOManagement.h
 * @brief   Inner control loop: sensor inputs, PID voltage control and PWM.
 */

#ifndef __IO_MANAGEMENT_H__
#define __IO_MANAGEMENT_H__

#include "const.h"
#include "pid.h"
#include "adc.h"
#include "ina281.h"
#include "STM32TimerInterrupt_Generic.h"

// =============================================================================
// Types
// =============================================================================

/// Measurements and converter state of one solar string.
typedef struct ArrayData {
    float dutyCycle = 0;  ///< Last commanded duty cycle, 0 to 72. [percent]
    float voltage = 0;    ///< String voltage. [V]
    float current = 0;    ///< String current. [A]
    float curPower = 0;   ///< String power. [W]
} ArrayData;

/// Converter operating mode. The values are transmitted over CAN.
enum class ChargeMode : bool {
    CONST_CURR,  ///< Converters held off
    MPPT         ///< Converters regulating
};

// =============================================================================
// Shared state
// =============================================================================

/// Latest measurements of each string.
extern volatile ArrayData arrayData[NUM_ARRAYS];

/// Battery voltage. [V]
extern volatile float battVolt;

/// State of the boost enable switch.
extern volatile bool boostEnabled;

/// Present converter operating mode.
extern volatile ChargeMode chargeMode;

/// Battery state of charge, received over CAN. [percent]
extern volatile float packSOC;

/// Derated charge current limit, received over CAN. [A]
extern volatile float packChargeCurrentLimit;

/// Arrival time of the last pack status message, 0x101. Zero if none. [ms]
extern volatile uint32_t packStatusTime;

/// Arrival time of the last charge limit message, 0x103. Zero if none. [ms]
extern volatile uint32_t chargeLimitTime;

/// True while the battery must not be charged. See updateBatteryCutoff().
extern volatile bool batteryCutoff;

/// Net battery current, received over CAN: solar input less motor draw. [A]
extern volatile float packCurrent;

/// Current from this board into the battery. [A]
/// The higher of the sensor reading and the estimate from string power.
extern volatile float outputCurrent;

// =============================================================================
// Functions
// =============================================================================

/**
 * @brief   Configures the PID controllers, PWM and pins, then starts the loop.
 * @note    Call after initADC(). Measurements update automatically afterwards.
 */
void initData();

/**
 * @brief   Clears the PID integrator of every string.
 */
void resetPID();

/**
 * @brief   Clears the PID integrator of one string.
 * @param   array  String index, 0 to NUM_ARRAYS - 1.
 */
void resetArrayPID(uint8_t array);

/**
 * @brief   Sets the same voltage target for every string.
 * @param   voltage  Target, limited to V_TARGET_MAX. [V]
 */
void setVoltOut(float voltage);

/**
 * @brief   Sets the voltage target of one string.
 * @param   voltage  Target, limited to V_TARGET_MAX. [V]
 * @param   array    String index, 0 to NUM_ARRAYS - 1.
 */
void setArrayVoltOut(float voltage, uint8_t array);

/**
 * @brief   Drives the overvoltage fault reset line, then returns it low.
 * @param   value  Level to hold for OV_FAULT_RST_PERIOD.
 */
void clearOVFaultReset(uint8_t value);

/**
 * @brief   Sets the output capacitor discharge line.
 * @param   value  Level to drive. High discharges the capacitors.
 */
void setCapDischarge(uint8_t value);

#endif  // __IO_MANAGEMENT_H__
