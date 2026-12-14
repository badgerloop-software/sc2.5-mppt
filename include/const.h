/**
 * @file    const.h
 * @brief   Central configuration: pin map, sensor scaling, limits and tuning.
 *
 * Every value that may need to change between boards, strings or battery packs
 * lives in this file. Units are given in square brackets after each entry.
 */

#ifndef CONST_H
#define CONST_H

// =============================================================================
// Per-board configuration
// =============================================================================

/// Number of solar strings wired to this board, 1 to 3. [count]
/// The car uses two boards: one drives 2 strings and the other drives 3.
/// This is the only value that must change between them.
#define NUM_ARRAYS 3

// =============================================================================
// Loop timing
// =============================================================================

/// Period of the inner loop: sensor reads, PID and PWM update. [us]
#define IO_UPDATE_PERIOD 100000

/// Inner-loop period as required by the PID library. [s]
#define PID_UPDATE_PERIOD ((float)IO_UPDATE_PERIOD / 1000000)

/// Period of the outer loop: charge algorithm update. [us]
#define MPPT_UPDATE_PERIOD (10 * IO_UPDATE_PERIOD)

/// Time spent servicing received CAN messages per main-loop pass. [ms]
#define DATA_SEND_PERIOD 50

/// Time the overvoltage fault reset line is held after a command. [us]
#define OV_FAULT_RST_PERIOD 250000

// =============================================================================
// Debug output
// =============================================================================

/// Serial output format. [selector]
///   0 - Disabled
///   1 - Human-readable dashboard
///   2 - CSV (the header prints, but loop() does not yet print the rows)
///   3 - One status line per string
#define DEBUG_PRINT 3

// =============================================================================
// Pin map: analog inputs
// =============================================================================

/// String voltage inputs. [ADC channel]
#define VOLT_CHANNEL_1 ADC_CHANNEL_11  // PA_6
#define VOLT_CHANNEL_2 ADC_CHANNEL_9   // PA_4
#define VOLT_CHANNEL_3 ADC_CHANNEL_6   // PA_1

/// String current inputs, from the INA281 amplifiers. [ADC channel]
#define CURR_PIN_1 ADC_CHANNEL_12  // PA_7
#define CURR_PIN_2 ADC_CHANNEL_10  // PA_5
#define CURR_PIN_3 ADC_CHANNEL_8   // PA_3

/// Battery current input, from the TMCS1100 sensor. [ADC channel]
#define BATTERY_CURR_CHANNEL ADC_CHANNEL_5  // PA_0, A0

/// Battery voltage input. [ADC channel]
#define BATTERY_VOLT_CHANNEL ADC_CHANNEL_15  // PB_0, D3

// =============================================================================
// Pin map: digital inputs and outputs
// =============================================================================

/// Boost enable switch input. High enables the converters.
#define BOOST_ENABLED_PIN D4  // PB_7

/// Converter gate-drive PWM outputs. All three are channels of TIM1.
#define PWM_OUT_1 PA_9   // D1
#define PWM_OUT_2 PA_10  // D0
#define PWM_OUT_3 PA_8   // D9

/// Outputs commanded over CAN.
#define OV_FAULT_RST_PIN D5    // PB_6
#define DISCHARGE_CAPS_PIN D6  // PB_1

/// Level of DISCHARGE_CAPS_PIN that leaves the output capacitors charged.
/// On the Car 2.5 board, high connects 2.5 kohm across the battery output.
#define DISCHARGE_CAPS_OFF LOW

// =============================================================================
// Sensor scaling
// =============================================================================

/// String voltage at full-scale ADC input, about 104.2 V. [V]
/// Readings saturate here, so no string voltage limit may exceed this value.
constexpr float V_SCALE = (103.3 / 3.3) * 3.33;

/// Battery voltage at full-scale ADC input, about 335.8 V. [V]
constexpr float BATT_V_SCALE = 3.325 * 101;

/// Current shunt resistance for each string. [ohm]
#define INA_SHUNT_R 0.01

/// ADC reference voltage, the full-scale input. [V]
#define ADC_VREF 3.3f

/// Battery current sensor output at zero current. [V]
#define BATT_I_ZERO 0.5f

/// Battery current sensor gain, 200 mV/A. [A/V]
#define BATT_I_SCALE 5.0f

/// Highest battery current the sensor can report, 14 A. [A]
constexpr float BATT_I_MAX = (ADC_VREF - BATT_I_ZERO) * BATT_I_SCALE;

/// ADC samples averaged for each voltage and current reading. [count]
#define ADC_AVG_SAMPLES 16

// =============================================================================
// String voltage limits
// =============================================================================

/// String voltage above which its converter is switched off. [V]
/// Must be below V_SCALE to be measurable, and above the highest open-circuit
/// voltage of the string, or the converter will never start.
#define V_MAX 100.0f

/// Highest string voltage the charge algorithms may request. [V]
#define V_TARGET_MAX 95.0f

static_assert(V_MAX < V_SCALE, "V_MAX must be within the ADC range");
static_assert(V_TARGET_MAX < V_MAX, "V_TARGET_MAX must be below V_MAX");

// =============================================================================
// Battery limits
// =============================================================================
// Pack: 29S10P Samsung INR21700-50S.

/// Battery voltage at which all converters switch off, 4.10 V per cell. [V]
#define V_BATT_MAX 118.8f

/// Battery voltage below which charging restarts after V_BATT_MAX. [V]
/// The gap stops the converters switching on and off at the cutoff.
#define V_BATT_RESUME 117.5f

/// Battery voltage at which power is tapered, 4.08 V per cell. [V]
#define V_BATT_CV 118.2f

/// Rating of the output fuse on each board, F1. [A]
#define BOARD_FUSE_A 15.0f

/// Fraction of the fuse rating available for charging. [ratio]
#define CHG_CURRENT_MARGIN 0.85f

/// Fuse-derived charge current ceiling for one board, 12.75 A. [A]
#define I_CHG_MAX_FUSE (BOARD_FUSE_A * CHG_CURRENT_MARGIN)

static_assert(V_BATT_RESUME < V_BATT_CV, "V_BATT_RESUME must be below taper");
static_assert(I_CHG_MAX_FUSE < BATT_I_MAX,
              "I_CHG_MAX_FUSE must be within the current sensor range");

/// Charge current limit below which charging stops at once. [A]
/// The BMS sends whole amperes, so only a limit of zero is below this value.
#define CHG_LIMIT_OFF 0.5f

/// Time without a BMS message after which charging stops. [ms]
/// Must be longer than the period of BMS messages 0x101 and 0x103.
#define BMS_TIMEOUT 5000

/// Derating applied to the charge current limit sent by the BMS. [ratio]
#define CONST_CURR_SAFETY_MULT 0.9

// =============================================================================
// Inner loop: PID and PWM
// =============================================================================

/// Proportional gain. Positive, because the PID input is mirrored. [ratio]
/// See pidMirror() in IOManagement.cpp.
#define P_TERM 0.7

/// Integral time constant. A smaller value integrates faster. [s]
#define I_TERM 0.2

/// Derivative time constant. [s]
#define D_TERM 0

/// String voltage range mapped onto the PID input. [V]
#define PID_IN_MIN 0
#define PID_IN_MAX 115

/// Duty cycle range available to the PID. [fraction]
#define PWM_DUTY_MIN 0
#define PWM_DUTY_MAX 0.72

/// Converter switching frequency. [Hz]
#define PWM_FREQ 100000

// =============================================================================
// Outer loop: shared settings
// =============================================================================

/// Charge algorithm identifiers.
#define MPPT_ALGO_PO 0
#define MPPT_ALGO_SAFE_CHARGE 1

/// Charge algorithm selected at power-up. [selector]
#define DEFAULT_MPPT_ALGO MPPT_ALGO_PO

/// Voltage target before the first boost enable. [V]
#define INIT_VOLT 9

// =============================================================================
// Outer loop: Perturb and Observe
// =============================================================================

/// Voltage step and initial direction. [V]
#define INIT_VOLT_STEP (-0.5)

/// Distance from a duty limit that counts as stuck at it. [percent]
#define DUTY_STUCK_MARGIN 1.0f

/// Consecutive updates at a duty limit tolerated before moving away. [count]
#define MAX_STUCK_CYCLES 5

/// Voltage jump used to move away from a duty limit. [V]
#define MOVE_VOLTAGE 5

// =============================================================================
// Outer loop: SafeCharge
// =============================================================================
// CC_CV_BACKOFF_STEP also applies to P&O.

/// Voltage step while tracking the maximum power point. [V]
#define INCCOND_STEP 0.3f

/// Width of the "at maximum power" band, as a fraction of I/V. [ratio]
/// Relative, so that tracking accuracy does not depend on sunlight.
#define INCCOND_DEADBAND_FRAC 0.05f

/// Changes smaller than these are treated as no change. [V], [A]
#define INCCOND_MIN_DV 1e-3f
#define INCCOND_MIN_DI 1e-3f

/// Current below which a string is treated as open circuit. [A]
#define OPEN_CIRCUIT_CURRENT 0.05f

/// Voltage step used to shed power at a battery limit. [V]
#define CC_CV_BACKOFF_STEP 0.5f

/// Furthest the target may move from the measured voltage. [V]
#define TARGET_LEAD_MAX 5.0f

#endif  // CONST_H
