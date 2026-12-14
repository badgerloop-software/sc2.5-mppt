# MPPT Firmware Change Log

## Unreleased — control fixes and documentation

Tested by running the firmware source against a simulated panel and battery. Not
yet tested on hardware.

### Fixed

- **String overvoltage cutoff could never trigger.** `V_MAX` was 110 V, but the
  voltage reading saturates at 104.2 V. `V_MAX` is now 100 V and `V_TARGET_MAX`
  is 95 V, down from 105 V. A build with `V_MAX` beyond the sensor range fails.
- **SafeCharge stopped short of maximum power in low light.** The "at maximum
  power" band was a fixed 0.05 A/V, larger than the signal in weak sun. It is
  now 5 percent of `I/V`.
- **SafeCharge did not resume after a full battery.** The voltage target rose
  without limit while shedding power, and open circuit was mistaken for maximum
  power. The target now stays within 5 V of the measured voltage, and an open
  circuit string steps down.
- **The PID could stick at zero duty.** The integrator windup protection in the
  library assumes a positive gain. The PID input is now mirrored, which allows a
  positive `P_TERM`. The response is otherwise unchanged.
- **Duty cycle was rounded to whole percentages.** One percent moved a string by
  more than 1 V. The resolution is now 0.125 percent.
- **P&O reset itself about every 6 seconds.** The stuck-duty checks compared a
  percentage with a fraction.

- **The capacitor discharge was on from power-up.** PB_1 was driven high, which
  on the Car 2.5 board connects 2.5 kohm across the battery output. It is now
  held low. Set `DISCHARGE_CAPS_OFF` to `HIGH` for a board with the opposite logic.
- **String temperatures were not temperatures.** The firmware read PA_0 as a
  thermistor, but it is the battery current sensor. The board has no thermistor.
  Temperature is no longer sent over CAN or printed, so IDs 0x404, 0x409 and 0x40E
  are unused.
- **A BMS limit of zero took about a minute to act.** Power was only stepped
  down. The converters now switch off at the next 100 ms update.
- **Charging continued after BMS messages stopped.** The last values stayed in
  use. Charging now stops after 5 s without 0x101 or 0x103. A board that has never
  received them still runs.
- **The converters switched on and off at the 118.8 V cutoff.** Charging now
  restarts only below 117.5 V, with a soft start.
- **The charge current ceiling exceeded the board fuse.** It was 34 A, from the
  40 A pack fuse. It is now 12.75 A, from the 15 A fuse on each board.

### Changed

- **The default algorithm is now P&O.** It was SafeCharge.
- **P&O now tapers at 118.2 V and enforces the charge current limit.** Both
  algorithms use the same checks.
- The charge current is now measured by the battery current sensor. The previous
  estimate from string power is used when it is higher.
- Voltage and current readings are now the average of 16 samples.
- All source files follow the documentation style in `README.md`.
- Removed commented-out code and constants that nothing used.
- Added cppcheck settings to `platformio.ini`, run with `pio check`.

### Corrections to the entry below

- The default algorithm in that version was SafeCharge, not P&O.
- The battery limits are 118.2 V and 118.8 V, not 121.2 V and 121.8 V.

## Unreleased — selectable charge algorithm + per-board config robustness

### New features

**1. Selectable charge algorithm**
- Added `MpptAlgo` enum (`PerturbObserve`, `SafeCharge`), a `volatile activeAlgo`
  selector, and `setMpptAlgo()` (resets PIDs on switch). `mpptUpdate()` dispatches
  to the chosen algorithm.
- Compile-time default via `DEFAULT_MPPT_ALGO` in `const.h` — **defaults to the
  existing P&O**, so on-car behavior is unchanged until you opt in. Runtime switch
  also possible.
- Files: `include/mppt.h`, `src/mppt.cpp`, `include/const.h`.

**2. Algorithm 2 — Incremental Conductance MPPT with CC–CV battery limiting**
  (`src/mppt.cpp`)
- Tracks panel MPP via incremental conductance (`dI/dV` vs `-I/V`, with deadband).
- **CV taper** at `battVolt >= 121.2V` (4.18 V/cell), **CC backoff** above
  `min(BMS limit, 34A)`, **hard stop** (converters off) if boost disabled or
  `battVolt >= 121.8V` (4.20 V/cell). Limits shed power by pushing array voltage
  toward Voc.
- No temperature cutoff (charge current is small vs. cell rating).

**3. Battery-safety constants** (`include/const.h`)
- New block derived from 29S10P INR21700-50S + 40A fuse: `V_BATT_MAX`, `V_BATT_CV`,
  `I_CHG_MAX_FUSE` (85% of fuse), plus tunables `INCCOND_STEP`, `INCCOND_DEADBAND`,
  `CC_CV_BACKOFF_STEP`. Centralized for easy tuning.

### Per-board string configuration (2-board / 5-string setup)

**4. `NUM_ARRAYS` is now the only knob to change between boards.**
- Previously, setting `NUM_ARRAYS` to 2 would **fail to compile** (hardcoded
  3-element initializers). Fixed:
  - `arrayPins` entries 2 & 3 now `#if NUM_ARRAYS >= 2/3` guarded
    (`src/IOManagement.cpp`).
  - `targetVoltage`/`targetVoltage_C` zero-filled, seeded to `INIT_VOLT` in
    `initMPPT()` (`src/mppt.cpp`).
  - P&O statics (`stepSize`, `stepSize_C`) seeded via loop instead of brace lists
    (`src/mppt.cpp`).
- Added a prominent PER-BOARD CONFIG banner at `NUM_ARRAYS` (`include/const.h`).
- Verified by building at both `NUM_ARRAYS=3` and `=2` — both succeed
  (RAM 4.1% -> 3.8%, confirming arrays resize).

### Bug fixes

**5.** P&O constant-current branch used `arrayData[0].voltage` for every array
  -> now `arrayData[i]` (`src/mppt.cpp`).
**6.** SOC-based mode switch in `updateData()` now only runs under P&O — otherwise
  it forced the converters off underneath the safe-charge algo
  (`src/IOManagement.cpp`).
**7.** `DEBUG_PRINT==2` read `arrayData[2]` unconditionally (out-of-bounds on a
  2-string board) and passed the `targetVoltage` array where a float was expected
  (UB). Debug printer and CSV header now loop over `NUM_ARRAYS`; `DEBUG_PRINT==1`
  target-voltage print fixed to `targetVoltage[0]` (`src/main.cpp`).

### Open items (NOT changed — assigned to follow-up owner)

- **CAN ID collision between the two boards.** Both boards transmit on the same IDs
  (0x400–0x416). On a shared bus the 2-string and 3-string boards overwrite each
  other, and `format.json` only defines 3 strings total (not 5). Likely needs a
  per-board CAN ID offset and a 5-string data-format spec. Left alone pending bus
  architecture decision.
- Stale `// offset by 3*i` comment in `canMppt.cpp` (code correctly uses `5*i`).

### Notes

- `embedded-pio` submodule must be initialized to build
  (`git submodule update --init`).
- Algorithm 2 is **not bench-tested** — constants/steps need hardware validation
  before charging a real pack.
