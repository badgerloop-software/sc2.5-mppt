# sc2.5-mppt

Firmware for the Car 2.5 maximum power point tracking (MPPT) boards. Each board
controls up to three boost converters, one per solar string, and charges the
battery pack.

> **Status:** Perturb and Observe (P&O), the selected algorithm, has been tested
> in simulation but not on hardware. Bench test it with a current-limited supply
> before charging a pack.

## Contents

- [How it works](#how-it-works)
- [Getting started](#getting-started)
- [Configuration](#configuration)
- [Charge algorithms](#charge-algorithms)
- [Protection](#protection)
- [Pin map](#pin-map)
- [CAN messages](#can-messages)
- [Debug output](#debug-output)
- [Known limitations](#known-limitations)
- [Code checks](#code-checks)
- [Documentation style](#documentation-style)
- [Repository origin](#repository-origin)

## How it works

A solar string delivers its greatest power at one particular voltage, which
changes with sunlight and temperature. Each boost converter sets the voltage of
its string. The battery fixes the converter output voltage, so raising the duty
cycle lowers the string voltage:

```text
V_string = V_battery * (1 - duty)
```

Two control loops run from timer interrupts:

| Loop  | Period | Purpose                                    | Function       |
|-------|--------|--------------------------------------------|----------------|
| Outer | 1 s    | Choose the voltage target for each string  | `mpptUpdate()` |
| Inner | 100 ms | Adjust the duty cycle to reach that target | `updateData()` |

The main loop only prints debug output and services the CAN bus.

### Source files

| File                                        | Contents                         |
|---------------------------------------------|----------------------------------|
| [const.h](include/const.h)                  | All configuration and tuning     |
| [main.cpp](src/main.cpp)                    | Startup, CAN traffic, debugging  |
| [IOManagement.cpp](src/IOManagement.cpp)    | Inner loop: sensors, PID and PWM |
| [mppt.cpp](src/mppt.cpp)                    | Outer loop: charge algorithms    |
| [canMppt.cpp](src/canMppt.cpp)              | CAN message handling             |
| `embedded-pio/`                             | Shared driver library, submodule |

## Getting started

You need [PlatformIO](https://platformio.org/) and access to the `embedded-pio`
repository over SSH. The target is an ST Nucleo-L432KC.

1. Fetch the driver library:

   ```sh
   git submodule update --init
   ```

2. Set `NUM_ARRAYS` in [const.h](include/const.h) to match the board.
3. Build, upload, and open the serial monitor:

   ```sh
   pio run
   pio run --target upload
   pio device monitor --baud 115200
   ```

If linking fails with ``undefined reference to `_write'``, the installed STM32
core is version 3.0.0. Add `-Wl,-u,_write` to `build_flags` in
[platformio.ini](platformio.ini).

## Configuration

All settings are in [const.h](include/const.h), with units. These are the ones
most likely to change:

| Setting             | Default    | Purpose                                     |
|---------------------|------------|---------------------------------------------|
| `NUM_ARRAYS`        | 3          | Strings on this board, 2 or 3 on the car    |
| `DEFAULT_MPPT_ALGO` | P&O        | Algorithm selected at power-up              |
| `V_MAX`             | 100 V      | String voltage that stops its converter     |
| `V_TARGET_MAX`      | 95 V       | Highest string voltage an algorithm can ask |
| `V_BATT_CV`         | 118.2 V    | Battery voltage where power is tapered      |
| `V_BATT_MAX`        | 118.8 V    | Battery voltage that stops all converters   |
| `V_BATT_RESUME`     | 117.5 V    | Battery voltage where charging restarts     |
| `BMS_TIMEOUT`       | 5000 ms    | Time without BMS messages before stopping   |
| `DEBUG_PRINT`       | 3          | Serial output format                        |

`V_MAX` must be higher than the open-circuit voltage of every string in cold
weather. A converter never starts while its string is above this limit.

## Charge algorithms

### Perturb and Observe

P&O is the selected algorithm. Every second it steps the voltage of each string
by 0.5 V and reverses direction when power falls.

| Condition                                  | Action                           |
|--------------------------------------------|----------------------------------|
| Power rose or held after the last step     | Step again in the same direction |
| Power fell after the last step             | Reverse direction                |
| Duty cycle at a limit for 6 updates        | Move 5 V away, reset the PID     |
| Battery at `V_BATT_CV`, or current limit   | Raise by 0.5 V to shed power     |
| Battery at `V_BATT_MAX`, or 98% charge     | Switch the converters off        |

In simulation, P&O takes about 1 minute to reach 90 percent power after the
boost switch turns on.

### SafeCharge

SafeCharge is available but not selected. To use it, set `DEFAULT_MPPT_ALGO` to
`MPPT_ALGO_SAFE_CHARGE`. It finds maximum power by incremental conductance and
respects the battery limits. At maximum power, `dI/dV + I/V` is zero. The sum is
positive when the string voltage is too low and negative when it is too high.

| Condition                                     | Action                        |
|-----------------------------------------------|-------------------------------|
| Below maximum power voltage                   | Raise the target by 0.3 V     |
| Above maximum power voltage                   | Lower the target by 0.3 V     |
| At maximum power, within 5 percent            | Hold the target               |
| Battery at `V_BATT_CV`, or current at limit   | Raise by 0.5 V to shed power  |
| Battery at `V_BATT_MAX`, or boost disabled    | Switch the converters off     |

## Protection

| Check                     | Limit             | Response                        |
|---------------------------|-------------------|---------------------------------|
| String voltage            | `V_MAX`           | That converter switches off     |
| Battery voltage           | `V_BATT_MAX`      | All off until `V_BATT_RESUME`   |
| BMS charge current limit  | Zero              | All converters switch off       |
| BMS messages              | None for 5 s      | All off until messages return   |
| Battery voltage, taper    | `V_BATT_CV`       | Power reduced gradually         |
| Charge current            | BMS or 12.75 A    | Power reduced gradually         |
| State of charge           | 98 percent        | All converters off, P&O only    |
| Boost enable switch       | Low               | All converters switch off       |

Voltage, charge and switch checks run every 100 ms. The taper and current checks
run every second. Until the BMS reports, the state of charge reads 50 percent,
so the 98 percent stop cannot act, and the charge current limit is 10 A.

The BMS timeout, `BMS_TIMEOUT`, applies to messages 0x101 and 0x103 separately. It
starts only after a message has arrived once, so a board without CAN still runs
on the bench.

The 12.75 A limit is 85 percent of the 15 A output fuse on each board. The
charge current is the higher of the battery current sensor reading and an
estimate from string power, so a failed sensor cannot hide a high current.

## Pin map

| Function                | String 1 | String 2 | String 3 |
|-------------------------|----------|----------|----------|
| Voltage input           | PA_6     | PA_4     | PA_1     |
| Current input           | PA_7     | PA_5     | PA_3     |
| PWM output              | PA_9     | PA_10    | PA_8     |

| Function                            | Pin        |
|-------------------------------------|------------|
| Battery voltage input               | PB_0       |
| Battery current input               | PA_0       |
| Boost enable input                  | PB_7       |
| Overvoltage fault reset output      | PB_6       |
| Output capacitor discharge output   | PB_1       |

Driving PB_1 high connects 2.5 kohm across the battery output, which draws about
4 to 6 W. The firmware holds it low. Car 2.5 schematic sheets 4 and 5 show this
behavior, but the cover sheet states the opposite. `DISCHARGE_CAPS_OFF` in
[const.h](include/const.h) sets the level for boards that differ.

## CAN messages

The bus runs at 250 kbit/s.

### Received

| ID    | Bytes | Contents                            | Format                    |
|-------|-------|-------------------------------------|---------------------------|
| 0x050 | 0     | Output capacitor discharge          | 1 discharges, 0 stops     |
| 0x051 | 0     | Overvoltage fault reset level       | 0 or 1                    |
| 0x101 | 0-1   | Pack current                        | High byte first, 0.1 A    |
| 0x101 | 4     | State of charge                     | 0.5 percent               |
| 0x103 | 0-1   | Charge current limit                | Low byte first, 1 A       |

The firmware multiplies the received charge current limit by 0.9.

### Transmitted

For string `n`, counting from 0, the base ID is `0x402 + 5n`. Values marked
float are 32-bit, low byte first.

| ID       | Contents                                      | Format |
|----------|-----------------------------------------------|--------|
| 0x400    | Boost enable state                            | 1 byte |
| 0x401    | Mode: 0 is off, 1 is regulating               | 1 byte |
| Base     | String voltage, V                             | float  |
| Base + 1 | String current, A                             | float  |
| Base + 2 | Not sent. Was string temperature              | None   |
| Base + 3 | Duty cycle, percent                           | float  |
| Base + 4 | Voltage target, V, or -1 when held off        | float  |

## Debug output

`DEBUG_PRINT` selects the serial format, at 115200 baud:

| Value | Format                                                        |
|-------|---------------------------------------------------------------|
| 0     | Disabled                                                      |
| 1     | Dashboard, refreshed in place                                 |
| 2     | CSV. The header prints, but the main loop never prints rows   |
| 3     | One status line per string                                    |

The printed and transmitted duty cycle keeps its last value while a converter is
off. Check the mode before reading it.

## Known limitations

- **Slow limit response:** power changes by one step per second. In simulation
  the current took up to 18 s to fall below a newly lowered 4 A limit, then
  varied around it by up to 0.9 A.
- **Shared current limit:** each board compares the full pack limit with its own
  output. Two boards can together exceed it.
- **Duplicate CAN IDs:** both boards transmit on the same IDs, so their data
  collides on a shared bus.
- **Pack current format:** the firmware decodes pack current as unsigned.
  Confirm the BMS format before using the value for control.
- **Charge limit byte order:** 0x103 is decoded low byte first, but 0x101 is
  decoded high byte first. Confirm both against the BMS configuration.
- **No BMS at power-up:** if no BMS message ever arrives, the board still charges,
  with a 10 A limit.
- **Partial shading:** the algorithms can settle on a local power peak.

## Code checks

Run `pio check` before opening a pull request. It runs cppcheck with the settings
in `platformio.ini`.

## Documentation style

Use these rules for every source file:

- Keep comment lines within 80 characters, in plain ASCII.
- Start each file with a Doxygen `@file` and `@brief` block.
- Divide files into sections with the 80-character `// ====` banner.
- Document public functions in the header, and local ones at the definition.
- Begin each `@brief` with a verb, such as "Reads" or "Sets".
- Put `///` above a constant or variable, and `///<` after a structure member.
- End the description with its unit in square brackets, such as `[V]`.
- Explain why the code does something. Do not restate what it does.
- Delete unused code instead of commenting it out.

Record every behavior change in [CHANGELOG.md](CHANGELOG.md).

## Repository origin

This repository was created from the
[`v2.0.00`](https://github.com/badgerloop-software/sc2-mppt/tree/v2.0.00) tag of
the original
[`badgerloop-software/sc2-mppt`](https://github.com/badgerloop-software/sc2-mppt)
repository. The starting commit is `edff0e0`.
