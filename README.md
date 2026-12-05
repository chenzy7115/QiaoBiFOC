# QiaoBi FOC - ESP32 Dual-Motor Sensor-Based FOC / SVPWM

[English](README.md) | [简体中文](README.zh-CN.md)

> **Teaching edition (PlatformIO / Arduino, WEMOS LOLIN32 Lite).** The production firmware
> (ESP-IDF v6.0.2, protocol v1.2) is [qiaobi-foc](https://github.com/chenzy7115/qiaobi-foc);
> its desktop app is [qiaobi-foc-desktop](https://github.com/chenzy7115/qiaobi-foc-desktop).

## Firmware + desktop app: use both repositories together

This repository is the **ESP32 firmware**. The Windows host application lives in
[QiaoBiFOC-Desktop](https://github.com/chenzy7115/QiaoBiFOC-Desktop).

| Component | Runs on | Repository | License |
| --- | --- | --- | --- |
| Firmware (this repository) | ESP32 / WEMOS LOLIN32 Lite | [QiaoBiFOC](https://github.com/chenzy7115/QiaoBiFOC) | GPL-3.0 |
| Desktop app | Windows 10/11 x64 | [QiaoBiFOC-Desktop](https://github.com/chenzy7115/QiaoBiFOC-Desktop) | Proprietary, binary only |

- **Together:** the desktop app connects to this firmware over USB serial at 115200 baud and adds the safety handshake, dual-motor control, live plots, PID tuning, and CSV logging. GUI control requires both repositories.
- **Firmware alone:** you can flash this firmware and drive it from any serial terminal; the desktop app is optional.
- **Tested pairing:** firmware tag [`v0.1.0`](https://github.com/chenzy7115/QiaoBiFOC/tree/v0.1.0) with desktop release [`v0.1.0`](https://github.com/chenzy7115/QiaoBiFOC-Desktop/releases/tag/v0.1.0).
- **Older firmware:** desktop v0.1.0 is fail-closed. If `VB`/`VBUS` semantics or `M0/M1` PID identity are missing, it refuses `VB` changes and `LIMIT` increases and disables control. Update the firmware instead of bypassing the check.

QiaoBi FOC is modified from DengFOC V0.2 and restructured by Qiaobi as a PlatformIO project. It targets the **WEMOS LOLIN32 Lite (ESP32)** and uses the **Arduino framework**.

The project implements the following for two motors:

- AS5600 magnetic encoder reading, revolution counting across wraparound, and angular velocity calculation;
- Two-phase current sensing, ADC offset calibration, and Clarke/Park transforms;
- Current, velocity, and position loops, plus a position-velocity-current cascade interface;
- Seven-segment SVPWM and six 30 kHz PWM outputs;
- Serial torque targets and current, angle, and velocity data output;
- Independent targets for two motors, runtime parameter/mode adjustment, connection-loss protection, fault queries, and recovery guidance;
- NVS persistence for configuration and alignment data, a task watchdog, and extended CSV telemetry.

> **Safety notice**: Before power-up, verify the driver bus voltage, current-sensing parameters, enable polarity, and motor phase sequence. GPIO12 is an ESP32 strapping pin (MTDI). The hardware must keep it low during reset (for example, with a pull-down resistor); otherwise, the wrong flash voltage may be selected and the board may fail to start. During encoder alignment, the program applies approximately 3 V to each motor for approximately one second. Secure the motors, remove propellers, and allow the rotor to turn safely. The project adds target limiting, connection-loss stopping, software overcurrent protection, and encoder-fault shutdown, but these measures do not replace driver hardware overcurrent protection, a current-limited power supply, or an emergency stop. Use a small current target for initial testing.

## 1. Hardware and Pinout

The default parameters come from the source project and assume the same board wiring as the DengFOC V0.2 example. All pin numbers are ESP32 GPIO numbers, not the silkscreen numbers on the board.

| Function | M0 | M1 |
| --- | --- | --- |
| PWM A | GPIO 32 | GPIO 26 |
| PWM B | GPIO 33 | GPIO 27 |
| PWM C | GPIO 25 | GPIO 14 |
| LEDC channels | 0, 1, 2 | 3, 4, 5 |
| Current sensing A | GPIO 39 | GPIO 35 |
| Current sensing B | GPIO 36 | GPIO 34 |
| Encoder I²C | I²C0 | I²C1 |
| I²C SDA | GPIO 19 | GPIO 23 |
| I²C SCL | GPIO 18 | GPIO 5 |

Shared and fixed parameters:

| Parameter | Default |
| --- | --- |
| Driver enable | GPIO 12, active high; must be low during reset |
| Bus voltage | 12.6 V |
| PWM frequency | 30 kHz |
| PWM resolution | 8 bits, duty counts 0–255 |
| AS5600 address | `0x36` |
| I²C frequency | 1 MHz (AS5600 datasheet maximum) |
| ADC | 3.3 V reference, 12 bits, maximum count 4095 |
| Shunt resistor | 0.01 Ω |
| Current-sense amplifier gain | 50 |
| Motor pole pairs | 7 for both M0 and M1 |
| Motor/encoder direction | 1 for both M0 and M1 |
| Serial baud rate | 115200 |

Both current-sensing channels use only phases A and B. Phase C remains disconnected.

## 2. Environment Preparation

1. Install VS Code and the PlatformIO IDE extension.
2. Open the project root directory—the directory containing `platformio.ini`—with PlatformIO.
3. The project pins `espressif32@8.0.0`. On the first build, PlatformIO automatically installs the corresponding platform, Arduino-ESP32 framework, and Xtensa toolchain.
4. Connect the LOLIN32 Lite over USB and confirm that the computer detects its COM port.

## 3. Build, Upload, and Serial Monitor

Run the following from the PlatformIO terminal with the project root as the current directory.

### Build

```powershell
pio run
```

By default, `pio run` builds only the `lolin32_lite` environment. The Build/Upload buttons in the PlatformIO toolbar also process only this environment. The `esp32dev` environment remains available as an optional compatibility target and can be built explicitly with `-e esp32dev`. Regular firmware users only need PlatformIO, which automatically downloads the ESP32 toolchain. **MinGW, `g++`, and the native test environment are not required.**

To explicitly build the current board:

```powershell
pio run -e lolin32_lite
```

A successful build produces:

```text
.pio/build/lolin32_lite/firmware.bin
.pio/build/lolin32_lite/firmware.elf
```

### Upload

```powershell
pio run -e lolin32_lite -t upload
```

If the port cannot be detected automatically, specify the actual COM port:

```powershell
pio run -e lolin32_lite -t upload --upload-port COM5
```

### Upload and Monitor in One Step

```powershell
pio run -e lolin32_lite -t upload -t monitor
```

You can also run `QiaoBi FOC: Upload and Monitor` from the VS Code task panel. If `pio` is not available in the terminal and PlatformIO is installed in the user directory, use:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite -t upload -t monitor
```

To open only the serial monitor:

```powershell
pio device monitor -e lolin32_lite -b 115200
```

Usually press `Ctrl+C` to exit the monitor.

## 4. First Power-Up and Quick Start

### 4.1 Safety Preparation

1. Disconnect motor power or use a current-limited power supply, and confirm that GPIO12 is low during ESP32 reset.
2. Remove propellers, confirm that the rotor can turn safely during alignment, and check that the mechanism is not jammed.
3. Verify the bus voltage, enable polarity, current-sense resistor/gain, pole pairs, and phase sequence.
4. Do not start with a large current target. Use only `0.05`–`0.1 A` initially.

### 4.2 Power-Up Self-Test Sequence

`setup()` performs the following steps in order:

1. Initializes the 115200 serial port;
2. Keeps the driver disabled, sets the bus voltage, and initializes all six LEDC PWM channels to zero duty;
3. Fixes ADC attenuation at 11 dB, sets a 20 ms timeout for both I²C buses, and reads the AS5600;
4. Calibrates both ADC offsets separately at zero current, taking 1000 samples per channel;
5. Aligns M0 and M1 in sequence on every power-up by default. If `kSkipAlignIfSaved` is explicitly enabled, valid NVS alignment data is loaded first, with mechanical alignment as an automatic fallback;
6. Configures both current PIDs and enters `loop()` with a fixed 1 ms period;
7. Prints a short command summary and enables the 5 s `loopTask` watchdog.

Serial initialization messages include:

```text
完成PWM初始化设置
编码器加载完毕
M0 0电角度：...
M1 0电角度：...
loopTask 看门狗已启用：5 s
就绪：裸数字=双电机共享目标(A)，0=停止；HELP 查看命令。
```

These messages are printed in Chinese by the firmware. Because of encoder settling, ADC calibration, and mechanical alignment, the default time from power-up to the main loop is approximately 4–5 s.

### 4.3 Minimum First-Run Procedure

1. After power-up, wait for both `0电角度` messages and the `就绪` message. If `安全故障` appears, follow the serial recovery instructions.
2. Send `HELP\n` to confirm that the command channel works.
3. Send `M0 0.05\n` to apply a small current to M0 only and check its direction; send `M0 0\n` to stop M0.
4. Send `M1 0.05\n` to check M1, then send `M1 0\n`.
5. Once both directions are correct, send the bare number `0.1\n` to control both motors together, or continue using independent commands.
6. Send `GET\n` to view targets, PIDs, faults, and cycle timing. Increase targets gradually before running under load for an extended period.

## 5. Serial Control

### 5.1 Legacy Protocol and Default Behavior (Unchanged)

Both motors default to current/torque mode. Send a floating-point number followed by a newline:

```text
0.5\n
```

This still sets the target q-axis current of both M0 and M1 to `0.5 A`.

- Send `0\n`: sets both target currents to zero;
- Positive/negative values: change the target current direction;
- The default target limit is `±0.5 A` and can be changed online with `LIMIT`. A limited target is acknowledged as “已限幅” (target limited);
- `NaN`, `Inf`, malformed commands, and commands longer than 64 bytes are rejected. Invalid targets do not change the current target;
- **The connection-loss timeout is disabled by default**. After one input, the target remains active until a new command or `0\n`;
- The legacy five-field CSV is still printed once every 101 control loops, approximately 10 Hz.

> The default target-hold behavior is unsuitable for unattended operation. For deployment, send `TIMEOUT ON 500\n` to explicitly enable connection-loss stopping and use a hardware emergency stop as well.

### 5.2 Independent Targets

```text
M0 0.5\n      # Set M0 only to 0.5 A
M1 -0.2\n     # Set M1 only to -0.2 A
T 0.3\n       # Set both motors; equivalent to the bare number 0.3
M0 0\n        # Stop M0 independently; M1 keeps its target
STOP\n        # Stop both control loops; position mode does not return to absolute zero
```

Note that both motors still share `kEnablePin=12`. Independent targets mean independent current targets/zeroing, **not independent hardware enable**. Independent power disconnection requires hardware changes; see Section 6.

### 5.3 Command Reference

Commands are case-insensitive and must end with a newline. `HELP` prints the same summary at any time.

| Command | Description |
| --- | --- |
| `P0/P1 <value>`, `I0/I1`, `D0/D1`, `R0/R1` | Current-loop P/I/D/output ramp |
| `VP0/VI0/VD0/VR0/VL0 <value>` | M0 velocity-loop P/I/D/ramp/limit |
| `AP0/AI0/AD0/AR0/AL0 <value>` | M0 angle-loop P/I/D/ramp/limit |
| `VP1/VI1/VD1/VR1/VL1 <value>` | M1 velocity-loop P/I/D/ramp/limit |
| `AP1/AI1/AD1/AR1/AL1 <value>` | M1 angle-loop P/I/D/ramp/limit |
| `LIMIT <A>` | Absolute target limit for both motors; must be below both overcurrent thresholds |
| `VB <V>` | Configures the bus-voltage value online and updates current-loop output limiting (velocity-loop limit follows `LIMIT`); this is not voltage-sampling calibration |
| `OC0/OC1 <A>` | Per-motor raw phase-current overcurrent threshold; must exceed the target limit |
| `MAXVEL0/MAXVEL1 <rad/s>` | Per-motor overspeed protection; `0` disables it, disabled by default |
| `TIMEOUT ON/OFF [ms]` | Enables/disables connection-loss stopping at runtime; accepts 20–60000 ms |
| `MODE0/MODE1 TORQUE/VEL/POS/VELPOS` | Changes the control mode per motor. Position mode holds the current position on entry; torque/velocity mode clears the target and resets the PID |
| `STREAM STD/EXT/ON/OFF [loops]` | Telemetry format, enable state, and report interval (1–10000 loops) |
| `GET [nonce]` | Queries targets, PIDs, limits, faults, stream configuration and cycle timing; the first line returns `VBUS=NA` (not measured on this hardware) and configured `VB`; PID lines explicitly identify `M0/M1`; an optional uint32 nonce is echoed before the complete GET block |
| `FAULT? [nonce]` | Queries the latched reason and recovery guidance; an optional uint32 nonce is echoed before the response as a recovery-order barrier |
| `CLEAR` | Explicitly clears a non-encoder fault when the encoder is healthy; realignment follows |
| `CAL` | Recalibrates current offsets when both motors are stopped and fault-free |
| `ALIGN [0/1/ALL]` | Repeats mechanical alignment for the specified motor(s); both by default |
| `ZERO0/ZERO1` | When both motors are stopped, sets the current mechanical position as that motor's cumulative position zero and resets its control state |
| `SAVE [CONFIG/ALIGN]` | When both motors are stopped, saves control parameters and/or alignment plus current offsets; disables the driver before writing flash |
| `LOAD [CONFIG/ALIGN]` | Loads when both motors are stopped and validation succeeds. Loading alignment also requires both encoders to be healthy |
| `FACTORY` | When both motors are stopped, deletes NVS data, restores default runtime parameters, and realigns |

A `nonce` must be a decimal uint32 from 1 to 4294967295, without leading zeros, signs, or extra arguments. Plain `GET`/`FAULT?` remain compatible with the current firmware; restart and TIMEOUT/STREAM recovery use nonces to reject stale replies. Multiple GET requests in one firmware loop are coalesced into one response: an existing pending nonce is preserved when a later bare GET arrives and is not replaced by a later nonce; a pending bare GET can be upgraded by an arriving nonce. Requests not covered by the merged response time out on the desktop.

Example:

```text
I0 150\n
VP0 0.15\n
TIMEOUT ON 500\n
MODE0 VEL\n
M0 1.0\n       # Velocity mode: rad/s, not A
MODE0 TORQUE\n # Return to torque mode; M0 target is cleared automatically
```

The first GET line is `VBUS=NA V VB=<configured voltage> V TARGET_LIMIT=<current limit> A TIMEOUT=<ON/OFF>/<milliseconds> ms`. The current firmware has no bus-voltage sensing channel, so `VBUS=NA` explicitly means not measured; `VB` is the configured value used for SVPWM and current-loop limiting. Parameter-write confirmation must use `VB`, never treat the configured value as a measurement. PID lines use `M0/M1 CURRENT|VELOCITY|ANGLE P=… I=… D=… RAMP=… LIMIT=…`; motor identity must be explicit and identical M0/M1 values must not be deduplicated by text. Older firmware may return numeric `VBUS` without `VB`, or PID lines without motor identity. The current desktop forbids `VB` changes and increasing `LIMIT`; an identity-ambiguous PID snapshot is rejected as authoritative state, control is disabled, and STOP is requested. Update firmware and desktop together.

Out-of-range parameters return `ERR` and leave the original value unchanged. PID changes reset the corresponding controller. Verify stability with a small target first.

### 5.4 Fault Messages and Recovery

The first fault immediately prints the reason and recovery guidance, followed by a reminder every 1.5 s. In the fault state, commands are accepted but control is not executed. Target commands are explicitly rejected instead of being echoed as if the motor were running.

```text
FAULT?\n
CLEAR\n        # Only for non-encoder faults whose cause has been resolved; realignment follows
```

Encoder initialization or continuous communication faults cannot be recovered with `CLEAR` alone. Power-cycle the board after checking wiring and pull-ups. Automatic recovery is disabled by default.

### 5.5 Default and Extended Telemetry

The default five-field format is unchanged:

```text
M0电流(A),M1电流(A),M0累计角度(rad),M0速度(rad/s),目标电流(A)
0.498700,0.497900,1.234500,0.056700,0.500000
```

The five-field header is printed in Chinese by the firmware. Send `STREAM EXT 10\n` to print a one-time header followed by extended CSV:

```text
timestamp_ms,M0_Iq_A,M1_Iq_A,M0_angle_rad,M0_velocity_rad_s,M0_target(A),M1_angle_rad,M1_velocity_rad_s,M1_target(A),fault
```

Send `STREAM STD 100\n` to restore the default format and rate. Velocity is in **rad/s**, not rpm. Target units in the extended header depend on each motor's mode. The final field of the default five-field stream is still interpreted according to M0's current mode.

### 5.6 Parameter and Alignment Persistence

```text
STOP\n              # Stop both motors before all NVS save/load and ZERO operations
SAVE CONFIG\n       # Saves PIDs, limits, Vbus, timeout, stream configuration, and per-motor modes; does not save targets
SAVE ALIGN\n        # Saves both zero electrical angles, pole pairs, directions, and A/B current offsets
LOAD CONFIG\n       # Loads after validating version, CRC, length, and parameter ranges
LOAD ALIGN\n        # Loads when encoders are healthy; realign after mechanical/encoder movement
FACTORY\n           # Clears NVS, restores defaults, stays disabled, and realigns in the next control loop
```

The NVS configuration structure is version 1 and includes version, length, and CRC. Failed validation is not applied; records from older versions must be saved again. Saving or loading briefly disables the driver and resets control state. If the driver was enabled before a successful operation, it is re-enabled when the system remains ready. After a successful `FACTORY`, the driver stays disabled and realignment is performed. The defaults are `kAutoLoadConfig=false` and `kSkipAlignIfSaved=false`. To enable automatic restoration at power-up, modify `qiaobi_config.h` and reflash:

```cpp
constexpr bool kAutoLoadConfig = true;
constexpr bool kSkipAlignIfSaved = true;
```

> The zero electrical angle depends on the mechanical position of the encoder relative to the rotor. Saved data may no longer apply after moving a motor, encoder bracket, or coupling. Power-cycle to inspect the mechanism, then send `ALIGN ALL` and `SAVE ALIGN` again.

### 5.7 Common Fault Troubleshooting

| Serial reason | Check first | Recovery |
| --- | --- | --- |
| `编码器初始化失败` | AS5600 power, SDA/SCL, pull-ups, address 0x36, I²C pins | Fix the issue and power-cycle |
| `编码器通信故障` | Loose bus, interference, cable length, pull-ups, and 20 ms timeout | Fix the issue and power-cycle |
| `M0/M1 对齐失败` | Pole pairs, direction, phase sequence, mechanical jamming, alignment voltage, and allowed movement | Power-cycle after inspection or use `ALIGN` |
| `M0/M1 软件过流保护` | Short circuit, load, sense gain/resistor, target limit, and overcurrent threshold | `STOP`/power-cycle first, then `CLEAR` or power-cycle after resolving the cause |
| `电流采样异常` | ADC pins, amplifier output range, offsets, and sensing parameters | Power-cycle and inspect; use `CAL` if necessary |
| `SVPWM 输入无效` | Bus-voltage parameter and abnormal sensor values | Power-cycle and inspect; check `VB` |
| `M0/M1 超速保护` | Mechanical load, velocity-loop direction, and `MAXVEL` threshold | Power-cycle and inspect; resolve the cause of runaway before lowering the threshold |

Fault reasons are printed in Chinese by the firmware.

### 5.8 Complete Operating Procedure

This section provides a complete sequence from opening the serial port to stable operation. Commands are case-insensitive and must end with a newline. Press Enter in PlatformIO Monitor or Arduino Serial Monitor to send them.

#### 5.8.1 Open the Serial Port and Stop the Data Flood

1. Confirm that the serial monitor baud rate is **115200**.
2. After power-up, wait approximately 4–5 s for PWM, encoder, current-offset, and mechanical-alignment initialization.
3. If continuous CSV data hides the “ready” message, send:

```text
STREAM OFF
```

4. Then send:

```text
HELP
GET
FAULT?
```

`STREAM OFF` disables telemetry only; it does not stop the motors. Send `STOP` or `0` to stop them. Send `STREAM STD 100` to restore the default five-field telemetry.

To see the complete power-up messages, keep the serial monitor open and press the board's `RESET` button. Startup messages are printed once and can be viewed again after reset.

#### 5.8.2 First Power-Up Checks

Do not apply a large target on the first power-up. Check in this order:

```text
STREAM OFF
GET
FAULT?
```

Confirm:

- `READY=1` and `FAULTED=0`;
- Both motors are in `TORQUE` mode;
- Current offsets and mechanical alignment are complete;
- Bus voltage, target limit, and overcurrent thresholds in `GET` match the hardware;
- `CYCLE(max/avg)` in `GET` is the execution time of the control code per iteration. It should be clearly below 1000 us, and `OVERRUN` should not keep increasing.

Then verify each motor's direction:

```text
M0 0.05
M0 0
M1 0.05
M1 0
```

Use only a small target of approximately `0.05 A` each time. If the direction is incorrect, send `STOP`, disconnect power, and check the current-sense direction, phase sequence, and `kM0Direction` / `kM1Direction`. Do not correct direction by forcing a large current.

#### 5.8.3 Routine Startup and Stopping

For each run, follow this sequence:

```text
STREAM OFF
GET
TIMEOUT ON 500
```

Notes:

- `TIMEOUT ON 500` clears targets if no new serial command arrives within 500 ms. It is suitable for attended operation or when the host computer remains online;
- The default `TIMEOUT OFF` preserves the legacy “run continuously after one input” behavior;
- Unattended operation also requires a hardware emergency stop, driver hardware overcurrent protection, and a current-limited power supply.

To stop during operation:

```text
STOP
```

`STOP` withdraws both closed-loop outputs. The bare number `0` also stops both motors. In position mode, neither `0` nor `STOP` commands the motors to return to absolute zero.

#### 5.8.4 Current/Torque Mode

Both motors default to `TORQUE`, with targets in A.

Control both together:

```text
0.10
```

Equivalent to:

```text
T 0.10
```

Control independently:

```text
M0 0.10
M1 -0.05
```

Stop only one:

```text
M0 0
```

M1 then keeps its original target. Use `STOP` or `0` to stop both.

Change the shared target limit:

```text
LIMIT 1.0
```

The target limit must be below both overcurrent thresholds. For initial testing, set `LIMIT` to a small value matching the motor's rated current, then tune gradually.

#### 5.8.5 Velocity Mode

Using M0 as an example:

```text
MODE0 VEL
M0 0.50
```

The target unit for `M0 0.50` is now **rad/s**, not A. Entering velocity mode automatically clears that motor's target and resets the controller, so a new velocity target must be set after `MODE0 VEL`.

Inspect and adjust the velocity loop:

```text
GET
VP0 1.0
VI0 0.10
VL0 1.0
```

These values demonstrate command syntax only; they are not universal tuning values. Actual parameters must be tuned gradually for the motor, load, and driver. Velocity-loop error is in rad/s and angle-loop error in rad (no degree conversion); the default velocity loop is VP=0.15, VI=1.0, with its output limit following `LIMIT`.

Stop and return to torque mode:

```text
STOP
MODE0 TORQUE
```

#### 5.8.6 Position and Position-Velocity Modes

Position mode uses cumulative mechanical angle in rad. Entering position mode first holds the current mechanical position to avoid sudden movement.

Position loop only:

```text
MODE0 POS
M0 1.570796
```

Position-velocity-current cascade:

```text
MODE0 VELPOS
M0 1.570796
```

Stop position control:

```text
STOP
```

In position mode, `0` means “withdraw control output,” not “move to absolute 0 rad.” To redefine the current position as the cumulative position zero, stop both motors and send:

```text
ZERO0
```

Use `ZERO1` for M1. Both motors must be stopped before `ZERO0` / `ZERO1`.

#### 5.8.7 Independent Dual-Motor Example

The following example keeps M0 at a low velocity while M1 holds a small torque target:

```text
STOP
MODE0 VEL
MODE1 TORQUE
M0 0.30
M1 0.05
```

Targets, stopping, and mode changes are independent, but the current hardware shares the driver enable pin. `M0 0` stops only M0's control target; it does not disconnect M0's driver power.

#### 5.8.8 Online Tuning Order

Tune in the order “current loop → velocity loop → position loop”:

1. In `TORQUE` mode with a small current target, verify current-loop direction, noise, and the overcurrent threshold;
2. Adjust the current loop with `P0/P1`, `I0/I1`, `D0/D1`, and `R0/R1`;
3. Switch to `VEL` and adjust the velocity loop with `VPx`, `VIx`, `VDx`, `VRx`, and `VLx`;
4. Switch to `POS` or `VELPOS` and adjust the position loop with `APx`, `AIx`, `ADx`, `ARx`, and `ALx`;
5. Change one parameter at a time, in steps of 5%–10% of the target value;
6. After each change, inspect cycle timing, fault status, and actual current in `GET`. Do not change several parameters dramatically at once.

PID changes reset the corresponding controller to prevent residual integration. Before tuning under load, confirm that the mechanism cannot run away or collide.

#### 5.8.9 Current Calibration, Mechanical Alignment, and Zeroing

Current-offset calibration requires both motors to be stopped and fault-free:

```text
STOP
CAL
```

Mechanical alignment rotates the rotor, so the mechanism must be safe first:

```text
STOP
ALIGN ALL
```

Use `ALIGN 0` or `ALIGN 1` to align one motor. After alignment, save the zero electrical angles and current offsets:

```text
SAVE ALIGN
```

Set the position zero:

```text
STOP
ZERO0
ZERO1
```

`ZERO0` / `ZERO1` set the cumulative mechanical position reference; they do not replace encoder zero-electrical-angle alignment. After mechanical movement of a motor, encoder bracket, or coupling, repeat `ALIGN` and `SAVE ALIGN`.

#### 5.8.10 Save and Restore Configuration

Stop both motors before all save, load, and factory-reset operations:

```text
STOP
SAVE CONFIG
SAVE ALIGN
```

After a restart or the next power-up, load manually:

```text
STOP
LOAD CONFIG
LOAD ALIGN
```

Restore factory settings:

```text
STOP
FACTORY
```

`FACTORY` deletes NVS data, restores default parameters, and repeats alignment. It may move the rotor and must be performed under mechanically safe conditions.

The defaults `kAutoLoadConfig=false` and `kSkipAlignIfSaved=false` mean that every power-up performs mechanical alignment and does not automatically load NVS. For automatic restoration, modify `qiaobi_config.h`:

```cpp
constexpr bool kAutoLoadConfig = true;
constexpr bool kSkipAlignIfSaved = true;
```

Reflash after modifying the file. NVS is suitable for configuration that changes infrequently. Do not write it every control cycle or during frequent tuning.

#### 5.8.11 Data Logging and Plotting

The default five-field CSV is output approximately every 100 ms. Disable telemetry first when interactive debugging:

```text
STREAM OFF
```

Restore default logging when needed:

```text
STREAM STD 100
```

Use the extended format when both motors' angles, velocities, and targets are needed:

```text
STREAM EXT 10
```

The extended format prints a one-time header, followed by one row every 11 control loops. The default five-field format remains available for compatibility with the original host software.

Telemetry is standard CSV text and can be used with common serial tools such as VOFA+ for display, logging, and plotting.

#### 5.8.12 Fault Handling and Recovery

After a fault, the driver is disabled and target commands are rejected. Read the fault information first:

```text
FAULT?
```

After investigating and resolving the cause:

- Encoder initialization or communication fault: power-cycle, inspect AS5600 power, wiring, pull-ups, and address, then power up again;
- Non-encoder fault such as overcurrent, alignment, or overspeed: resolve the cause and send `CLEAR`; the system will realign;
- If the cause is unknown: send `STOP`, disconnect power, and inspect. Do not repeatedly attempt `CLEAR`.

`CLEAR` is not a reset button and does not replace troubleshooting. After power-cycling or `CLEAR`, send `GET` and `FAULT?` again to confirm that the system is ready.

#### 5.8.13 Complete Debugging Session Example

This example demonstrates command order only. Adjust actual current and velocity targets according to mechanical safety:

```text
STREAM OFF
HELP
GET
FAULT?
TIMEOUT ON 500
LIMIT 1.0
M0 0.05
M0 0
M1 0.05
M1 0
MODE0 VEL
M0 0.20
STOP
MODE0 TORQUE
SAVE CONFIG
STREAM STD 100
```

If the motors are still running when `SAVE CONFIG` is executed, the command returns `ERR`. Send `STOP` before saving.

## 6. Hardware and Control Parameter Changes

Most parameters are centralized in:

```text
lib/QiaoBiFOC/src/qiaobi_config.h
```

Common modifications:

| Constant | Purpose |
| --- | --- |
| `kEnablePin` / `kEnableActiveLevel` | Driver enable pin and active level |
| `kPowerSupplyVoltage` | Configured bus voltage (not measured); affects duty conversion and current-loop limiting |
| `kM0PwmPins` / `kM1PwmPins` | PWM pins for both motors |
| `kM0PwmChannels` / `kM1PwmChannels` | LEDC channels for both motors |
| `kPwmFrequencyHz` / `kPwmResolutionBits` | PWM frequency and resolution |
| `kM0I2cSdaPin` / `kM0I2cSclPin` | M0 encoder I²C pins |
| `kM1I2cSdaPin` / `kM1I2cSclPin` | M1 encoder I²C pins |
| `kM0CurrentPins` / `kM1CurrentPins` | A/B phase current ADC pins |
| `kShuntResistanceOhm` | Shunt resistor |
| `kCurrentSenseAmplifierGain` | Current-sense amplifier gain |
| `kM0CurrentGainSign` / `kM1CurrentGainSign` | Current direction correction; use `-1.0f` when reversed |
| `kM0PolePairs` / `kM1PolePairs` | Motor pole pairs |
| `kM0Direction` / `kM1Direction` | Motor and encoder directions |
| `kAlignMaxMovementRad` | Maximum allowed mechanical angle change during alignment; one revolution by default |
| `kCurrentPidP/I/D/Ramp` | Current PID parameters actually used by the main program |
| `kCurrentFilterTimeConstant` | Current-feedback low-pass time constant; 0.01 s by default |
| `kControlPeriodUs` | Fixed main-control-loop period; 1000 us by default |
| `kMaxTargetCurrentA` | Absolute serial target-current limit; 0.5 A by default |
| `kSerialCommandBufferSize` | Fixed serial command buffer length; 64 bytes by default |
| `kSerialCommandTimeoutEnabled` | Serial connection-loss timeout switch; defaults to `false` (hold target) |
| `kSerialCommandTimeoutMs` | Stop delay after enabling timeout protection; 500 ms by default |
| `kEncoderMaxConsecutiveErrors` | Consecutive encoder read failures before shutdown; 20 by default |
| `kOverCurrentThresholdA` | Raw phase-current software overcurrent threshold; 1.5 A by default |
| `kOverCurrentDebounceCycles` | Consecutive overcurrent cycles; 3 by default |
| `kSerialBaudRate` | Serial baud rate |

Rebuild and reflash after changing hardware parameters. Repeat power-up alignment after changing motor direction, pole pairs, or current direction.

Additional deployment switches:

| Constant | Default | Purpose |
| --- | --- | --- |
| `kI2cTimeoutMs` | 20 ms | Per-operation encoder I²C timeout to prevent a stuck bus |
| `kWatchdogTimeoutS` | 5 s | `loopTask` watchdog timeout |
| `kFaultReportIntervalMs` | 1500 ms | Serial reminder interval after a fault is latched |
| `kSkipAlignIfSaved` | `false` | When explicitly enabled, allows NVS zero electrical angles to skip mechanical alignment |
| `kAutoLoadConfig` | `false` | When explicitly enabled, loads NVS control parameters at power-up |

`qiaobi_config.h` now includes compile-time checks for GPIOs, ADC1 pins, LEDC timing, I²C, target/overcurrent threshold relationships, the serial buffer, and timing parameters.

**Hardware boundary for independent stopping**: The current `kEnablePin` is shared by both motors. `M0 0` / `M1 0` can stop only the corresponding motor. If one driver must be powered down while the other continues running, provide independent EN control for each driver and modify the hardware/configuration.

## 7. Switching Control Modes

Both motors default to current/torque mode. You can now switch modes online with `MODE0` / `MODE1` without modifying source code or reflashing:

1. Use `GET` to inspect the current mode and PIDs;
2. Set the relevant loop parameters with commands such as `VPx` / `APx` if necessary;
3. Send `MODE0 VEL\n`. That motor's target is cleared and its controller is reset. Send `MODE0 POS\n` or `MODE0 VELPOS\n` to hold the current mechanical position first and avoid sudden zeroing;
4. Use `M0 <target>\n` to set the target for that mode. Verify with a small target first.

Changing modes resets that motor's current/velocity/angle PIDs and filters to prevent residual integration. Bare numbers are still interpreted according to each motor's current mode: A for `TORQUE`, rad/s for `VEL`, and rad for `POS` and `VELPOS`. Command target boundaries are ±0.5 A (adjustable with `LIMIT`) and ±100000 rad/s. Position targets are limited to ±6283.185 rad (1000 turns) relative to the accumulated angle when the command is received, preventing absolute targets after multi-turn operation from being incorrectly clamped. Internal current commands generated by velocity/angle loops are also constrained by `LIMIT` so they cannot bypass current-target protection.

`STOP`, the bare number `0`, and the serial connection-loss timeout all stop the corresponding control. In torque/velocity mode, the target becomes zero. In position mode, closed-loop output is withdrawn and **the absolute position is not rewritten to 0 rad**. To resume position holding, send a nonzero position target or re-enter `POS` / `VELPOS` to hold the current position.

Available interfaces:

| Mode | M0 interface | M1 interface | Target unit |
| --- | --- | --- | --- |
| Current/torque | `QB_M0_setTorque` | `QB_M1_setTorque` | A |
| Velocity loop | `QB_M0_setVelocity` | `QB_M1_setVelocity` | rad/s |
| Position loop | `QB_M0_set_Force_Angle` | `QB_M1_set_Force_Angle` | rad |
| Position-velocity-current | `QB_M0_set_Velocity_Angle` | `QB_M1_set_Velocity_Angle` | rad |

The low-level `QB_M0_setTorque(Uq, angle_el)` / `QB_M1_setTorque(Uq, angle_el)` functions accept **q-axis voltage (V) and electrical angle (rad)**. They differ from the single-parameter `QB_Mx_setTorque(Target)` current-target interface.

## 8. Project Structure

```text
.
├── platformio.ini                 # lolin32_lite / esp32dev / native configuration
├── src/
│   └── main.cpp                   # Entry point, initialization, and fixed-cycle control
├── lib/QiaoBiFOC/
│   ├── library.json               # PlatformIO library metadata
│   └── src/
│       ├── qiaobi_config.h        # Centralized hardware, control-loop, and serial parameters
│       ├── QiaoBiFOC.cpp/.h       # Dual-motor FOC, runtime state, and public interface
│       ├── qiaobi_console.cpp/.h  # Serial commands, queries, and fault guidance
│       ├── qiaobi_math.cpp/.h     # Clarke/Park, angle normalization, and wrap-aware velocity
│       ├── qiaobi_svpwm.cpp/.h    # Testable seven-segment SVPWM core
│       ├── qiaobi_as5600.cpp/.h   # Encoder driver
│       ├── qiaobi_current.cpp/.h  # Current sensing and offset calibration
│       ├── qiaobi_pid.cpp/.h      # PID controllers
│       └── qiaobi_lowpass_filter.cpp/.h # First-order low-pass filter
├── tools/
│   └── run_native_tests.ps1      # Native unit-test launcher
├── test/test_qiaobi_algorithms/  # Native unit tests
├── LICENSE                         # GPL-3.0 license
├── NOTICE                          # Attribution and modification notes
├── README.md                       # English documentation
└── README.zh-CN.md                 # Chinese documentation
```

PlatformIO automatically discovers `lib/QiaoBiFOC` and adds `lib/QiaoBiFOC/src` to the header search path. No additional third-party PlatformIO libraries are required: the encoders use the ESP-IDF new `i2c_master` driver (1 MHz), current sensing uses `adc_oneshot` directly, PWM uses Arduino-ESP32 LEDC, and the console uses Arduino Serial.

## 9. Porting Results

### Source Project Inspection

The source directory was a flat Arduino project containing 11 files, with no `platformio.ini`, `library.json`, or additional dependency directory. Files used for dual-motor SVPWM included:

- The DengFOC V0.2 Arduino entry point and corresponding `.cpp/.h` source files;
- `DengFOC.cpp/.h`;
- `AS5600.cpp/.h`;
- `InlineCurrent.cpp/.h`;
- `pid.cpp/.h`;
- `lowpass_filter.cpp/.h`.

### Porting Method

- Algorithm and driver files were moved into `lib/QiaoBiFOC/src`, preserving the original implementation, GPL notices, and numerical paths when renaming the project to QiaoBi FOC;
- The `.ino` entry point was adapted to `src/main.cpp`;
- `qiaobi_config.h` was added to centralize pins, PWM, I²C, ADC, motor, and control parameters previously scattered across source files;
- `platformio.ini` pins `espressif32@8.0.0`, retains the `lolin32_lite` environment and Arduino framework, and sets the serial monitor rate to 115200.

### ESP32 / Arduino Adaptation

The current environment uses Arduino-ESP32 3.3.12, where the legacy `ledcSetup()` and `ledcAttachPin()` functions are no longer available. Therefore:

- `ledcAttachChannel(pin, freq, resolution, channel)` binds the six PWM channels;
- GPIO-addressed `ledcWrite(pin, duty)` sets the duty cycle;
- The source project's 30 kHz, 8-bit, 0–255 duty cycle, and channel mapping are unchanged.

Initialization issues in the source project were also corrected:

- The driver remains disabled during initialization and is enabled only after PWM channels are bound and cleared, avoiding an uncertain duty cycle on the enable edge;
- Unused phase-C ADC pins are explicitly initialized to avoid reading uninitialized memory;
- Both velocity-loop output limits are initialized to the target current limit (`kMaxTargetCurrentA`) and follow `LIMIT` changes to avoid integral windup;
- Current-loop output is limited to the `Vbus/√3` SVPWM linear-modulation region to avoid overmodulation with negative `T0`.

### Preserved Algorithms and Features

- SVPWM six-sector selection, active-vector times `T1/T2`, zero-vector time `T0`, and seven-segment duty allocation;
- Two-phase current Clarke/Park transforms and q-axis current calculation;
- AS5600 12-bit angle reading, revolution counting across wraparound, and velocity calculation;
- Trapezoidal-integration PID, integral limiting, output limiting, and slew-rate limiting;
- Current, velocity, position, and position-velocity-current control interfaces;
- One serial target controlling both motors simultaneously;
- Serial output fields, order, and format.

### Build Verification

Both ESP32 environments have been built in the current Windows environment:

```powershell
& "C:\Users\18960\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite
& "C:\Users\18960\.platformio\penv\Scripts\pio.exe" run -e esp32dev
```

The builds succeeded, with both the algorithm core and console included. Resource usage from the latest build:

- Flash: 347,791 bytes for both `lolin32_lite` and `esp32dev`, approximately 26.5%;
- RAM: 24,696 bytes, approximately 7.5%;
- Firmware outputs: `.pio/build/lolin32_lite/firmware.bin` and `.pio/build/esp32dev/firmware.bin`.

## 10. Safety and Reliability Improvements

While retaining the dual-motor SVPWM algorithm and control flow, this revision adds the following protection and robustness measures:

### Runtime Safety

- **Target protection**: Serial targets are checked with `isfinite()`. Torque mode is limited to the runtime current limit (initially `kMaxTargetCurrentA`), while velocity/position modes use their own unit boundaries. Internal current commands in non-torque modes are also constrained by the current limit. Invalid commands do not change the current target.
- **Connection-loss stopping (optional)**: Disabled by default to support continuous operation after one input. `TIMEOUT ON [ms]` enables it at runtime for both targets.
- **Software overcurrent protection**: If either motor's raw phase current exceeds its threshold for the configured number of consecutive cycles, a fault is latched, the driver is disabled, and all six PWM outputs are cleared.
- **Encoder fault tolerance**: I²C write and read return values are checked. On failure, the last valid angle is retained; a fault is latched after the consecutive-failure threshold is reached.
- **Alignment protection**: Parameters and encoder state are checked before alignment. Communication, phase current, and mechanical angle change are monitored during alignment. Abnormal movement or overcurrent prevents entry into the main loop.
- **Fault latching**: The system does not recover automatically. The serial port prints the reason and recovery guidance and reminds periodically. Power-cycle after resolving the issue, or explicitly use `CLEAR` for non-encoder faults and realign.
- **Command isolation in the fault state**: Target commands are rejected after a fault, avoiding the misleading behavior of echoing a target while the motor is actually stopped.
- **Watchdog and I²C timeouts**: Each encoder I²C transaction has a 20 ms timeout, and the `loopTask` watchdog is 5 s. A failed watchdog feed resets the chip. The safe EN/PWM state after reset must still be verified with hardware pull-downs. At boot an I²C bus recovery (SCL pulses + STOP) runs first, preventing an AS5600 bus lockup when a reset interrupts a read transaction.
- **Per-motor protection**: M0/M1 overcurrent thresholds can be set independently. Optional overspeed protection is disabled by default.

### PWM and Initialization

- The driver remains disabled until PWM is initialized to zero duty and can be enabled only after initialization completes;
- `QB_disable()` clears all six PWM outputs and resets all PID and low-pass filter states;
- Both the current loop and low-level `QB_M0_setTorque()` / `QB_M1_setTorque()` are limited to the SVPWM linear-modulation region;
- SVPWM sector numbers are limited to 1–6 and `T0` to 0–1, eliminating floating-point boundary issues and abnormal duty cycles;
- PWM output functions write zero and return immediately for NaN, Inf, or invalid bus voltage.

### Real-Time Behavior and Numerical Robustness

- The main loop uses `micros()` to maintain a fixed 1 ms period and realigns the period after an overrun instead of trying to catch up;
- The current-feedback low-pass time constant was reduced from 50 ms to 10 ms to reduce additional current-loop phase lag. Retune after changing motors or PID parameters;
- Serial commands use a fixed 64-byte buffer and support pasting multiple commands. Oversized commands are discarded through the newline with one error message. Command parsing is separate, and the legacy bare-floating-point protocol is retained;
- SVPWM, Clarke/Park, wrap-aware revolution counting, and velocity calculation were extracted into a pure-function core for native unit testing. Both public wrapper interfaces remain unchanged;
- PID controllers reset and return zero for non-finite errors. The low-pass filter adds a reset interface and non-finite input protection;
- Encoder timestamps use unsigned types, and cumulative angles use `double` internally to reduce overflow and precision-degradation risks during long runs;
- ADC attenuation is explicitly set to 11 dB so the 3.3 V range assumption matches the hardware configuration.

> **Hardware constraint**: Software cannot completely eliminate the GPIO12 strapping risk. Confirm that the driver EN input does not pull GPIO12 high during ESP32 reset. Add a pull-down resistor or use another GPIO if necessary. The software overcurrent threshold `kOverCurrentThresholdA` must also be tuned for the actual shunt resistor, amplifier gain, and motor rated current. With the default target-hold mode, disconnecting the serial port does not stop the motor automatically. Send `0` or use a hardware emergency stop/driver-disable measure.

## 11. Build, Tests, and Unverified Items

### Build and Tests

Firmware cross-compilation has been completed for `lolin32_lite` and `esp32dev`. By default, `pio run` builds only `lolin32_lite` to avoid processing multiple environments in one operation. Build `esp32dev` explicitly with `-e esp32dev`. The optional `native` environment is for host-side algorithm tests and is not part of a normal build.

On Windows, run native tests with the project script:

```powershell
.\tools\run_native_tests.ps1
```

The script automatically locates `g++` and PlatformIO. If no C++ compiler is installed, the script can install MSYS2 MinGW-w64 through `winget`:

```powershell
.\tools\run_native_tests.ps1 -Install
```

This installation step is **only relevant for developers who need to run unit tests**. It is not required merely to build, upload, and run ESP32 firmware.

Tests cover PID proportional/integral/ramp/limiting/NaN reset, low-pass filtering, six-sector SVPWM and invalid inputs, Clarke/Park, angle normalization, wrap-aware revolution counting, and velocity differencing. They have been run with MinGW-w64 GCC 16.2.0, and **all 25 tests pass**. The QiaoBi FOC Desktop test suite passes **864/864**.

Hardware-in-the-loop, overcurrent, watchdog, and encoder-fault injection tests must be performed manually using a hardware checklist.

### Items Requiring Hardware Verification

The following still need to be confirmed with actual hardware:

- Whether external wiring matches the source project, especially driver enable polarity and motor phase sequence;
- Whether the AS5600 is correctly connected, I²C pull-ups are suitable, and the actual address is `0x36`;
- Whether the current-sense direction, 0.01 Ω shunt resistor, and 50× amplifier gain are accurate;
- Whether both motors have 7 pole pairs and encoder orientation matches the configuration;
- Whether actual bus voltage is 12.6 V and 30 kHz PWM matches the driver dead time;
- Whether ADC reference voltage, linearity, and offset calibration meet control requirements;
- Dual-motor loaded performance and current/velocity-loop stability;
- Whether the actual control period meets motor and driver requirements;
- Whether the default 0.5 A target limit and 1.5 A software overcurrent threshold suit the actual motor and sensing circuit;
- Whether GPIO12 remains low throughout reset.

- The project's final real-machine test (S-10) passed on COM7 with M1 motion plus a light load and M0 zero-target protection, covering the serial link, independent targets, stopping, and connection-loss behavior. Other hardware combinations and the remaining checklist items still require validation.

### Default Behavior Compatibility

- Bare floating-point numbers still set both targets;
- The connection-loss timeout remains disabled by default, so one input runs continuously;
- Sending `0` still stops both motors;
- The legacy five-field CSV is still printed every 101 loops by default;
- Mechanical alignment still runs on every power-up without automatically loading NVS;
- Both motors still default to torque mode. SVPWM/PID numerical paths and public free-function interfaces are retained. Per-motor modes saved in NVS are restored only after explicit save/load or when automatic loading is enabled.

New behaviors are explicitly triggered by commands or configuration switches, including alignment skipping, automatic parameter loading, connection-loss stopping, `CLEAR`, mode switching, and extended telemetry.

### Renaming and Compatibility

- QiaoBi FOC is an incompatible public-API rename of the original DengFOC example: `DFOC_*` becomes `QB_*`, `DengFOC.h` becomes `QiaoBiFOC.h`, and other headers become `qiaobi_*.h`. External projects must update includes and interface names accordingly.
- Serial commands, the bare-number protocol, and the field order of both five-field and extended CSV remain unchanged. The original serial host software can continue to be used without renaming.
- The Preferences/NVS namespace changed from `"foc"` to `"qiaobi_foc"`, and the configuration structure version was reset to 1. Existing `"foc"` data is not read or migrated automatically. After upgrading, run `SAVE CONFIG` and `SAVE ALIGN` again. `FACTORY` clears only the new namespace.

## 12. Copyright and License

QiaoBi FOC was modified by Qiaobi from DengFOC V0.2:

- Project copyright: Copyright (C) 2026 Qiaobi
- Original copyright: Copyright (C) 灯哥 (DengFOC)
- License: GNU General Public License Version 3 or any later version (GPL-3.0-or-later)

The original copyright, attribution, and license notices must be retained. See `NOTICE` for complete attribution and modification notes and `LICENSE` for the full license text. When distributing this project or modified firmware, you must provide the corresponding source code and comply with GPL-3.0-or-later.
