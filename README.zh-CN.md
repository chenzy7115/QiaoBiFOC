# QiaoBi FOC - ESP32 双电机有感 FOC / SVPWM

[English](README.md) | [简体中文](README.zh-CN.md)

> **教学版（PlatformIO / Arduino，WEMOS LOLIN32 Lite）。** 生产版固件（ESP-IDF v6.0.2，协议 v1.2）见
> [qiaobi-foc](https://github.com/chenzy7115/qiaobi-foc)，配套上位机见
> [qiaobi-foc-desktop](https://github.com/chenzy7115/qiaobi-foc-desktop)。

## 固件 + 上位机：两个仓库配合使用

本仓库是 **ESP32 固件**；Windows 上位机位于
[QiaoBiFOC-Desktop](https://github.com/chenzy7115/QiaoBiFOC-Desktop)。

| 组件 | 运行环境 | 仓库 | 许可证 |
| --- | --- | --- | --- |
| 固件（本仓库） | ESP32 / WEMOS LOLIN32 Lite | [QiaoBiFOC](https://github.com/chenzy7115/QiaoBiFOC) | GPL-3.0 |
| 上位机 | Windows 10/11 x64 | [QiaoBiFOC-Desktop](https://github.com/chenzy7115/QiaoBiFOC-Desktop) | 专有许可，仅二进制 |

- **配合使用**：上位机通过 USB 串口以 115200 波特率连接本固件，提供安全握手、双电机控制、实时曲线、PID 整定和 CSV 记录；使用图形界面需要两个仓库。
- **单独使用**：本固件可独立烧录，并通过任意串口终端直接控制；上位机为可选组件。
- **实测组合**：固件标签 [`v0.1.0`](https://github.com/chenzy7115/QiaoBiFOC/tree/v0.1.0) 与上位机发布版 [`v0.1.0`](https://github.com/chenzy7115/QiaoBiFOC-Desktop/releases/tag/v0.1.0)。
- **旧固件**：上位机 v0.1.0 采用 fail-closed。缺少 `VB`/`VBUS` 语义或 `M0/M1` PID 身份时，会禁止修改 `VB`、禁止提高 `LIMIT` 并禁用控制；请升级固件，不要绕过检查。

QiaoBi FOC（峭壁 FOC）基于 DengFOC V0.2 修改，并由 Qiaobi 重构为 PlatformIO 工程，目标开发板为 **WEMOS LOLIN32 Lite（ESP32）**，使用 **Arduino 框架**。

工程实现两路电机的：

- AS5600 磁编码器读取、跨零圈数累计和角速度计算；
- 两相电流采样、ADC 零偏校准和 Clarke/Park 变换；
- 电流闭环、速度闭环、位置闭环及位置-速度-电流三级闭环接口；
- 七段式 SVPWM 和六路 30 kHz PWM 输出；
- 串口力矩目标输入及电流、角度、速度数据输出；
- 双电机独立目标、运行时可调参数/模式/失联保护、故障查询与恢复指引；
- NVS 配置与对齐数据持久化、任务看门狗和扩展 CSV 遥测。

> **安全提示**：上电前必须核对驱动器母线电压、电流采样参数、使能极性和电机相序。GPIO12 是 ESP32 的 strapping 引脚（MTDI），硬件上必须保证复位期间为低电平（例如增加下拉电阻），否则可能选择错误的 flash 电压而无法启动。编码器对齐时程序会分别向两个电机施加约 3 V 电压并持续约 1 秒，请固定电机、移除螺旋桨并允许转子安全转动。工程已增加目标限幅、失联停止、软件过流和编码器故障停机，但这些保护不能替代驱动器硬件过流保护、限流电源和急停措施。首次运行建议使用小电流目标验证。

## 1. 硬件与引脚

默认参数来自源工程，假定目标板接线与源 DengFOC V0.2 示例一致。所有引脚均为 ESP32 GPIO 编号，不是开发板丝印编号。

| 功能 | M0 | M1 |
| --- | --- | --- |
| PWM A | GPIO 32 | GPIO 26 |
| PWM B | GPIO 33 | GPIO 27 |
| PWM C | GPIO 25 | GPIO 14 |
| LEDC 通道 | 0、1、2 | 3、4、5 |
| 电流采样 A | GPIO 39 | GPIO 35 |
| 电流采样 B | GPIO 36 | GPIO 34 |
| 编码器 I²C | I²C0 | I²C1 |
| I²C SDA | GPIO 19 | GPIO 23 |
| I²C SCL | GPIO 18 | GPIO 5 |

共用及固定参数：

| 参数 | 默认值 |
| --- | --- |
| 驱动器使能 | GPIO 12，高电平有效；复位期间必须为低电平 |
| 母线电压 | 12.6 V |
| PWM 频率 | 30 kHz |
| PWM 分辨率 | 8 位，占空比计数 0–255 |
| AS5600 地址 | `0x36` |
| I²C 频率 | 1 MHz（AS5600 数据手册上限） |
| ADC | 3.3 V 参考、12 位、最大计数 4095 |
| 采样电阻 | 0.01 Ω |
| 电流检测运放增益 | 50 |
| 电机磁极对数 | M0/M1 均为 7 |
| 电机/编码器方向 | M0/M1 均为 1 |
| 串口波特率 | 115200 |

两路电流检测均只使用 A/B 相，C 相保持未连接状态。

## 2. 环境准备

1. 安装 VS Code 和 PlatformIO IDE 扩展。
2. 使用 PlatformIO 打开本工程根目录，即包含 `platformio.ini` 的目录。
3. 工程固定使用 `espressif32@8.0.0`，首次构建时 PlatformIO 会自动安装对应平台、Arduino-ESP32 框架和 Xtensa 工具链。
4. 用 USB 连接 LOLIN32 Lite，并确认电脑识别到对应 COM 口。

## 3. 构建、烧录和串口监视

在 PlatformIO 终端中，当前目录应为本工程根目录。

### 构建

```powershell
pio run
```

`pio run` 默认只构建 `lolin32_lite` 环境，点击 PlatformIO 工具栏的 Build/Upload 也只会处理这一种环境。`esp32dev` 保留为可选兼容环境，需要时通过 `-e esp32dev` 显式构建。普通固件使用者只需要 PlatformIO，PlatformIO 会自动下载 ESP32 工具链，**不需要安装 MinGW、`g++` 或 native 测试环境**。

如果只构建当前板卡，也可显式指定：

```powershell
pio run -e lolin32_lite
```

成功后生成：

```text
.pio/build/lolin32_lite/firmware.bin
.pio/build/lolin32_lite/firmware.elf
```

### 烧录

```powershell
pio run -e lolin32_lite -t upload
```

如果自动检测不到端口，可指定实际 COM 口：

```powershell
pio run -e lolin32_lite -t upload --upload-port COM5
```

### 一键烧录并监视

```powershell
pio run -e lolin32_lite -t upload -t monitor
```

VS Code 中也可通过任务面板运行 `QiaoBi FOC: Upload and Monitor`。若终端找不到 `pio`，而 PlatformIO 已安装在用户目录，可使用：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite -t upload -t monitor
```

只打开串口：

```powershell
pio device monitor -e lolin32_lite -b 115200
```

退出监视器通常按 `Ctrl+C`。

## 4. 首次上电流程与快速上手

### 4.1 安全准备

1. 断开电机动力或使用限流电源，确认 GPIO12 在 ESP32 复位期间为低电平。
2. 移除螺旋桨，确认对齐时转子可安全转动，机械机构无卡滞。
3. 核对母线电压、使能极性、电流采样电阻/增益、极对数和相序。
4. 先不要把目标电流设大；首次只使用 `0.05`～`0.1 A`。

### 4.2 上电自检顺序

`setup()` 按以下顺序执行：

1. 初始化 115200 串口；
2. 保持驱动器禁用，设置母线电压并初始化六路 LEDC PWM 为零占空比；
3. 固定 ADC 为 11 dB 衰减，为两路 I²C 设置 20 ms 超时并读取 AS5600；
4. 在零电流状态下分别校准两路 ADC 零偏，各采样 1000 次；
5. 默认每次上电依次对齐 M0、M1；如显式开启 `kSkipAlignIfSaved`，则优先加载有效 NVS 对齐数据，失败自动回退到机械对齐；
6. 设置两路电流 PID，进入固定 1 ms 周期的 `loop()`；
7. 打印简短命令提示，启用 5 s `loopTask` 看门狗。

串口初始化信息包括：

```text
完成PWM初始化设置
编码器加载完毕
M0 0电角度：...
M1 0电角度：...
loopTask 看门狗已启用：5 s
就绪：裸数字=双电机共享目标(A)，0=停止；HELP 查看命令。
```

由于编码器稳定等待、ADC 校准和机械对齐，默认上电到进入主循环需要约 4–5 s。

### 4.3 首次运行最小步骤

1. 上电后等待两路 `0电角度` 与 `就绪` 提示；若出现 `安全故障`，按串口恢复指引处理。
2. 发送 `HELP\n`，确认命令通道正常。
3. 发送 `M0 0.05\n`，只给 M0 小电流，确认转向；发送 `M0 0\n` 停止 M0。
4. 发送 `M1 0.05\n` 检查 M1，再发送 `M1 0\n`。
5. 两路方向正确后，可发送裸数字 `0.1\n` 同时控制两路，或继续使用独立命令。
6. 发送 `GET\n` 查看目标、PID、故障和周期耗时；带载长时间运行前逐步增加目标。

## 5. 串口控制

### 5.1 旧协议与默认行为（保持不变）

默认两路均为电流力矩模式。发送一个浮点数并以换行结尾：

```text
0.5\n
```

仍表示将 M0、M1 的目标 q 轴电流都设置为 `0.5 A`。

- 发送 `0\n`：两路目标电流为零；
- 正值/负值：改变目标电流方向；
- 默认目标限幅为 `±0.5 A`，可通过 `LIMIT` 在线修改；超限时回显“已限幅”；
- `NaN`、`Inf`、非法格式和超过 64 字节的命令会被拒绝，非法目标不会改变当前目标；
- **默认失联超时关闭**：输入一次后目标保持，直到新命令或 `0\n`；
- 默认仍每 101 个控制循环输出一次旧五字段 CSV，约 10 Hz。

> 默认目标保持不适合无人值守。部署时发送 `TIMEOUT ON 500\n` 显式启用失联停止，并配合硬件急停。

### 5.2 独立目标

```text
M0 0.5\n      # 仅设置 M0 为 0.5 A
M1 -0.2\n     # 仅设置 M1 为 -0.2 A
T 0.3\n       # 同时设置两路，与裸数字 0.3 等价
M0 0\n        # M0 独立停止，M1 保持原目标
STOP\n        # 停止两路控制；位置模式下不会回到绝对零点
```

注意：两路仍共用 `kEnablePin=12`。独立目标是独立电流目标/回零，**不是独立硬件使能**；独立断电需要修改硬件，见第 6 节。

### 5.3 命令表

命令不区分大小写，以换行结束。`HELP` 可随时打印相同摘要。

| 命令 | 说明 |
| --- | --- |
| `P0/P1 <值>`、`I0/I1`、`D0/D1`、`R0/R1` | 电流环 P/I/D/输出变化率 |
| `VP0/VI0/VD0/VR0/VL0 <值>` | M0 速度环 P/I/D/ramp/limit |
| `AP0/AI0/AD0/AR0/AL0 <值>` | M0 角度环 P/I/D/ramp/limit |
| `VP1/VI1/VD1/VR1/VL1 <值>` | M1 速度环 P/I/D/ramp/limit |
| `AP1/AI1/AD1/AR1/AL1 <值>` | M1 角度环 P/I/D/ramp/limit |
| `LIMIT <A>` | 两路目标绝对限幅；必须小于两路 OC 阈值 |
| `VB <V>` | 在线设置母线电压配置值，并同步更新电流环输出限幅（速度环限幅跟随 `LIMIT`）；不是电压采样校准 |
| `OC0/OC1 <A>` | 分路原始相电流过流阈值，必须高于目标限幅 |
| `MAXVEL0/MAXVEL1 <rad/s>` | 分路超速保护；`0` 关闭，默认关闭 |
| `TIMEOUT ON/OFF [ms]` | 运行时开启/关闭失联停止，允许 20–60000 ms |
| `MODE0/MODE1 TORQUE/VEL/POS/VELPOS` | 分路切换控制模式；进入位置模式时保持当前位置，切到力矩/速度模式时目标清零并复位 PID |
| `M0/M1 <目标>`、`T <目标>`、裸数字 | 设置分路/双路目标；位置模式的 `0` 走安全停止而非绝对位置限幅 |
| `STOP`、`M0/M1 0` | 独立/全部停止；位置模式目标保留为当前累计角并撤销输出，不回绝对零点 |
| `STREAM STD/EXT/ON/OFF [loops]` | 遥测格式、开关和上报间隔（1–10000 loops） |
| `GET [nonce]` | 查询目标、PID、限幅、故障、流配置和周期耗时；首行返回 `VBUS=NA`（当前硬件未测母线）与配置 `VB`；PID 行以 `M0/M1` 显式标明电机；可选 uint32 nonce 会在完整 GET 块前原样回显 |
| `PING` | 静默保活：仅重置失联计时，无应答输出；接收端走快路径，适合高频心跳 |
| `FAULT? [nonce]` | 查询锁存原因与恢复指引；可选 uint32 nonce 会在应答前回显，供上位机建立恢复顺序屏障 |
| `CLEAR` | 非编码器故障且编码器健康时显式清锁存；随后自动重新对齐 |
| `CAL` | 两路已停止且无故障时重新校准电流零偏 |
| `ALIGN [0/1/ALL]` | 重新执行指定电机机械对齐，默认两路 |
| `ZERO0/ZERO1` | 两路已停止时，将当前机械位置设为该路累计位置零点并复位该路控制状态 |
| `SAVE [CONFIG/ALIGN]` | 两路已停止时保存控制参数和/或对齐+电流零偏；写 flash 前禁用驱动器 |
| `LOAD [CONFIG/ALIGN]` | 两路已停止且校验通过后加载；加载对齐还要求两路编码器健康 |
| `FACTORY` | 两路已停止时删除 NVS 数据并恢复默认运行参数，随后重新对齐 |

`nonce` 必须为 `1–4294967295` 的十进制整数，不允许前导零、符号或额外参数。普通 `GET`/`FAULT?` 继续兼容；设备重启或 TIMEOUT/STREAM 恢复时，上位机使用 nonce 拒绝旧应答。同一固件循环内多个 GET 会合并为一次输出：若已有 pending nonce，后到的裸 GET 不会将其清零，后到的不同 nonce 也不会覆盖第一个；若 pending 请求原本为裸 GET，后到的 nonce 可将其升级。后续未被合并应答确认的请求由上位机超时结算。

GET 首行格式为 `VBUS=NA V VB=<配置电压> V TARGET_LIMIT=<电流限幅> A TIMEOUT=<ON/OFF>/<毫秒> ms`。当前固件没有母线电压采样通道，`VBUS=NA` 明确表示未测量；`VB` 是用于 SVPWM 和电流环限幅的配置值。参数写入确认必须使用 `VB`，不得把配置值当作实测电压。PID 行格式为 `M0/M1 CURRENT|VELOCITY|ANGLE P=… I=… D=… RAMP=… LIMIT=…`，电机身份不能省略，即使两路参数完全相同也不能按文本去重。旧固件可能只返回数值型 `VBUS` 且没有 `VB`，也可能输出不带电机身份的 PID 行；当前桌面会禁止修改 `VB` 或提高 `LIMIT`，对身份歧义的 PID 快照拒绝作为控制权威状态、禁用控制并请求 STOP。请同时更新固件与上位机。

示例：

```text
I0 150\n
VP0 2\n
TIMEOUT ON 500\n
MODE0 VEL\n
M0 1.0\n       # 速度模式，单位 rad/s，不是 A
MODE0 TORQUE\n # 切回力矩模式，M0 目标自动清零
```

参数越界会返回 `ERR` 且不改变原值。PID 修改会复位对应控制器；先用小目标验证稳定性。

### 5.4 故障提示与恢复

故障首次触发时立即打印原因和恢复指引，之后每 1.5 s 提醒一次。故障态只接收命令，不执行控制；目标命令会被明确拒绝，不再回显为“正在运行”。

```text
FAULT?\n
CLEAR\n        # 仅用于已排除故障的非编码器故障；随后重新对齐
```

编码器初始化/连续通信故障不能仅靠 `CLEAR` 恢复，需断电检查接线与上拉后重新上电。默认不会自动恢复运行。

### 5.5 默认与扩展遥测

默认五字段格式保持不变：

```text
M0电流(A),M1电流(A),M0累计角度(rad),M0速度(rad/s),目标电流(A)
0.498700,0.497900,1.234500,0.056700,0.500000
```

发送 `STREAM EXT 10\n` 后输出一次性表头和扩展 CSV：

```text
timestamp_ms,M0_Iq_A,M1_Iq_A,M0_angle_rad,M0_velocity_rad_s,M0_target(A),M1_angle_rad,M1_velocity_rad_s,M1_target(A),fault
```

发送 `STREAM STD 100\n` 恢复默认格式和频率。速度单位为 **rad/s**，不是 rpm。扩展表头的目标单位随分路模式变化；默认五字段流的最后一个字段仍跟随 M0 当前模式解释。

### 5.6 参数与对齐持久化

```text
STOP\n              # 所有 NVS 保存/加载和 ZERO 操作前先停止两路
SAVE CONFIG\n       # 保存 PID、限幅、Vbus、超时、流配置和分路模式，不保存目标
SAVE ALIGN\n        # 保存两路零电角度、极对数、方向和 A/B 相电流零偏
LOAD CONFIG\n       # 校验版本、CRC、长度和参数范围后加载
LOAD ALIGN\n        # 编码器健康时加载；机械/编码器移位后必须重新 ALIGN
FACTORY\n           # 清除 NVS 并恢复默认，保持禁用并在下一控制循环重新对齐
```

NVS 配置结构版本为 1，记录带版本、长度和 CRC；校验失败不会应用，旧版本记录需要重新保存。保存或加载前会短暂禁用驱动器并复位控制状态，若操作前已使能且操作成功，会在系统仍就绪时恢复使能；`FACTORY` 成功后保持禁用并重新对齐。默认 `kAutoLoadConfig=false`、`kSkipAlignIfSaved=false`；要启用上电自动恢复，必须修改 `qiaobi_config.h` 并重新烧录：

```cpp
constexpr bool kAutoLoadConfig = true;
constexpr bool kSkipAlignIfSaved = true;
```

> 零电角度依赖编码器与转子的机械相对位置。电机、编码器支架或联轴器发生移位后，旧数据可能不再适用；必须先断电检查机械，再发送 `ALIGN ALL` 并重新 `SAVE ALIGN`。

### 5.7 常见故障排错

| 串口原因 | 优先检查 | 恢复方式 |
| --- | --- | --- |
| `编码器初始化失败` | AS5600 供电、SDA/SCL、上拉、地址 0x36、I²C 引脚 | 修复后重新上电 |
| `编码器通信故障` | 总线松动、干扰、线缆长度、上拉与 20 ms 超时 | 修复后重新上电 |
| `M0/M1 对齐失败` | 极对数、方向、相序、机械卡滞、对齐电压与允许转角 | 断电检查后重新上电或 `ALIGN` |
| `M0/M1 软件过流保护` | 短路、带载、采样增益/电阻、目标限幅与 OC 阈值 | 先 `STOP`/断电，排除后 `CLEAR` 或重新上电 |
| `电流采样异常` | ADC 引脚、运放输出是否越界、零偏与采样参数 | 断电检查，必要时 `CAL` |
| `SVPWM 输入无效` | 母线电压参数、传感器数值是否异常 | 断电排查，检查 `VB` 设置 |
| `M0/M1 超速保护` | 机械负载、速度环方向、`MAXVEL` 阈值 | 断电检查，降低阈值前先排除飞车原因 |

### 5.8 完整使用流程

本节给出一套从打开串口到稳定运行的完整操作顺序。命令均不区分大小写，每条命令必须以换行结束；在 PlatformIO Monitor 或 Arduino Serial Monitor 中按回车即可发送。

#### 5.8.1 打开串口与关闭刷屏

1. 确认串口监视器波特率为 **115200**。
2. 上电后等待约 4–5 s，完成 PWM、编码器、电流零偏和机械对齐初始化。
3. 如果只看到连续 CSV 数据而错过“就绪”提示，先发送：

```text
STREAM OFF
```

4. 再发送：

```text
HELP
GET
FAULT?
```

`STREAM OFF` 只关闭遥测，不会停止电机；需要停机时发送 `STOP` 或 `0`。恢复默认五字段遥测可发送 `STREAM STD 100`。

如果想查看完整上电信息，保持串口监视器打开，然后按开发板 `RESET` 键。启动提示只打印一次，复位后可再次看到。

#### 5.8.2 首次上电检查

首次上电不要直接施加较大目标，按以下顺序确认：

```text
STREAM OFF
GET
FAULT?
```

确认：

- `READY=1`、`FAULTED=0`；
- 两路模式均为 `TORQUE`；
- 电流零偏和机械对齐已完成；
- `GET` 中的配置 `VB`、目标限幅、过流阈值与硬件设置一致；`VBUS=NA` 不表示实测电压；
- `GET` 中的 `CYCLE(max/avg)` 是单轮控制代码执行耗时，应明显小于 1000 us，且 `OVERRUN` 不持续增长；

然后分别验证两路方向：

```text
M0 0.05
M0 0
M1 0.05
M1 0
```

每次只给 `0.05 A` 左右的小目标。如果转向不符合预期，先发送 `STOP` 并断电，检查电流采样方向、相序和 `kM0Direction` / `kM1Direction`，不要用大电流强行纠正。

#### 5.8.3 日常启动与停止

推荐每次运行按以下顺序操作：

```text
STREAM OFF
GET
TIMEOUT ON 500
```

说明：

- `TIMEOUT ON 500` 表示 500 ms 内没有收到新的串口命令时停止目标，适合有人值守或上位机在线场景；
- 默认 `TIMEOUT OFF` 是为了兼容“输入一次后持续运行”的旧行为；
- 无人值守场景必须同时使用硬件急停、驱动器硬件过流保护和限流电源。

运行中随时可以停止：

```text
STOP
```

`STOP` 会撤销两路闭环输出。发送裸数字 `0` 也会停止两路；在位置模式下，`0` 和 `STOP` 都不会命令电机回到绝对零点，而是把目标保留为当前累计角、撤销闭环输出，且不经过位置目标限幅。

#### 5.8.4 电流力矩模式

默认两路均为 `TORQUE`，目标单位为 A。

同时控制两路：

```text
0.10
```

等价于：

```text
T 0.10
```

独立控制：

```text
M0 0.10
M1 -0.05
```

只停止其中一路：

```text
M0 0
```

此时 M1 保持原目标。停止全部使用 `STOP` 或 `0`。

修改两路共用的目标限幅：

```text
LIMIT 1.0
```

目标限幅必须低于两路过流阈值。首次测试建议先把 `LIMIT` 调到与电机额定电流相匹配的较小值，再逐步调试。

#### 5.8.5 速度模式

以 M0 为例：

```text
MODE0 VEL
M0 0.50
```

此时 `M0 0.50` 的目标单位是 **rad/s**，不是 A。进入速度模式时，该路目标会自动清零并复位控制器；发送 `MODE0 VEL` 后还需要重新设置速度目标。

查看和调整速度环：

```text
GET
VP0 1.0
VI0 0.10
VL0 1.0
```

以上数值仅演示命令格式，不是通用整定值。实际参数必须根据电机、负载和驱动器逐步整定。速度环误差单位为 rad/s、角度环误差单位为 rad（不做度换算）；速度环默认 VP=0.15、VI=1.0，输出限幅跟随 `LIMIT`。

停止并切回力矩模式：

```text
STOP
MODE0 TORQUE
```

#### 5.8.6 位置与位置-速度模式

位置模式使用累计机械角度，单位为 rad。进入位置模式时会先保持当前机械位置，避免突然运动。

仅位置环：

```text
MODE0 POS
M0 1.570796
```

位置-速度-电流三级模式：

```text
MODE0 VELPOS
M0 1.570796
```

停止位置控制：

```text
STOP
```

注意：位置模式下的 `0` 表示“目标=当前累计角并撤销控制输出”（`ACTIVE=0`），不是“移动到绝对 0 rad”。该安全停止路径不经过 ±1000 圈的位置目标限幅，避免多圈运行后把绝对 0 限幅成大目标。`STOP`、`M0/M1 0`、裸数字 0、失联超时及切换模式前停止均遵循此语义。如果需要把当前位置重新定义为累计位置零点，应在两路停止后发送：

```text
ZERO0
```

M1 使用 `ZERO1`。执行 `ZERO0` / `ZERO1` 前必须确保两路都已停止。

#### 5.8.7 双电机独立运行示例

以下示例让 M0 保持较小速度，同时让 M1 保持较小力矩目标：

```text
STOP
MODE0 VEL
MODE1 TORQUE
M0 0.30
M1 0.05
```

两路可以分别设置目标、停止和切换模式，但当前硬件共用驱动器使能引脚。`M0 0` 只停止 M0 的控制目标，不等于切断 M0 驱动器电源。

#### 5.8.8 在线调参顺序

建议按“电流环 → 速度环 → 位置环”的顺序整定：

1. 使用 `TORQUE` 模式和小电流目标，先确认电流环方向、噪声和过流阈值；
2. 用 `P0/P1`、`I0/I1`、`D0/D1`、`R0/R1` 调整电流环；
3. 切换到 `VEL`，用 `VPx`、`VIx`、`VDx`、`VRx`、`VLx` 调整速度环；
4. 切换到 `POS` 或 `VELPOS`，用 `APx`、`AIx`、`ADx`、`ARx`、`ALx` 调整位置环；
5. 每次只修改一个参数，从目标值的 5%～10% 步进；
6. 每次修改后观察 `GET` 中的周期耗时、故障状态和实际电流，不要同时大幅修改多个参数。

修改 PID 会复位对应控制器，避免旧积分残留。带载调试前应确认机械机构不会飞车或撞击。

#### 5.8.9 电流校准、机械对齐与零点

电流零偏校准要求两路已停止且无故障：

```text
STOP
CAL
```

机械对齐会让转子转动，必须先确认机构安全：

```text
STOP
ALIGN ALL
```

只对齐一路时可使用 `ALIGN 0` 或 `ALIGN 1`。对齐完成后，如需保存零电角度和电流零偏：

```text
SAVE ALIGN
```

设置位置零点：

```text
STOP
ZERO0
ZERO1
```

`ZERO0` / `ZERO1` 设置的是累计机械位置参考，不会替代编码器零电角度对齐。电机、编码器支架或联轴器发生机械移位后，应重新执行 `ALIGN` 和 `SAVE ALIGN`。

#### 5.8.10 保存与恢复配置

所有保存、加载和恢复出厂操作前先停止两路：

```text
STOP
SAVE CONFIG
SAVE ALIGN
```

重启或下次上电后手动加载：

```text
STOP
LOAD CONFIG
LOAD ALIGN
```

恢复出厂设置：

```text
STOP
FACTORY
```

`FACTORY` 会删除 NVS 数据、恢复默认参数并重新对齐，可能使转子运动，必须在机械安全条件下执行。

默认 `kAutoLoadConfig=false`、`kSkipAlignIfSaved=false`，即默认每次上电都执行机械对齐且不自动加载 NVS。若希望上电自动恢复，需要修改 `qiaobi_config.h`：

```cpp
constexpr bool kAutoLoadConfig = true;
constexpr bool kSkipAlignIfSaved = true;
```

修改后重新烧录。NVS 适合保存不频繁变化的配置，不建议每个控制周期或频繁调参时写入。

#### 5.8.11 数据采集与绘图

默认五字段 CSV 约每 100 ms 输出一次。需要交互调试时先关闭遥测：

```text
STREAM OFF
```

需要记录默认数据时恢复：

```text
STREAM STD 100
```

需要双电机角度、速度和目标时使用扩展格式：

```text
STREAM EXT 10
```

扩展格式会先输出一次性表头，之后每 11 个控制循环输出一行。默认五字段格式仍用于兼容原上位机。

遥测输出为标准 CSV 文本，可接入 VOFA+ 等常用串口工具进行显示、记录和绘图。

#### 5.8.12 故障处理与恢复

发生故障后，驱动器会被禁用，目标命令会被拒绝。先读取故障信息：

```text
FAULT?
```

排查并消除原因后：

- 编码器初始化或通信故障：断电检查 AS5600 供电、接线、上拉和地址，然后重新上电；
- 过流、对齐或超速等非编码器故障：排除原因后发送 `CLEAR`，系统会重新对齐；
- 无法确定原因时：先 `STOP`，再断电检查，不要连续尝试 `CLEAR`。

`CLEAR` 不是复位按钮，不能代替故障排查。重新上电或 `CLEAR` 后，应再次发送 `GET` 和 `FAULT?` 确认系统就绪。

#### 5.8.13 一次完整调试会话示例

以下示例仅演示命令顺序，实际电流和速度目标必须根据机构安全调整：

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

如果执行 `SAVE CONFIG` 前仍处于运行状态，命令会返回 `ERR`。保存前必须先 `STOP`。

## 6. 修改硬件和控制参数

主要参数集中在：

```text
lib/QiaoBiFOC/src/qiaobi_config.h
```

常见修改项：

| 常量 | 用途 |
| --- | --- |
| `kEnablePin` / `kEnableActiveLevel` | 驱动器使能引脚和有效电平 |
| `kPowerSupplyVoltage` | 母线电压配置值（非实测），影响占空比换算和电流环限幅 |
| `kM0PwmPins` / `kM1PwmPins` | 两路电机 PWM 引脚 |
| `kM0PwmChannels` / `kM1PwmChannels` | 两路 LEDC 通道 |
| `kPwmFrequencyHz` / `kPwmResolutionBits` | PWM 频率和分辨率 |
| `kM0I2cSdaPin` / `kM0I2cSclPin` | M0 编码器 I²C 引脚 |
| `kM1I2cSdaPin` / `kM1I2cSclPin` | M1 编码器 I²C 引脚 |
| `kM0CurrentPins` / `kM1CurrentPins` | A/B 相电流 ADC 引脚 |
| `kShuntResistanceOhm` | 采样电阻 |
| `kCurrentSenseAmplifierGain` | 电流检测运放增益 |
| `kM0CurrentGainSign` / `kM1CurrentGainSign` | 电流方向校正，反向时改为 `-1.0f` |
| `kM0PolePairs` / `kM1PolePairs` | 电机磁极对数 |
| `kM0Direction` / `kM1Direction` | 电机和编码器方向 |
| `kAlignMaxMovementRad` | 对齐期间允许的最大机械角变化，默认 1 圈 |
| `kCurrentPidP/I/D/Ramp` | 主程序实际使用的电流 PID 参数 |
| `kCurrentFilterTimeConstant` | 电流反馈低通时间常数，默认 0.01 s |
| `kControlPeriodUs` | 主控制循环固定周期，默认 1000 us |
| `kMaxTargetCurrentA` | 串口目标电流绝对限幅，默认 0.5 A |
| `kSerialCommandBufferSize` | 串口命令固定缓冲长度，默认 64 字节 |
| `kSerialCommandTimeoutEnabled` | 串口失联超时保护开关，默认 `false`（目标保持） |
| `kSerialCommandTimeoutMs` | 启用超时保护后的停止等待时间，默认 500 ms |
| `kEncoderMaxConsecutiveErrors` | 编码器连续读取失败停机阈值，默认 20 次 |
| `kOverCurrentThresholdA` | 原始相电流软件过流阈值，默认 1.5 A |
| `kOverCurrentDebounceCycles` | 过流连续超阈值次数，默认 3 次 |
| `kSerialBaudRate` | 串口波特率 |

修改硬件参数后需要重新构建并烧录。电机方向、极对数或电流方向改变后，应重新执行上电对齐。

新增部署开关：

| 常量 | 默认值 | 作用 |
| --- | --- | --- |
| `kI2cTimeoutMs` | 20 ms | 单次编码器 I²C 超时，防止总线挂死 |
| `kWatchdogTimeoutS` | 5 s | `loopTask` 看门狗超时 |
| `kFaultReportIntervalMs` | 1500 ms | 故障锁存后的串口提醒间隔 |
| `kSkipAlignIfSaved` | `false` | 显式开启后允许使用 NVS 零电角度跳过机械对齐 |
| `kAutoLoadConfig` | `false` | 显式开启后上电加载 NVS 控制参数 |

`qiaobi_config.h` 末尾增加了编译期检查，覆盖 GPIO、ADC1 引脚、LEDC 时钟、I²C、目标/过流阈值关系、串口缓冲和周期参数。

**独立启停的硬件边界**：当前 `kEnablePin` 是两路共用 GPIO。`M0 0`/`M1 0` 只能独立停止该路；若需要一路驱动器断电而另一路继续运行，必须为每路驱动器提供独立 EN 控制并修改硬件/配置。

## 7. 切换控制模式

默认两路均为电流力矩模式。现在无需修改源码或重新烧录，可用 `MODE0`/`MODE1` 在线切换：

1. 用 `GET` 查看当前模式与 PID；
2. 必要时用 `VPx`/`APx` 等命令设置对应环参数；
3. 发送 `MODE0 VEL\n`，该路目标自动清零并复位控制器；发送 `MODE0 POS\n` 或 `MODE0 VELPOS\n` 时则先保持当前机械位置，避免突然回零；
4. 用 `M0 <目标>\n` 设置该模式目标，先用小目标验证。

切换模式会复位该路电流/速度/角度 PID 与滤波器，避免旧积分残留。默认裸数字仍按两路当前模式解释：`TORQUE` 为 A，`VEL` 为 rad/s，`POS` 和 `VELPOS` 为 rad。命令目标边界分别为 ±0.5 A（可由 `LIMIT` 修改）、±100000 rad/s；位置目标以接收命令时的累计角度为中心，最大相对偏移 ±6283.185 rad（1000 圈），避免多圈运行后的绝对目标被错误截断。速度环/角度环产生的内部电流指令还会受 `LIMIT` 约束，避免绕过电流目标保护。

`STOP`、裸数字 `0`、`M0/M1 0` 和串口失联超时都会停止对应控制：力矩/速度模式下目标为零并撤销输出；位置模式下则把目标设为当前累计角、撤销闭环输出（`ACTIVE=0`），**不会把绝对位置改写为 0 rad，也不经过位置目标限幅**。需要重新启用位置保持时，发送非零位置目标，或重新进入 `POS`/`VELPOS` 模式以保持当前位置。`ZERO0`/`ZERO1` 仅在两路均停止时可用，并会清除对应旧目标。

可用接口：

| 模式 | M0 接口 | M1 接口 | 目标单位 |
| --- | --- | --- | --- |
| 电流力矩 | `QB_M0_setTorque` | `QB_M1_setTorque` | A |
| 速度闭环 | `QB_M0_setVelocity` | `QB_M1_setVelocity` | rad/s |
| 位置闭环 | `QB_M0_set_Force_Angle` | `QB_M1_set_Force_Angle` | rad |
| 位置-速度-电流 | `QB_M0_set_Velocity_Angle` | `QB_M1_set_Velocity_Angle` | rad |

底层 `QB_M0_setTorque(Uq, angle_el)` / `QB_M1_setTorque(Uq, angle_el)` 接收的是 **q 轴电压（V）和电角度（rad）**，与上层单参数 `QB_Mx_setTorque(Target)` 的电流目标接口不同。

## 8. 工程结构

```text
.
├── platformio.ini                 # lolin32_lite / esp32dev / native 配置
├── src/
│   └── main.cpp                   # 入口、初始化流程和固定周期控制
├── lib/QiaoBiFOC/
│   ├── library.json               # PlatformIO 库元数据
│   └── src/
│       ├── qiaobi_config.h        # 集中硬件、控制环和串口参数
│       ├── QiaoBiFOC.cpp/.h       # 双电机 FOC、运行状态和公共接口
│       ├── qiaobi_console.cpp/.h  # 串口命令、查询与故障提示
│       ├── qiaobi_math.cpp/.h     # Clarke/Park、角度归一化与跨零速度
│       ├── qiaobi_svpwm.cpp/.h    # 可测试的七段式 SVPWM 计算核心
│       ├── qiaobi_as5600.cpp/.h   # 编码器驱动
│       ├── qiaobi_current.cpp/.h  # 电流采样和零偏校准
│       ├── qiaobi_pid.cpp/.h      # PID 控制器
│       └── qiaobi_lowpass_filter.cpp/.h # 一阶低通滤波
├── tools/
│   └── run_native_tests.ps1     # native 单元测试启动脚本
├── test/test_qiaobi_algorithms/  # 原生单元测试
├── LICENSE                         # GPL-3.0 许可证
├── NOTICE                          # 来源与修改说明
├── README.md                       # 英文文档
└── README.zh-CN.md                 # 中文文档
```

PlatformIO 会自动发现 `lib/QiaoBiFOC`，并将 `lib/QiaoBiFOC/src` 加入头文件搜索路径。工程不需要额外第三方 PlatformIO 库：编码器使用 ESP-IDF 新版 `i2c_master` 驱动（1 MHz），电流采样使用 `adc_oneshot` 直采，PWM 使用 Arduino-ESP32 LEDC，串口使用 Arduino Serial。

## 9. 移植结果说明

### 源工程检查

源目录为扁平 Arduino 工程，共 11 个文件，没有 `platformio.ini`、`library.json` 或额外依赖目录。实现双电机 SVPWM 所需的文件为：

- DengFOC V0.2 的 Arduino 入口及对应 `.cpp/.h` 源文件
- `DengFOC.cpp/.h`
- `AS5600.cpp/.h`
- `InlineCurrent.cpp/.h`
- `pid.cpp/.h`
- `lowpass_filter.cpp/.h`

### 迁移方式

- 将算法和驱动文件迁入 `lib/QiaoBiFOC/src`，在重命名为 QiaoBi FOC 时保留原实现、GPL 声明与数值路径。
- 将 `.ino` 入口适配为 `src/main.cpp`。
- 新增 `qiaobi_config.h`，把原先分散在源码中的引脚、PWM、I²C、ADC、电机及控制参数集中管理。
- `platformio.ini` 固定为 `espressif32@8.0.0`，保留 `lolin32_lite` 和 Arduino 框架，并设置 115200 串口监视速率。

### ESP32 / Arduino 适配

当前环境使用 Arduino-ESP32 3.3.12，旧式 `ledcSetup()` 和 `ledcAttachPin()` 已不再提供，因此：

- 使用 `ledcAttachChannel(pin, freq, resolution, channel)` 绑定六个 PWM 通道；
- 使用按 GPIO 寻址的 `ledcWrite(pin, duty)` 输出占空比；
- 保持源工程的 30 kHz、8 位、0–255 占空比和通道映射不变。

同时修正了源工程的初始化问题：

- 初始化期间保持驱动器禁用，PWM 绑定并清零后才使能，避免使能边沿出现不确定占空比；
- 明确初始化未使用的 C 相 ADC 引脚，避免读取未初始化内存；
- 两路速度环按目标电流限幅（`kMaxTargetCurrentA`）初始化输出限幅，并随 `LIMIT` 修改同步跟随，避免积分饱和；
- 电流环输出限制在 `Vbus/√3` 的 SVPWM 线性调制区，避免负 `T0` 过调制。

### 保留的算法和功能

- SVPWM 六扇区判断、有效矢量时间 `T1/T2`、零矢量时间 `T0` 和七段占空比分配；
- 两相电流 Clarke/Park 变换及 q 轴电流计算；
- AS5600 12 位角度读取、跨零圈数累计和速度计算；
- 梯形积分 PID、积分限幅、输出限幅和变化率限制；
- 电流、速度、位置及位置-速度-电流控制接口；
- 单串口目标同时控制两路电机；
- 串口输出字段、顺序和格式。

### 构建验证

已在当前 Windows 环境完成两个 ESP32 环境构建：

```powershell
& "C:\Users\18960\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite
& "C:\Users\18960\.platformio\penv\Scripts\pio.exe" run -e esp32dev
```

构建成功，算法核心与控制台均参与编译。最近一次构建资源占用：

- Flash：`lolin32_lite` 347,791 字节、`esp32dev` 347,791 字节，约 26.5%；
- RAM：24,696 字节，约 7.5%；
- 固件输出：`.pio/build/lolin32_lite/firmware.bin`、`.pio/build/esp32dev/firmware.bin`。

## 10. 安全保护与可靠性改进

本轮在保留双电机 SVPWM 算法和控制流程的基础上，增加了以下保护与健壮性措施：

### 运行安全

- **目标保护**：串口目标进行 `isfinite()` 校验；力矩模式限制到运行时电流限幅（初始为 `kMaxTargetCurrentA`），速度/位置模式使用各自单位边界。非力矩模式的内部电流指令也受电流限幅约束，非法命令不会改变当前目标。
- **失联停止（可选）**：默认关闭以支持单次输入后持续运行；`TIMEOUT ON [ms]` 可在运行时启用并同时作用于两路目标。
- **软件过流**：任一路原始相电流连续超过阈值达到设定次数后，锁存故障、禁用驱动器并清零六路 PWM。
- **编码器容错**：I²C 写入和读取均检查返回值；失败时保留上次有效角度，连续失败达到阈值后锁存故障。
- **对齐保护**：对齐前检查参数和编码器状态，对齐期间检查通信、相电流和机械角变化；异常转动或过流时禁止进入主循环。
- **故障锁存**：故障后不会自动恢复。串口会打印原因、恢复指引并周期提醒；排除问题后可重新上电，非编码器故障可显式 `CLEAR` 后重新对齐。
- **故障态命令隔离**：故障后目标命令被拒绝，不会出现“回显目标但实际停机”的误导。
- **看门狗与 I²C 超时**：两路编码器单次 I²C 事务超时 20 ms，`loopTask` 看门狗 5 s；喂狗失败会触发芯片复位，复位后的 EN/PWM 安全态仍需结合硬件下拉实测。上电时先执行 I²C 总线恢复（SCL 脉冲 + STOP），防止复位打断读事务导致 AS5600 锁死总线。
- **分路保护**：M0/M1 过流阈值可独立设置；可选超速保护默认关闭。

### PWM 与初始化

- 驱动器在 PWM 初始化为零占空比前保持禁用，初始化完成后才允许使能。
- `QB_disable()` 会同时清零六路 PWM，并复位全部 PID 和低通滤波状态。
- 电流环和底层 `QB_M0_setTorque()` / `QB_M1_setTorque()` 均限制在 SVPWM 线性调制区。
- SVPWM 扇区号限制在 1–6，`T0` 限制在 0–1，消除浮点边界和异常占空比。
- PWM 输出函数遇到 NaN、Inf 或非法母线电压时直接写零并返回。

### 实时性与数值健壮性

- 主循环使用 `micros()` 固定到 1 ms 周期，超时后重新对齐周期，避免追帧。
- 电流反馈低通时间常数由 50 ms 调整为 10 ms，降低电流环额外相位滞后；更换电机或 PID 参数后应重新整定。
- 串口命令改用 64 字节固定缓冲，支持一次粘贴多条命令；超长命令丢弃到换行并输出一次错误提示。命令解析层独立，裸浮点数旧协议保留。
- SVPWM、Clarke/Park、跨零圈数和速度计算提取为纯函数核心，便于原生单元测试；两路公开包装接口不变。
- PID 遇到非有限误差时复位并返回零；低通滤波器增加重置接口和非有限输入保护。
- 编码器时间戳改为无符号类型，累计角度内部使用 `double`，降低长时间运行溢出和精度退化风险。
- ADC 显式设置为 11 dB 衰减，使 3.3 V 量程假设与硬件配置一致。

> **硬件约束**：GPIO12 的 strapping 风险无法通过软件完全消除。必须确认驱动器 EN 输入在 ESP32 复位期间不会把 GPIO12 拉高，必要时增加下拉电阻或改用其他 GPIO。软件过流阈值 `kOverCurrentThresholdA` 也需要根据实际采样电阻、运放增益和电机额定电流整定。默认目标保持模式下，串口断开不会自动停止电机，必须发送 `0` 或使用硬件急停/驱动器禁用措施。

## 11. 构建、测试与未验证事项

### 构建与测试

已完成 `lolin32_lite` 和 `esp32dev` 固件交叉编译。`pio run` 默认只构建 `lolin32_lite`，避免一次操作处理多个环境；`esp32dev` 可通过 `-e esp32dev` 显式构建，`native` 是可选的主机端算法测试环境，不会参与普通 Build。

Windows 上运行 native 测试可使用项目脚本：

```powershell
.\tools\run_native_tests.ps1
```

脚本会自动查找 `g++` 和 PlatformIO。如果本机没有 C++ 编译器，可让脚本通过 `winget` 安装 MSYS2 MinGW-w64：

```powershell
.\tools\run_native_tests.ps1 -Install
```

该安装步骤**只对需要运行单元测试的开发者有意义**；仅编译、烧录和运行 ESP32 固件时无需执行。

测试覆盖 PID 比例/积分/ramp/限幅/NaN 复位、低通滤波、SVPWM 六扇区与非法输入、Clarke/Park、角度归一化、跨零圈数和速度差分。已使用 MinGW-w64 GCC 16.2.0 实际运行，**14 项测试全部通过**。

硬件在环、过流、看门狗和编码器故障注入需按实测清单人工执行。

### 仍需实测确认

以下内容仍需要结合实际硬件确认：

- 外接线是否与源工程一致，特别是驱动器使能极性和电机相序；
- AS5600 是否正常连接、I²C 上拉是否合适以及实际地址是否为 `0x36`；
- 电流采样方向、0.01 Ω 采样电阻和 50 倍运放增益是否准确；
- 两路电机是否均为 7 对极，编码器安装方向是否与配置一致；
- 实际母线电压是否为 12.6 V，30 kHz PWM 和驱动器死区是否匹配；
- ADC 参考电压、线性度及零偏校准是否满足控制要求；
- 双电机带载性能、电流环和速度环稳定性；
- 实际控制周期是否满足电机和驱动器要求；
- 默认 0.5 A 目标限幅和 1.5 A 软件过流阈值是否适合实际电机与采样电路；
- GPIO12 在复位期间是否始终为低电平。

- 项目最终实机专项 S-10 已在 COM7 通过：M1 运动 + 轻载、M0 零目标保护，覆盖串口链路、分路目标、停止与失联行为。其他硬件组合与清单中的剩余项目仍需验证。

### 默认行为兼容性

- 裸浮点数仍同时设置两路目标；
- 默认失联超时仍关闭，单次输入持续运行；
- 发送 `0` 仍停止两路；
- 默认每 101 个循环输出原五字段 CSV；
- 默认每次上电仍执行机械对齐，不自动加载 NVS；
- 默认两路仍为力矩模式，SVPWM/PID 数值路径与公开自由函数接口保留；NVS 中的分路模式只有在显式保存/加载或开启自动加载后才会恢复。

新增行为均有命令或配置开关显式触发，包括跳过对齐、自动加载参数、失联停止、CLEAR、模式切换和扩展遥测。

### 重命名与兼容性

- QiaoBi FOC 是对原 DengFOC 示例的公开 API 不兼容重命名：`DFOC_*` 统一改为 `QB_*`，`DengFOC.h` 改为 `QiaoBiFOC.h`，其他头文件改为 `qiaobi_*.h`。外部工程需要同步修改 include 和接口名。
- 串口命令、裸数字协议、五字段 CSV 与扩展 CSV 字段顺序保持不变，原串口上位机无需改名即可继续使用。
- Preferences/NVS 命名空间由 `"foc"` 改为 `"qiaobi_foc"`，配置结构版本重置为 1。程序不会自动读取或迁移旧 `"foc"` 数据；升级后请重新执行 `SAVE CONFIG` 和 `SAVE ALIGN`。`FACTORY` 只清理新命名空间。

## 12. Windows 上位机

Windows 上位机已于 2026-11-28 迁出本仓库，现为独立项目，本机位于 `D:\python\FOC\foc_desktop`（本仓库 `tools/` 仅保留 native 测试脚本）。上位机基于 PySide6、pyserial 和 pyqtgraph，提供双电机独立目标、四种控制模式（TORQUE/VEL/POS/VELPOS，POS/VELPOS 为相对坐标）、PID 与保护参数在线整定、实时 Iq/速度/角度曲线、故障提示、串口日志和 CSV 记录。项目状态与需求见该目录的 `PROJECT_TRACKING.md` 与 `REQUIREMENTS.md`。

### 独立环境

所有依赖只安装到项目内的 `.venv`，不修改系统 Python 或全局包。首次使用在**上位机项目根目录**执行：

```powershell
cd D:\python\FOC\foc_desktop
.\setup_env.ps1
```

启动上位机：

```powershell
.\run_desktop.ps1
```

运行自动化测试：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

打包为不需要安装 Python 的 Windows 文件夹：

```powershell
.\build_exe.ps1
```

输出位于 `dist\QiaoBiFOC`，运行其中的 `QiaoBiFOC.exe`。

### 连接与安全行为

- 默认波特率为 115200，连接后先发送 `STOP`，不会自动恢复上次目标；
- 端口列表优先排列 CH340、CP210、FT232 等 USB 串口，避免默认选中主板自带串口（如 COM1）后“已连接但收不到 FOC 数据”；连接后 4 秒内未收到 `READY` 会给出换端口提示；
- 初始化时依次执行 `STREAM OFF`、`GET`、`FAULT?`、`TIMEOUT ON 500` 和 `STREAM EXT 50`（20 Hz 遥测）；
- 运行中每 200 ms 发送一次普通 `GET`，同时刷新状态并作为固件失联保护心跳；重启/TIMEOUT/STREAM 恢复时改用 nonce GET 和 nonce `FAULT?` 屏障；
- 统一停止按钮使用最高命令优先级，串口断开时也会尝试发送 `STOP`；
- 目标、模式和停止控件只在“已连接、`READY=1`、无故障锁存、有效遥测足够新、TIMEOUT ON 500 已确认且无恢复屏障”时启用，每路面板会显示当前禁用原因；
- 目标数字框获得焦点时会全选旧值；**只有按 Enter 或点击“设置目标”才会下发**，输入后点击其他地方不会发送；
- POS/VELPOS 面板值为相对入口零点的偏移（进入模式自动锁存累计角度零点，"重新锁定位置零点"可重新锁零），避免小绝对目标导致多圈飞行；
- `CLEAR`、`CAL`、`ALIGN`、`LOAD ALIGN` 和 `FACTORY` 等操作需要二次确认；
- 同一串口不能被 VOFA、串口监视器和本上位机同时打开；端口被占用时会提示关闭其他程序；
- 软件停止不能替代硬件急停、驱动器过流保护和限流电源。

### 验证边界

上位机单元测试当前 **864 项**全部通过（覆盖协议解析、命令优先级、目标显式下发、输入防冲刷、量程联动、POS 相对坐标、CSV 记录与界面构建；分支覆盖率 92.54%），固件 native 测试 **25/25** 通过；COM7 实机已验证连接、`READY` 状态、扩展遥测解析与 TORQUE 滑块平滑控制。S-10 最终实机专项已通过（COM7、M1 运动 + 轻载、M0 零目标保护），覆盖串口链路、分路目标、停止与失联行为；其他硬件组合与清单中的剩余项目仍需按安全清单自行验证。上位机正式 EXE 为 E-07，已作为 REL-01 v0.1.0 公开测试版发布（仅二进制）。

## 13. 版权与许可

QiaoBi FOC 由 Qiaobi 基于 DengFOC V0.2 修改而来：

- 本项目版权：Copyright (C) 2026 Qiaobi
- 原始版权：Copyright (C) 灯哥（DengFOC）
- 许可证：GNU General Public License Version 3 or any later version（GPL-3.0-or-later）

原始版权、署名和许可声明必须保留。完整来源与修改说明见 `NOTICE`，许可证
全文见 `LICENSE`。分发本项目或修改后的固件时，必须同时提供相应源代码并遵守
GPL-3.0-or-later 的要求。
