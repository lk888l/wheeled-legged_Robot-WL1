# WL1 小车端固件

[中文](README.md) | [English](README_en.md) | [返回项目主页](../README.md)

`car_firmware` 是 WL1 轮腿机器人的车体端固件，目标芯片为
STM32F411CEU6。固件读取 ICM-42688-P 和左右轮编码器，运行串级 PID 控制，
驱动 TB6612 双路直流电机与两路腿部舵机，默认通过 USART1 蓝牙串口接收遥控命令，nRF24L01+ 可选。

当前运行路径使用 STM32 HAL、FreeRTOS 和 C++23：

- `save` 一键将全部运动调参、双轮 PWM 死区、Kp 模式及自适应腿高开关保存到内部 Flash，断电恢复；姿态 P 按 61.5 mm 基准线性补偿腿高，见 [保存命令](docs/commands.md#flash-参数保存)；
- `install on` 腿部舵机安装模式：屏蔽轮电机与自适应腿高，双腿保持 44.5 mm；`install off` 退出后控制保持关闭；
- 10 ms 姿态环，计算左右轮 PWM；
- 50 ms 速度、转向和横滚/腿高控制；
- 默认使用 ZX-D30 BLE 串口透传，9600 8N1；nRF24L01+ 默认关闭；
- USART1 DMA 收发，可在线查看状态和修改控制参数；
- `anglebias` 可经车端串口或 BLE 运行时调整最低腿高的重心基准，
  并按限幅后双腿平均目标高度补偿，见 [命令参考](docs/commands.md#控制命令)；
- `rollbias` 可经车端串口/BLE 或可选 nRF 校准自适应腿高的横滚中点，使用 `save` 保存并在断电后恢复；
- ETL 固定容量容器，用于命令队列和 UART 缓冲；
- PA0 板载 KEY 单击、双击和长按，5 ms 低优先级扫描、静态任务和有界事件队列；
- 心跳、命令、舵机、运动和按键业务分别封装为继承 `AppTask` 的任务类；
- 在 `main.cpp` 中逐个显式初始化硬件模块，用轻量报告记录全部结果；
- IMU、编码器、电机和舵机是控制必需硬件；串口、nRF 和命令任务失败不阻止平衡启动；
- 运动指令 500 ms 超时后，速度、转向、横滚目标归零，保持腿高并继续平衡计算。

进一步阅读：

- [软件架构](docs/architecture.md)：启动流程、任务、控制环和并发模型；
- [蓝牙串口适配与验证](docs/bluetooth-uart.md)：接线、微信 BLE/SPP 区别、分帧协议与实测范围；
- [蓝牙 OTA 升级](docs/bluetooth-ota.md)：首次安装、按住 PA0 进入维护、电脑上传固件和中断恢复。
- [命令参考](docs/commands.md)：串口/无线命令、默认参数和调参顺序；
- [PA0 按键](docs/button-a0.md)：事件时序、内存、业务接入及实时性边界；
- [调试与故障排查](docs/troubleshooting.md)：上电检查、常见故障和
  CubeMX 重新生成检查项。

> [!WARNING]
> 控制必需硬件与任务通过检查后启动平衡；通信模块是否存在、是否配对不参与门控。
> 这道门控不能替代物理安全措施；首次烧录、修改控制方向或调整 PID 时，仍应
> 架空车轮、断开电机功率或使用限流电源，并确保可以立即断电。

## 快速开始

### 1. 准备工具

- CMake 3.28 或更新版本；
- Ninja、Make 或其他 CMake 支持的构建工具；
- Arm GNU Toolchain，命令前缀为 `arm-none-eabi-`；
- Python 3.9 或更新版本，用于打包固件；
- OpenOCD 和 ST-Link，用于烧录与调试；
- STM32CubeMX（可选），仅在修改 `.ioc` 外设配置时需要。

确认工具可以从 `PATH` 中找到：

```sh
cmake --version
arm-none-eabi-gcc --version
openocd --version
```

### 2. 构建

在 `car_firmware` 目录执行：

```sh
cmake -S . -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug --parallel
```

用于实际上车的优化构建：

```sh
cmake -S . -B build/Release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/Release --parallel
```

初始化、按键、任务生命周期、命令业务与 PID 等回归测试可在主机独立运行：

```sh
cmake -S tests -B build/host-tests -G Ninja
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

如果系统没有 Ninja，可将 `-G Ninja` 换成可用生成器，例如 Windows 上的
`-G "MinGW Makefiles"`。切换生成器时使用新的构建目录。

构建输出位于所选构建目录：

- `WL1_F411CEU6.ota`：蓝牙升级包，只更新应用并保留调参；
- `WL1_F411CEU6_update.hex/.bin`：日常更新，保留已保存参数；
- `WL1_F411CEU6_factory.hex/.bin`：空片、其他固件转入或恢复出厂，包含默认参数记录；
- `WL1_F411CEU6.elf`：调试和程序区烧录，不包含参数记录；
- `WL1_F411CEU6.hex/.bin`：兼容旧文件名，内容与 update 一致；
- `WL1_F411CEU6.map`：链接映射和内存分析。

构建配置说明：

| `CMAKE_BUILD_TYPE` | 编译选项 | 用途 |
| --- | --- | --- |
| `Debug` 或未指定 | `-Og -g` | 调试、单步和变量观察 |
| `Release` | `-O3 -fno-fast-math` | 实际运行，保留 VQF 初始化所需的 NaN 语义 |
| `RelWithDebInfo` | `-O3 -fno-fast-math -g` | 优化运行并保留调试信息 |
| `MinSizeRel` | `-Os` | 优先减小镜像 |

工程固定使用 Cortex-M4F 硬浮点 ABI（`fpv4-sp-d16`）、C11 和 C++23。

### 3. 使用 ST-Link 烧录

连接 SWDIO、SWCLK、GND 和目标板参考电压后，按芯片用途选择：

| 场景 | 烧录目标 | 擦除范围 |
| --- | --- | --- |
| 空芯片、之前烧录了其他固件、需要恢复出厂参数 | `flash_factory` | 扇区 0–7，原参数全部清除 |
| 已运行本工程，只更新程序并保留调参 | `flash_update` | 扇区 0–6，保留整个扇区 7 |

```sh
cmake --build build/Release --target flash_factory
# 后续保留参数更新：
cmake --build build/Release --target flash_update
```

若已经用万用表确认主控板供电正常，但特定 ST-Link 仍误报低 Vref，可使用仓库内
经过本板验证的 HLA 兼容配置执行同一份烧录脚本：

```sh
openocd -f STlink_hla.cfg \
  -f build/Release/flash_factory.cfg
# 后续更新使用 build/Release/flash_update.cfg。
```

也可配置 `-DWL1_OPENOCD_CONFIG=STlink_hla.cfg` 的绝对路径，让两个 CMake 烧录目标
使用 HLA。脚本在暂停后使用 1800 kHz 完成写入与校验，复位时降回 100 kHz。
HLA 是兼容后端，只用于已确认属于测量误报的调试器；其他 ST-Link 仍优先使用
`STlink.cfg` 的标准 SWD 后端。

镜像本身不携带擦除指令。factory 必须配合完整擦除扇区 7，不能只覆盖第一条默认
记录。上面的脚本已固定擦除范围、校验并复位运行；详见
[首次烧录、更新与参数保留](docs/flash-images.md)。

烧录后，USART1 会按顺序输出每个初始化步骤，例如：

```text
[app] WL1 startup begin
[task][ OK ] Heartbeat
[init][ OK ] command-uart
[init][FAIL] imu-icm42688p
...
[app] state=init-failed control=off hw_fail=... task_fail=0
```

每个失败都会立即输出，但不会中断后续初始化。最终只有
`state=ready control=on` 才表示平衡与电机输出已获准运行。

## 启动、安全门控与 LED 心跳

FreeRTOS 调度器启动后，`AppBootstrap` 才调用 C++ 组合入口 `CPP_Main()`。
`Component/UserApp/main.cpp` 直接按以下顺序初始化硬件模块：

1. USART1 命令接收；
2. ICM-42688-P；
3. 左编码器；
4. 右编码器；
5. TB6612 轮电机 PWM；
6. 左舵机 PWM；
7. 右舵机 PWM；
8. nRF24L01+（仅 `WL1_ENABLE_NRF24=ON` 时初始化，默认跳过）。

每次调用后记录结果、输出日志并延时 3 ms，失败时继续初始化后续模块。
`InitializationReport::all_succeeded(bsp::kRequiredHardwareMask)` 统一检查报告有效、
必要模块全部尝试且全部成功；漏掉必要模块也不能通过门控。检查未通过时，
不创建 `ServoControl` 和 `MotionControl`，
强制轮电机 compare 为 0、方向脚为低，并停止两路舵机 PWM。独立的
`Heartbeat` 仍运行；USART1 或 nRF 中任一可用时，`CommandService` 仍运行，
可使用 `ping`、`status` 和原有参数命令。会导致输出的请求在安全模式下会被拒绝。

PC13 LED 按低电平点亮处理。一个“闪”表示约 120 ms 亮，模式如下：

| 状态 | LED 模式 | 周期 | 含义 |
| --- | --- | ---: | --- |
| `booting` | 100 ms 亮 / 100 ms 灭连续交替 | 200 ms | 正在逐项初始化 |
| `ready` | 80 ms 亮 / 920 ms 灭 | 1 s | 全部初始化成功，控制已启用 |
| `init-failed` | 连闪 2 次后停顿 | 1 s | 至少一个硬件步骤失败，安全模式 |
| `task-failed` | 连闪 3 次后停顿 | 1.12 s | FreeRTOS 应用任务创建失败，安全模式 |
| `runtime-fault` | 80 ms 亮 / 80 ms 灭连续快闪 | 160 ms | 运行期 IMU 连续读取失败，输出已关闭 |

没有串口适配器时，可通过 ST-Link/GDB 读取
`g_app_system_state`、`g_app_hardware_attempted_mask`、
`g_app_hardware_failed_mask`、`g_app_task_failed_mask` 和
`g_app_control_enabled`。位定义与上述初始化顺序一致，从 bit 0 开始。

`control=on` 表示硬件与任务就绪。轮电机还需满足与 `main` 相同的 500 ms 稳定
姿态门控，`status` / `controlstate` 中的 `armed=1` 才表示平衡解锁。`anglebias`
设置最小腿高重心基准；四组 PID 可用原有 `-p/-i/-d` 命令在线调整。
`anglepid -p` 调整中间腿高的 Kp 基准，`-manual` 指定固定 Kp，`-auto` 恢复补偿。
确认参数后用 `save` 保存，断电恢复。详见命令参考。

## 首次上电

建议按以下顺序缩小故障范围：

1. 断开电机功率或架空车轮，只给逻辑部分和 ST-Link 供电；
2. 确认 USART1 能收到启动日志；
3. 执行 `control off` 和 `showimu -y`。分别俯仰和侧倾车身，核对 Pitch 和 Roll 的轴向及正负号。确认后执行 `showimu -n`，保持轮电机功率断开，在平衡姿态执行 `control on` 以继续检查。
4. 执行 `showrpm -y`，手动转动车轮，确认左右编码器有响应；
5. 给舵机供电，使用 `legheight 44.5` 检查两侧方向和机械限位；
6. 连接蓝牙客户端，先发送速度、转向和横滚归零的运动命令，再用 `controlstate` 检查目标值；
7. 最后接通电机功率，先用限流电源和支架检查反馈方向。

详细检查方法见 [调试与故障排查](docs/troubleshooting.md)。

## 硬件连接

PCB 打板文件与原理图 PDF 见[项目主页的硬件资料](../README.md#硬件资料)。

### 核心与调试接口

| 功能 | MCU 引脚 | 参数 |
| --- | --- | --- |
| USART1 TX | PA15 | 9600（可配置）, 8-N-1，DMA2 Stream 7 |
| USART1 RX | PA10 | 9600（可配置）, 8-N-1，DMA2 Stream 5，Receive-to-idle |
| SWDIO | PA13 | ST-Link |
| SWCLK | PA14 | ST-Link |
| Status LED | PC13 | 低有效；模式见“启动、安全门控与 LED 心跳” |
| Onboard KEY | PA0 | 上拉输入、按下接地；5 ms 扫描，不启用 EXTI |
| HSE | PH0/PH1 | 25 MHz |
| LSE | PC14/PC15 | 32.768 kHz |

PA15 不是常见的 USART1_TX 默认引脚；接串口工具时应以本表和
`Core/Src/usart.c` 为准。

### ICM-42688-P

原理图第 1 页的 U3 是 GY-521，**U3 的 1 脚为 +5 V**。换装时按模块丝印接线。ICM-42688-P 芯片的 VDD 和 VDDIO 均为 1.71–3.6 V。只有在模块规格明确支持 5 V 输入，且主机侧 I²C 电平为 3.3 V 时，才可沿用 U3 的 +5 V 供电。[WL1 原理图](../hardware/wheeled-legged_Robot-WL1-schematics.pdf) · [TDK 数据手册，第 20–21 页](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf#page=20)

| 模块信号 | WL1 接法 |
| --- | --- |
| VDD / 3V3 | 对于 3.3 V 供电模块，从主板 3V3 取电 |
| GND | U3 第 2 脚，与主控共地 |
| AD0 / MISO | U3 第 3 脚，PB6。固件启用输入弱下拉，默认七位地址为 `0x68`。若模块将 AD0 拉高，地址为 `0x69` |
| SDA | U3 第 4 脚，PB7，I²C1_SDA（AF4） |
| SCL | U3 第 5 脚，PB8，I²C1_SCL（AF4） |
| CS | U3 第 6 脚，飞线接 3.3 V（模块 VDDIO），选择 I²C |

I²C1 配置为 400 kHz。PB7、PB8 均为开漏并启用内部上拉。模块或总线上的外部上拉应接到 3.3 V，以满足该速率的上升时间要求。驱动轮询读取，INT 引脚无需连接。

驱动探测 `0x68` 和 `0x69` 两个七位地址。本次换装的模块在 `0x69` 应答，实测寄存器 `WHO_AM_I`（`0x75`）返回 `0x47`。陀螺仪和加速度计均以 1 kHz 更新，量程分别为 ±1000 °/s 和 ±4 g。主控每 10 ms 连续读取 12 字节的六轴数据，传给 HAL 的读写超时参数为 5 ms。VQF 按 100 Hz 更新并在线估计陀螺零偏，加速度倾角修正的滤波时间常数 `tauAcc` 为 1.0 s。

当前模块的实测安装方向对应 `kBodyAxes = {-2, 1, 3}`。机体 X 向前、Y 向左、Z 向上，分别对应传感器的 −Y、+X、+Z。断开电机功率，执行 `control off` 和 `showimu -y`，从同一姿态分别抬起车头和车身左侧，可观察到抬车头时 Pitch 减小、抬左侧时 Roll 增大。更改模块安装方向后，应重新核对这两个动作。电机通电后的车轮纠偏方向仍待验证。`control on` 保留零偏估计，并重新经过 500 ms 稳定门控。[板级轴映射](Component/Bsp/BoardImu.cpp)

### 电机与编码器

| 功能 | MCU 引脚 | 外设 |
| --- | --- | --- |
| 左轮 PWM / TB6612 A | PA8 | TIM1_CH1，约 10 kHz |
| 右轮 PWM / TB6612 B | PA9 | TIM1_CH2，约 10 kHz |
| AIN1 / AIN2 | PA6 / PA7 | 左轮方向 |
| BIN1 / BIN2 | PB0 / PB1 | 右轮方向 |
| 左编码器 A / B | PA5 / PA1 | TIM2_CH1 / CH2 |
| 右编码器 A / B | PB4 / PB5 | TIM3_CH1 / CH2 |

当前 PID 路径将 TB6612 B 通道方向反相。两路 PWM 共用可调的最小非零比较值，
默认 0（不启用补偿），可用 `deadzone <0..1000>` 在线修改，并用 `save` 断电保存。
PWM 命令最终限幅为 `-1000..1000`；零命令是专门的安全分支，
不会再应用死区，compare 保持为 0。

### 腿部舵机

| 功能 | MCU 引脚 | 外设 |
| --- | --- | --- |
| 左腿舵机 | PA2 | TIM9_CH1 |
| 右腿舵机 | PA3 | TIM9_CH2 |

TIM9 产生 100 Hz PWM。软件将目标腿高限制为 `44.5..78.5 mm`，经四连杆
逆运动学换算为舵机角度。机械尺寸和坐标系定义位于
`Component/UserApp/CtrlAlgorithm/LegKinematics.hpp`。

### nRF24L01+（可选，默认关闭）

仅在构建时设置 `-DWL1_ENABLE_NRF24=ON` 才启用此通道。

| nRF 信号 | MCU 引脚 | 说明 |
| --- | --- | --- |
| SCK | PB13 | SPI2_SCK |
| MISO | PB14 | SPI2_MISO |
| MOSI | PB15 | SPI2_MOSI |
| CSN | PA4 | 软件片选，低有效 |
| CE | PB12 | 收发模式控制 |
| IRQ | PA12 | 上拉输入、下降沿 EXTI；模块缺失时避免悬空 |
| VCC | 3.3 V | 不可接 5 V |
| GND | GND | 与主控共地 |

SPI2 时钟约 6.25 Mbit/s，收发均使用 DMA。建议在 nRF 模块电源附近放置
去耦电容；无线异常时首先检查 3.3 V 供电和共地。

### 预留 OLED 接口

`Component/HardWare/OLED` 驱动会参与编译，但当前应用没有初始化或刷新
OLED。CubeMX 保留了软件 I²C 引脚：

| 信号 | MCU 引脚 |
| --- | --- |
| O_SCL | PB10 |
| O_SDA | PB3 |

## 遥控命令协议

默认通过 USART1 蓝牙串口传输文本命令，客户端推荐使用 `@<命令>\n`
分帧，其中 `\n` 表示实际 LF 换行字节。运动命令正文格式为：

```text
R <turn_target> <velocity_target> <roll_degrees> <leg_height_mm>
```

示例：

```text
@R 0 0 0 61.5\n
```

字段顺序必须保持为转向、速度、横滚、腿高，客户端方向定义应与小车控制
坐标系一致。命令正文最多 32 字节，支持 BLE 分包；接线与 BLE 配置见
[ZX-D30 蓝牙文档](docs/zx-d30.md)，完整分帧规则和命令范围见
[命令参考](docs/commands.md)。

### 可选 nRF24L01+ 通道

启用 nRF 后，初始化和寄存器回读验证成功才进入接收模式。有效 payload
为同一套命令正文，以 `0x00` 补齐到 32 字节。射频参数如下：

| 参数 | 当前设置 |
| --- | --- |
| Data rate | 2 Mbps |
| RF channel | 2（2402 MHz） |
| Address width | 5 bytes |
| RX Pipe 0 / TX address | `11 52 01 31 41` |
| Payload width | 32 bytes |
| RF power | 0 dBm |
| CRC | 1 byte |
| Auto ACK | 开启 |
| Auto retry | 500 μs 间隔，最多 15 次 |

启用此通道时，发送端的射频参数和 `R` 命令格式应与小车保持一致。
全部可用命令和限制见 [命令参考](docs/commands.md)。

## 软件结构

```text
car_firmware/
├── Component/
│   ├── Application/               # 初始化报告、AppTask、运行状态、纯按键状态机
│   ├── Bsp/                       # 板级硬件门面、稳定模块 ID 与名称
│   ├── HardWare/
│   │   ├── IMU/                  # ICM-42688-P 驱动与 VQF
│   │   ├── Motor/                # 编码器、TB6612、舵机
│   │   ├── OLED/                 # 当前未启用的 OLED 驱动
│   │   └── Telecontrol/          # nRF24L01+ 驱动
│   ├── Module/
│   │   ├── Basic/                # TaskReactor、SafeQueue
│   │   └── include/etl/          # Embedded Template Library
│   ├── Peripheral/               # USART DMA 封装
│   └── UserApp/
│       ├── CtrlAlgorithm/        # PID、LQR、腿部运动学
│       ├── Tasks/                # 五个继承 AppTask 的业务任务类
│       ├── ControlState.hpp      # 参数、反馈及腿目标快照
│       └── main.cpp              # 组合入口、初始化、安全门控
├── Core/                         # STM32CubeMX 生成代码
├── Drivers/                      # STM32 HAL / CMSIS
├── Middlewares/                  # FreeRTOS
├── CMakeLists.txt
├── CMakeLists_template.txt
├── STlink.cfg
├── STlink_hla.cfg                 # Vref 已确认误报时的低速兼容配置
├── tests/                          # 主机状态机、并发与业务回归测试
└── WL1_F411CEU6.ioc
```

C 入口是 `Core/Src/main.c`。`MX_FREERTOS_Init()` 只创建 `AppBootstrap`；
调度器启动后，该任务调用 `CPP_Main()` 进行硬件组合、逐项初始化和应用任务
创建，随后删除自身。这与参考工程的 app-main task 模型一致，同时避免在
调度器启动前创建软件定时器、信号量或调用会阻塞的初始化代码。

这里借鉴 [esp_idf_template](https://github.com/lk888l/esp32_idf/tree/main/esp_idf_template)
的入口组合、模块封装和分层思路，并按本项目需要调整启动方式：在 `main.cpp`
逐模块调用初始化，失败后保留诊断通道，最后统一安全门控。初始化不再经过工厂、
函数指针表或观察回调；业务仍由独立 FreeRTOS 任务运行。具体取舍和新增模块步骤见
[软件架构](docs/architecture.md)。

`MotionControlTask` 保留串级 PID、10 ms/50 ms 周期和原优先级，只在必要任务与
硬件安全门控通过后启动。`LQR` 算法类保留作实验，未调度的旧入口循环已移除。
`MainControl.*` 和 OLED 模块同样尚未接入应用路径。

## 开发约定

- `Core/` 中手写逻辑放在 `USER CODE`；GPIO 声明和配置变更同步 `.ioc`，避免重新生成丢失；
- `CMakeLists.txt` 标记为模板生成文件，持久修改应同步到
  `CMakeLists_template.txt`；
- 源文件 glob 使用 `CONFIGURE_DEPENDS`，新增任务文件会触发 CMake 重新检查；
- 任务继承 `AppTask`，在组合入口注入依赖，禁止复制或销毁运行中的任务；
- 新硬件在 `Bsp/HardwareModule.hpp` 分配稳定 ID，并在 `main.cpp` 显式初始化、记录结果；
- 控制共享数据通过 `ControlState` 快照传递，不跨任务暴露可写引用；
- 不要在 ISR 中调用普通 FreeRTOS API，只使用 `...FromISR` 版本；
- 会调用 FreeRTOS ISR API 的中断，其 NVIC 数值优先级不得小于 5；
- 控制任务中避免动态分配、阻塞式 I/O 和高频 UART 输出；
- 修改轮向、编码器方向或姿态符号后，必须架空验证闭环反馈方向；
- 修改遥控命令协议时，同步检查蓝牙客户端、小车固件和命令文档；
- 提交前至少完成 Debug、Release 构建和 `git diff --check`。
