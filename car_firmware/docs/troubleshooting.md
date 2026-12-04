# 调试与故障排查

本文按“安全与供电 → 启动日志 → 传感器 → 执行器 → 无线协议”的顺序排查。
不要在传感器方向和硬件接线尚未确认时直接提高 PID。

## 最小安全上电检查

1. 架空车轮，或断开 TB6612 的电机功率；
2. 使用限流电源，确认逻辑 3.3 V 和舵机/电机电源没有接反；
3. ST-Link、串口、nRF、传感器和电机驱动共地；
4. nRF24L01+ 只接 3.3 V，并在模块附近放置去耦电容；
5. 烧录后执行 verify，再复位运行；
6. USART1 使用 PA15/PA10、默认 9600, 8-N-1（模块与固件必须一致）；
7. 默认 7 个初始化结果与 nRF 的 `[init][SKIP]`；以 `[app] state=...` 结束；
8. 暂不开启电机功率，分别检查 IMU、编码器和舵机。

## 启动日志

| 日志 | 含义 |
| --- | --- |
| `[init][ OK ] <name>` | 该硬件步骤完成；固件继续下一项 |
| `[init][FAIL] <name>` | 该硬件步骤失败；固件记录失败位并继续下一项 |
| `[task][ OK ] <name>` | 对应应用任务创建成功 |
| `[task][FAIL] <name>` | 任务创建失败，优先检查 FreeRTOS heap 和任务栈 |
| `[app] state=ready control=on ...` | 所有启动门控通过，平衡控制已启用 |
| `[app] state=init-failed control=off ...` | 至少一个控制必需硬件步骤失败，执行器保持安全状态 |
| `[runtime][FAIL] imu read; control stopped` | 连续 3 次 IMU 读取失败，已在运行期关断输出 |
| `nRF: send success` | TX 完成且收到 ACK |
| `nRF: send fail` | 达到最大自动重发次数 |
| `receive: ...` | 收到无法匹配的文本命令 |

nRF 默认关闭；显式启用后才回读 RF channel 和 address width。通信失败不阻止平衡。
nRF 启用时，SPI DMA 虽然完成但模块缺失、
MISO 悬空或寄存器值不匹配时，`radio-nrf24` 仍会报告失败。

## 常见现象

| 现象 | 优先检查 |
| --- | --- |
| 无任何日志、LED 不翻转 | 供电、BOOT0、复位、时钟、HardFault、镜像地址 |
| `[task][FAIL] ...` | 32 KiB FreeRTOS heap、任务栈、重复创建对象 |
| `[init][FAIL] imu-icm42688p` | 检查 U3 第 4 脚 SDA（PB7）、第 5 脚 SCL（PB8）、3.3 V 上拉和共地。第 6 脚 CS 飞线接 3.3 V。检查第 3 脚 AD0（PB6）电平，低电平对应 `0x68`，高电平对应 `0x69`。该地址应在寄存器 `0x75` 返回 `0x47` |
| IMU 值跳变或缓慢漂移 | 安装方向、振动、陀螺零偏、采样周期 |
| 手转轮子但 RPM 为 0 | TIM2/TIM3 引脚、编码器供电、相线和计数器 |
| 电机一上电就全速 | 反馈符号、Pitch 偏置、编码器左右映射、PWM 方向 |
| 左右轮纠偏方向相反 | TB6612 B 反相配置、左右电机接线、差速符号 |
| 舵机顶到机械限位 | PA2/PA3 映射、舵机装配零位、`-10°` 偏置、连杆尺寸 |
| 遥控器有发送但小车不响应 | 默认关闭 nRF；启用后检查地址、频道、速率、payload 长度、PA12 IRQ |
| 微信搜不到 HC-05/JDY-31 | 经典 SPP 模块不能连接 BLE 接口；需要 BLE UART 模块 |
| 蓝牙串口无数据 | 模块 TX→PA10、RX→PA15，共地，波特率与当前构建一致 |
| 串口偶尔少日志 | UART 固定发送缓冲已满；高频日志会被丢弃 |
| PC13 连闪 2 次 | 硬件初始化失败；执行 `status` 或读失败位图 |
| PC13 连闪 3 次 | 应用任务创建失败；检查 heap 和任务栈 |
| PC13 连续快闪 | 运行期 IMU 读取故障，输出已关闭 |

## IMU 排查

原板 U3 的 1 脚是 +5 V。按替换模块的供电规格和丝印接线，确认 CS 和两根 I²C 上拉均接 3.3 V。驱动在 `0x68`、`0x69` 探测 ICM-42688-P 并核对芯片身份。[ICM-42688-P 接线表](../README.md#icm-42688-p)

断开电机功率，在串口执行以下命令。

```text
control off
showimu -y
```

静止放置时 Roll/Pitch 应稳定，六轴融合的 Yaw 可以随时间漂移。分别俯仰和侧倾车身，确认 Pitch 和 Roll 的轴与正负方向。如果两轴互换或反向，在 `BoardImu.cpp` 中调整 `kBodyAxes`，重新构建并重复检查。确认后停止连续输出。

```text
showimu -n
```

`control off` 时 VQF 继续在线估计陀螺零偏，可让车身保持静止，待姿态稳定后再恢复控制。
若更换 IMU 后出现振荡，先核对轴向和符号，再检查传感器滤波延迟、1 kHz 寄存器更新率及 10 ms 控制周期。

更换 ICM-42688-P 或调整安装方向后应重新检查姿态及平衡基准。`anglebias <值>` 设置最小腿高的持久运行时
基准，`anglebias` 查询基准和实际补偿值；执行 `save` 后重启恢复已保存基准；无有效记录时使用 9.5° 默认值。
使用 `controlstate` 区分控制任务已运行和姿态已满足启动门控。

## 编码器和电机排查

先保持电机断电，执行：

```text
showrpm -y
```

手动分别转动左右轮，确认：

- 左轮只影响 `A`，右轮只影响 `B`；
- 同向转动时符号符合预期；
- 静止时数值回到 0；
- 50 ms 采样窗口内没有明显随机跳变。

完成后执行 `showrpm -n`。

闭环方向检查时，将车体固定在支架上并短时接通电机功率。车体向前倾时，车轮
应向前追赶重心；若相反，应先修正 IMU/PWM 方向，不能靠增大 PID 解决。

`motor` 命令在当前 PID 路径中不会直接驱动电机，不能用它作为硬件点动测试。
TB6612 的零命令有独立安全分支，compare 保持 0，不会应用当前配置的死区。
进入安全模式时还会把四个方向脚拉低。

## 舵机与腿部机构

从最低安全高度开始：

```text
legheight 44.5
```

再小步增加，例如：

```text
legheight 50
legheight 60
```

任务会把实际目标限制为 `44.5..78.5 mm`。若两侧方向不同或顶住：

1. 检查 PA2 是否连接左腿、PA3 是否连接右腿；
2. 检查右舵机反向脉宽映射；
3. 检查两侧装配零位和代码中的 `-10°` 偏置；
4. 对照 `LegKinematics.hpp` 的连杆长度；
5. 断电手动确认机构全行程没有死点。

不要依赖软件限幅代替机械限位。

## 无线链路

两端必须同时满足：

1. RF channel 为 2；
2. data rate 为 2 Mbps；
3. 地址为 `11 52 01 31 41`；
4. Pipe 0 payload width 为 32；
5. auto ACK 开启；
6. payload 是补零的 ASCII 文本；
7. 字段顺序为 Turn、Velocity、Roll、Height；
8. 小车 PA12 配置为上拉输入、下降沿 EXTI；
9. SPI2 RX/TX DMA 中断和 EXTI15_10 中断正常。

典型中心帧：

```text
R 0.0 -0.0 0.0 61.5
```

若遥控器持续报告 `radio: no ACK`：

- 检查小车是否已经上电并进入 RX；
- 检查 nRF 3.3 V 在发射瞬间是否跌落；
- 检查 CE、CSN 和 IRQ 是否接反；
- 在 `NRF24L01P::signal_IRQEvent()` 设置断点，确认 RX_DR；
- 检查 SPI DMA 信号量能否在 100 tick 超时前释放。

`nrfsend` 和 `nrfshow` 会让小车临时进入 TX。排查正常遥控接收时先执行
`nrfshow -nn`，并避免主动发送测试帧。

## 构建问题

### 找不到构建工具

```sh
cmake --version
arm-none-eabi-gcc --version
ninja --version
```

如果没有 Ninja，可使用：

```sh
cmake -S . -B build/Debug -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug --parallel
```

不要在同一个构建目录中切换 CMake 生成器。生成器或工具链路径变化后，使用
新的构建目录重新配置。

### 找不到 `arm-none-eabi-*`

将 Arm GNU Toolchain 的 `bin` 目录加入 `PATH`，确保 `gcc`、`g++`、
`objcopy`、`objdump` 和 `size` 来自同一套工具链。

### 链接空间不足

构建时会打印 RAM/FLASH 占用，详细来源见 `WL1_F411CEU6.map`。优先检查：

- 新增任务的栈深度；
- 全局/静态缓冲；
- 浮点格式化和未使用的 C++ 模板实例；
- 是否误把新的第三方源码目录全部加入递归 glob。

## OpenOCD 与 GDB

烧录并校验：

```sh
openocd -f STlink.cfg \
  -c "program build/Debug/WL1_F411CEU6.elf verify reset exit"
```

启动 GDB server：

```sh
openocd -f STlink.cfg
```

另一个终端连接：

```sh
arm-none-eabi-gdb build/Debug/WL1_F411CEU6.elf
```

```gdb
target remote localhost:3333
monitor reset halt
load
monitor reset run
```

没有连接串口或外部模块时，等待约 1 秒后中断目标并读取启动状态：

```gdb
monitor reset run
shell sleep 1
monitor halt
p g_app_system_state
p/x g_app_hardware_attempted_mask
p/x g_app_hardware_failed_mask
p/x g_app_task_failed_mask
p g_app_control_enabled
```

仅连接主控板时，默认构建中缺少 ICM-42688-P 对应 bit 1，`g_app_hardware_failed_mask` 为 `0x02`。
启用 nRF 且两个模块均未连接时，bit 7 也会置位，失败位图为 `0x82`。两种情况下状态均为 `initialization_failed`（数值 3），
`g_app_control_enabled` 必须为 0。编码器、电机和舵机步骤只能验证 MCU 定时器
是否成功启动，无法在没有反馈/识别引脚的情况下判断板外器件是否物理存在。

以下为本次任务类/按键改造之前的历史上板记录，连续 3 次复位结果一致。
2026-09-05 改造仅做软件验证；这些数值不能作为新版的上板证明。新版无外部模块时
还应创建 ButtonA0，任务尝试位图预计为 `0x13`；`motor` 拒绝文本也已更新。

| 检查项 | 实测值 | 结论 |
| --- | --- | --- |
| 硬件尝试 / 失败位图 | `0xFF / 0x82` | 8 项全部执行；IMU、nRF 失败后仍继续 |
| 任务尝试 / 失败位图 | `0x03 / 0x00` | 仅 Heartbeat、CommandService 创建成功 |
| 系统状态 / 控制门 | `3 / 0` | `initialization_failed`，控制关闭 |
| TIM1 CCR1 / CCR2 | `0 / 0` | 左右轮 PWM 为零 |
| PA6、PA7、PB0、PB1 | 全部低电平 | TB6612 四个方向输入关闭 |
| TIM9 CCER、CCR1、CCR2 | `0 / 0 / 0` | 两路舵机 PWM 已停止 |
| PC13 LED | 两次约 120 ms 点亮，随后约 640 ms 熄灭 | `init-failed` 心跳符合设计 |

ST-Link VCP（COM22，115200 8-N-1）串口实测同时覆盖 LF 和 CRLF 帧：

| 输入 | 实测应答 |
| --- | --- |
| `ping` | `pong state=init-failed control=off` |
| `status` | `status=init-failed control=off hw_fail=130 task_fail=0` |
| `motor 100 100` | `motor rejected: control is in safe mode` |
| `unknown_probe` | `receive: unknown_probe` |

执行被拒绝的 `motor` 命令后再次读取寄存器，TIM1/TIM9 CCR 仍全部为 0，四个
TB6612 方向位仍为低电平。

若 OpenOCD 报告 target voltage 过低，应先用万用表确认目标板 VCC 和 ST-Link
Vref，不能仅凭“仍能识别芯片”忽略欠压。若已独立确认供电正常且该探头属于
已知测量误报，可改用 `STlink_hla.cfg`：复位和寄存器调试使用 100 kHz，整片
Flash 写入在 `reset halt` 后显式切换到 1800 kHz；本次 V2J48M35 在此速度完成
校验，400 kHz 会映射到 240 kHz 并出现算法超时。本项目
所连接的 ST-LINK/V2 已通过 CPUID 读取、ELF 写入校验和多次复位运行验证。
标准探头仍应优先使用 `STlink.cfg`。

## CubeMX 重新生成检查项

使用 `WL1_F411CEU6.ioc` 重新生成后至少检查：

PA0 必须保留 `KEY_A0` 上拉输入及低有效配置，不开启 EXTI；PC13 仍是低有效 LED。

1. MCU 仍为 STM32F411CEU6，HSE 25 MHz，SYSCLK 100 MHz；
2. `Core/Src/freertos.c` 的 `StartAppBootstrap()` USER CODE 中仍在调度器启动后
   调用 `CPP_Main()`，而 `MX_FREERTOS_Init()` 不提前调用它；
3. FreeRTOS tick 仍为 1 kHz、heap 仍满足任务创建需求；
4. USART1 仍映射 PA15/PA10，RX/TX DMA 分别为 Stream 5/7；
5. SPI2 仍映射 PB13/PB14/PB15，DMA 分别为 Stream 3/4；
6. PA12 仍为上拉输入、下降沿 EXTI，优先级为 6；
7. SPI/UART DMA 中断优先级仍为 5；
8. TIM1/TIM2/TIM3/TIM9 的引脚、prescaler 和 period 未改变；TIM2/TIM3 的四路编码器
   输入保留上拉，两个定时器的 IC1Filter/IC2Filter 均为 15；
9. I2C1 配置为 PB8/SCL、PB7/SDA、AF4 开漏上拉、400 kHz。PB6 配置为 AD0 弱下拉输入。
10. CMake 中 `Component/Application`、`Component/Bsp` 和 UserApp 的 include/source
    glob 仍完整；
11. Debug 和 Release 都能完成编译、链接并生成 ELF/HEX/BIN。

## 保存失败或重启参数不符

先发 `params` 查看 `flash_valid/unsaved/armed/enabled`。普通 save 可以在平衡运行中
执行，无需 control off；busy 表示启动中或存储已被占用，或正在运行时请求了 recycle。
只有回收维护需要 control off 并等待 armed=false；初始化或 IMU 故障不能用 control on 绕过。
`save: unchanged` 代表当前设置已经持久化。`full` 需显式 `save recycle`，擦除期间
断电可能丢失历史记录。保留调参时使用 `flash_update`，只擦除扇区 0–6；链接脚本
保留 0x08060000 起的 128 KiB 参数区。空芯片或其他固件转入使用 `flash_factory`，
明确擦除扇区 7 并写入默认记录，避免旧数据占满日志或后面的旧有效记录覆盖默认值。
详见 [烧录方式](flash-images.md) 和 [实板验证](flash-images-validation-2026-09-19.md)。

旧文档中 `anglepid -p` 的固定模式已改为中间腿高基准调节；固定值请使用
`anglepid -manual <value>`。旧实板报告仅适用于各自指定的历史镜像；当前烧录和
持久化验证以 2026-09-19 报告为准，协议以 [命令参考](commands.md) 为准。
