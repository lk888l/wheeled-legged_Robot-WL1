# 通过蓝牙更新 WL1 固件

本功能升级小车 STM32F411CEU6 的应用程序。ZX-D30 沿用现有接线和 9600 8N1 配置，模块 TX 接 PA10，RX 接 PA15。电脑可以直连 BLE，也可以通过经典蓝牙 SPP 模块的虚拟串口传输。

## 首次安装

在 `car_firmware` 目录执行以下命令。已有 WL1 车辆用 `flash_update` 安装引导程序和应用，同时保留扇区 7 的调参记录。空片或需要恢复出厂设置时才选 `flash_factory`，该目标会清除原调参。

```sh
cmake -S . -B build/Release -G Ninja -DCMAKE_BUILD_TYPE=Release -DWL1_COMMAND_UART_BAUD=9600
cmake --build build/Release --parallel
cmake --build build/Release --target flash_update
```

第三条命令需要连接 ST-Link。以后发布应用时只需前两条命令，交付生成的 `build/Release/WL1_F411CEU6.ota`。如果模块已配置其他波特率，首次安装时让 `WL1_COMMAND_UART_BAUD` 与模块一致。常驻引导程序使用首次烧录时的设定；改变它需要再次用 ST-Link 更新。

## 使用 ZX-D30

1. 支撑车体，让车轮离地，断开微信遥控、VOFA+ 等占用模块的客户端。
2. 按住板载 **PA0 / KEY**，按下并释放 **RESET**，约一秒后松开 KEY。引导程序会一直等待连接。维护期间两轮电机和两路舵机的 PWM 保持低电平。
3. 在电脑安装 BLE 支持，扫描并记下自己模块的地址。

```sh
python -m pip install bleak
python tools/wl1_ota.py scan
```

4. 将下面的示例地址替换为扫描结果，然后上传。工具订阅 FFE1 通知，优先通过 FFE2 写入，每个 BLE 分片最多 20 字节。

```sh
python tools/wl1_ota.py upload build/Release/WL1_F411CEU6.ota --ble C8:47:80:12:6B:B2
```

5. 工具显示字节进度，待设备确认整包校验并应答启动命令后，MCU 自动复位。默认波特率下请预留数分钟。用原有客户端发送 `@ping\n`（末尾为换行），可确认新应用命令通道已启动。

### 使用蓝牙虚拟串口

JDY-31 等 SPP 模块先在系统中配对，找到其出站串口号。按同样的按键步骤进入维护，再运行以下命令，将 `COM5` 改为实际端口。

```sh
python -m pip install pyserial
python tools/wl1_ota.py upload build/Release/WL1_F411CEU6.ota --port COM5 --baud 9600
```

## 中断与恢复

| 现象 | 处理 |
| --- | --- |
| 找到设备但没有引导程序回应 | 确认已松开 RESET、按键是 PA0，其他客户端已断开，模块与引导程序的 UART 波特率相同。旧版应用需要先用 ST-Link 安装一次引导程序。 |
| 上传中蓝牙断连 | 重新执行同一条上传命令。设备仍在维护模式且未复位时会返回已写入的偏移。 |
| 写入中掉电或镜像 CRC 错误 | 再次上电，设备会留在维护模式。重新上传完整有效包即可；单应用分区在擦除后需传完才能恢复运行。 |
| 已完成校验，但没有收到启动应答 | 松开 PA0 后复位，使用 `ping` 检查应用。 |
| 误选 `.bin`、`.hex`、其他板型的包 | 选择当前工程生成的 `.ota`。上位机在连接前检查包头、板型、链接地址和校验值。 |

## Flash 布局与校验

扇区划分依据 STM32F411xE 的物理擦除边界。[ST 参考手册 RM0383，第 3.3 节](https://www.st.com/resource/en/reference_manual/dm00119316-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=44)

| 扇区 | 地址范围 | 用途 |
| --- | --- | --- |
| 0–1 | `0x08000000..0x08007FFF` | 常驻引导程序，32 KiB |
| 2–6 | `0x08008000..0x0805FFFF` | 前 512 字节预留给清单，应用向量表位于 `0x08008200`，应用最多 359,936 字节 |
| 7 | `0x08060000..0x0807FFFF` | 运动参数日志，蓝牙升级全程保留 |

升级包由 32 字节小端包头和原始应用组成。包头记录格式版本、板型、加载地址、长度、应用 CRC32、包头 CRC32 和提交标记。每个数据帧独立校验，设备确认后才发送下一块。写完后，引导程序从 Flash 复验应用 CRC32、栈指针、复位向量与镜像内的板型及地址标记，最后写入提交标记。每次正常启动都重新检查已提交的镜像。

本版使用 CRC32 检测损坏，接受开发者自行构建的兼容包。升级包没有发布者签名，进入维护模式后应使用来源可信的固件。

## 实板验收

首次迁移后用 `ping` 检查正常启动，记录已保存的参数。按键进入维护并上传另一版应用，复位后核对应用行为和参数。再分别在传输中断开蓝牙、在写入中切断电源，验证能重传、能正常启动、参数仍在。可经 SWD 比较升级前后扇区 0–1 与扇区 7 的读回数据，并用示波器确认维护期间电机和舵机没有 PWM 脉冲。
