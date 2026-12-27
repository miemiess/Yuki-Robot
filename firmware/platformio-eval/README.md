# MMY-TwoWheelRobot V2.1B～V2.1F 双板编译验证

V2.1F 沿用 E 版的硬件窗口和舵机分配，未改变 MCU 引脚。示例不含 U9 事件锁存、舵机总线容错和整机保护，实际电路验收另见[试制清单](../../hardware/pcb/v2-midsize/revF/QUALIFICATION.md)。

建议用 PlatformIO 管理两套固件，在同一工程内分开编译。先用 Arduino 和 SimpleFOC 调通单轮，再验证双轮电流采样。G431 的定时器、ADC 注入组和时钟用 STM32CubeMX 复核，必要时局部使用 HAL 或 LL。

**这里的程序只验证编译和链接，不能用于驱动机器人。** 未烧录，未测试板间通信、传感器、双路电流环、平衡性能或故障保护。对应[双板原理图和 BOM](../../hardware/pcb/v2-midsize/revF/README.md)及[接线与验收顺序](../../hardware/pcb/v2-midsize/revF/PINOUT.md)。

## 在 Windows 上复现

用 VS Code 的 PlatformIO 扩展打开包含 [platformio.ini](platformio.ini) 的本目录。在 PlatformIO 终端中执行以下命令，首次运行需要下载平台和依赖。只选 Build，暂不执行 Upload。

```powershell
pio run -e foc06
pio run -e host07
pio run -e imu07
```

| 环境 | 本次验证内容 | 静态 RAM | 程序占用 |
|---|---|---:|---:|
| [foc06](src/foc06.cpp) | STM32G431CBU6，两组 6PWM 驱动、电流采样和 MT6701 SSI 对象，未初始化功率级 | 1,872 / 32,768 B | 26,764 / 131,072 B |
| [host07](src/host07.cpp) | ESP32-S3-N4，USB CDC、两路 UART 和 I²C 调用，ESP-NOW 与 TWAI 仅检查头文件 | 24,400 / 327,680 B | 334,661 / 1,310,720 B |
| [imu07](src/imu07.cpp) | 07 分时读 U6 与 J4 的 WHO_AM_I，轮驱请求保持低 | 22,816 / 327,680 B | 299,725 / 1,310,720 B |

### IMU 首次上电检查

只接已验证的逻辑电源，断开电机和舵机。先按[装配表](../../hardware/pcb/v2-midsize/revF/README.md#imu-选择)选一种 IMU，断电换装。imu07 使用 SPI 模式 0、1 MHz，串口 115200，每秒打印两路结果。U6 片选 GPIO39，J4 片选 GPIO10，寄存器 0x75 的期望值为 0x47。未装位置可能读到浮空值。先单独验证各路，再考虑两颗同时插装，逐片验证未选中的 SDO 高阻。示例只读标识，尚未验证中断、采样、标定或闭环。

本次使用 PlatformIO Core 6.2.0。表中只计入验证程序，无法由此推算完整固件的 CPU 负载或控制频率。07 使用 [S3 DevKitC-1](https://docs.platformio.org/en/latest/boards/espressif32/esp32-s3-devkitc-1.html) 模板并覆盖为 4 MB Flash，已核对生成的分区表末地址为 0x400000（不含）。程序占用的分母是单个应用分区容量。

## 06 板的移植注意事项

1. 固定 `ststm32@19.7.1`、STM32duino 2.12.0、[SimpleFOC 2.4.0](https://github.com/simplefoc/Arduino-FOC/releases/tag/v2.4.0) 和 SimpleFOCDrivers 1.0.9。实测升级到 `ststm32@20.1.0` 后，SimpleFOC 的 `stm32_mcu.cpp` 调用 `enableTimerClock` 时参数类型不匹配，编译失败。
2. [MicroSpora 示例](https://github.com/simplefoc/microspora_simplefoc_firmware/blob/main/platformio.ini)同样采用 [genericSTM32G431CB](https://docs.platformio.org/en/stable/boards/ststm32/genericSTM32G431CB.html)。本板 PC6 用于右轮 PWM，PA11、PA12 用于编码器片选，下载和调试走 J2 的 ST-Link / SWD。USART3 已改到 PB10、PB11，避免占用 PA2、PA3。板间串口不要混发调试日志。模板默认使用 HSI，单独定义 `HSE_VALUE` 不会切换到外部 16 MHz 晶体。
3. 已查到左轮 TIM1、右轮 TIM8 和两个 ADC 的目标映射。右轮 PC6、PB3、PB8、PB4、PB9、PB5 对应 TIM8 的复用项，PA0 需选择 ADC2_IN1。实际初始化后要读回配置，并用示波器检查互补波形、死区和采样触发。两颗 MT6701 分别使用 SPI1、SPI3，避免默认 MOSI 占用 PA7、PB5。驱动寄存器共用 SPI2。
4. **先校准电流增益。** [SimpleFOCDrivers 1.0.9 的 DRV8316 枚举](https://github.com/simplefoc/Arduino-FOC-drivers/blob/v1.0.9/src/drivers/drv8316/drv8316.h)将 00、01、10、11 标作 0.15、0.1875、0.25、0.375 V/A。[TI DRV8316C 数据手册第 12 页](https://www.ti.com/lit/ds/symlink/drv8316c.pdf#page=12)给出的实际增益依次为 0.15、0.30、0.60、1.20 V/A。代码中的 300 mV/A 只用于构造对象，没有设置硬件寄存器。启用电流环前应按 C 版写入并回读两颗驱动的配置，以已知电流核验零点、比例和方向。
