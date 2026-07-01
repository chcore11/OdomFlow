# AGV 底盘接线说明

## 控制器

- 开发板：STM32G474RE / NUCLEO-G474RE
- 所有下表引脚均按当前 CubeMX 生成代码和板级程序核对。
- 不要在电机带载时插拔信号线。

## TB6612 与电机

| 功能 | STM32 引脚 | 外设/说明 | TB6612 端 |
|---|---|---|---|
| 左轮 PWM | PB4 | TIM3_CH1 | PWMA |
| 左轮方向 1 | PA1 | GPIO output | AIN1 |
| 左轮方向 2 | PA4 | GPIO output | AIN2 |
| 右轮 PWM | PB10 | TIM2_CH3 | PWMB |
| 右轮方向 1 | PB0 | GPIO output | BIN1 |
| 右轮方向 2 | PB5 | GPIO output | BIN2 |
| 驱动使能 | PA6 | GPIO output | STBY |

- 左电机连接 TB6612 的 AO1/AO2，右电机连接 BO1/BO2。
- 上电默认 PWM 为 0 且 STBY 拉低。
- 若单侧方向相反，优先修改 `main.c` 中对应的 `LEFT_MOTOR_INVERT` 或 `RIGHT_MOTOR_INVERT`，不要带电交换线缆。

## 编码器

| 编码器 | 信号 | STM32 引脚 | 当前模式 |
|---|---|---|---|
| 左轮 | A 相 | PA7 | EXTI7，上升沿 |
| 左轮 | B 相 | PB6 | GPIO input，方向判定 |
| 右轮 | A 相 | PC1 | EXTI1，上升沿 |
| 右轮 | B 相 | PC0 | GPIO input，方向判定 |

- 编码器输出电平必须与 STM32 3.3 V GPIO 兼容。
- 当前软件期望车辆前进时左右计数均为正；若符号相反，调整 `LEFT_ENC_DIR` 或 `RIGHT_ENC_DIR`。
- 编码器供电和电机动力线尽量分开走线；线较长时建议使用双绞线并做好去耦。

## HC-05 蓝牙串口

| HC-05 | STM32 引脚 | 说明 |
|---|---|---|
| RXD | PC10 / USART3_TX | STM32 发往 HC-05 |
| TXD | PC11 / USART3_RX | HC-05 发往 STM32 |
| GND | GND | 必须共地 |
| VCC | 按模块板规格供电 | 常见带底板模块可接 5 V，裸模块需核对规格 |

串口配置为 9600-8-N-1，无硬件流控。确认所用 HC-05 模块 RXD 的逻辑电平要求；必要时对 STM32 TX 到 HC-05 RX 使用合适的电平/分压方案。

## 电源与共地

- TB6612 `VM` 接电机电源，电压必须符合电机和驱动器规格。
- TB6612 `VCC` 接逻辑电源，建议与 STM32 3.3 V 逻辑兼容。
- NUCLEO GND、TB6612 GND、电机电源负极、编码器 GND、HC-05 GND 必须共地。
- 不要从 NUCLEO 的 3.3 V 引脚直接给电机供电。
- 电机电源入口和 TB6612 附近应布置合适的储能及去耦电容。
- 首次上电将车轮悬空，使用限流电源更安全；方向错误或失控时立即发送 `s` 或切断电机电源。

