# RotatingWheel

基于 STM32F103 的旋转轮控制工程，包含车轮速度/定距控制、转向位置控制、RS485 Modbus RTU 从机，以及 Python/Tkinter 上位机。

## 功能

- 车轮直流电机闭环调速
  - PI + 摩擦前馈
  - 目标速度斜坡
  - 低速自适应测速窗口
  - PWM 1ms 分段逼近
  - 快衰减 / 慢衰减运行中切换
- 车轮定距移动
  - 按剩余距离提前减速
  - 到位后锁定，避免过冲回弹
- 转向位置控制
  - PA7 每圈原点回零
  - 绝对角度 / 相对角度
  - 到位迟滞，抑制减速箱回差抖动
- RS485 Modbus RTU 从机
  - 9600-8-N-1
  - 默认从机 ID：`1`
  - 支持参数配置、控制、状态反馈
  - 支持广播同步执行
- 上位机
  - Python + Tkinter
  - 串口连接、轮询、配置读写
  - 从机 ID 扫描
  - 快/慢衰减切换

## 硬件连接

| 功能 | 引脚 / 外设 |
|---|---|
| 车轮电机 PWM | TIM1_CH1/CH2，PA8/PA9 |
| 转向电机 PWM | TIM1_CH3/CH4，PA10/PA11 |
| 车轮 AS5600 | 软件 I2C，PB10=SCL / PB11=SDA |
| 转向 AS5600 | 软件 I2C，PB8=SCL / PB9=SDA |
| 转向每圈原点 | PA7，EXTI 捕获 |
| RS485 Modbus | USART2，PA2=TX / PA3=RX |
| RS485 方向控制 | PA4=DE |
| 无线调试 | USART1，PB6=TX / PB7=RX，9600-8-N-1 |

PWM 频率为 `20kHz`，控制占空比范围为 `-1000 ~ +1000`：

- `0`：停止
- 正数：正转
- 负数：反转

## 目录结构

```text
Core/                       STM32 应用与驱动源码
  Inc/                      头文件
  Src/                      源文件
Drivers/                    STM32 HAL / CMSIS
Host/                       Python 上位机
MDK-ARM/                    Keil MDK 工程
RotatingWheel.ioc           STM32CubeMX 工程配置
RS485_MODBUS_PROTOCOL.md    Modbus 协议说明
```

## 编译与烧录

使用 Keil MDK 打开：

```text
MDK-ARM/RotatingWheel.uvprojx
```

编译后通过 J-Link / ST-Link 烧录。

主要配置：

- MCU：STM32F103xB
- 系统时钟：72MHz
- PWM：TIM1，20kHz
- RS485：USART2，9600-8-N-1

## 上位机

安装依赖：

```bat
cd Host
pip install -r requirements.txt
```

启动：

```bat
python modbus_gui.py
```

使用步骤：

1. 选择 RS485 对应的 COM 口；
2. 连接；
3. 从机 ID 填 `1`，或点击“扫描ID”；
4. 读取配置 / 发送速度、位置、转向指令。

> 同一个 COM 口不要同时被串口监控软件和上位机打开，否则会出现响应被抢走或超时。

## Modbus 协议

完整寄存器表、报文示例和写入顺序见：

```text
RS485_MODBUS_PROTOCOL.md
```

常用寄存器：

| 地址 | 名称 | 说明 |
|---|---|---|
| `0x0000` | DEV_ID | 从机 ID |
| `0x0001` | FW_VER | 固件版本 |
| `0x0002` | STATUS | 状态位 |
| `0x0003` | FAULT | 故障码 |
| `0x0020` | WHEEL_MODE | 车轮模式：0 停止 / 1 恒速 / 2 定距 |
| `0x0021` | WHEEL_SPEED_SET | 车轮目标速度 mm/s |
| `0x0022~23` | WHEEL_DIST_SET | 定距距离，int32 |
| `0x0025` | WHEEL_TRIG | 写 1 执行车轮命令 |
| `0x0026` | WHEEL_DECAY_MODE | 0=快衰减，1=慢衰减 |
| `0x0040` | STEER_MODE | 0 保持 / 1 绝对角 / 2 相对角 |
| `0x0041` | STEER_ANGLE_SET | 目标角度 |
| `0x0042` | STEER_TRIG | 写 1 执行转向命令 |
| `0x0043` | STEER_DECAY_MODE | 0=快衰减，1=慢衰减 |

## 注意事项

- 电机首次运行前先确认转向、编码器方向和限位。
- 转向回零需要 PA7 原点信号正常。
- 大电流运行时注意 AT8236 散热和电源容量。
- 慢衰减在零占空比时是刹车保持，快衰减在零占空比时是滑行。
- 调试完成后建议关闭 `MODBUS_VERBOSE_DEBUG`，避免 9600 无线调试输出阻塞主循环。
