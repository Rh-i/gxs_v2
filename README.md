# gxs_v2 下位机

STM32H723 三全向轮底盘固件，用于智能救援赛题的机器人下半身：底盘运动、遥控与上位机
指令仲裁、场地信息（出发区 / 安全区颜色）的确认与上报。

## 文件树

```
gxs_v2/
├── CMakeLists.txt · CMakePresets.json · gxs_v2.ioc   构建脚本 / CubeMX 工程
├── Core/              CubeMX 生成的初始化与中断（含 FreeRTOSConfig.h）
├── Drivers/           STM32H7 HAL + CMSIS
├── Middlewares/Third_Party/ICBSP   板级库（串口 / PWM / 编码器 / 电机 / 舵机 / 按键 / OLED）
├── user/
│   ├── board/         board_cfg（外设与设备实例）、board_init()、hardware_config.h（库配置入口）
│   ├── module/        chassis / host / host_protocol / field_page / module_cfg（全局实例）
│   ├── app/           app_init()、app_task.hpp；7 个任务壳在 app/task/
│   ├── docs/          上位机协议.md
│   └── tools/         proto_test.py（PC 端协议测试）
├── Flash/             OpenOCD / J-Link 烧录脚本
└── cmake/             工具链与 CubeMX 接入
```

## 硬件

| 项     | 参数                                             |
| ------ | ------------------------------------------------ |
| MCU    | STM32H723VGT6，550 MHz，1 MB Flash / 128 KB DTCM |
| 电机   | 3 路 H 桥，PWM 10 kHz（ARR 27499）               |
| 编码器 | 500 线 × 4 倍频，减速比 1:30，轮径 6.5 cm       |
| 舵机   | 2 路，TIM5_CH1 / CH2，500~2500 µs，270°        |
| 遥控   | R9DS，SBUS                                       |
| 显示   | SSD1306 128×64，I2C1，地址 0x3C                 |
| 按键   | KEY1 = PE4，KEY2 = PE5，按下为低                 |

串口分配：

| 串口    | 引脚               | 波特率 | 用途                 |
| ------- | ------------------ | ------ | -------------------- |
| USART1  | PB6 = TX，PB7 = RX | 921600 | 上位机协议           |
| UART5   | PB5 / PC12         | 100000 | R9DS SBUS            |
| UART8   | PE0 / PE1          | 921600 | 调试打印 + VOFA 波形 |
| USART10 | PE2 / PE3          | 921600 | 预留                 |

## 任务

FreeRTOS（CMSIS_V2），tick 1 kHz。优先级从高到低：

| 任务            | 周期       | 优先级      | 职责                                           |
| --------------- | ---------- | ----------- | ---------------------------------------------- |
| `motor_task`  | 1 kHz      | High1 (41)  | 三台电机的速度环，唯一调用 `update()` 的地方 |
| `host_task`   | 事件驱动   | High (40)   | 上位机串口收发，空闲时睡 `portMAX_DELAY`     |
| `key_task`    | 50 ms      | Normal (24) | KEY1 / KEY2 消抖与短按、长按识别               |
| `servo_task`  | 50 Hz      | Normal (24) | 舵机目标角推进                                 |
| `remote_task` | 100 Hz     | Normal (24) | 读 R9DS，按 CH5 决定控制源                     |
| `oled_task`   | 40 ms 节拍 | Low (8)     | 给节拍；画面与刷屏判断在 `module/field_page` |
| 库 `sys_task` | 10 ms      | 52          | ICBSP 的串口 / 总线巡检                        |
| 定时器服务      | —         | 20          | `FIELD_STATUS` 重发                          |

`motor_monitor_task`（1 kHz，VOFA 波形）默认注释掉，需要时在 `app_main.cpp` 打开。

## 功能

**控制源**。CH5 三挡：`+100` 上位机、`0` 强制停车、`-100` 遥控。遥控器掉线时自动交给
上位机并先停一次车。控制源不是上位机时，运动指令回 `ACK(3)`，正在跑的动作回
`MOVE_DONE(3)`。

**速度环**。1 kHz 任务里原子化采样编码器增量与 dt，一阶低通 100 Hz，三台电机各有独立
PID。速度环输出的是占空比，`out_max` 为 100。

**运动学**。三全向轮，轮心到中心 10 cm，平移限幅 130 cm/s、自转限幅 13 rad/s。电机顺序
为 M1 右前、M2 左前、M3 正后。

**上位机协议**。帧格式、指令表、回帧、测试字节串都在
[`user/docs/上位机协议.md`](user/docs/上位机协议.md)。要点：无版本字段，`AA 55` 帧头，
`0D 0A` 帧尾，`SUM` 从 `TYPE` 起累加。

**场地系模式（`CMD_POSE`）**。上位机在场地系里给速度 + 车头 yaw（0.1°、0~3599，
俯视逆时针为正、0° = 场地 +x），下位机用编码器角速度把 10 Hz 的 yaw 外推到每拍，
变换到车体系后下发；自转由上位机闭环。帧超时 300 ms 即停车并回 `EVENT(3)`。

**场地页**。画面与刷屏判断在 `user/module/field_page.cpp`，`oled_task` 只给 40 ms 节拍，画面不变时不刷。
OLED 显示四角出生点与红蓝两处安全区，右侧显示当前选中项。KEY1 短按换出生点，
KEY2 短按换颜色，长按 500 ms 推送 `FIELD_STATUS`（100 ms 一帧，共 10 帧，收到上位机的
`0xAC` 提前停止）；确认成功后右侧显示 `已发送` 一秒。

## 赛题：智能救援

场地为一块方形场地：四角各有一个**出发区**（1~4），场地中间有两处**安全区**（红、蓝）。
比赛开始时确定本队的出发区与安全区颜色，机器人从出发区出发，在上位机（视觉 + 导航）的
指挥下完成救援任务，最后回到对应颜色的安全区。

本固件承担的部分：

1. **现场信息确认**：在 OLED 场地图上选出发区与安全区颜色，长按确认后通过
   `FIELD_STATUS` 上报上位机（上位机只认这一帧）；
2. **运动执行**：接受上位机的速度 / 位移 / 舵机指令，驱动三全向轮底盘与两路舵机；
3. **安全兜底**：遥控器 CH5 随时夺回控制权，急停指令任何模式下都生效。

## 联调

上位机接 USART1。测试时用 CH343P（USB 厂商号 `1a86`）转到电脑，一般枚举成
`/dev/ttyACM0`，参数 921600 8N1。

```bash
python3 user/tools/proto_test.py find                              # 找哪个口在跑协议
python3 user/tools/proto_test.py -p /dev/ttyACM0 ping --count 5    # 判活
python3 user/tools/proto_test.py -p /dev/ttyACM0 monitor           # 解码打印所有回帧
python3 user/tools/proto_test.py -p /dev/ttyACM0 selftest          # 全流程自检
```

其余命令（速度、位移、舵机、急停、场地确认）见协议文档 §12。

## 调试

UART8 是调试口，`print_uart(...)` 的输出和 VOFA 波形共用这一路。VOFA 用 JustFloat 四通道，
观察对象由 `motor_monitor_index` 选择（0/1/2 对应三台电机，≥3 停发），测试波形由
`motor_test` 控制（0 关闭、1 方波、2 正弦、4 开环占空比）。两者都需要在调试器里改
RAM，改完不用重新烧录。测试波形不影响遥控 / 上位机，测试时自己别同时下发运动指令。
