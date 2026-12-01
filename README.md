# 车载滚球平衡系统

一套完整的滚球平衡小车工程，按职责分为三个独立部分：

| 部分 | 主控 | 职责 |
|---|---|---|
| `balance/` | STM32F407 | 平衡控制：视觉数据接收、球位置 PD + 慢积分、摆杆倾角 → 闭环步进绝对位置、状态机、任务心跳 |
| `chassis/` | TI MSPM0G3507 | 底盘：灰度循迹、双路电机 PWM、编码器测速、PID、JY61P 姿态、按键、OLED |
| `vision/` | K230 | 视觉：YOLOv5 检测钢球 + OpenCV 轮廓精修球心，像素→厘米标定，13 字节 UART 帧 + CRC16 |

数据链：

```
K230 (vision/)  --UART 13B, CRC16-->  STM32F407 (balance/)
                                          |
                                          v
                                     摆杆倾角 -> 丝杆步进绝对位置
```

底盘（`chassis/`）负责把车开到指定位置并保持车身姿态，平衡（`balance/`）在车上完成
滚球闭环，两者通过机械安装配合，软件上通过传感器数据独立运行。

## 目录

```
balance/                 STM32F407 平衡工程
  Core/                  CubeMX 外设初始化 + FreeRTOS 任务表
  add/
    application/         main_task、vision（UART 收帧）、chassis（命令定义）、test_task、monitor、imu
    middle/              pid_control：球位置 PD + 慢积分、29 点倾角-脉冲查表、状态机
    bsp/                 Emm_V5 闭环步进、servo、Buffer_usart 环形缓冲、
                         motor、encoder、pid、JY901s
    bsp_MPU6050/         MPU6050 + DMP 姿态解算
    bsp_oled/            OLED 显示

chassis/                 TI MSPM0G3507 底盘工程（CCS）
  bsp/
    Gray.c/.h            灰度传感器循迹
    motor.c/.h           双路电机 PWM + 方向
    encoder.c/.h         编码器测速
    pid.c/.h             PID
    jy61p.c/.h           JY61P 姿态
    key.c/.h             按键
    timer.c/.h           定时器节拍
    uart.c/.h            串口
    OLED.c/.h            显示
  empty.c                主程序
  empty.syscfg           SysConfig 外设配置（生成 ti_msp_dl_config.h/c）
  .ccsproject/.cproject  CCS 工程文件

vision/
  vision_V2.0.py         K230 视觉程序
```

## 平衡控制（balance/）

```
K230 像素坐标
      |  UART：0x55 … 0xAA，13 字节，CRC16-Modbus
      v
Vision_ParseFrame()  ->  g_robot_cmd
      v
Balance_Run()        球位置 PD + 近目标慢积分 -> 目标摆杆角度
      v
倾角-脉冲标定表插值（29 点）
      v
Emm_V5_Pos_Control() 闭环步进绝对位置
```

- 查表作为静态前馈，视觉位置是最终反馈；钢球接近目标且速度低时启用慢积分，
  学习一个很小的非零平衡角，补偿机械零点与安装水平误差。
- 视觉超过 200 ms 未更新自动切 `BALANCE_STOP`，避免失联后失控。
- 状态机：`STOP` / `MOVE_5CM` / `KEEP_CENTER` / `KEEP_ARBITRARY`。
- 调试只改 `g_debug_mode` 一个变量：`AUTO` / `RELEASE` / `MANUAL_PULSE` / `MANUAL_ANGLE`。

## 底盘（chassis/）

- `Gray` 读多路灰度，给出循迹偏差；
- `motor` 输出两路 PWM，`encoder` 读定时器计数得到轮速；
- `pid` 做速度环/循迹环，`jy61p` 提供航向，`OLED` 显示状态；
- `empty.syscfg` 定义引脚与外设，导入 CCS 后会自动重新生成 `ti_msp_dl_config.c/h`。

## 视觉（vision/）

- YOLOv5 在管道 ROI 内检测钢球，再用 OpenCV 轮廓 + 最小外接圆精修球心；
- 三点分段线性标定把像素映射成相对中心的厘米坐标；
- 按真实帧间隔估算沿管方向速度；
- 输出 13 字节 UART 帧（帧头 0x55、帧尾 0xAA、CRC16），字段与 `balance/add/application/vision.h` 一致。

## 编译

- `balance/`：用 STM32CubeMX 生成 `Drivers/` 与 `Middlewares/`（FreeRTOS）后加入 `add/`；
- `chassis/`：用 Code Composer Studio 导入工程，SysConfig 会生成底层配置；
- `vision/`：K230 上安装 `ultralytics`、`opencv-python`、`pyserial` 后直接运行。
