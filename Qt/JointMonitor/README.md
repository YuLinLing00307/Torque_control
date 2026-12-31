# JointMonitor — 关节模组 SFC 在线监视 Qt 上位机

Qt 5.9 (MinGW 32-bit) / QtSerialPort / QtCharts。目标：在线观察 SFC 运行时的力矩、速度指令、位置、电流曲线，并可发 `START` / `STOP`。

## 目录

```
Qt/JointMonitor/
├── JointMonitor.pro      qmake 工程
├── main.cpp
├── mainwindow.h/.cpp    主界面：串口、2×2 曲线、日志、CSV 导出
├── frameparser.h/.cpp   二进制遥测帧解析（AA 55 帧头 + CRC16-CCITT）
├── tests/test_parser.cpp 解析器单测（合成帧）
└── release/JointMonitor.exe 已编译 + windeployqt 打包，可直接双击运行
```

## 编译 / 运行

已用 `E:\Qt\5.9\mingw53_32` 编译通过，`release/JointMonitor.exe` 已用 windeployqt 配好 DLL，可直接双击。
重新编译：

```powershell
$env:Path = "E:\Qt\5.9\mingw53_32\bin;E:\Qt\Tools\mingw530_32\bin;" + $env:Path
cd E:\1STM32\Torque_control\Qt\JointMonitor
qmake JointMonitor.pro
mingw32-make -j4
```

## 串口协议（USART1，921600 8N1，固件 DMA TX/RX）

### 下行遥测帧（板子 → Qt，23 字节，小端，RUN 中 25 Hz）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2 | 帧头 | `AA 55` |
| 2 | 1 | len | 固定 18 |
| 3 | 4 | t_ms | u32，毫秒时间戳（uwTick） |
| 7 | 2 | raw | i16，mN·m（滤波前原始力矩） |
| 9 | 2 | f | i16，mN·m（去重力后的外力矩） |
| 11 | 4 | vel | i32，counts/s（速度指令） |
| 15 | 4 | pos | i32，counts（输出位置） |
| 19 | 2 | cur | i16，‰（电流实际值） |
| 21 | 2 | crc16 | CRC16-CCITT(poly 0x1021, init 0xFFFF)，覆盖字节 0..20 |

固件主循环每 40 ms 发一帧（25 Hz），只在 `ADM_STEP_RUN` 时发；ASCII 日志行不含 0xAA/0x55，可与二进制帧混在同一串口，Qt 会自动把非帧字节归到日志框（GBK 解码）。

### 停机尾段帧（板子 → Qt，24 字节，小端）

`STOP` 后固件把 4 ms/行的波形环（最多 2000 行 = 8 s）**异步**补发，不阻塞 NJ70 采集。帧头 `AA 55 13 01`，后面 18 字节与遥测帧完全相同，末尾 CRC16；`t_ms` = 启动时刻 `RunT0` + 相对启动毫秒（与实时帧同一时钟基准）。Qt 把尾段帧收进 `m_tailFrames`，不画实时图，导出 CSV 时另存 `*_tail.csv`；状态栏显示尾段帧数。

### 兼容的过渡 ASCII 格式

若暂不改固件发二进制帧，也可以每 40 ms 打一行：

```
[T] t_ms,raw_mNm,f_mNm,vel_cps,pos_cnt,cur_permil\r\n
```

Qt 的 `MainWindow::logText()` 会识别 `[T]` 前缀并直接画图。

### 上行命令（Qt → 板子，ASCII 行）

- `START\n` → 调 `App_Joint_Adm_Start()`
- `STOP\n` → 调 `App_Joint_Adm_Stop()`

固件在 `app_nj70.c` 的 `HAL_UARTEx_RxEventCallback` 里把 USART1 事件转给 `App_Link_RxEvent()`，主循环 `App_Link_Task()` 执行命令。

## 界面

- 顶部：串口选择/刷新、波特率（115200/460800/921600）、连接、START、STOP、清空曲线、导出 CSV
- 中部 2×2 曲线：力矩 raw/f (N·m)、速度指令 (rad/s)、位置 (deg)、电流 (‰)；横轴 20 s 滚动
- 底部：串口文本日志（ADM/SFC 日志、STOP 后的 `[SFC]` dump）
- 换算：`vel rad/s = counts/s / 83443`，`pos deg = counts × 360 / 524288`，`raw/f N·m = mN·m / 1000`

## 固件侧实现（2026-12-31，`Drivers/APP/app_link.c/.h`）

1. USART1 TX 环形缓冲（2 KB）+ DMA（`fputc` 只入队）；RX `ReceiveToIdle_DMA` 行解析，`START` / `STOP` 在主循环执行
2. RUN 中 25 Hz 23 字节遥测帧（快照 `App_Joint_GetSnap()`，与控制口 fmt 一致，raw/f 限幅 ±32.767 N·m）
3. 停机后不再同步回放：`Stop()` 只置尾段标志，主循环 `App_Link_Task()` 异步补发 24 字节尾段帧（4 ms/行）
