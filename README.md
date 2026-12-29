# ESP32_Con_LCE

基于 ESP32-S3 + ADS1115 的 LCE（液晶弹性体）恒流驱动、电阻采样、温度反演与保护控制固件，配套一个 PyQt5 实时曲线 / CSV 记录上位机。

> 当前固件可以正常构建、采样、上报与执行保护，但**标定表尚未加载**（见文末“已知限制”），因此温度反演结果始终无效、控制输出保持为 0，闭环控温需要先补齐标定数据。

## 硬件连接

| 功能 | ESP32-S3 引脚 | 说明 |
| --- | --- | --- |
| 低边 NMOS PWM | GPIO4 | LEDC 低速模式，20 kHz，10 bit |
| 恒流源使能 / 保护 | GPIO5 | 高有效；保护锁存或急停期间拉低 |
| I2C SDA | GPIO8 | ADS1115，400 kHz，内部上拉 |
| I2C SCL | GPIO9 | 同上 |

- ADS1115 地址 `0x48`（ADDR 接地），通道 AIN0–AIN1 差分，PGA ±2.048 V。
- 恒流源设定 `I_DRIVE_A = 2.5 A`，LCE 标称电阻 `0.5 Ω`，差分运放增益 1。
- 引脚、阈值、标定表尺寸集中在 [main/board_config.h](main/board_config.h)。

## 构建与烧录

工具链：ESP-IDF v5.1.2，目标 `esp32s3`（已在 `sdkconfig.defaults` 中固定）。

```powershell
# 在 ESP-IDF 5.1 PowerShell 环境中
idf.py set-target esp32s3   # 首次或切换目标时执行；会按 sdkconfig.defaults 重新生成 sdkconfig
idf.py build
idf.py -p COMx flash monitor
```

- `sdkconfig` 是生成物，不纳入版本控制；修改配置请改 `sdkconfig.defaults`。
- 日志输出走 UART0（115200）；上位机数据协议走 ESP32-S3 原生 USB-Serial-JTAG 口。`sdkconfig.defaults` 已关闭 USB-Serial-JTAG 第二控制台，避免日志混入数据帧。

## 上位机

```powershell
python -m pip install -r host/requirements.txt
python host/monitor.py
```

- 在“端口”中选择 ESP32-S3 的原生 USB-Serial-JTAG 对应 COM 口；波特率对该虚拟串口无实际影响。
- 可实时查看 T / ε / duty / I，导出带主机时间与设备时间戳的 CSV。
- 逻辑回归测试（不需要安装 PyQt5/pyserial）：`python host/test_monitor_logic.py`。

## 通信协议

上行（控制任务每 5 ms 发送一帧，约 200 Hz）：

```text
T:30.00,E:0.0000,D:0.150,I:1.25,TS:5000\r\n
```

`T` 温度(℃)、`E` 形变、`D` 实际输出占空比、`I` 估算电流(A)、`TS` 设备 `esp_timer` 时间戳(µs)。

下行命令按行解析，以 `\n` 或 `\r\n` 结尾，行内不能跨命令混写：

| 命令 | 含义 |
| --- | --- |
| `SET:60.0` | 设置目标温度，夹取到 [30, 100] ℃；非法数值忽略 |
| `STOP` | 立即停止加热（PWM=0）并进入急停，需要 `RUN` 恢复 |
| `RUN` | 解除急停并清除已锁存的保护故障；若故障条件仍存在，下一控制周期会重新触发 |

## 保护行为

| 条件 | 行为 |
| --- | --- |
| ADS1115 读取失败 / 超时 | 立即 PWM=0 并锁存急停，避免无反馈保持旧占空比；修复后需 `RUN` |
| 温度 > 95 ℃（软限温） | 暂停加热，不锁存；温度回落后自动恢复 |
| 温度 > 100 ℃ | 硬过温锁存，关闭恒流源使能，需 `RUN` 且条件解除后才能恢复 |
| 温度 > 110 ℃ | 熔断级锁存，行为同上 |
| 电流 > 4 A | 过流锁存，行为同上 |
| 上电 | 先 PWM=0、恒流源关闭；外设初始化成功且控制任务开始运行后才由保护模块使能恒流源 |
| 收到 `SET` 之前 | 目标温度默认 0 ℃（低于量程），不加热 |

## 目录结构

```text
ESP32_Con_LCE/
├── CMakeLists.txt / sdkconfig.defaults
├── main/
│   ├── main.c            # app_main、PWM、控制任务、通信任务
│   ├── ads1115.c/.h      # ADS1115 单次差分采样（legacy I2C 驱动）
│   ├── comm.c/.h         # USB-Serial-JTAG 收发、按行命令解析
│   ├── control.c/.h      # 前馈 + 增益调度 PI 温控
│   ├── lce_sense.c/.h    # R→(T,ε) 标定表反演
│   ├── protection.c/.h   # 过流/过温检测与锁存
│   ├── ringbuf_shared.h  # 控制任务→通信任务的样本消息缓冲
│   └── board_config.h    # 引脚、阈值、量程
├── host/
│   ├── monitor.py        # PyQt5 + pyqtgraph 上位机
│   ├── test_monitor_logic.py
│   └── requirements.txt
└── .vscode/ .devcontainer/
```

## 本次检查修复要点

- **构建配置**：`sdkconfig.defaults` 的 UTF-8 中文注释在中文 Windows（GBK 默认编码）下导致 kconfgen `UnicodeDecodeError`；改为纯 ASCII，并显式固定 `esp32s3`、UART0 日志控制台与关闭 USB-Serial-JTAG 第二控制台。重新生成的 `sdkconfig` 才真正应用了默认的 1000 Hz 系统节拍与 240 MHz 主频（旧 `sdkconfig` 是 100 Hz / 160 MHz 的过期值，会使 5 ms 控制延迟被取整为 0）。
- **ADS1115 驱动**：`driver/i2c_master.h` 仅存在于 IDF 5.2+，改为 IDF 5.1.2 可用的 `driver/i2c.h`；原实现忽略通道/PGA 入参且用 128 SPS 连续转换，现按入参下发 MUX/PGA 的单次转换（860 SPS）并轮询完成位、带超时。
- **通信层**：补上从未安装的 USB-Serial-JTAG 驱动；修复 `buf[64]` 读满时 `buf[n]=0` 的栈越界；由任意分片 `strstr` 改为按行缓存解析、长度封顶、数值范围校验；`RUN` 同时清除保护锁存。
- **安全逻辑**：保护锁存后不再被后续正常读数覆盖为 `PROT_OK`；软限温真正停止加热且可自动恢复；ADS 读取失败时强制 PWM=0；PWM 占空比限幅并处理 NaN；先置安全输出再初始化外设。
- **样本传递**：`StreamBuffer` 改为 FreeRTOS `MessageBuffer`，避免缓冲空间不足时写半帧导致样本字段错位。
- **标定反演**：不再把全 0 占位表标记为“已加载”；插值坐标夹到表范围，消除表外外推与 NaN 风险。
- **上位机**：修复阻塞读循环饿死 `open_port`/`close_port`/`send` 队列槽函数（点击“连接”无效）的问题，改为工作线程内 `QTimer` 非阻塞读取；改善重连/设备重启后的时间基准、丢拍统计和残帧恢复。

## 已知限制 / TODO

- `lce_sense_init()` 目前不加载任何标定数据，`s_R_table` 为全 0 占位，`s_cal_loaded=false`，因此 `lce_sense_update()` 只会给出 `r_ohm` 且 `valid=false`，`control_step()` 输出 0。需要实现从 NVS/SPIFFS 加载标定曲面并置 `s_cal_loaded=true` 后才能闭环控温。
- 形变 ε 仍按 0 假设，双变量联合反演与升/降温分支仍未实现；`control.c` 中的率相关逆补偿为 TODO。
- 标定阈值 `best_err < 0.02 Ω`、`T_FUSE_C` 等级联保护参数需结合实测标定确认。
- 上位机 UI 未在本机实际启动验证（当前 Python 环境未安装 PyQt5/pyserial/pyqtgraph）；已通过 `host/test_monitor_logic.py` 验证协议解析与串口字节流处理逻辑。
