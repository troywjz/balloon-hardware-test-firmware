# FCFM 飞控检测与任务固件

- 飞控硬件版本：`V1.0.5`
- 飞控固件版本：`V1.0.5.11`
- MCU：STM32F405RGT6

固件继续保留 ADC、IMU、I²C/TCA9548、GNSS、SDIO、两个阀、两个泵、两个
空心杯电机和两个舵机的原板级测试能力，并增加 E28-2G4M20SX（SX1281）正式
任务通信。射频功能没有替换或删除原来的传感器、存储和执行器功能。

上电默认进入 `maintenance`（维护）模式：执行器锁定、E28 硬件复位、不主动发射。
默认每 5 秒输出一次环境传感器读数，可在板级配置中关闭。USB CDC 命令使用 CRLF 结尾。

## 简化命令

```text
version
status
test
mission start antenna
mission stop
```

- `version`：显示硬件版本、固件版本和当前模式。
- `status`：只返回一条当前状态，不执行完整测试。
- `test`：执行全部非执行器状态测试，并包含 E28 非发射探测。
- `mission start antenna`：确认两端天线已经安装，初始化 E28 并进入正式任务模式。
- `mission stop`：停止执行器、锁定输出、复位 E28，并同步关闭任务日志。

## 电池电压

电池输入 `VBAT` 经 20 kΩ / 10 kΩ 分压后接入 PC5（`ADC1_IN15`）；固件按
`VBAT ≈ ADC 引脚电压 × 3` 换算。只接 USB 时，读到接近 0 mV 属于正常现象。

- `adc`：立即读一次，输出 `raw`、`pin_mv`、`vbat_mv` 和 `hal`。
- `adc stream` / `adc stop`：开启或停止电压输出，约每秒一条，末尾为 `vbat_mv=<毫伏>`。
  测试泵时可先开启，再观察运行期间的电压变化；短于采样间隔的压降可能被跳过。
- `imu stream`、`mag stream` 的每条采样行末尾也会带上 `vbat_mv`；`vbat_mv=na`
  表示本次 ADC 读取失败。上电默认关闭所有 USB 采样流。

## 一个命令完成全部状态测试

发送：

```text
test
```

固件会先锁定全部执行器和射频发射，然后依次完成：

1. USB CDC 响应。
2. 当前模式、ADC 原始值、ADC 引脚电压和电池估算电压。
3. IMU/射频/电机故障/SD 卡检测等数字输入。
4. E28 安全状态和无发射 SPI 探测。
5. ICM-45686 复位、WHO_AM_I 和六轴原始数据探测。
6. I²C 上游及 TCA9548 八个下游通道扫描。
7. 按配置读取 SH1 内囊、SH2 外囊、SH3 外界气压，计算相对外界的
   压差，读取 SH4 上的 SHT40 温湿度，并分别读取 TCA9548 ch4/ch5 上的
   板载和外接 MMC5983MA。
8. USART6 GNSS 1000 ms 数据捕获。
9. SD 卡挂载和临时文件写入/读回/删除验证。

`test` 不会启动任何泵、阀、电机或舵机，不会格式化 SD 卡。SD 验证使用
`FC_SD.TMP`，读回一致后立即删除，不在卡中遗留测试文件。没有天线时可以执行
`test`，因为射频步骤不会进入 TX。

I²C/BMP3xx 定向诊断使用：

```text
i2c diag <0..7>
```

该命令会读回 TCA9548 通道控制字，分别在当前速率和 100 kHz 下探测
BMP3 系列地址 `0x76`/`0x77` 和 BMP5 系列地址 `0x46`/`0x47`，并读取芯片 ID；
结束后恢复原 I²C
速率。命令不会驱动执行器或射频发射。

读取自动识别的 BMP388/BMP390/BMP390L/BMP58x 实际温度和气压数据：

```text
baro <0..7>
baro all
sht40
mag onboard
mag external
mag all
mag stream onboard
mag stream external
mag stream all
mag stop
sensors all
```

`baro <0..7>` 会自动识别两代传感器。BMP3 系列读取出厂校准参数并使用 Bosch
整数补偿；BMP58x 输出已经在芯片内部线性化，固件按数据手册比例换算。命令打印
24 位原始值、摄氏温度和 Pa 气压，随后让传感器回到待机/睡眠模式并关闭 TCA9548
下游通道。`baro all` 按配置依次测试内囊、外囊和环境气压计，支持上述两代
传感器，并以环境气压为基准输出汇总压差。

`sht40` 固定读取 `SH4/ch3` 上地址 `0x44` 或 `0x45` 的 SHT40，使用无加热高精度
测量命令，校验两段 CRC-8（Cyclic Redundancy Check，循环冗余校验）后输出温度和
相对湿度。`mag onboard` 和 `mag external` 分别读取 `ch4`、`ch5` 上地址 `0x30`
的 MMC5983MA；驱动每次只允许一个 TCA9548 通道导通，完成或失败后都会关闭全部
下游通道。`sensors all` 会依次执行三颗气压计、一颗 SHT40 和两颗 MMC5983MA
的集中测试；`test` 中的环境传感器步骤也使用相同映射。

### 环境读数实时输出

`App/Inc/fc_board_config.h` 中的 `FC_ENVIRONMENT_STREAM_ENABLED` 默认为 `1U`，
设为 `0U` 可关闭；修改后需重新生成并烧录。`FC_ENVIRONMENT_STREAM_PERIOD_MS`
默认为 `5000U`，单位为毫秒。默认通道是 SH1/ch0 内囊、SH2/ch1 外囊、
SH3/ch2 外界、SH4/ch3 SHT40；如实际接线改变，修改同一配置文件中的通道。

正常输出示例（数值仅为示例）：

```text
FC env temperature_c=20.01 humidity_rh=49.18 altitude_m=336.8 ambient_kpa=97.344 outer_kpa=97.243 outer_minus_ambient_kpa=-0.101 inner_kpa=97.245 inner_minus_outer_kpa=0.002 age_ms=150
```

气压及压差单位为 kPa（kilopascal，千帕），保留三位小数；外囊压差为外囊减
外界，内囊压差为内囊减外囊。显示的压差是未做零点校准的两个绝对压力之差，
不同传感器的偏差会影响结果。`age_ms` 表示从本轮采样开始至输出的时间；
传感器读取失败或样本超过两个输出周期时，受影响字段显示 `NA`。

海拔是根据外界气压和标准大气模型估算的气压高度，不是卫星定位海拔。
`FC_ENVIRONMENT_SEA_LEVEL_PRESSURE_PA` 默认为 `101325U` 帕，可改为所需的海平面
参考气压；天气与参考气压误差会影响高度。当前气压驱动仅把 30000～125000 Pa、
-40～85 °C 的气压计读数作为有效值，超出范围时相关字段为 `NA`。

采样与主控制任务分开，串口忙或射频发射期间可能跳过一次输出。手动 I²C 命令
若碰到采样占用，会返回 `FC i2c busy reason=environment_sampling retry=1`，
稍后重发即可。实时输出仅用于观察，不会设置压力上限或自动停止执行器。

`mag stream [onboard|external|all]` 每 500 ms 输出传感器缓存中的原始计数和 mG
数据，适合移动磁铁或旋转传感器观察数值是否变化；默认使用 `all`，发送 `mag stop`
停止。板载磁力计固定为 `TCA9548 ch4/SCL4/SDA4`，SH7 外接磁力计固定为
`TCA9548 ch5/SCL5/SDA5`（外接接口SH7），两者地址均为 `0x30`。该命令不会访问IMU，也不会驱动
执行器或射频。若外接模块未安装，对应通道显示 `initialized=0 valid=0` 属于预期。

## IMU 连续诊断

ICM-45686 身份读取或焊接调试时可以发送：

```text
imu stream
```

固件会尝试写入 ICM-45686 的 16 g/100 Hz、2000 dps/100 Hz 和六轴低噪声配置，
但不会因为 `WHO_AM_I` 异常而停止；随后以 10 Hz 连续输出 `0x72`、旧型号兼容探测的
`0x75`、`0x00`～`0x0B` 的 12 个原始字节、解码后的六轴有符号整数、相邻
采样变化字节数和 HAL 传输结果。该模式只用于判断总线、错料和原始数据是否随运动
变化，`TRANSFER_OK` 不等于器件已经通过身份校验。

若检测到 `0x75=0x47` 且 `0x72` 不是 `0xE9`，诊断模式会把器件提示为
`ICM42688P`，改用该旧型号的配置寄存器和从 `0x1F` 开始的数据区；其他异常身份值
仍按 ICM-45686 数据区强制读取。该兼容仅用于识别错料，不改变 V1.0.5 的正式器件
要求。

停止连续输出：

```text
imu stop
```

正式功能仍只接受 ICM-45686 的 `0x72=0xE9`；诊断模式不把异常身份器件标记为有效
遥测数据，也不会驱动执行器或启用射频发射。

V1.0.5.9 上电后会在维护任务中执行一次 ICM-45686 复位、WHO_AM_I、六轴配置和原始
数据读取；即使身份校验失败，也会继续打印一次未认证的原始六轴数据，便于与 RoEx
的“初始化失败后仍继续读取”行为对比。它将保持 CS 低电平的分段事务设为常规读取
路径，同时保留连续整帧事务用于对比。`imu cs` 会先输出 MCU 对 CS 的高低电平读回，然后保持 CS 为低电平 5 秒；测量完成
后自动恢复高电平。`imu spi normal`、`imu spi slow`、`imu spi veryslow` 分别选择
SPI1 `/4`、`/8`、`/32` 分频，当前 84 MHz APB2 时钟下约为 21 MHz、10.5 MHz
和 2.625 MHz。`imu` 命令会比较保持 CS 低电平的连续整帧读取与分段读取，并报告 HAL SPI
错误码；`HAL_OK` 只表示 STM32 SPI 外设完成传输，不表示 IMU 返回了有效身份。
SPI1 默认使用 Mode3（CPOL=1、CPHA=1），并提供 `imu spi mode0` 作为对照；两种模式
均可在维护模式下运行时切换。`imu spi delay 0|1|10|100` 只改变分段读取中地址发送
后的等待时间，默认仍为 0 ms。
PA4 使用推挽输出，MCU 内部不启用上拉；外部 R55 继续提供 CS 的空闲高电平。

### 无逻辑分析仪的 IMU 测试顺序

以下测试只在 `maintenance` 模式进行，建议先只连接 USB，断开执行器和电池侧负载：

1. 发送 `version`，确认固件为 `V1.0.5.11`；上电启动输出会先显示一次 `boot_init`，
   也可发送 `imu stop` 停止连续诊断。
2. 万用表置直流电压档，黑表笔接 GND，分别测 C12 两端中非 GND 端和 C13 两端中非
   GND 端；两路都应约为 3.3 V。不要直接给 LGA 焊盘加力。
3. 发送 `imu cs`。串口出现 `hold_low_ms=5000` 后，测 R55 左侧的 AP_CS 端对 GND，
   应接近 0 V；同时 R55 右侧 3V3_SYS 端应约为 3.3 V。命令结束后 AP_CS 应恢复约
   3.3 V。若串口 `reset_read=0` 但 R55 左侧仍为高电平，说明 MCU 到 R55/IMU 的
   实际网络存在开路或测错位置。
4. 默认 Mode3 下发送 `imu spi normal`、`imu spi delay 0`、`imureset`、`imu`，记录
   `mode`、`full`、`split` 和 `delay_ms`。再依次发送 `imu spi delay 1`、`imu`，
   `imu spi delay 10`、`imu`，`imu spi delay 100`、`imu`，确认等待是否影响结果。
5. 发送 `imu spi mode0`、`imureset`、`imu`，与 Mode3 对比；完成后发送 `imu spi mode3`
   恢复默认模式。若两种模式、各档等待和 `imu spi veryslow` 都固定为 `0x01`，则
   响应等待、SPI 频率、CPOL/CPHA 和 HAL 事务形式均未改变现象。
6. 发送 `imu i2c diag`。若两个地址仍为 `who_ack=0` 且 `who_stage=2`，说明器件在
   AP_CS 置高的 I²C 访问下也没有应答；随后发送 `imureset`，让 SPI1 恢复后的状态
   重新初始化。

结果判定：CS 高低正常、两种 SPI 模式、三档 SPI 频率和连续整帧/分段读取均固定为 `0x01`，并且软件 I²C
地址阶段仍 NACK 时，优先检查 IMU 两路电源在芯片附近是否真实存在、LGA pin 1/pin 12
方向与焊接，不再优先修改 INT1/INT2 或继续降低 SPI 频率。若 `id72=0xE9`，而
`id75_legacy` 异常，只说明旧器件兼容探测值异常，不影响 ICM-45686 身份判断。

## IMU 软件 I²C 诊断

当 SPI 读取持续异常、且无法直接探测 LGA 底部焊盘时，可以发送：

```text
imu i2c diag
```

该命令不会修改 PCB。执行期间临时停止 IMU 数据流，将 SPI1 反初始化，把 PA5/PA7
配置为低速开漏软件 I²C，PA4保持高电平选择 I²C 接口，PA6分别驱动 AD0 测试
`0x68` 和 `0x69` 两个7位地址。命令会检查总线空闲电平、地址/寄存器 ACK，并读取
`WHO_AM_I(0x72)` 和 `INTF_CONFIG0(0x2C)`；结束后自动恢复 SPI1。

本诊断仅使用 MCU 内部上拉，结果只用于定位问题，不能替代正式 I²C 外部约4.7 kΩ
上拉。输出中的 `who_stage=2` 或 `intf_stage=2/5` 表示地址阶段没有得到 ACK；若
有 ACK 且读到 `who=0xE9`，说明 IMU、电源和主要焊接路径基本可工作，问题应集中在
SPI 的片选、MISO或时序。执行命令前后建议分别发送 `imu stop`、`imureset` 和 `imu`
确认 SPI 已恢复。

## 执行器测试

执行器必须先在飞控 USB 串口本地解锁：

```text
actuator arm
```

解锁后不再按时间自动失效，保持到执行 `actuator stop`、`actuator disarm`、任务停止、
失联保护、复位或断电为止。一次只允许一个执行器动作，每次动作限制为 50～300000 ms，
空心杯电机占空比限制为 1%～30%。

执行器动作的最短和最长时长统一配置在 `App/Inc/fc_board_config.h`，飞控本地、飞控远程
和地面站命令校验共用这两个值。当前解锁没有自动超时；如需自动上锁，需另外实现相应的
安全逻辑。

```text
actuator status
actuator valve 1 300
actuator valve 2 300
actuator pump 1 fwd 300
actuator pump 1 rev 300
actuator pump 2 fwd 300
actuator pump 2 rev 300
actuator motor 1 fwd 10 300
actuator motor 1 rev 10 300
actuator motor 2 fwd 10 300
actuator motor 2 rev 10 300
actuator servo 1 1500 500
actuator servo 2 1500 500
actuator stop
actuator disarm
```

### 分组气囊执行器命令

这些命令通过飞控板的 USB CDC 串口发送，适合在 VSCode 串口监视器中逐条执行。
分组关系与当前 V1.0.5 原理图一致：组 1 为 XH1（泵 1）+ XH3（阀 2），组 2 为
XH2（泵 2）+ XH4（阀 1）。`intake` 打开对应电磁阀并使泵正向运行，`exhaust`
打开对应电磁阀并使泵反向运行；动作到时或收到 stop 后，泵停止且两路电磁阀关闭。

```text
actuator arm
actuator group 1 intake 300
actuator group 1 exhaust 300
actuator group 2 intake 300
actuator group 2 exhaust 300
actuator group stop
actuator disarm
```

时长限制为 50～300000 ms。`inhale`/`exhale`、`fwd`/`rev` 可分别作为
`intake`/`exhaust` 的兼容别名。首次测试应卸除机械负载，确认实际充排气方向；若
方向与逻辑相反，只需调整 `PUMP1_FORWARD_INVERTED` 或 `PUMP2_FORWARD_INVERTED`，
不需要修改引脚连接。

`intake` 和 `exhaust` 在本固件中只表示 H 桥施加到泵电机上的两种相反极性，不代表
泵或外部气路已经具备双向输送能力。当前水路观察表明所用泵大概率为单向泵，因此现阶段
只能把这些命令作为泵阀联动和电气方向测试；正式充排气功能需要选用明确支持双向输送的
泵，或通过电磁阀/气路切换实现，并在空气介质下重新验收。若泵额定介质仅为空气，不得
继续用水测试，以免液体进入泵体或电机。

首次测试必须卸除机械负载、固定泵和电机，并从短时、低占空比开始。

下电前建议把“上锁”作为固定操作规程，但上锁不是电气上断电的必要条件：断电本身会让
输出消失。维护模式下先执行 `actuator stop` 或 `actuator disarm`，再用
`actuator status` 确认 `armed=0`、`action=none`。任务模式下必须先执行
`mission stop`，再用 `status` 等待 `log_owner=0`，确认日志已经同步、关闭并卸载；
随后先断开电池，再断开 USB。只执行器上锁并不能代替任务日志的安全收尾。

`fwd` 是 forward（正向）的缩写，`rev` 是 reverse（反向）的缩写。固件中的逻辑
正向默认对应驱动器 IN1 有效，但这不等于机械安装后的实际充气方向或推力方向。
首次测试每一路后，如果实际方向相反，只把 `flight_board_test.c` 顶部对应的
`PUMP1_FORWARD_INVERTED`、`PUMP2_FORWARD_INVERTED`、
`MOTOR1_FORWARD_INVERTED` 或 `MOTOR2_FORWARD_INVERTED` 从 `0` 改为 `1`。
固件会执行“请求方向 XOR（异或）通道反相”，不需要改 CubeMX 引脚。

## 正式任务模式

正式模式使用 2405 MHz、LoRa SF7、812.5 kHz、CR 4/5、私有同步字 `0x12`。
SX1281 芯片功率设置为最低档 `-18 dBm`，但 E28 外部 PA 后的实际天线口功率仍需
实测。没有安装两端 2.4 GHz 天线时，严禁执行 `mission start antenna`。

操作顺序：

1. 两块板断电并安装匹配的 2.4 GHz 天线。
2. 先在地面站执行 `mission start antenna`。
3. 再在飞控执行 `mission start antenna`。
4. 地面站开始显示飞控每 1000 ms 回传的遥测。
5. 如需远程执行器测试，飞控本地执行 `actuator arm` 后，再从地面站发送 `fc ...`。
6. 结束时地面站先发送 `fc stop`，确认完成 ACK；随后两端执行 `mission stop`。

正式模式支持的地面指令：

```text
fc status
fc stop
fc valve <1|2> <50..300000ms>
fc pump <1|2> <fwd|rev> <50..300000ms>
fc motor <1|2> <fwd|rev> <1..30%> <50..300000ms>
fc servo <1|2> <1000..2000us> <50..300000ms>
```

每条指令包含任务号、序号、地面发送时刻、有效期和 CRC16。飞控拒绝重复/旧序号、
错误任务号、非法范围、未进入任务模式、未本地解锁或执行器正忙的指令。地面站会
显示 `started`、`completed`、`stopped` 或 `rejected` 及拒绝原因。

飞控遥测当前每秒回传：

- 任务号、系统模式、机载毫秒时间戳和故障位。
- 电池估算电压、ADC 原始值。
- ICM-45686 WHO_AM_I、六轴原始值与有效性，板载/外接 MMC5983MA 三轴磁场值
  （mG）及传感器有效位，SD 卡存在状态。
- 链路有效性、当前执行器类型/通道/方向/值/剩余时间。
- 射频收包、发包和错误计数，以及地面端测得的 RSSI/SNR。
- 飞控任务日志状态。

GNSS 位置、压力、温度和电流等字段要在对应传感器驱动、单位和有效性规则冻结后再
加入正式遥测；本版不会把尚未验证的数据伪装成有效值。

当前遥测负载为 V3、57 字节；地面站继续兼容旧的 V1（30 字节）和 V2（32 字节）
负载。V3 的 `sensor_valid_flags` bit0/bit1/bit2 分别表示 IMU、板载磁力计和外接
磁力计数据有效。故障位 bit7/bit8 分别表示板载/外接磁力计当前无有效数据。

地面站每 2000 ms 发送心跳。飞控连续 6000 ms 未收到有效地面帧时进入
`failsafe`，停止执行器并取消输出解锁；恢复链路后也不会自动补执行旧指令，需本地
执行 `mission stop` 后重新进入任务模式。

## CSV 任务日志

`mission start antenna` 成功后，低优先级日志任务会独占 FatFs 文件系统；控制任务
只向固定队列非阻塞投递记录，因此慢卡或坏卡不会阻塞执行器定时和失联保护。
每秒同步一次，`mission stop` 时按“先停止输出，再写停止事件并同步关闭文件”的顺序
收尾。日志失败不会阻止射频任务，但遥测的日志状态会变为 `2`，故障位 bit6 置位。

文件名满足 FAT 8.3 限制，且不会覆盖旧实验：

- `FCD0001.CSV`：FCD = Flight Controller Data（飞控周期数据），记录频率 10 Hz。
- `FCE0001.CSV`：FCE = Flight Controller Events（飞控事件），记录任务、指令应答、
  失联和射频错误等离散事件。

执行器记录同时保存 `direction_requested`（逻辑请求方向）和
`direction_applied`（应用逐通道反相后的电气驱动方向），便于首轮校准追溯。

每次任务自动选择下一组相同编号。任务期间 `sd` 只查询记录器状态，`sdtest` 会被
拒绝，必须先执行 `mission stop`，等待 `status` 显示 `log_owner=0` 后再拔卡或运行
`sdtest`。`log=0/1/2` 分别表示关闭、正常记录、记录错误；即使错误会话关闭后仍保留
`log=2` 供追查，此时以 `log_owner=0` 作为文件已关闭、可以拔卡的判据，并检查
`log_result` 和 `log_drop`。CSV 可直接用 Excel 打开，也可按逗号分隔导入其他分析工具。

## 通道映射

- 阀1/阀2：PC13、PC14。
- 泵1：DRV8833 B 通道，PB2/PB3。
- 泵2：DRV8833 D 通道，PA3/PA2。
- 空心杯电机1：TIM3 CH3/CH4，PB0/PB1。
- 空心杯电机2：TIM3 CH1/CH2，PB4/PB5。
- 舵机1/舵机2：TIM2 CH1/CH2，PA0/PA1，50 Hz。
- I²C 复用器：ch0、ch1、ch2 分别为内囊、外囊和环境气压计，ch3 为 SHT40，ch4 为板载
  MMC5983MA，ch5 为外接 MMC5983MA。
- E28：只使用 DIO1 中断。V1.0.5 的 DIO3 已接地，固件把 DIO2/DIO3 IRQ 掩码
  固定为 0，不读取或配置 DIO3。

## 供电安全

只连接 USB 时，MCU 和 `3V3_SYS` 可以工作，但 `3V3_RADIO`、`VBAT+5V` 和
`5V_ACT` 需要电池侧供电。测试 E28、SD 卡和执行器前，先用万用表确认相应电源轨。

飞控仍连接 USB 时如需拔掉电池，应先执行 `mission stop`；确认射频为 reset、
TXEN/RXEN 为低后再断开电池。不要把 `3V3_SYS` 与 `3V3_RADIO` 直接短接。

## 构建与烧录文件

```powershell
cmake --preset Debug
cmake --build --preset Debug --clean-first
```

烧录文件：

```text
build/Debug/FCFM_BOARD_TEST_V1.0.5.11.hex
```

如果使用 CubeMX 重新生成代码，必须确认 PB12 `SPI2_CS_RADIO` 初始输出为低，且
`MX_SPI2_Init` 不在 `main()` 中自动调用；SPI2 只在飞控确认电池侧射频电源存在后
动态初始化，以降低 USB 单独供电时的反向供电风险。同时复查
`FATFS/Target/sd_diskio.c` 的未对齐写入慢路径：`BSP_SD_WriteBlocks_DMA`
之后必须等待 `WRITE_CPLT_MSG`，不能等待 `READ_CPLT_MSG`。
