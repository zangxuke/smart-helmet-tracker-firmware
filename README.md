# 智能安全帽追踪器固件 · 性能优化

**Smart Helmet Tracker Firmware — Power & Performance Optimization**

4G Cat.1 · GNSS 定位 · 语音交互 · 低功耗调度 · 远程升级

---

> 本仓库是个人在**已量产产品**中负责部分的代码节选，用于展示工程能力。
> 产品功能与整体架构是既有成果，我的工作是在这套架构之上做**功耗与性能优化**（详见第 3 节）。
> 所有服务器地址、账号、设备 SN 已脱敏，代码按模块节选，无法独立编译（依赖 Quectel UniRTOS CSDK）。

---

## 1. 这是个什么产品

一款用于工地/矿区的**智能安全帽**：内置 4G Cat.1 模组、GNSS、麦克风与扬声器、SPI NAND 存储、加速度计/气压计/光感，以及 UWB 定位模块。设备通过 MQTT 与平台通信，具备：

| 能力 | 说明 |
|---|---|
| 定位上报 | 内置 GNSS 多星座定位，支持 CORS/NTRIP 差分（RTK），定位结果按周期上报 |
| 语音交互 | 按键触发录音（AMR-NB 编码存 NAND）、平台下发文本 TTS 播报、状态语音提示 |
| 佩戴检测 | AP3426 光感判断是否脱帽，BMA255 判断静止/运动 |
| 低功耗 | 长时间静止后进入**静默态**（关射频、断外设、进 LPM 深睡），定时开窗定位上报 |
| 远程升级 | FOTA 差分升级、UWB 模块固件升级 |
| 现场调试 | 多路串口复用 + `$$` 命令行，可在线改参数、读状态、抓日志 |

**硬件平台**：Quectel EG800Z-CN（Cat.1，Eigen 718PM 基带）
**软件平台**：Quectel UniRTOS CSDK，应用层 13 个 RTOS 任务、约 2.4 万行

![系统架构](docs/images/system-arch.png)

*分层结构：13 个 RTOS 任务 → 中间件 → 驱动 → SDK → 硬件。橙色框为功耗优化涉及的部分*

---

## 2. 我的职责

我负责该产品的**功耗与性能优化**，工作方式是：

1. **先把产品吃透** —— 13 个任务的调度关系、3V3 电源轨上有哪些负载、每个外设由哪个 GPIO 控制、静默态与工作态的转换条件；
2. **建量化基线** —— 用 Keithley DMM6500（1 s 采样）长时间记录整机电流，与串口日志按时间戳对齐，把"平均电流"拆解到具体动作上；
3. **改一处、验一处** —— 每次只动一个变量，用实测数据判断收益，收益不足就回退，不留在代码里。

下面三个案例是这套方法的具体结果，其中第三个是**做完又主动回退**的方案——我认为把"为什么放弃"讲清楚，比堆功能更能说明工程判断力。

---

## 3. 三个有代表性的工作

### 3.1 静默态待机电流回归：2 mA → 4.5 mA

**现象**：同一硬件、同一台设备，历史固件静默态平均 2 mA，新版本变成 4.5 mA。波形上看不出异常，只是"跳变变密了"。

**实测**（DMM6500，静默态 3 分钟）：

![静默态实测电流波形](docs/images/current-silent.jpg)

*静默态整机电流（Keithley DMM6500，3 分钟窗口）：底电流仅 0.447 mA，却每隔一小段就被一次 48 mA 的窄脉冲打穿*

> Avg +4.527 mA · Max +48.73 mA · Min +0.447 mA · Std +11.94 mA

**分析**：Std 11.94 mA 远大于均值，说明电流不是稳定的 4.5 mA，而是"很低的底电流 + 高频窄脉冲"。脉冲峰值 40~48 mA，正好是模组被唤出 LPM 深睡时的瞬态。

于是把统计特征换算成物理量：
- 底电流 ≈ 0.45 mA（Min）
- 单次唤醒脉冲 ≈ +48 mA，持续几十 ms
- 平均值 = 底电流 + 脉冲的**时间占空比**

占空比翻倍 → 平均值翻倍。顺着这条线查任务，定位到 `cx_builtin_gnss_task()` 的空闲轮询：

```c
/* 历史版本 */
qosa_task_sleep_sec(5);

/* 出问题的版本 */
qosa_task_sleep_sec(1);
```

GNSS 任务在空闲时每 5 s 醒一次，被改成了每 1 s 醒一次。**唤醒频次 ×5，但每次唤醒的开销不变**，于是平均电流从 2.43 mA 抬到 4.53 mA —— 实测比值 4.53 / 2.43 = 1.86，与"脉冲占空比增加"的模型一致。

![轮询间隔对比](docs/images/poll-interval.png)

*脉冲高度不变，变的只有密度：1 s 轮询（上，实测 4.53 mA）与 5 s 轮询（下，按唤醒次数推算 ≈2.4 mA）*

**修复**：恢复 5 s 轮询（本次提交的 `src/app` 中即为修复后版本）。按唤醒次数比例推算，静默态平均值回到 **≈2.4 mA**；该值待下一轮整机复测确认，图上标注为"推算"而非实测。

**这件事的方法论**：不要盯着平均值调参数，先把平均值拆成"底电流 + 脉冲 × 占空比"，再看哪个因子变了。平均值是结果，占空比才是原因。

---

### 3.2 静默窗口调度：为什么"静默时定位永远失败"

产品在静默态不是完全断电，而是**周期性开窗**：到点拉电源、开射频、定位、上报、关窗。开窗判据是两个平台可下发参数：

```
cnt × Interval ≥ silent_bat_i
```

- `Interval`：正常上报周期（如 30 s）
- `silent_bat_i`：静默态下的上报间隔（如 120 / 300 s）

我把 `silent_bat_i` 与 `Interval` 都下发成 30 s 做验证，结果发现一个设计层面的矛盾：

> **窗口长度 ≈ 30 s，而 GNSS 冷启动捕获需要 30~40 s。**

窗口在定位收敛之前就关闭了，于是每个窗口都是"拉电 → 捕获 → 超时 → 上报 NULL → 关窗"。连续观察 3 分钟，上报全是 `1x=NULL / 1y=NULL`，并且上报完 35 s 平台就判离线（`alarm: offline`），表现为设备频繁上下线。

这不是代码 bug，而是**参数与物理约束不匹配**：窗口必须大于冷启动时间，或需要靠 AGPS / 备份域星历把捕获时间压到窗口以内。结论沉淀成两条现场规范：静默上报间隔不低于 120 s；改窗口参数前先确认当次冷启动耗时。

![功耗状态机](docs/images/power-states.png)

*三个状态之间的转换条件，以及一个开窗周期内的电流如何被拆开*

---

### 3.3 工作态寻星高电流段：一个做完又回退的方案

**现象**：工作态（Interval=30 s）波形里，每次定位都会出现一段 70~110 mA、持续几十秒的高电流，占整个周期的大头。

![工作态周期波形](docs/images/current-fix-window.jpg)

*工作态 3.75 分钟窗口，7 个周期、间隔 ≈30 s 与上报周期吻合：平台段约 40 mA，捕获段 70~110 mA，上报瞬间尖峰打到 482 mA（Avg 56.3 mA / Std 35.1 mA）*

**假设**：搜星这几十秒里，脱帽检测、BLE、UWB、NAND 都在"陪跑"，把它们关掉应该能削掉一截。

**做法**：对照硬件原理图逐条电源轨梳理可控负载，然后实现"捕获期让电"：

| 电源轨 | 控制脚 | 负载 | 处理 |
|---|---|---|---|
| +3.3VD | `VDD_3V3_EN`（GNSS_LDO_EN） | 内置 GNSS LDO、UWB、音频 Codec+PA | 不能断（会连 GNSS 一起断） |
| 3.3VD_CAP | `CAP_CONTROL` | AP3426 脱帽/光感 | 捕获期写 standby |
| VDD_NAND | `SPI_RST` | W25N01GV | **不动**（TTS 要读音频文件） |
| SENSOR_VCC | 直连 1.8V | BMA255 + BMP280 | 不动（运行期无周期访问） |

代码上加了 `cx_periph_suspend_for_fix()` / `cx_periph_resume_after_fix()`，在 `qcm_gnss_start()` 前后成对调用。恢复时必须判静默标志——否则静默态下会把本该关掉的脱帽/蓝牙重新唤醒，这是容易踩的坑。

**结果**：实测平均电流几乎不变。

原因很直接：AP3426 standby + BLE sleep 的收益合计不到 1 mA，而 GNSS 捕获叠加 LTE 发射是 70~110 mA 的物理开销，前者完全被后者掩盖。在这条波形上，1 mA 的改善连一个像素都看不出来。

**决策**：整体回退。

理由有三条，缺一条我都不会退：
1. 收益 < 1 mA，对整机续航无可测影响；
2. 引入了一处状态耦合（resume 逻辑必须与静默态判断保持一致），是新的风险点；
3. 它掩盖了真正的问题——高电流来自 GNSS 冷启动，正确的方向是**缩短捕获时间**（AGPS、备份域保持星历、天线改善、降星座），而不是关掉旁边的外设。

这个结论同样有价值：它把优化方向从"关外设"钉死在"降低捕获时间"上，避免了后续反复走弯路。

---

## 4. 迭代轨迹：同一个功耗问题追了五轮

上面三个案例拆开看是三个点，连起来是一条完整的调试轨迹。下面这张表是真实过程，**包括我判断错的那一轮**：

| 轮次 | 当时的判断 | 动作 | 结果 |
|---|---|---|---|
| 1 | 静默态太耗电 | 落地静默方案：关射频 + 断外设 + 进 LPM | 实测 2 mA，基线建立 |
| 2 | 300 s 没进寻星，怀疑缺冷启动 | 加固件加载重试、3V3 上电等待 1500 ms、超时 45→50 s | **无效**；还引入回归，静默电流升到 4.5 mA |
| 3 | 4.5 mA 是"脉冲变密" | 回退第 2 轮全部改动 | 固件恢复干净，但 4.5 mA 仍在 → 证明第 2 轮不是根因 |
| 4 | 从统计特征反推 | Std 11.9 mA ≫ Avg 4.53 mA → 拆成「底电流 + 脉冲 × 占空比」→ 命中 GNSS 任务空闲轮询 1 s（历史为 5 s） | 修复，推算回到 ≈2.4 mA |
| 5 | 静默窗口能不能出解 | 下发 `silent_bat_i = Interval = 30 s` 实测 | 31.8 s 出解、9 颗星；但暴露"窗口 < 冷启动"的参数矛盾 |
| 6 | 搜星段外设陪跑 | 原理图逐轨排查 + 捕获期 suspend/resume | 收益 < 1 mA，被 70~110 mA 捕获电流掩盖 → **回退** |

**为什么把错的第 2 轮也写进来**：真正的调试能力不在于一次猜对，而在于**能证伪自己的假设**。第 2 轮我猜"需要冷启动"，加了重试，结果既没解决问题、又引入了新回归——所以第 3 轮先做的是**回退**，用"回退后问题依然存在"来排除假设，再重新收集证据。这个过程比"我一眼看出是轮询间隔"真实得多。

**这一轮踩过的两个坑**（都写进团队规范了）：

1. **把"关窗"误判成"GNSS 掉电"**。电流曲线上下跳到 0.4 mA，第一反应是 GNSS 被异常关闭；实际上那是静默窗口结束、整条 3V3 轨断电的正常动作。根因是**没把串口日志和电流曲线放在同一条时间轴上**——对齐之后，"窗口开→射频上线→捕获→上报→关窗"五个动作和五个台阶严格一一对应。

   ![被误读的波形](docs/images/current-tracking.jpg)

   *就是这张图：每周期末尾那个掉到 ≈0.4 mA 的窄谷把我带偏了一轮。它不是掉电复位，是关窗（Min 406 µA / Avg 43.7 mA / Max 106.7 mA）*
2. **恢复逻辑要考虑静默态**。捕获结束恢复外设时，如果无脑把脱帽/蓝牙重新打开，静默态下本该关闭的外设会被唤醒，反而更耗电。这类"只在某个状态下才成立"的分支，是低功耗代码里最容易埋 bug 的地方。

---

## 5. 录音链路：把开销从存储和传输上省回来

录音是这款产品最耗资源的功能。原始实现用 PCM 直存直传，30 分钟录音体积巨大、上传包数接近 5000。优化后：

| 环节 | 优化前 | 优化后 |
|---|---|---|
| 编码 | PCM | AMR-NB MR475（13 B/帧，20 ms/帧） |
| 存储 | 顺序写 | W25N01GV 环形缓冲，按文件头 + 数据页组织 |
| 上传 | 小包逐发 | 6 页合并 12 KB/包，13 B 帧头（时间戳/长度/序号/首末标记） |
| 流控 | 无 | QoS1 在途仅 1 包，每 25 包让出 100 ms 防饿死其它任务 |
| 断网 | 丢失 | 联网后自动补传，`s_last_up_ts` 去重 |

**副作用处理**：包变大后，单包失败的代价变高，所以上传循环里加了发布失败即中止、由补传机制兜底的策略，而不是原地重试——重试会把 MQTT 任务堵死。

**顺带发现的一个固件缺陷**（已定位，未在上线版本修复）：

```c
/* 首包一律写 0xF0，即使它同时也是末包 */
s_up_buf[9] = (offset == 0) ? 0xf0 :
              ((offset + dlen >= total_len) ? 0x0f : 0x00);
```

只要 `offset == 0`，这一包就只标首包。**总长小于 12 KB（约 18 秒以内）的单包录音永远拿不到末包标记**，接收端若严格按末包收尾就会一直挂着。修法是把两个条件组合起来：

```c
s_up_buf[9] = (offset == 0)
    ? ((offset + dlen >= total_len) ? 0xFF : 0xF0)
    : ((offset + dlen >= total_len) ? 0x0F : 0x00);
```

---

## 6. 沉淀下来的几条工程方法

1. **把平均值拆成可解释的物理量**。平均电流 = 底电流 + 脉冲 × 占空比。任何"平均值变了"的问题，先问是哪个因子变了。
2. **日志与仪器必须时间对齐**。串口日志的每一行、电流曲线的每一个台阶，落到同一时间轴上才能互相解释。做不到对齐，就会把"关窗"误判成"掉电复位"。
3. **先算模型再改代码**。改 `silent_bat_i` 之前先算窗口够不够容纳冷启动；改轮询间隔之前先算占空比变化。算不出来就别改。
4. **负结果要量化并回退**。"试过没用"和"试过，收益 < 1 mA，被 X 掩盖，因此回退"是两件完全不同的事，后者才构成工程结论。

---

## 7. 代码结构

```
src/
├── app/       13 个 RTOS 任务：调度、按键、LED、消息队列、录音上传、
│              MQTT、数据通道、NMEA、NTRIP、BLE、FOTA、PWRKEY
├── power/     静默态进出、运动检测、系统参数（cx_silent / cx_system）
├── gnss/      按需定位、捕获超时自学习、CORS/NTRIP 差分客户端
├── audio/     PCM 采集、AMR-NB 编码、NAND 环形缓冲、TTS 播报
├── net/       MQTT 链路与重连、JSON 协议编解码、数据拨号
├── uwb/       UWB 模块串口协议、DFU 升级
├── fota/      FTP 差分升级
├── drivers/   SPI NAND、SPI/I2C/GPIO/UART、电量计、加速度计/气压计/光感
└── cli/       串口命令行（$$ 指令集）
```

## 8. 从哪读起

| 关注点 | 文件 |
|---|---|
| 系统怎么起来的 | `src/app/cx_main.c`（任务创建与初始化顺序） |
| 功耗优化主体 | `src/power/cx_silent.c`、`src/gnss/cx_gps.c` |
| 录音与上传 | `src/audio/cx_nand_audio.c`、`src/audio/cx_amr_enc.c` |
| 网络与协议 | `src/net/user_mqtt.c`、`src/net/cx_protocol_json.c` |
| NAND 驱动 | `src/drivers/w25n01gv.c`、`src/drivers/cx_spinand.c` |

## 9. 关于构建

本仓库是**节选**，不包含 Quectel UniRTOS CSDK、工具链与板级配置，无法独立编译。原工程通过 `unirtos_build.py` 交叉编译产出 `at_command.hbinpkg` 整包固件。保留源码原貌是为了可读性，未做裁剪或重排。

## 10. 说明

- 所有服务端地址、NTRIP 账号、设备 SN 已替换为占位值；
- 代码版权归原公司及 Quectel 所有，此处仅用于个人能力展示，请勿用于商业用途；
- 涉及产品参数的数值（电流、周期）均为实测记录，推算值已明确标注。

---

# English Version

## What this product is

A **smart safety helmet** for construction and mining sites: 4G Cat.1 module, GNSS, microphone and speaker, SPI NAND storage, accelerometer / barometer / ambient-light sensor, and a UWB module. It reports over MQTT and supports on-demand positioning, voice recording and TTS playback, helmet-wear detection, aggressive low-power scheduling, and FOTA.

Hardware: Quectel EG800Z-CN (Cat.1, Eigen 718PM). Software: Quectel UniRTOS CSDK, 13 RTOS tasks, ~24k lines of application code.

## My role

I own **power and performance optimization** on this product. The features and the overall architecture were already in place; my job was to make the system cheaper to run without changing what it does.

Working method: understand every task and every load on the 3V3 rail → establish a quantitative baseline with a Keithley DMM6500 (1 s sampling) aligned to serial logs → change one variable at a time → keep it only if the measured gain justifies the added risk.

## Three representative pieces of work

**1. Standby current regression, 2 mA → 4.5 mA.**
The waveform looked normal, only "denser". Standard deviation (11.9 mA) far exceeded the mean, which meant the current was a very low floor plus high-frequency narrow pulses. Decomposing the average into *floor + pulse × duty cycle* pointed straight at the GNSS task's idle polling interval, which had been changed from 5 s to 1 s. Wake-ups became 5× more frequent while the per-wake cost stayed the same, giving 4.53 / 2.43 = 1.86 — matching the measured ratio. Restoring 5 s polling brings the average back to ≈2.4 mA by calculation (to be confirmed by the next full-device measurement; the chart labels it as an estimate rather than a measurement).

**2. Silent-window scheduling: why positioning always failed in silent mode.**
The device wakes periodically to fix and report, gated by `cnt × Interval ≥ silent_bat_i`. With both parameters set to 30 s, the window (~30 s) was shorter than a GNSS cold start (30–40 s), so every window ended before convergence: `1x=NULL` reports and an `offline` alarm 35 s later. Not a code bug but a parameter/physics mismatch. The outcome became a field rule: silent reporting interval ≥ 120 s, and check cold-start time before touching window parameters.

**3. High current during fix acquisition — a change I implemented and then reverted.**
Each fix produced a 70–110 mA plateau. My hypothesis was that AP3426, BLE, UWB and NAND were idling along. I traced the schematic rail by rail and implemented suspend/resume around `qcm_gnss_start()`. Measured gain: under 1 mA — completely masked by GNSS acquisition plus LTE transmission. I reverted it because (a) the gain was unmeasurable, (b) the resume path introduced a state coupling with silent mode, and (c) it obscured the real lever, which is *shortening acquisition* (AGPS, ephemeris retention in the backup domain, antenna, constellation selection), not switching off neighbors. Documenting the negative result is what kept later effort pointed at the right target.

## Iteration log: one power problem, six rounds

The three cases above are points; connected, they are the actual debugging path — **including the round where I was wrong**.

| Round | Hypothesis | Action | Outcome |
|---|---|---|---|
| 1 | silent mode draws too much | implemented silent mode (RF off, peripherals off, LPM) | 2 mA baseline |
| 2 | no fix within 300 s → needs cold start | firmware-load retry, 1500 ms rail delay, timeout 45→50 s | **no effect**, and introduced a 4.5 mA regression |
| 3 | the regression is "denser pulses" | reverted round 2 completely | 4.5 mA persisted → hypothesis eliminated |
| 4 | decompose the statistics | Std 11.9 mA ≫ Avg 4.53 mA → floor + pulse × duty cycle → GNSS idle polling at 1 s (historically 5 s) | fixed; ≈2.4 mA by calculation |
| 5 | can a silent window actually converge? | set `silent_bat_i = Interval = 30 s` | 31.8 s fix with 9 satellites, but the window is shorter than a cold start — a parameter-level conflict |
| 6 | peripherals idle during acquisition | rail-by-rail schematic audit + suspend/resume | under 1 mA, masked by 70–110 mA → reverted |

The wrong round is in the table on purpose. Debugging capability shows up in **disproving your own hypothesis**, not in getting it right on the first guess. Round 3 was a revert rather than a fix, and "the problem survives the revert" is exactly what cleared round 2 and sent me back to the data.

Two traps worth recording: reading a window close as a GNSS brown-out (the logs and the current trace were not on a shared time axis, so five actions and five steps looked like one anomaly), and resume logic that re-enables peripherals while the device is in silent mode — the classic "only valid in one state" branch that low-power code tends to hide.

## Recording pipeline

PCM → AMR-NB MR475 (13 B/frame, 20 ms), stored in a W25N01GV ring buffer, uploaded in 12 KB chunks with a 13-byte header (timestamp / length / sequence / first-last flags), QoS1 with a single packet in flight, 100 ms yield every 25 packets, and automatic retransmission after reconnection with `s_last_up_ts` deduplication. I also found a firmware defect where a single-packet recording (under ~12 KB, i.e. shorter than 18 s) never receives the last-packet flag, because the flag expression short-circuits on `offset == 0`; the fix is included inline in section 4.

## Engineering takeaways

- Split an average into explainable physical quantities before tuning anything.
- Instrument data and logs must share a time axis, otherwise a window close looks like a brown-out reset.
- Build the model before changing code — if you cannot predict the gain, do not ship the change.
- A negative result only counts as engineering when it is quantified and reverted.

## Repository notes

This is a **code excerpt**, not a buildable project: the SDK, toolchain and board configuration are not included. All server addresses, credentials and device serial numbers have been replaced with placeholders. Source is kept in its original form for readability.
