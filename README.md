# 智能安全帽追踪器固件 · 功耗与稳定性优化

**Smart Helmet Tracker Firmware — Power, Latency and Stability Work**

4G Cat.1 · GNSS 按需定位 · 语音交互 · 低功耗调度 · 远程升级

---

> 本仓库是个人在**已量产产品**中负责部分的代码节选，用于展示工程能力。
> 产品功能与整体架构是既有成果，我的工作是在这套架构之上做**功耗与稳定性优化**：
> 把静默态电流从 100~200 mA 压到 2.3 mA，并修掉定位、播报、上报周期、录音上传等一批现场问题。
> 所有服务器地址、账号、设备 SN 已脱敏，代码按模块节选，无法独立编译（依赖 Quectel UniRTOS CSDK）。

---

## 1. 这是个什么产品

一款用于工地/矿区的**智能安全帽**：内置 4G Cat.1 模组、GNSS、麦克风与扬声器、SPI NAND 存储、加速度计/气压计/光感，以及 UWB 定位模块，通过 MQTT 与平台通信。

| 能力 | 说明 |
|---|---|
| 定位上报 | 内置 GNSS 多星座定位，支持 CORS/NTRIP 差分（RTK），按周期上报，静默时按 `silent_bat_i` 开窗 |
| 语音交互 | 长按录音（PCM → AMR-NB 存 NAND → 分片上传）、平台下发文本 TTS 播报、按键/状态语音提示 |
| 佩戴检测 | AP3426 光感判断脱帽，BMA255 判断静止/运动，静止满 `silent_timeout` 进入静默 |
| 低功耗 | 静默态关射频、断 3V3 轨、进 LPM 深睡；按 `silent_bat_i` 周期开窗定位上报 |
| 远程升级 | FOTA 差分升级、UWB 模块固件升级 |
| 现场调试 | 多路串口复用 + `$$` 命令行，可在线改参数、读状态、抓日志 |

**硬件**：Quectel EG800Z-CN（Cat.1，Eigen 718PM 基带），13 个 RTOS 任务、应用层约 2.4 万行。

![系统架构](docs/images/system-arch.png)

*分层结构：13 个 RTOS 任务 → 中间件 → 驱动 → SDK → 硬件。橙色框为功耗优化涉及的部分*

---

## 2. 我的职责

产品功能与任务框架是既有成果，我负责**功耗与稳定性**这条线，工作方式是：

1. **先把产品吃透** —— 13 个任务的调度关系、3V3 轨上挂了哪些负载、每个外设由哪个 GPIO 控制、静默态与工作态怎么切换；
2. **建量化基线** —— 用 Keithley DMM6500（1 s 采样，纯稳压电源供电、USB 与电池都断开）长时间记录整机电流，与串口日志按时间戳对齐，把"平均电流"拆到具体动作上；
3. **改一处、验一处** —— 每次只动一个变量，用实测判断收益，收益不足就回退，不留在代码里。

结果：静默态从 **100~200 mA** 一路压到 **2.28 mA**（模组手册休眠指标 0.86 mA @PF=64 / 1.31 mA @PF=32），并修掉 13 个现场与结构性问题（第 6 节）。

---

## 3. 先把功耗的账算清

### 3.1 三个状态

![功耗状态机](docs/images/power-states.png)

*三个状态之间的转换条件，以及一个开窗周期内的电流如何被拆开*

### 3.2 五个省电杠杆

功耗不是一处压下来的，是五个层次叠加的结果。每一层都对应一个具体的坑：

| 层次 | 手段 | 关键点 |
|---|---|---|
| 内核 | **LPM 投票** | SDK 是投票制，任一 voter 反对就不睡。开机处 `qosa_lpm_app_vote_disable()` 让模组永远停在「空闲 27 mA」档 |
| 网络 | **RRC 快释放** | 无数据 5 s 后释放 RRC 进休眠（`no_data_time`）；异常时按 `retry_time` 重试 |
| 板级 | **3V3 轨门控** | `VDD_3V3_EN`（pin100，兼 GNSS LDO 使能）一次切掉内置 GNSS LDO、UWB、音频 codec + PA |
| 外设 | **按状态关断** | 静默时 AP3426 standby、BLE 睡眠、LED 灭、UWB 串口停轮询 |
| 定位 | **GNSS 按需** | 非 RTK 模式下「请求 → start → 出解即 stop」，不再 24 h 常开 |

前四层决定**底电流**，第五层决定**占空比**——后者才是平均电流的主项。

### 3.3 关键参数（含单位、范围、踩过的坑）

这张表是这套系统里真正会咬人的参数，都是实测踩出来的：

| 参数 | 生产值 | 单位 / 合法范围 | 作用 | 坑 |
|---|---|---|---|---|
| `Interval` | 300 s | 30~7200 | 工作态上报周期；同时是静默开窗的**计数步长** | 改它不会改变静默寻星周期，只是改了步长 |
| `silent_bat_i` | 3600 s | ≥ 30 | 静默态开窗间隔 | 实际开窗周期 = `ceil(silent_bat_i / Interval) × Interval`，**永远是 Interval 的整数倍**；< 30 走不进静默上报分支 |
| `silent_timeout` | 60 s | ≥ 60（协议层钳位） | 静止多久进静默 | 累计步长是 `silent_interval`，两者不一致就会"看起来没进静默" |
| `silent_interval` | 5 s | — | 加速度采样 / 静默计时步长 | 曾改 30 s，导致 `silent_timeout=60` 实际要 360 s 才进静默 |
| `silent_offset` | 5 | 加速度阈值 | 静止判定灵敏度 | 调得极小，轻微抖动就会把计时清零，永远进不了静默 |
| `silent_sw` | 1 | 0 / 1 | 静默总开关 | 空值下发会把参数写成垃圾（见 6.9） |
| `charger_bat_i` | 3600 s | ≥ 5 | 充电时的上报周期 | 稳压电源接 5V_IN 会被判成"充电"，走这条路而不是 `Interval` |
| `CX_LTE_ENTER_WINDOW_S` | 45 s | — | 进静默到 cfun0 的窗口 | 进静默后射频还要在线一会儿收告警 |
| `CX_LTE_REPORT_WINDOW_S` | 60 s | — | 开窗到关射频的窗口 | 曾从 180 s 砍到 60 s，直接把"建链 13 s + 定位 60 s"卡死（见 6.3） |
| `CX_SILENT_FIX_TIMEOUT_S` | 35~45 s | — | 静默窗口内定位等待上限 | 必须给"上电 + 冷启 + 发布 + 收窗"留出余量 |
| 定位超时阶梯 | 静默 35 / iv≥120→60 / iv≥30→20 / 其余 5 s | — | 按上报周期决定等多久 | 曾有一档是 3 s，冷启动必失败，表现为"永远无经纬度" |
| LPM `delay_time` | 2000 ms | ≥ 1000 | 投完票到入睡的最短延迟 | 任何比它更密的唤醒都会把睡眠顶掉 |
| LPM `no_data_time` | 5 s | 1~50 | 无数据多久释放 RRC | 填 0 等于关掉快释放，LTE 一直挂连接态 |
| LPM `retry_time` | 300 s | 60~36000 | 异常时关快释放的间隔 | **单位是秒，不是分钟**；照抄 800K 的 `5`（分钟）会被整体校验拒掉（见 6.1） |
| GNSS 空闲轮询 | 5 s | — | GNSS 任务查请求标志的周期 | 被改成 1 s，静默电流从 2.4 mA 抬到 4.5 mA（见 5.1） |
| UWB 空闲轮询 | 5000 ms | — | UWB 串口交互周期 | 原 100 ms 常驻，把 LPM 反复顶掉 |

### 3.4 一个静默周期的时间线

以 `silent_bat_i = 300 s`、`Interval = 30 s` 为例（串口实测）：

```
12.2s  [SILENT] enter       静止累计超 60 s，置静默标志
17.2s  [LTE] cfun0: RF off  关射频，MQTT 断开
       ...                  3V3 轨断电，整机 0.4~0.5 mA
257.1s [LTE] window open    按 300 s 周期开窗：cfun1 → 重连 MQTT
257.8s [GNSS] 3V3 rail on   拉 3V3，等 400 ms 让 GNSS 芯片 boot
258.3s [GNSS] start         开始捕获（冷启动 15~25 s 出解）
303.5s [GNSS] fix done      出解 / 或 45 s 超时失败
307.2s [LTE] cfun0          收窗，回到 0.4 mA
```

这条时间线是后面所有分析的基准。离开它，电流曲线上的每个台阶都无法解释。

---

## 4. 主线：100~200 mA → 2.3 mA 的七轮排查

同样是"电流高"，七轮里的成因完全不同。这张表是真实过程，**包括判断错、改了又退的那几轮**：

| 轮次 | 现象 | 当时的假设 | 动作 | 结果 |
|---|---|---|---|---|
| 1 | 空闲停在 27 mA | LPM 投票被禁用 | 开机 `qosa_lpm_app_vote_disable()` → 允许休眠 | 模组能睡了，但电流仍 100~200 mA |
| 2 | 100~200 mA 长期大电流 | 外设/轮询太密 | 收紧 UWB 100 ms、NTRIP 200 ms、GNSS 1 s 轮询 | **无效**——不是根因 |
| 3 | 同上 | GNSS 常开 | 对齐 800M/800K：`cx_gnss_need_continuous()` 只 RTK 常开，非 RTK 出解即 stop | **100~200 → 20~50 mA**，确认主因 |
| 4 | 静默态仍 20~50 mA | 3V3 轨没断 | 进静默 `cx_uwb_set_power(0)` 拉低 `VDD_3V3_EN`，出静默恢复并重建 codec | 掉到 10 mA 级 |
| 5 | 还是偏高 | RRC 快释放没配上 | 按 800K 补 `rfr_enable/no_data_time/retry_time` | **配置整体校验失败**：`retry_time` 单位是秒，填 5 低于 60 下限 |
| 6 | 配上了仍不降 | 下发没到 modem | 反汇编 `libunirtos_system.a` 的 `config_set/get`，发现"非连接态跳过下发 + 新旧值相同跳过下发"；改到 MQTT 连上后直下发 | **实测无效**（两次对照都不变）→ 回退，只留只读诊断 |
| 7 | 静默 20~50 mA 且脉冲 0.6 s 一个 | 周期性唤醒顶掉 LPM | 静默态 sensor 轮询 5 s → 30 s（后又因运动唤醒延迟改回 5 s） | 底电流到 **0.3 mA**，平均 **2.278 mA** |

**第 6 轮是最值得写的一轮**：反汇编给出了完整的因果链——`config_get` 只读本地缓存，所以"回读 rfr=1"什么都不能证明；真正下发函数 `qosa_nw_set_rrc_fast_release` 在非连接态直接跳过；`config_set` 在新旧值相同时 `beq` 跳过。开机那次 set 发生在注网之前，于是配置从未到过 modem。推理链非常完整，**但改完实测一点没变**——所以整条路线回退。

这件事的结论写在团队规范里：反汇编能证明"代码没走到"，不能证明"走到了就有效"；两条都得实测。

### 修完的账

| 状态 | 改前 | 改后 | 手段 |
|---|---|---|---|
| 静默态平均（窗口之间） | 100~200 mA | **2.28 mA** | 上述 7 轮；摊进开窗后整机均值 9.47 mA，见 5.2 |
| 静默态底电流 | 20 mA 级 | **0.3~0.5 mA** | 3V3 断轨 + cfun0 + LPM |
| 工作态平均（Interval=30 s） | — | **56.3 mA** | GNSS 捕获 + LTE 发射，物理开销 |

---

## 5. 四个深挖案例

### 5.1 静默态回归：2 mA → 4.5 mA

**现象**：同一硬件、同一台设备，11.23 固件静默 2 mA，新版本变 4.5 mA。波形上看不出"坏"，只是跳变变密了。

**两张实拍**（同一台设备、同一静默态、同一台 DMM6500）：

![11.23 基线](docs/images/silent-baseline.jpg)

*基线（11.23）：4 分钟窗口内只有开头 27 s 出现 9 根 48 mA 窄脉冲，其余时间平在 0.5 mA*

![回归后](docs/images/silent-regression.jpg)

*回归（新版）：同一个 48 mA 的脉冲，但连续不断地打了 1 分 47 秒*

| 指标 | 11.23 基线 | 出问题的版本 |
|---|---|---|
| Avg | +2.435 mA | +4.528 mA |
| Max | +47.99 mA | +48.73 mA |
| Min | +0.531 mA | +0.447 mA |
| Std | +8.29 mA | +11.95 mA |
| 尖峰分布 | 只在开头 27 s 出现 9 根，之后一路平 | 连续 1 分 47 秒，约每秒 2 根 |
| 采样窗口 | 4:05 | 2:50 |

**推理**：两张图窗口长度不同，不能直接比平均值；但**脉冲高度几乎一样（47.99 vs 48.73 mA），差别只在密度**。把平均值拆开：

```
平均值 = 底电流 + 脉冲幅度 × 占空比
0.5 mA + 48 mA × 占空比 = 2.435 mA  →  占空比 ≈ 4%
0.5 mA + 48 mA × 占空比 = 4.528 mA  →  占空比 ≈ 8.4%
```

Std 11.95 mA 远大于均值 4.53 mA，也说明这不是一个稳定值，而是"低压 + 窄脉冲"。

顺着"密度翻倍"查唤醒源，命中 GNSS 任务的空闲轮询：

```c
/* 历史版本（11.23） */
qosa_task_sleep_sec(5);

/* 出问题的版本 */
qosa_task_sleep_sec(1);
```

每唤醒一次就把 LPM 顶出深睡，产生一次 40~48 mA、几十 ms 的脉冲。唤醒频次 ×5，单次开销不变，平均电流随之抬升——实测比值 4.528 / 2.435 = **1.86**，与占空比模型一致。

![轮询间隔对比](docs/images/poll-interval.png)

*同一颗 48 mA 脉冲，密度翻 5 倍，平均值从 2.435 mA 抬到 4.528 mA；曲线按轮询密度推算，两个平均值均为实测*

**修复**：恢复 5 s 轮询（`src/app` 里即修复后版本）。

**方法论**：不要盯着平均值调参数。先把平均值拆成"底电流 + 脉冲 × 占空比"，再看哪个因子变了。平均值是结果，占空比才是原因。

---

### 5.2 把时间轴拉长：静默态整体 9.5 mA

前面那些数字都取自"窗口之间"的稳态。把 DMM6500 的 buffer 拉长到 31 分钟，才看到整机在真实时间尺度上的样子——规律得像节拍器：

![静默态 31 分钟整体波形](docs/images/silent-longrun.jpg)

*31 分钟连续记录（Buffer defbuffer1）：Avg +9.47 mA / Min +523.7 µA / Max +103.9 mA / Std +17.68 mA。每约 4 分钟一轮开窗——簇内是 40~48 mA 平台（射频在线、GNSS 捕获）+ 100 mA 尖峰（发射），簇间回落到 0.5 mA 底电流*

两个口径都对，回答的是不同问题：

| 口径 | 实测 | 回答的问题 |
|---|---|---|
| 窗口之间的稳态 | 2.28 mA | 优化本身做到了什么，可与模组手册 0.86 / 1.31 mA 对照 |
| 摊进周期性开窗 | 9.47 mA | 整机真实平均，直接决定续航 |

按每轮开窗约 60 s、周期约 240 s 折算，占空比约 25%，反推簇内平均约 36 mA，与"40 mA 平台 + 100 mA 尖峰"的混合一致：`0.5 + 36 × 0.25 ≈ 9.5 mA`。

**这张图才是整条优化线的验收口径**：底电流决定"不干活时有多省"，开窗占空比决定"干活占多久"，两者乘起来才是能写进规格书的续航数字。只报 2.28 mA 会高估续航，只报 9.47 mA 又看不出优化本身的效果。

---

### 5.3 静默窗口装不下冷启动

产品在静默态不是完全断电，而是**周期性开窗**：到点拉 3V3、开射频、定位、上报、关窗。开窗判据是两个平台可下发参数：

```
send_data_cnt × Interval ≥ silent_bat_i
实际开窗周期 = ceil(silent_bat_i / Interval) × Interval
```

把 `silent_bat_i` 与 `Interval` 都下发成 30 s 做验证，结果暴露一个设计层面的矛盾：

> **窗口长度 ≈ 30 s，而 GNSS 冷启动需要 15~25 s 出解、30~40 s 才稳。**

![30 s 窗口实测](docs/images/misread-dip.jpg)

*把两个参数都设成 30 s 的静默实测：每 30 s 一轮，末尾那个掉到 0.4 mA 的窄谷是关窗。这三段台阶分别是"射频在线但 GNSS 已关（≈30 mA）→ 捕获 + 发射（70~110 mA）→ 关窗（0.4 mA）"*

连续观察 3 分钟，上报全是 `1x=NULL / 1y=NULL`，且每包之后约 35 s 平台判离线（`alarm: offline`）再重连，表现为"静默态频繁上下线"。

这不是代码 bug，而是**参数与物理约束不匹配**：窗口必须大于冷启动时间，或者靠 AGPS / 备份域星历把捕获时间压进窗口。沉淀成两条现场规范：

- 静默上报间隔不低于 120 s；
- 改窗口参数前，先确认当前硬件状态下的冷启动耗时。

**我自己在这里踩过一个坑**：看到那个掉到 0.4 mA 的谷，第一反应是"GNSS 被异常关闭了"，还据此怀疑过供电。实际上它是关窗时整条 3V3 轨断电的正常动作。根因是**没把串口日志和电流曲线放在同一条时间轴上**——对齐之后，"窗口开 → 射频上线 → 捕获 → 上报 → 关窗"五个动作与五个台阶严格一一对应，一次就解释清楚了。

---

### 5.4 工作态寻星高电流段：一个做完又主动回退的方案

**现象**：工作态（`Interval = 30 s`，不进静默）波形里，每次定位都有一段 70~110 mA 的高电流，占整个周期的大头。

![工作态实测](docs/images/work-mode-30s.jpg)

*工作态实测：底 40 mA，每次定位冲到 70~120 mA，上报瞬间 482 mA 尖峰；Avg 56.3 mA / Std 35.1 mA*

对照 11.23 的 41.4 mA（高段 ~10 s / 低段 ~24 s，占空比 29%），这一版高段 20~22 s、低段 8~10 s，**占空比 67%**。原因很直接：11.23 那 10 s 高段其实从来没出过解（10 s < TTFF），这一版把超时放宽到能出解，占空比自然上去了。

**假设**：搜星这几十秒里，脱帽检测、BLE、UWB、NAND 都在"陪跑"，关掉应该能削一截。

**做法**：对照硬件原理图逐轨梳理可控负载，实现"捕获期让电"：

| 电源轨 | 控制脚 | 负载 | 处理 |
|---|---|---|---|
| +3.3VD | `VDD_3V3_EN`（GNSS_LDO_EN） | 内置 GNSS LDO、UWB、音频 Codec + PA | 不能断（会连 GNSS 一起断） |
| 3.3VD_CAP | `CAP_CONTROL` | AP3426 脱帽/光感 | 捕获期写 standby |
| VDD_NAND | `SPI_RST` | W25N01GV | **不动**（TTS 要读音频文件） |
| SENSOR_VCC | 直连 1.8 V | BMA255 + BMP280 | 不动（运行期无周期访问） |

代码上加了 `cx_periph_suspend_for_fix()` / `cx_periph_resume_after_fix()`，在 `qcm_gnss_start()` 前后成对调用。恢复时必须判静默标志——否则静默态下会把本该关掉的脱帽/蓝牙重新唤醒，这是最容易踩的坑。

**结果**：实测平均电流几乎不变。

AP3426 standby + BLE sleep 的收益合计不到 1 mA，而 GNSS 捕获叠加 LTE 发射是 70~110 mA 的物理开销，前者被后者完全掩盖。在这条波形上，1 mA 的改善连一个像素都看不出来。

**决策：整体回退。** 理由三条，缺一条我都不会退：

1. 收益 < 1 mA，对整机续航无可测影响；
2. 引入了一处状态耦合（resume 必须与静默态判断保持一致），是新的风险点；
3. 它掩盖了真正的问题——高电流来自 GNSS 冷启动，正确方向是**缩短捕获时间**（AGPS、备份域保持星历、天线改善、降星座），不是关掉旁边的外设。

这条结论同样有价值：它把优化方向钉死在"降低捕获时间"上，避免后续反复走弯路。

---

## 6. 修过的 Bug

功耗之外，这条线上还处理了一批现场问题。每一个都附根因，因为**根因往往和现象不在同一层**：

| # | 现象 | 根因 | 修法 |
|---|---|---|---|
| 6.1 | 静默态电流 20~50 mA 怎么调都不降 | `retry_time` 单位是**秒**、合法范围 60~36000，照抄 800K 的 `5`（分钟）被 `qosa_lpm_config_set()` 整体校验拒掉，RRC 快释放根本没配上 | 改 `retry_time = 300`，并加 `qosa_lpm_config_get()` 回读打印 |
| 6.2 | 改了 RRC 仍不降 | 反汇编发现：`config_get` 只读本地缓存；真正下发的 `qosa_nw_set_rrc_fast_release` 在非连接态直接 skip；`config_set` 在新旧值相同时 `beq` 跳过。开机那次 set 在注网之前，等于从未下发 | 改到 MQTT 连上后直下发；**实测仍无效 → 回退**，只留只读诊断 |
| 6.3 | 刷机后无经纬度、按键不播报、上报恒 8 s | 窗口从 180 s 砍到 60 s，"建链 13 s + 定位 60 s = 73 s > 60 s"，定位包发不出去；定位超时被压到 3 s，冷启动必失败；GNSS 5 s 轮询把请求量化成 5 s 栅格 → 固定 3+5 ≈ 8 s | 窗口回 90 s、静默超时 35 s、超时阶梯去掉 3 s 档、轮询 5 s→1 s |
| 6.4 | 按键第一次有语音，之后按没反应 | LPM 投票变化会重配唤醒 pad，把按键 pad 的中断使能清掉；静默播报时投了禁睡票，播完没人重挂 `cx_key_wakeup_pin_mount()` | 在播报收尾与 `cx_tts_lpm_vote()` 内重挂 pad |
| 6.5 | 同上，另一台机器 | `qosa_sem_create` 失败分支漏放音频互斥锁，之后所有播报卡 `WAIT_FOREVER`；按键去抖用 `time(NULL)`，RTC 未同步时差值恒 0 | 加锁超时 8 s + 补释放；去抖改单调时钟 `qosa_get_running_time()` |
| 6.6 | 静默态"只寻星一次" | 稳压电源接 5V_IN 被判成充电，`charging == 1` 直接跳过静默上报分支，只走 `charger_bat_i` | 门控改为"静默优先"：`if (cx_g_silent_flag \|\| charging == 0)` |
| 6.7 | 静默态 GNSS 0 星，十几分钟 `sv=0` | 进静默 `cx_uwb_set_power(0)` 断 3V3，而 `VDD_3V3_EN` 同时是 GNSS LDO 使能 → 芯片掉电后 GNSS 子系统状态失效 | 开窗时给 3V3 上电再 start；掉过电的轮次走 full reinit |
| 6.8 | 退出静默后能收到指令但没声音 | 3V3 断轨把 ES8311 codec + PA 一起复位，退出静默只恢复了供电，没重建音频；UWB reinit 还会再断 100 ms，二次复位 | 新增 `cx_tts_reinit()` + 重试；UWB 改"只重建串口、不上下电"；静默播报时临时给 3V3，播完延时 3 s 再断 |
| 6.9 | MQTT 下发参数后，参数变成垃圾值 | 协议层空值查询与写入是同一个分支，`sscanf` 失败后不 return，拿栈上残留 `i` 继续写。实测把 `Interval` 写成 7200、`silent_sw` 写成 1627390464 | 只带值下发；回读改用上报 JSON 的 `gt` 字段 |
| 6.10 | 设备永久连不上 MQTT | `cx_mqtt_sem` 被 OPEN/CONNECT/SUBSCRIBE/PUBLISH 多事件共用，残留计数让 `qosa_sem_wait(FOREVER)` 提前返回 → 代码误判 TCP 失败、关掉自己刚建的连接；每轮重试泄漏一个 client 句柄（SDK 只有 create/close），池子耗尽 | 改为"以标志为准的分段轮询 + 自旋上限"；失败路径统一 close 并交 60 s 重连定时器 |
| 6.11 | 静默态红灯一直闪、电流对不上 | LED 自检分支置位后永不自清，只靠 60 s 兜底；MQTT 巡检每 60 s 又置位一次，接近常闪 | 加 30 s 自清；进静默主动清 LED 标志再灭灯 |
| 6.12 | 厂内录音上传，单包录音收不到"末包" | `s_up_buf[9] = (offset==0) ? 0xf0 : ((offset+dlen>=total_len) ? 0x0f : 0)`：首包一律 0xF0，短于 12 KB（约 18 s）的录音永远拿不到 0x0F | 两个条件组合：首末同包给 0xFF |
| 6.13 | 静默首轮必 0 星（`firmware load evt err=9`） | 3V3 上电 400 ms 就 start，GNSS 芯片还没 boot 完 | 加 500 ms 判定 + 重试一次（**该方案被否，已回退**；实测 err=9 不致命，出解正常） |

---

## 7. 沉淀下来的几条工程方法

1. **把平均值拆成可解释的物理量**。平均电流 = 底电流 + 脉冲 × 占空比。任何"平均值变了"的问题，先问是哪个因子变了。
2. **日志与仪器必须时间对齐**。串口日志的每一行、电流曲线的每一个台阶，落到同一时间轴上才能互相解释。做不到对齐，就会把"关窗"误判成"掉电复位"。
3. **先算模型再改代码**。改 `silent_bat_i` 之前先算窗口够不够容纳冷启动；改轮询间隔之前先算占空比变化。算不出来就别改。
4. **静态分析能证明"没走到"，不能证明"走到了就有效"**。第 4 节第 6 轮反汇编推理链完整，实测仍然无效——两条都得验。
5. **负结果要量化并回退**。"试过没用"和"试过，收益 < 1 mA，被 X 掩盖，因此回退"是两件完全不同的事，后者才构成工程结论。
6. **状态机的边角最容易埋 bug**。这批问题里至少 4 个（6.4、6.6、6.7、6.8）都是"只在某个状态下才成立"的分支：恢复外设时不判静默标志、断轨后不重建 codec、充电门控盖掉静默分支。

---

## 8. 代码结构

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

## 9. 从哪读起

| 关注点 | 文件 |
|---|---|
| 功耗主体：静默进出、3V3 门控 | `src/power/cx_silent.c`、`src/power/cx_system.c` |
| GNSS 按需定位、超时阶梯 | `src/gnss/cx_gps.c` |
| LPM 投票与上报周期 | `src/app/cx_main.c` |
| MQTT 链路与重连 | `src/net/user_mqtt.c` |
| 协议编解码（含下发参数的坑） | `src/net/cx_protocol_json.c` |
| 录音与上传分包 | `src/audio/cx_nand_audio.c`、`src/audio/cx_amr_enc.c` |
| TTS 与 3V3 临时供电 | `src/audio/cx_tts.c` |
| NAND 驱动 | `src/drivers/w25n01gv.c`、`src/drivers/cx_spinand.c` |

## 10. 关于构建

本仓库是**节选**，不包含 Quectel UniRTOS CSDK、工具链与板级配置，无法独立编译。原工程通过 `unirtos_build.py` 交叉编译产出 `at_command.hbinpkg` 整包固件。保留源码原貌是为了可读性，未做裁剪或重排。

## 11. 说明

- 所有服务端地址、NTRIP 账号、设备 SN 已替换为占位值；
- 代码版权归原公司及 Quectel 所有，此处仅用于个人能力展示，请勿用于商业用途；
- 涉及产品参数的数值（电流、周期、超时）均为实测记录；示意图中由实测值推算的曲线已单独标注。

---

# English Version

## What this product is

A **smart safety helmet** for construction and mining sites: 4G Cat.1 module, GNSS, microphone and speaker, SPI NAND storage, accelerometer / barometer / ambient-light sensor, and a UWB module. It reports over MQTT and supports on-demand positioning, voice recording and TTS playback, helmet-wear detection, aggressive low-power scheduling, and FOTA.

Hardware: Quectel EG800Z-CN (Cat.1, Eigen 718PM). Software: Quectel UniRTOS CSDK, 13 RTOS tasks, ~24k lines of application code.

## My role

I own **power and stability** on this product. Features and the task framework were already in place; my job was to make the system cheaper to run and to fix field defects without changing what it does.

Working method: understand every task and every load on the 3V3 rail → establish a quantitative baseline with a Keithley DMM6500 (1 s sampling, supply-only, USB and battery disconnected) aligned to serial logs → change one variable at a time → keep it only if the measured gain justifies the added risk.

Result: silent-state current from **100–200 mA** down to **2.28 mA** (module datasheet: 0.86 mA @PF=64, 1.31 mA @PF=32), plus thirteen field defects fixed.

## Where the current goes

Five levers, stacked: LPM voting (the SDK refuses to sleep if any voter objects), RRC fast release, 3V3 rail gating (`VDD_3V3_EN` doubles as the GNSS LDO enable, so it cuts the GNSS LDO, UWB and the audio codec in one go), peripheral shutdown while silent, and on-demand GNSS. The first four set the floor current; the fifth sets the duty cycle — and the duty cycle is what dominates the average.

Two parameters do most of the damage if misread: the silent window is `ceil(silent_bat_i / Interval) × Interval`, so it is always an integer multiple of `Interval`; and `retry_time` in the LPM config is in **seconds** (range 60–36000), not minutes.

## Seven rounds from 100–200 mA to 2.3 mA

| Round | Symptom | Hypothesis | Outcome |
|---|---|---|---|
| 1 | idles at 27 mA | LPM voting disabled at boot | module can sleep; current still 100–200 mA |
| 2 | 100–200 mA sustained | polling too dense | **no effect** |
| 3 | same | GNSS always on | **100–200 → 20–50 mA**, main cause confirmed |
| 4 | 20–50 mA while silent | 3V3 rail never cut | drops to ~10 mA |
| 5 | still high | RRC fast release not configured | **config rejected outright**: `retry_time = 5` is below the 60 s minimum |
| 6 | configured, still high | config never reached the modem | disassembly showed "skip unless attached + skip if unchanged"; re-sent after MQTT connect → **still no measurable change**, reverted |
| 7 | 0.6 s pulse train | periodic wake-ups defeating LPM | sensor polling 5 s → 30 s; floor to 0.3 mA, average **2.278 mA** |

Round 6 is the one worth reading. The disassembly chain was airtight — `config_get` reads only a local cache, so a read-back proves nothing; the real setter skips when not attached; `config_set` short-circuits when the value is unchanged. The change was still measurably useless. Static analysis can prove code was not reached; it cannot prove that reaching it helps.

## Four deep dives

**1. A 2 mA → 4.5 mA regression.** Two captures on the same device: the baseline shows nine 48 mA pulses in the first 27 s and then a flat 0.5 mA floor (Avg 2.435 mA); the regression shows the *same* pulse height firing continuously for 1 m 47 s (Avg 4.528 mA). Decomposing the average into *floor + pulse × duty cycle* gives 4% vs 8.4% duty, and 4.528 / 2.435 = 1.86 matches the model. The wake-up source was the GNSS task's idle polling, changed from 5 s to 1 s.

**2. The full picture over 31 minutes.** Same device, same silent state, buffer stretched to 31 min: Avg 9.47 mA, Min 0.52 mA, Max 103.9 mA, Std 17.68 mA, with one 100 mA cluster every ~4 minutes. 2.28 mA is the steady state *between* windows; 9.47 mA is what the battery actually sees. Quoting only the first one overstates runtime, quoting only the second hides the optimisation.

**3. A silent window shorter than a cold start.** With `silent_bat_i = Interval = 30 s`, every window closed before convergence: `1x=NULL` reports and an `offline` alarm 35 s later. Not a code bug — a parameter/physics mismatch. Field rule: silent reporting interval ≥ 120 s. I also misread the 0.4 mA dip at the end of each cycle as a GNSS brown-out, purely because the log and the trace were not on a shared time axis.

**4. A change I implemented and reverted.** Each fix produced a 70–110 mA plateau. I traced the schematic rail by rail and suspended AP3426, BLE and UWB interaction around `qcm_gnss_start()`. Measured gain: under 1 mA, fully masked by acquisition plus LTE transmission. Reverted, because the gain was unmeasurable, the resume path introduced a state coupling with silent mode, and it obscured the real lever — shortening acquisition (AGPS, ephemeris retention, antenna, constellation), not switching off neighbours.

## Defects fixed

`retry_time` unit mismatch rejecting the whole LPM config; RRC fast release never reaching the modem; a window shrink from 180 s to 60 s starving the fix+report path (no coordinates, no voice prompt, fixed 8 s reporting); key-pad interrupt enable cleared by every LPM vote change; audio mutex leaked on a `qosa_sem_create` failure path; `time(NULL)`-based key debounce that never advances without RTC sync; the charge gate swallowing the silent reporting branch; the GNSS subsystem dying after the 3V3 rail cut; codec not rebuilt after rail restore (no voice on silent exit); MQTT client leaked per reconnect until the pool was exhausted; LED self-test flags never cleared; single-packet recordings never flagged as last packet.

## Engineering takeaways

- Split an average into explainable physical quantities before tuning anything.
- Instrument data and logs must share a time axis, otherwise a window close looks like a brown-out reset.
- Build the model before changing code — if you cannot predict the gain, do not ship the change.
- Static analysis proves reachability, not effectiveness; measure both.
- A negative result only counts as engineering when it is quantified and reverted.
- "Only valid in one state" branches are where low-power code hides its bugs.

## Repository notes

This is a **code excerpt**, not a buildable project: SDK, toolchain and board configuration are not included. All server addresses, credentials and device serial numbers have been replaced with placeholders. Source is kept in its original form for readability.
