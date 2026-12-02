# SafeAge-ROS2

[English](README.md) | **简体中文**

[![交叉口死锁清零](https://img.shields.io/badge/交叉口场景-80%2F80%20安全完成%20(对比%2032%2F80)-16a34a?style=flat-square)](#核心结果一览)
[![全场景车队安全](https://img.shields.io/badge/全部240组车队-237%2F240%20安全%20%C2%B7%200%20死锁-0284c7?style=flat-square)](#核心结果一览)
[![C++17内核](https://img.shields.io/badge/C%2B%2B17%20内核-96.4%20%C2%B5s%20P99%20%C2%B7%200%20B%20堆分配-b9770e?style=flat-square)](#原生-c17真实载体与形式化验证)
[![全链路审计](https://img.shields.io/badge/审计门禁-20%2F20%20通过%20%C2%B7%20SHA--256%20校验-6c3483?style=flat-square)](#快速开始与完整复现)
[![License: MIT](https://img.shields.io/badge/License-MIT-475569?style=flat-square)](LICENSE)

> **面向丢包无线 ROS 2 多机器人车队的信息年龄（AoI）与时延感知安全控制框架**  
> 结合复合路径预约（冲突咽喉 + 下游出口）、四时间戳 `±30 s` 因果时钟偏移反演、执行器端独立梯形制动租约与零堆分配 `10.5 KiB` C++17 路径决策内核，并在 Unix 数据报、内嵌 **lwIP IPv4/UDP** 及网关实时 `SIGKILL` 故障停机测试中完成端到端验证。

[核心结果](#核心结果一览) · [系统架构](#系统架构) · [可视化亮点](#可视化亮点) · [扩展与跨栈基准](#扩展评测与跨栈基准对比) · [原生与载体证据](#原生-c17真实载体与形式化验证) · [完整复现](#快速开始与完整复现) · [仓库结构](#仓库结构)

---

## 核心结果一览

在 **240 组留出 4 机器人任务**（`3 场景 × 4 无线信道 × 20 配对种子`）、**1,728 次扩展长尾评测**（`144` 独立种子束，持续计分至参考完全静止）以及 **6,912 次前瞻性跨栈基准对比** 上通过全部 **20/20 项自动化审计门禁**：

| 能力维度 / 评测基准 | **SafeAge-ROS2（完整路径控制）** | 对比消融与最强基线 |
|---|---|---|
| **配对交叉口死锁消除（核心因果增益）** | **80/80** 安全完成 · **0** 终端僵持 · **0** 安全间隙违规 | 仅关闭复合路径预约后，交叉口安全完成骤降至 **32/80**，产生 **48 次终端死锁** |
| **全部 240 组留出车队（`3 × 4 × 20`）** | **237/240** 安全完成（**98.8%**）· **0** 违规 · **0** 死锁 · **18.14 机器人/分** | 显著优于 `SafeAge-NoReservation`（**191/240**，`+19.2 pp`，Holm `p = 0.00493`）、`Vanilla-CBF+FIFO`（**183/240**，`+22.5 pp`，`p = 0.00016`）与 `Static-WorstCase-CBF`（**0/240**，全部死锁）；同时坦诚报告 `Dev-SceneSwitch` 达 **18.43 机器人/分**、`SafeAge-FIFO` 达 **240/240** |
| **扩展评测（`144` 种子束 / `1,728` 回合）** | **1,717/1,728** 安全完成 · **0** 违规种子束 · **18.206 机器人/分** | 同步总体风险上界 **4.37%**（低于预注册 `5%` 阈值），大幅优于 `SafeAge-NoReservation`（**1,389/1,728**，`15.379`）与 `Shared-Plant DRO Comparator`（**1,441/1,728**，`12.127`） |
| **前瞻性跨栈基准（`144` 配对种子束）** | **18.201**（遥测）/ **18.349**（理想本地）**机器人/分** | 双感知分层吞吐均值均高于 `DRO-Stack`（**16.572** / **17.026**），而 `DRO-Stack` 安全完成略高（**1,727/1,728** 对比 **1,722/1,728**；同步置信区间下联合占优尚未定论） |
| **零堆分配 C++17 路径内核** | **64 机器人**并发负载 P99 **96.42 µs** · 代码段 **10,512 B** · **0 B** 堆分配 | **52 组完整轨迹 / 19,996 控制步 / 3,120 结果字段** Python 与 C++ 逐比特完全一致 |
| **真实载体故障停机与时钟偏移不变性** | 网关进程被实时 `SIGKILL` 后，**4/4** 运动执行器独立安全制动至静止 | 在 Unix 数据报与内嵌 **lwIP IPv4/UDP** 上验证占用重启、陈旧指令重放与 **±30 s** 时钟偏移不变性 |

---

## 为什么无线多机器人安全控制容易失效

在仓储、工厂与窄通道场景下，丢包与时延会同时触发三类耦合失效：

1. **陈旧状态下的 CBF 要么碰撞、要么全局僵死：** 朴素控制障碍函数（`Vanilla-CBF+FIFO/EDF/MaxWeight-AoI`）假设状态实时新鲜，在同步航点基准上出现 **5.4%–7.1% 碰撞率** 与 **6.3%–9.6% 安全间隙违规率**；而保守的 `Static-WorstCase-CBF` 盲目放大安全管，导致 **100% 车队死锁（0/240）**。
2. **仅准入咽喉区域必然导致交叉口对顶死锁：** 若网关只检查交叉口入口空闲、却不连带预约下游出口，对向车流会在交叉区中心互相卡死——即便每台车本地制动证书完好，在 80 场配对交叉口任务中仍会出现 **48 次终端僵持**。
3. **部分送达与时钟漂移破坏同步假设：** 在真实数据报丢包与非同步时钟下，执行器可能继续执行旧租约，甚至彻底失去网关联系；每条被接受的运动指令都必须自带完备的本地制动尾段与因果年龄上界。

---

## 系统架构

```mermaid
flowchart LR
    A["机器人执行器<br/>(Mode-1 租约执行器与本地伺服)"] -->|"四时间戳状态回报<br/>(±30 s 因果时钟反演)"| B["路径网关<br/>(信息年龄与可达集包络)"]
    B --> C["复合预约仲裁器<br/>(冲突咽喉 + 下游出口)"]
    C --> D["C++17 零分配内核<br/>(10.5 KiB 代码段 · 压缩冲突图)"]
    D -->|"源锚定租约 +<br/>不可变制动尾段"| A
    B -.->|"选择性重传与<br/>截断间隙预测"| C
    A -.->|"看门狗 / 网关 SIGKILL"| E["独立梯形安全制动<br/>(确定性停靠静止)"]
```

SafeAge-ROS2 将四项经过形式化验证的核心机制紧密耦合：

1. **复合“冲突咽喉 + 下游出口”路径预约：** 网关同步预约共享冲突咽喉与已验证空闲的下游出口，并保留所有可能已送达的终点权限，直至收到 **两次新鲜下游确认** 才因果释放（[预约证明](docs/RESERVATIONS.md)）。
2. **四时间戳 `±30 s` 因果时钟反演与方向性年龄安全管：** 通过向外取整的四时间戳握手彻底摆脱节点时钟同步假设；按实际速度/加速度锥构造方向性可达集，避免各向同性最坏球体的过度保守（[理论与证明](docs/THEORY_AND_PROOFS.md)）。
3. **带不可变制动尾段的独立源锚定租约：** 执行器接收的每一条正向驱动指令均内置绝对截止时刻与完整本地梯形制动后缀；即便下行丢包、旧包乱序重放或网关突发崩溃（`SIGKILL`），每台运动机器人都可独立制动至安全静止（[执行器契约](docs/ACTUATION.md)）。
4. **付费信息极小极大下界与零堆分配 C++17 内核：** 在稀缺刷新预算下刻画紧致的信息-安全-吞吐下界（$R + L/(2r_\tau) \ge 1 - k/N$），并将仲裁、方向性可达集、几何路径准入与标量制动全部编译进无状态 `10,512 B` C++17 库，运行时 **0 字节堆分配**（[原生内核说明](docs/FINAL_KERNEL.md)）。

---

## 可视化亮点

### 1. 复合预约主导交叉口安全收益（配对消融与服务对比）

<p align="center">
  <img src="assets/final-effects.svg" alt="交叉口复合预约直接消融与汇总服务对比" width="100%"/>
</p>

- **上图（交叉口直接消融）：** 在 80 组配对交叉口任务（`4 种无线信道 × 20 种子`）中，开启复合预约将安全完成率从 **32/80 提升至 80/80**，彻底消除全部 **48 次终端死锁** 且保持 **0 安全间隙违规**。
- **下图（全场景配对对比）：** 在全部 240 组留出车队中，`SafeAge-Full` 相比 `SafeAge-NoReservation` 提升安全完成率 **+19.2 pp**（`[13.3, 24.6]`，Holm `p = 0.00493`），相比各类 `Vanilla-CBF` 基线提升 **+18.3 至 +22.5 pp**（`p <= 0.00061`）；同时如实展示在启用复合预约前提下，`Dev-SceneSwitch`（`18.43` 对比 `18.14 机器人/分`）与 `SafeAge-FIFO`（`240/240`）的强基线表现。

---

### 2. 12 个“场景 × 无线信道”留出测试单元的表现

<p align="center">
  <img src="assets/final-routes.svg" alt="12个场景与信道组合下的四机器人完成率与吞吐量" width="100%"/>
</p>

- 所有策略在完全相同的 20 组留出种子束（`101–120`）下运行，覆盖 **交叉口（crossing）**、**走廊（corridor）** 与 **瓶颈（bottleneck）** 三类地图及 **轻载、突发丢包、长时断联、偏移多径** 四种无线信道（`336 B/步` 通信预算）。
- `SafeAge-Full` 在 **12 个测试单元中的 11 个达到 20/20 满额安全完成**；仅在 `bottleneck/outage` 中出现 3 例超 24 s 截断时刻的未完成车队，且相关机器人仍在持续推进并在 `24.20–24.68 s` 内安全停稳（详见 [cutoff-rest.svg](assets/cutoff-rest.svg)）。

---

### 3. 复合占用机理与付费信息理论前沿

<p align="center">
  <img src="assets/route-occupancy.svg" alt="复合占用与独立制动弧长示意图" width="96%"/>
</p>

<p align="center">
  <img src="assets/theory-frontier.svg" alt="方向性年龄支撑与单次刷新信息价值前沿" width="100%"/>
</p>

- **复合占用安全边界：** 停靠车体与未确认清空的下游出口将持续阻塞冲突进入请求，防止第三台车封堵正在通过交叉口车辆的退路。
- **形式化与数值检验：** 经过 **39,103 次** 定理自动化检验（`0` 违例）、**8,000 次** 随机基元测试、**45 组** 近切线扫掠间距有理数 Bernstein 区间包络校验，以及 **864 行** 付费信息极小极大博弈验证。

---

### 4. 64 机器人密集冲突场景原生回调延迟

<p align="center">
  <img src="assets/native-latency.svg" alt="64机器人主机路由回调在空闲与并发负载下的延迟分布" width="96%"/>
</p>

- 在 64 机器人径向冲突测试夹具上（每工况 `160` 时隙，涵盖轮询 → 编解码 → 执行器回复 → 网关账本决策 → 指令提交全链路），完整回调链 P99 为 **5.113 ms**（空闲）与 **13.070 ms**（8 进程竞争负载），对比 `40 ms` 周期 **0/160 超时**，测量线程 **0 次堆分配**。
- 单独隔离 C++17 决策与伺服内核时，4 机器人空闲 P99 仅 **2.08 µs**，64 机器人并发负载 P99 仅 **96.42 µs**（对比 `1 ms` 预算 **0 超时**）。

---

## 扩展评测与跨栈基准对比

### 1. 持续至参考静止的扩展评测（每策略 `144` 种子束 · `1,728` 回合）

24 s 截断后关闭全部通信，并继续对已下发租约计分直至车队首次参考静止，杜绝截断后隐性碰撞（[完整表格](docs/RESULTS.md#extended-evaluation-through-reference-rest)）：

| 策略臂 | 安全完成车队数 | 平均吞吐（机器人/分） | 违规种子束 | 同步总体风险上界 |
|---|---:|---:|---:|---:|
| **`Reservation-SafeAge`** | **1,717 / 1,728** | **18.206** | **0** | **4.37%**（`< 5%`） |
| `Scene-Switch-Original` | 1,723 / 1,728 | 18.353 | 0 | 4.37% |
| `Scene-Switch-Retuned` | 1,724 / 1,728 | 18.330 | 0 | 4.37% |
| `SafeAge-Full` | 1,723 / 1,728 | 18.093 | 0 | 4.37% |
| `Reservation-SafeAge-FIFO` | 1,718 / 1,728 | 18.063 | 0 | 4.37% |
| `SafeAge-NoReservation` | 1,389 / 1,728 | 15.379 | 0 | 4.37% |
| `Shared-Plant DRO Comparator` | 1,441 / 1,728 | 12.127 | 0 | 4.37% |

### 2. 前瞻性跨栈基准对比（`Reservation-SafeAge` 对比 `DRO-Stack`，`144` 配对种子束）

两套软件栈共享完全相同的地图、种子束（`12001–12144`）、安全间隙（`0.06 m`）以及 `1,120 B / 40 ms` 公共应用字节上限，同时各自保留原生的路径规划、占用账本与本地制动逻辑（[评测协议](docs/RELEASE_VERIFICATION.md#prospective-cross-stack-benchmark-design)）：

| 感知分层 | `Reservation-SafeAge`<br>安全车队 · 吞吐 | `DRO-Stack`<br>安全车队 · 吞吐 | 配对吞吐差<br>`[同步置信区间]` | 同步风险上界 |
|---|---:|---:|---:|---:|
| **纯遥测（Telemetry-Only）** | **1,722/1,728** · **18.201** 机器人/分 | 1,727/1,728 · 16.572 机器人/分 | **+1.629** `[-9.41, +12.67]` | 3.73% / 3.73% |
| **理想本地感知（Ideal-Local）** | **1,726/1,728** · **18.349** 机器人/分 | 1,728/1,728 · 17.026 机器人/分 | **+1.324** `[-9.71, +12.36]` | 3.73% / 3.73% |

*科学诚实说明：* `Reservation-SafeAge` 在两种感知分层下均取得更高的经验吞吐均值，并满足预注册 `5%` 合成束风险阈值（`3.73%`）；`DRO-Stack` 安全完成车队略多（`+5` / `+2`），且分布无关的同步 Hoeffding 置信区间宽于预设边际，因此严格统计意义上的联合占优尚未定论。

---

## 原生 C++17、真实载体与形式化验证

| 验证层级 | 审计范围与实测结果 | 证据文件 |
|---|---|---|
| **C++17 决策与伺服内核** | `10,512 B` 代码段（`2,128 B` 路径内核 + `8,384 B` 核心），单函数静态栈帧最大 `32 B`，`8,004` 次计时调用 **0 B** 堆分配；64 机器人负载 P99 **96.42 µs** | [docs/FINAL_KERNEL.md](docs/FINAL_KERNEL.md) |
| **Python ↔ C++ 逐比特一致性** | **52** 组完整轨迹、**19,996** 控制步与 **3,120** 结果字段逐比特完全一致（另含 **43,008** 字节核心控制输出与 **512** 帧 CDR 编码校验） | [results/final/native/parity.json](results/final/native/parity.json) |
| **真实载体与 `SIGKILL` 故障停机** | 4 台 mode-1 执行器在 **Unix 数据报** 与内嵌 **lwIP IPv4/UDP**（空闲/并发负载）下 `0/79` 安装延迟 `> 1 ms`、`0` 次模型制动超期、最小安全间隙 `0.730–0.761 m`；网关实时 `SIGKILL` 后 **4/4** 运动执行器独立安全停稳 | [docs/ACTUATION.md](docs/ACTUATION.md) |
| **形式化与区间包络检验** | **39,103** 项定理检验（`0` 违例）、**8,000** 项基元测试、**45** 组有理数 Bernstein 扫掠距离包络、**236** 份 SHA-256 发布摘要 | [docs/THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md) |

---

## 快速开始与完整复现

需要 **Python 3.10+**、**C99 / C++17 编译器**；若需逐字节重生成 SVG 图表，另需 **ReportLab 4.4.9**（可通过环境变量 `FIGURE_PYTHON` 指定独立环境）。

```sh
# 1. 运行全部 20 项端到端审计（原生重编译、定理检验、Unix/lwIP 载体与 SIGKILL 测试、
#    240 车队 + 1,728 扩展 + 跨栈对比重放、图表重生成及 SHA-256 清单校验）
python3 scripts/audit_all.py

# 2. 校验发布仓库全部受控文件的 SHA-256 摘要
python3 scripts/release_manifest.py --check

# 3. 单独运行 C++17 路径内核逐比特一致性与微基准门禁
python3 scripts/check_final_native.py --output-dir results/final/native --iterations 2000
```

严格目标平台部署选项：`--require-host-udp --require-rmw` 用于在目标机器上强制验收内核 IPv4 与实时 ROS 2 DDS/Zenoh 中间件；`--require-physical-release` 要求接入独立实测的物理电机制动时序数据。

---

## 仓库结构

| 目录 / 路径 | 说明 |
|---|---|
| `native/` | 零堆分配 C++17 路径决策内核（[final_kernel.h](native/final_kernel.h)、[final_kernel.cpp](native/final_kernel.cpp)）与核心管状 MPC ABI |
| `ros2_bridge/` | Mode-1 路径网关、执行器租约模块、内嵌 lwIP IPv4/UDP 载体与 64 机器人密集测试夹具（[ros2_bridge/README.md](ros2_bridge/README.md)） |
| `experiments/` | 240 车队路径主实验、直接消融、同步航点基线及失效边界扫描脚本 |
| `synthesis/` | 预注册扩展评测、跨栈对比（`DRO-Stack`）与固定规划器因子实验配置 |
| `scripts/` | 20 门禁总审计脚本（[audit_all.py](scripts/audit_all.py)）、定理校验、图表生成器与 [release_manifest.py](scripts/release_manifest.py) |
| `docs/` | 完整技术文档：[RESULTS.md](docs/RESULTS.md)、[THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md)、[RESERVATIONS.md](docs/RESERVATIONS.md)、[ACTUATION.md](docs/ACTUATION.md)、[FINAL_KERNEL.md](docs/FINAL_KERNEL.md)、[RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md) 与 [PAPER_BLUEPRINT.md](docs/PAPER_BLUEPRINT.md) |
| `assets/` | 本文嵌入的全部可访问矢量 SVG 图表 |
| `results/` | 经审计的 CSV/JSON 实验归档、原生计时记录与 [SHA256SUMS](results/SHA256SUMS) |

---

## 范围说明与诚实局限

- **待实机验证项：** 在受限主机环境中内核 IPv4 绑定返回 `EPERM`（本仓库通过内嵌用户态 **lwIP IPv4/UDP** 完成真实协议栈验证）；实时 ROS 2 DDS/Zenoh 中间件开销、物理电机制动响应延迟及真实无线空口 MAC 竞争仍有待实机部署测量。
- **通用操作系统定时器抖动：** 尽管预提交的参考制动曲线全部满足模型截止期限（`0` 次模型超时），8 进程竞争负载下普通宿主机被动定时器唤醒延迟仍超过 `2 ms`（最大 `5.04–10.89 ms`），因此本仓库不声称在共享非实时操作系统上具备硬实时保证。
- **统计边界：** 在扩展评测与跨栈对比中，分布无关的同步 Hoeffding 置信区间使相对 `Dev-SceneSwitch` 和 `DRO-Stack` 的严格联合占优尚未定论；完整证据边界与风险说明见 [docs/RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md)。

---

## 开源许可与四层研究技术栈

本项目采用 [MIT 协议](LICENSE) 开源；参考动力学模型与对比组件来源记录于 [synthesis/track_d/upstream/provenance.json](synthesis/track_d/upstream/provenance.json)。

`SafeAge-ROS2` 属于可复现四层 AIoT 与信息物理系统（CPS）研究栈中的 **L4 · 韧性与 CPS 控制层**：

- **L1 · 可信感知与无线物理层：** [ShiftProof-CSI](https://github.com/Sver0411/ShiftProof-CSI) · [SensorTrust](https://github.com/Sver0411/SensorTrust)
- **L2 · 自适应观测层：** [AdaptiveSense](https://github.com/Sver0411/AdaptiveSense) · [TAIS](https://github.com/Sver0411/TAIS)
- **L3 · 新鲜度与有损链路层：** [sqrtw-aoi-csit-artifacts](https://github.com/Sver0411/sqrtw-aoi-csit-artifacts) · [IoT-MPQUIC-Scheduler](https://github.com/Sver0411/IoT-MPQUIC-Scheduler) · [NetAdapt-IoT](https://github.com/Sver0411/NetAdapt-IoT) · [EventGuard-LoRa](https://github.com/Sver0411/EventGuard-LoRa)
- **L4 · 韧性与 CPS 控制层：** [SafeAge-ROS2](https://github.com/Sver0411/SafeAge-ROS2) · [EdgeFaultLab](https://github.com/Sver0411/EdgeFaultLab) · [TinyEdgeBench](https://github.com/Sver0411/TinyEdgeBench) · [AgriTinyVision](https://github.com/Sver0411/AgriTinyVision) · [AgriTwin-CPS](https://github.com/Sver0411/AgriTwin-CPS) · [Smart-Agriculture-Edge-AI](https://github.com/Sver0411/Smart-Agriculture-Edge-AI)
