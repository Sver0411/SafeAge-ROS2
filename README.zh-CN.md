# SafeAge-ROS2

[English](README.md) | **简体中文**

[![路口零死锁](https://img.shields.io/badge/%E5%85%B1%E4%BA%AB%E8%B7%AF%E5%8F%A3-80%2F80%20%E5%AE%89%E5%85%A8%20(%E5%AF%B9%E6%AF%94%2032%2F80)-16a34a?style=flat-square)](#核心实测效果)
[![全场景车队](https://img.shields.io/badge/240%20%E5%9C%BA%E8%BD%A6%E9%98%9F-237%2F240%20%E5%AE%89%E5%85%A8%20%C2%B7%200%20%E6%AD%BB%E9%94%81-0284c7?style=flat-square)](#核心实测效果)
[![C++17 内核](https://img.shields.io/badge/C%2B%2B17%20%E5%86%85%E6%A0%B8-96.4%20%C2%B5s%20P99%20%C2%B7%200%20B%20%E5%A0%86-b9770e?style=flat-square)](#核心实测效果)
[![离线审计](https://img.shields.io/badge/%E7%A6%BB%E7%BA%BF%E5%AE%A1%E8%AE%A1-20%2F20%20%E9%97%A8%E7%A6%81%E9%80%9A%E8%BF%87-6c3483?style=flat-square)](#一键复现)
[![License: MIT](https://img.shields.io/badge/License-MIT-475569?style=flat-square)](LICENSE)

**SafeAge-ROS2 让无线多机器人车队在不撞车也不死锁的前提下高效通行——哪怕无线丢包、主机时钟偏差高达 `±30 s`，甚至中央网关突然崩溃。**

[工作原理](#工作原理) · [核心实测效果](#核心实测效果) · [一键复现](#一键复现) · [适用边界与硬件路线](#适用边界与硬件路线)

---

## 解决什么问题

多台仓储或工厂机器人通过 Wi-Fi 在窄通道、交叉路口协同行驶时，传统安全控制器常遇到三个棘手问题：

- **定位延迟让人进退两难。** 如果假设位置永远新鲜，丢包延迟就会导致擦碰与安全距越界；如果一刀切按最坏情况把安全圈放得很大，整个车队又会原地卡死（`0/240` 场完成）。
- **只看路口不看出口，极易顶牛死锁。** 就算每台车都能刹住，只要允许机器人进入路口却不确认下游出口是否空着，80 场路口测试就会有 **48 场**堵死在原地。
- **网关或无线随时可能断联。** 如果控制指令突然中断、或者车端与网关时钟不同步，正在移动的机器人必须能独立、确定地安全刹停。

---

## 工作原理

SafeAge-ROS2 在一个极简的零堆分配 C++17 内核中组合了四道防线：

- **“路口 + 出口”联合预约。** 机器人获准进入交叉口前，网关同时锁定冲突区和下游空出口，直到收到下游新鲜位置确认其彻底离开才释放，从根源上消除顶牛死锁。
- **抗时钟偏差的安全包络。** 通过四时间戳因果交互，即使车端与网关时钟相差 `±30 s` 也能算准状态信息的真实年龄，并用方向可达锥替代粗暴的大圆安全圈。
- **自带刹车尾巴的运动租约。** 每条发往执行器的运动指令都捆绑过期时间和本地梯形刹车曲线——一旦断网或网关被直接强杀（`SIGKILL`），所有运行中的机器人自动独立刹停。
- **零堆分配 C++17 内核。** 全部路径判定、预约仲裁与伺服限幅编译后仅 `10.5 KiB`，运行时 **0 字节**堆分配，与 Python 参考模型逐拍完全一致。

```mermaid
flowchart LR
    A["机器人执行器<br/>(本地伺服 + 自带刹车租约)"] -->|"1. 四时间戳状态上报<br/>(抗 ±30 s 时钟偏差)"| B["路径网关<br/>(信息年龄与可达包络)"]
    B -->|"2. 校验路口 + 下游出口"| C["联合预约仲裁器<br/>(不堵路口不顶牛)"]
    C -->|"3. 签发安全授权"| D["零堆分配 C++17 内核<br/>(10.5 KiB · 96.4 µs P99)"]
    D -->|"4. 限时租约 +<br/>内置刹车尾段"| A
    A -.->|"断网 / 网关 SIGKILL"| E["独立安全刹停<br/>(4/4 执行器实测通过)"]
```

![无线多机器人安全控制：路口死锁消除与 240 场车队表现](assets/fig_safety_and_throughput.png)

---

## 核心实测效果

| 测试项 | SafeAge-ROS2 | 基线 / 消融对照 |
|---|---|---|
| **共享交叉口（80 场匹配测试）** | **80/80 安全完成** · **0** 死锁 | 关闭出口预约仅 **32/80** 安全（**48** 场死锁） |
| **全部 240 场留出测试** | **237/240 安全（98.8%）** · **18.14 车/分钟** · **0** 碰撞 | `Vanilla-CBF+FIFO`：**183/240** · 静态最坏安全圈：**0/240** |
| **扩展测试（1,728 局追踪至静止）** | **1,717/1,728 安全** · **0** 违例簇 · **18.21 车/分钟** | 风险上界 `4.37%`，低于预注册 `5%` 门槛 |
| **C++17 内核性能与体量** | **64 车负载下 P99 仅 96.4 µs** · 代码 `10.5 KiB` · **0 B** 堆 | 与 Python 参考在 **52** 场完整回放（`19,996` 拍）逐位一致 |
| **崩溃故障安全与时钟偏差** | 网关被 `SIGKILL` 强杀后 **4/4** 运动执行器独立刹停 | 在 Unix 数据报与 **lwIP IPv4/UDP** 及 `±30 s` 时偏下通过 |

在全部 12 个地图 × 无线场景中，`SafeAge-ROS2` 有 11 个达到 **20/20 满通过**（仅在极端瓶颈断网场景中有 3 局超出 24 秒截止时间并平稳刹停）。完整统计表与跨架构对比见 [docs/RESULTS.md](docs/RESULTS.md) 和 [docs/THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md)。

![12 个地图与无线场景下的安全完成率矩阵](assets/fig_scene_radio_matrix.png)

![零堆分配 C++17 内核时延与闭环调度表现](assets/fig_realtime_latency.png)

---

## 一键复现

依赖 **Python 3.10+** 与 **C99 / C++17** 编译器：

```sh
# 1. 运行完整 20 门禁离线审计（C++17 编译、定理检验、Unix/lwIP SIGKILL 实测、
#    240 场与 1,728 局回放及 SHA-256 清单校验）
python3 scripts/audit_all.py

# 2. 校验全部受控文件的 SHA-256 摘要
python3 scripts/release_manifest.py --check

# 3. 单独运行 C++17 决策/伺服一致性与微基准测试
python3 scripts/check_final_native.py --output-dir results/final/native --iterations 2000
```

| 目录 | 说明 |
|---|---|
| `native/` | 零堆分配 C++17 路径内核（[final_kernel.h](native/final_kernel.h)、[final_kernel.cpp](native/final_kernel.cpp)）与核心控制模块 |
| `ros2_bridge/` | 路径网关、执行器租约模块、固定版本 lwIP IPv4/UDP 传输与 64 车测试夹具（[ros2_bridge/README.md](ros2_bridge/README.md)） |
| `experiments/` & `synthesis/` | 240 场主实验、路口消融、1,728 局扩展评测及跨架构基准 |
| `scripts/` | 20 门禁总审计（[audit_all.py](scripts/audit_all.py)）、定理核验、matplotlib 绘图脚本（[plot_readme_figures.py](scripts/plot_readme_figures.py)）与清单脚本 |
| `docs/` & `results/` | 数学证明（[THEORY_AND_PROOFS.md](docs/THEORY_AND_PROOFS.md)）、预约与执行器契约（[RESERVATIONS.md](docs/RESERVATIONS.md)、[ACTUATION.md](docs/ACTUATION.md)）、数据归档与 [SHA256SUMS](results/SHA256SUMS) |

---

## 适用边界与硬件路线

本仓库已完成全部仿真基准、形式化定理核验（`39,103` 项检验 `0` 违例）、C++17 逐位一致性与多进程 Unix/lwIP `SIGKILL` 故障安全实测。面向真实机器人的 ROS 2 DDS/Zenoh 中间件接入、电机实测制动延迟与空口 Wi-Fi 竞争测试均已预留标准门禁参数（`--require-host-udp --require-rmw --require-physical-release`，详见 [docs/RELEASE_VERIFICATION.md](docs/RELEASE_VERIFICATION.md)）。

---

## 开源协议与研究体系

采用 [MIT License](LICENSE) 开源。

属于四层 AIoT 与 CPS 研究体系的 **L4 · 韧性与 CPS 控制层**：**L1** [ShiftProof-CSI](https://github.com/Sver0411/ShiftProof-CSI) · [SensorTrust](https://github.com/Sver0411/SensorTrust) | **L2** [TAIS](https://github.com/Sver0411/TAIS) · [AdaptiveSense](https://github.com/Sver0411/AdaptiveSense) | **L3** [PQ-Slipstream](https://github.com/Sver0411/PQ-Slipstream) · [IoT-MPQUIC-Scheduler](https://github.com/Sver0411/IoT-MPQUIC-Scheduler) · [NetAdapt-IoT](https://github.com/Sver0411/NetAdapt-IoT) · [sqrtw-aoi-csit-artifacts](https://github.com/Sver0411/sqrtw-aoi-csit-artifacts) | **L4** **SafeAge-ROS2** · [AgriTinyVision](https://github.com/Sver0411/AgriTinyVision) · [EdgeFaultLab](https://github.com/Sver0411/EdgeFaultLab)
