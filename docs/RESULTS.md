# 实验成果与性能分析

本项目在 Webots R2025a 中开展自主搜救、多机器人协同和复杂地形通行实验，并通过独立的 Supervisor 记录机器人位姿、物理接触及任务完成情况。本文汇总主要实验结果，同时介绍 MuJoCo 强化学习训练及策略部署的效果。完整操作说明见[功能操作手册](USAGE.md)。

## 实验评价指标

**全确认时间**指从仿真开始到全部搜救目标均被有效确认所经历的时间。**完整任务通过**除要求确认全部目标外，还要求无误报、无重复确认，在线可达区域的搜索覆盖率达到 90%，并在规定时间内安全结束任务。多机器人搜救过程中，任意两台机器人的机身中心距离不得小于 0.90 m，任务结束后须保持停稳至少 3 s。台阶、低矮通道和自主起身实验还需要满足相应的专项评价标准。搜救实验使用仿真时间，训练耗时则按实际经过的时间计算。

**在线覆盖率**指机器人已搜索区域占本轮地图中已识别可达区域的比例。为了便于比较不同搜救模式，对照实验还将同组各轮实验的可达区域取并集，作为计算共同参考区域覆盖率和重复搜索面积的依据。重复搜索面积是指其中被至少两台机器人分别搜索过的面积；总行程为所有参与搜救的机器人实际运动距离之和。

## 综合自主搜救

| 场景 | 确认目标数 | 全确认时间 | 任务完成时间 | 在线覆盖率 | 总行程 | 最小中心距 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 单机基准组 | 3/3 | 130.7 s | 242.2 s | 98.19% | 24.03 m | — |
| 基础灾害搜救 | 3/3 | 34.4 s | 70.0 s | 98.68% | 13.26 m | 1.95 m |
| 进阶灾害搜救 | 4/4 | 155.2 s | 220.0 s | 98.52% | 30.02 m | 1.79 m |
| 倾倒后恢复搜救 | 3/3 | 45.4 s | 120.8 s | 98.51% | 22.97 m | 1.43 m |
| 综合研究站 | 4/4 | 155.2 s | 220.0 s | 98.52% | 30.02 m | 1.79 m |
| 地震研究站 | 6/6 | 137.0 s | 267.8 s | 97.06% | 52.35 m | 1.84 m |

上表展示了各场景中通过完整任务验收的代表性实验结果，均未出现重复确认或高位碰撞接触。综合场景由两台四足机器人（SDUog-A、SDUog-B）和一台轮式机器人（ROSbot）协同搜救，采用种子 42。综合研究站沿用进阶灾害场景的通行布局，表中两者的评分指标相同。地震研究站进一步扩大了搜索区域，并增加了搜救目标，因此两座研究站的耗时不宜直接作为搜救效率的对照。 [单机评分](../benchmarks/missions/solo.json) · [基础场](../benchmarks/missions/disaster.json) · [进阶场](../benchmarks/missions/disaster-rough.json) · [倾倒恢复场](../benchmarks/missions/disaster-recovery.json) · [综合研究站](../benchmarks/missions/research-station.json)

在地震研究站实验中，SDUog-A 成功通过台阶和凸脊，SDUog-B 完成双向低矮通道钻行，并两次通过东翼碎石区域后恢复普通步态。三台机器人各确认两个目标，在全部六个目标确认后继续搜索剩余区域，最终安全结束任务。 [地震研究站评分](../benchmarks/missions/earthquake-station.json)

在倾倒后恢复搜救实验中，四足机器人自主起身并恢复普通步态，随后完成台阶区域的搜索。在另一组受限空间实验中，四足机器人由于周围净空不足而拒绝起身并保持停车，轮式机器人接替其任务并完成目标确认。 [受限区转交评分](../benchmarks/missions/recovery-blocked.json)

## 多机器人协同对照

实验设置单机自主、双机独立和双机协同三种搜救模式。每组对照采用相同的地图、目标分布和评分标准，单机组使用对应的 A 起点。双机独立与协同模式均保留基本的通行安全机制，区别在于协同模式还共享地图、搜索覆盖信息和目标线索，并协调搜索任务。种子 42 使用原始起点，种子 43 和 44 交换两台机器人的起点。

| 种子 | 全确认时间，单机 / 独立 / 协同 | 重复搜索面积，独立 → 协同 | 总行程，独立 → 协同 | 协同组任务完成时间 |
| --- | ---: | ---: | ---: | ---: |
| 42 | 358.4 / 132.2 / 36.6 s | 51.03 → 2.83 m² | 70.44 → 28.24 m | 167.8 s |
| 43 | 156.0 / 132.2 / 35.6 s | 51.24 → 3.25 m² | 70.44 → 26.60 m | 277.0 s |
| 44 | 186.0 / 161.0 / 35.6 s | 42.62 → 18.14 m² | 71.73 → 38.90 m | 287.8 s |

| 指标 | 单机自主 | 双机独立 | 双机协同 |
| --- | ---: | ---: | ---: |
| 全部目标确认轮次 | 3/3 | 3/3 | 3/3 |
| 完整任务通过轮次 | 0/3 | 0/3 | 3/3 |
| 每轮重复确认数 | 0 | 3 | 0 |
| 共同参考区域覆盖率 | 64.07%–92.89% | 99.73%–99.88% | 96.66%–98.91% |

与双机独立搜救相比，双机协同搜救的全部目标确认时间缩短约 72%～78%，机器人总行程减少约 33～44 m。
虽然独立搜救组的覆盖率略高，但三轮实验均持续搜索至 360 s 的时间上限，且每轮都出现了重复目标确认。
单机搜救组同样未能在规定时间内完成任务，其中两轮的搜索覆盖率未达到验收要求。

实验结果表明，地图共享和任务协调能够有效减少机器人之间的重复搜索，提高搜救效率。不过，目标确认时间的缩短并不意味着整个搜救任务能够同等程度地提前完成，机器人初始位置及剩余区域的搜索难度仍会对任务完成时间产生影响。

![三组配对实验的全确认时间、重复面积、行程和共同覆盖率](../benchmarks/coordination/figures/coordination.svg)

[协同逐轮指标 CSV](../benchmarks/coordination/metrics.csv)

## 核心模块消融实验

为分析各模块对搜救性能的影响，分别调整异构任务竞价方式、移除强化学习残差、关闭局部搜索和自主恢复功能，并对比完整系统与消融后的任务完成情况。

| 实验模块 | 对照方式 | 完整系统通过次数 | 消融后通过次数 |
| --- | --- | ---: | ---: |
| 异构任务竞价 | 移除速度权重，仅保留路径代价等因素 | 2/2 | 1/2 |
| 主动跨阶策略 | 将强化学习残差置零 | 2/2 | 1/2 |
| 低姿钻行策略 | 将强化学习残差置零 | 2/2 | 0/2 |
| 局部搜索 | 关闭局部搜索模块 | 2/2 | 0/2 |
| 自主恢复 | 倾倒后停止运动，不执行起身 | 2/2 | 0/2 |

实验结果表明，强化学习残差能够改善四足机器人在低矮通道和台阶地形中的运动表现。局部搜索有助于机器人在狭窄入口及障碍物附近寻找可行路线，自主恢复则使倾倒后的机器人能够重新参与搜救任务。在异构任务竞价实验中，加入移动速度权重后，完整任务通过次数由 1 次增加至 2 次。

## 复杂地形通行

四足机器人与轮式机器人分别在两条测试车道上运行，以比较不同底盘在代表性地形中的通行能力。通行测试要求机器人安全到达终点并停稳；主动跨阶测试还需检查后足支撑情况，以及跨越障碍后能否恢复普通步态。

| 地形 | SDUog | ROSbot |
| --- | --- | --- |
| 274 mm 直线低顶 | 低姿通过，23.5 s 到达 | 通过，15.4 s 到达 |
| 215 mm 直线低顶 | 净空保护停车，无顶板接触 | 通过，15.4 s 到达 |
| 25 / 35 / 45 mm 直角台阶 | 均通过，分别在 20.1 / 20.5 / 20.7 s 到达 | 均因底盘接触未通过 |
| 连续四级 25 mm 台阶 | 通过，25.6 s 到达 | 底盘接触，未通过 |
| 9–35 mm 固定碎石 | 通过，24.3 s 到达 | 到达终点，底盘接触导致评分未通过 |
| 85 mm 凸脊，0.50 m 缓坡入口 | 3/3 通过，18.6–23.9 s 到达 | 0/3 |
| 85 mm 凸脊，直角入口 | 2/3 通过 | 0/3 |

在两种低矮通道中，轮式机器人均能顺利通过；四足机器人的优势则主要体现在台阶、楼梯、碎石及凸脊等地形中。对于 85 mm 高的凸脊，增设缓坡入口后，四足机器人的通过次数由 2/3 提升至 3/3。表中碎石通行结果对应所列固定布局，并不代表所有碎石地形。 [低顶台架](../benchmarks/terrain/low-passage-274.json) · [低顶保护](../benchmarks/terrain/low-passage-215.json) · [缓坡凸脊](../benchmarks/terrain/ridge-ramp.json) · [直角凸脊](../benchmarks/terrain/ridge-square.json) · [台阶、楼梯及碎石评分](../benchmarks/terrain/)

将 25 mm 台阶引入异构搜救场景后，四足机器人自主识别并跨越台阶，确认台面区域的目标，轮式机器人负责平地区域的搜索。两组不同起点的实验均确认了全部两个目标，任务完成时间分别为 40.4 s 和 45.0 s。在单机双房间低矮通道搜救实验中，四足机器人在两种初始条件下均成功确认目标，分别耗时 59.4 s 和 45.2 s，未出现机身与顶板接触或重叠。 [跨阶搜救](../benchmarks/missions/active-step-seed-42.json) · [另一跨阶起点](../benchmarks/missions/active-step-seed-43.json) · [低顶搜救 42](../benchmarks/missions/low-passage-seed-42.json) · [低顶搜救 43](../benchmarks/missions/low-passage-seed-43.json)

## 强化学习与高级动作

专项运动策略采用 PPO 算法在 MuJoCo 中训练，学习对参考步态关节目标的残差修正，并导出为 ONNX 模型，在 Webots 中验证运动性能。下表中的耗时为本地虚拟机上的实际训练及导出时间。

| 策略 | 训练步数，本次 / 累计 | 训练及导出耗时 | 主要结果 |
| --- | ---: | ---: | --- |
| 低姿行走 | 65,536 / 98,304 | 161.3 s | 请求速度 0.13 / 0.16 m/s 时，实测平均速度 0.097 / 0.125 m/s。两轮均通过交替支撑及接触检查，低姿急停也通过。 |
| 主动跨阶 | 65,536 / 163,840 | 161.1 s | 在 MuJoCo 的 25 mm 台阶上，7.2 s 内强化学习策略前进 1.143 m，仅使用参考步态时前进 0.416 m。实际台阶通行见 Webots 台架结果。 |
| 后腿平衡（实验性） | 49,152 / 49,152 | 193.8 s | 出现短暂双后足承重，抬头峰值约 0.22 rad，未达到后足直立与受控回落的验收条件。早期急停和普通步态恢复通过。 |

当低姿行走的期望速度为 0.16 m/s 时，改进后的策略将实际平均速度由 0.103 m/s 提升至 0.125 m/s，偏航角绝对值由 0.269 rad 降至 0.053 rad，速度跟踪和方向稳定性均有所改善。此外，四足机器人在两组分段侧滚测试中均完成整圈翻滚，随后重新站立并恢复行走。 [主动跨阶训练耗时](../benchmarks/training/active-step.json) · [后腿平衡评分](../benchmarks/skills/rear-balance.json) · [侧滚 42](../benchmarks/skills/side-roll-seed-42.json) · [侧滚 43](../benchmarks/skills/side-roll-seed-43.json)

## 适用范围

本项目的实验基于仿真 GPS/IMU 定位和红色圆柱目标，在线覆盖率仅反映机器人识别出的可达区域，并不等同于整个场景的实际覆盖率。机器人初始位置、狭窄入口和碎石布局发生变化后，仍可能出现停滞、漏搜或无法按时完成任务等问题。目前尚未实现稳定的后腿直立和双腿行走，受限空间中的定向起身能力也有待进一步验证。 [贴墙专项评分](../benchmarks/skills/side-wall-recovery.json)

AI 指挥功能单独进行测试。离线 Mock 模式验证了任务指派、取消及恢复自主搜救等功能，本地 API 兼容接口则验证了机器人执行地形运动技能时的状态查询及任务接管限制。目前的实验主要验证指挥功能本身，尚未对真实模型服务的多轮交互稳定性和任务收益进行系统比较。 [Mock 评分](../benchmarks/ai/mock.json) · [本机 API 评分](../benchmarks/ai/local-api.json)

## 复现

在仓库根目录运行。无桌面可用 `xvfb-run -a`。Webots 结果以各轮独立评分为准。两套训练策略可直接加载随仓库提供的 ONNX，续训及导出见 [训练复现](TRAINING.md)。

### 搜救与协同

```bash
bash scripts/build.sh
python3 scripts/run.py --map rescue --mode rescue --headless --timeout 1800
python3 scripts/demo.py --headless --seed 42 --ai mock --timeout 1800
python3 scripts/demo.py --earthquake --headless --seed 42 --ai mock --timeout 2400

python3 scripts/evaluate_m52.py --group coordination --seed 44 --swap-starts \
  --jobs 1 --output results/coordination-recheck
```

在已有数据上重算三组配对和协同图表，无需运行 Webots。脚本从 `benchmarks/coordination/` 自动读取种子 42 和 43，命令中的数据包提供种子 44。归档保存逐轮评分、覆盖掩码、事件和用于核对配对条件的场景指纹。绘图环境需要 Matplotlib。

```bash
python3 scripts/summarize_m52.py summary \
  --bundle benchmarks/coordination/seed-44 --output results/coordination-replay

.venv/bin/python scripts/plot_m52.py results/coordination-replay/metrics.json \
  --output results/coordination-replay
```

### 消融实验

```bash
python3 scripts/evaluate_m52.py --group disaster --seed 42 --seed 43 \
  --jobs 1 --output results/disaster-recheck
```

各轮任务是否通过以独立评分文件 `report.json` 为准。

### 地形台架与技能部署

```bash
LOW=training/artifacts/low-gait-m3r11.onnx
STEP=training/artifacts/active-step-m3r2.onnx

python3 scripts/validate_low_gait.py policy --policy "$LOW" --speed .13 --seed 43 \
  --output results/low-gait-check

python3 scripts/evaluate_terrain.py skill-tunnel skill-tunnel-low \
  --low-passage "$LOW" --jobs 1 --timeout 700 --output results/low-passage-check

python3 scripts/evaluate_terrain.py skill-step-25 skill-step-35 skill-step-45 \
  skill-stairs-25 skill-rubble --seed 42 \
  --step-policy "$STEP" --jobs 1 --timeout 450 --output results/active-step-check

python3 scripts/evaluate_terrain.py ridge ridge-ramp --mobility \
  --seed 42 --seed 43 --seed 44 --jobs 1 --output results/ridge-check

python3 scripts/run.py --map rescue-passage --mode rescue --low-passage "$LOW" \
  --headless --timeout 750

python3 scripts/run.py --map team --mode coop --fleet active-step --step-policy "$STEP" \
  --headless --timeout 850
```

地形测试完成后，可通过 `report.json` 中各机器人的 `traversed` 和 `unsafe` 字段查看通行结果及是否存在异常接触或姿态。对于 215 mm 高的低矮通道，四足机器人的预期表现是安全停车、拒绝进入。侧滚、起身和急停的复现命令见[技能操作与评分](USAGE.md#姿态动作起身与急停)。
