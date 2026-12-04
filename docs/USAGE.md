# Quadruped-SAR 功能操作手册

Quadruped-SAR 在 Webots 中运行单台 SDUog、双四足或由两台 SDUog 和一台 ROSbot 组成的异构队伍。初次使用可以从默认研究站开始，然后按需运行平地键盘控制、导航、运动技能或双机专项。

## 目录

- [准备与启动](#准备与启动)
- [研究站与综合搜救](#研究站与综合搜救)
- [地图、相机与录制](#地图相机与录制)
- [基础运动与自主导航](#基础运动与自主导航)
- [单机与多机搜救](#单机与多机搜救)
- [会车、断链与任务恢复](#会车断链与任务恢复)
- [姿态动作、起身与急停](#姿态动作起身与急停)
- [强化学习步态与地形测试](#强化学习步态与地形测试)
- [AI 指挥与模型配置](#ai-指挥与模型配置)
- [自动化回归与结果读取](#自动化回归与结果读取)

## 准备与启动

进入仓库根目录。推荐 Ubuntu 24.04 x86-64 和 Webots R2025a，基础编译依赖见 [README](../README.md#运行环境与安装)。Webots 未加入 `PATH` 时，将 `WEBOTS_HOME` 指向包含 `webots` 可执行文件的安装目录。普通运行使用随仓库提供的 ONNX 策略。

```bash
bash scripts/build.sh
python3 scripts/demo.py
```

| 运行方式 | 操作与结果 |
| --- | --- |
| 人工演示 | 键盘控制和交互技能台架由操作者触发动作，没有自动判定。先点击 Webots 三维窗口获取键盘焦点。 |
| 图形验收 | `run.py` 使用 `--live --realtime --hold`。终端打印控制台地址和本轮目录。浏览器提示「评分已完成，可以关闭 Webots 窗口」时可关窗。技能台架使用 `--show`。 |
| 自动验收 | `run.py` 或 `demo.py` 使用 `--headless`。给 `run.py` 传参时省略 `--realtime --hold`，需要遥测时仍可保留 `--live`。技能和地形台架省略 `--show`。无桌面环境时，用 `xvfb-run -a` 为单条命令提供 X 会话。 |

| 通用参数 | 用法 |
| --- | --- |
| `--timeout 秒数` | 增加等待评分的墙钟时间。报告和事件时间采用仿真秒，墙钟参数不会延长场景本身的仿真上限。 |
| `--results 目录` | `run.py` 和 `demo.py` 把本轮结果放入指定父目录，默认是 `results/`。使用 `--output` 的专项台架通常要求一个新目录。 |
| `--live-port 端口`、`--keep-view 秒数` | 控制环回面板监听端口和仿真结束后的保留时间。端口默认自动选择，`demo.py` 的 `--keep-view` 用于无窗口运行。 |
| `--camera primary/all/off` | 搜救入口中选择初始 RGB 叠层。前者开启首台，`all` 开启全部，`off` 隐藏 RGB。 |
| `--visualize`、`--no-visualize`、`--reset-view` | `run.py` 可显式启用或停用可视化。关闭可视化时不能同时用 `--live` 或 `--visualize`。`--reset-view` 重置受管理的 Webots 叠层布局。 |

## 研究站与综合搜救

`demo.py` 默认开启实时 Webots、浏览器控制台和离线 Mock。两张研究站均使用两台 SDUog、一台 ROSbot 和红色圆柱目标，四足可根据机载观测切换普通步态、钻行和主动跨阶等技能。

| 启动命令 | 观察与通过标准 |
| --- | --- |
| `python3 scripts/demo.py` | 研究站。默认种子 42 确认 4/4，核对越脊、台阶、低顶通行和最终停稳。可切到 SDUog-B 看钻行与碎石后的步态恢复，到 SDUog-A 看跨阶与越脊。 |
| `python3 scripts/demo.py --classic-look` | 以原版外观运行同一研究站，使用同一套物理评分。 |
| `python3 scripts/demo.py --earthquake` | 扩大的地震研究站。默认种子 42 确认 6/6，核对台阶、凸脊、低顶通行和最终停稳。可观察东翼连续碎石段，结合四足的技能日志检查后足通过和恢复普通步态。 |
| `python3 scripts/demo.py --earthquake --camera all --ai off` | 录制三路 RGB。保留浏览器地图与物理评分，关闭 AI 指挥区。 |
| `python3 scripts/demo.py --earthquake --headless --seed 42 --ai off --timeout 2400 --results results/earthquake-check` | 无窗口进行同一地震研究站验收，查看本轮 `report.json`。省略 `--earthquake` 可自动验收研究站。 |

也可用 `run.py` 单独打开综合灾害地图。下面选择一个场景名作为 `--fleet`。综合场景会加载随仓库提供的低姿和跨阶策略，`--low-passage` 与 `--step-policy` 可指定相同接口的替代 ONNX。

```bash
python3 scripts/run.py --map team --mode coop --fleet disaster \
  --live --realtime --hold --timeout 1400
```

| `--fleet` | 观察与附加判据 |
| --- | --- |
| `disaster` | 基础灾害场景，3/3。观察共享地图、主动跨阶和钻行。 |
| `disaster-rough` | 进阶场景，4/4。另检查凸脊完整通过，观察碎石上的技能接管与交回。 |
| `disaster-recovery` | 带物理倾倒扰动，3/3。核对四足起身、任务续接，以及跨阶和钻行。 |
| `disaster-showcase`、`disaster-quake` | 与两张研究站对应。日常演示可直接使用 `demo.py`。原版研究站外观可用 `--classic-look`，仅适用 `disaster-showcase`。 |

完整多机任务须确认全部真实目标，且无误报、重复确认、高位接触或未授权的异常姿态。联合可达覆盖率须达 90%，机器人最小中心距须达 0.90 m，终态保持至少 3 仿真秒。综合场景还会独立检查低顶接触和机身重叠、台阶后足承重、动作交回及用例要求的凸脊和恢复证据。在浏览器对照团队目标后，到报告里的 `disaster`、`recovery` 和物理指标核对；碎石期间的技能阶段也可从机器人目录的 `step-skill.csv` 检查。 [综合研究站全景](images/research-station-overview.jpg) · [地震研究站全景](images/earthquake-station-overview.jpg) · [实验数据](RESULTS.md#综合自主搜救)

## 地图、相机与录制

- 浏览器默认展示团队总览，可看融合栅格、各机轨迹及当前任务。切换机器人卡片可看本机雷达、路径、RGB 和技能触发原因。冻结画面后要解除冻结才会看到后续帧。
- 浏览器依据各机报告的观测位置关联目标，给团队目标分配 `T01` 形式的编号，显示疑似、待复核、已确认及确认者。编号可能跳号。Webots 内嵌地图以本机遥测为准，确认数会区分本机和该机已知的团队确认。最终以独立评分的有效确认数为准。
- Webots 的 `Overlays` 菜单下，进入对应机器人的 `Camera Devices → search camera` 和 `Display Devices → navigation display` 可分别切换相机和导航。也可关闭叠层右上角。相机支持拖动、缩放和双击弹出。全局用 `Shift+F10` 切换相机，用 `Shift+F12` 切换 Display。
- 视角移出地图时使用 `View → Restore Viewpoint`。画面黑屏时检查 `Simulation → Rendering`、相机或 Display 的全局开关，并让仿真推进几步。
- 研究站用斜上方全景展示三机协同，地震场景可配合 RGB 展示从发现到确认的过程。会车适合俯视同时录两机，起身、钻行和跨阶适合低位侧视，AI 过程适合录浏览器的提案、确认和回执。只录三维场景可用 Webots 录制；同步录控制台使用桌面录屏。
- 排查疑似雷达穿墙时，在单机视角分别查看雷达返回、射线和占据栅格。先关闭膨胀层，区分真实返回与规划安全边缘。门洞、矮墙上方的回波和二维投影都可能在墙的另一侧显示读数。蓝色 A* 格子是最近一次规划扩展的节点。

## 基础运动与自主导航

### 键盘和基础物理评分

```bash
python3 scripts/run.py --map motion --mode keyboard
```

点击三维窗口。用 `W/S` 前进或后退，`A/D` 左右横移，`Q/E` 左右转向。松键或按空格，观察机器人是否安全停稳。省略参数时，`run.py` 默认也会打开这个场景。

| 命令 | 预期及评分 |
| --- | --- |
| `python3 scripts/run.py --map motion --mode demo` | 自动播放基础运动序列，适合快速观察站立、前进、转向和停车。 |
| `python3 scripts/run.py --map motion --mode validate --live --realtime --hold --timeout 300` | 由独立 Supervisor 评分，前进 ≥0.35 m，左右各转 ≥0.60 rad，停稳位置漂移 ≤0.15 m，同时检查侧漂、姿态和高度。自动运行可改用 `--headless`。 |

`motion` 是最精简的平地。用 `--map small` 或 `--map medium` 可在原灾害布局复核基础动作。原始 `large` 支持键盘和基础演示，自动基础评分仅适用于 `motion`、`small` 和 `medium`。 [动作时间表](../common/m0_sequence.csv) · [基础运动评分](../common/acceptance.py)

### 导航与雷达断链保护

```bash
python3 scripts/run.py --map showcase --mode autonomous \
  --live --realtime --hold --timeout 900
```

| 可选 `--map` | 观察与通过标准 |
| --- | --- |
| `showcase` | 精简演示地图。观察激光建图、A* 路径、避障和到达终点。 |
| `m1-flat` | 平地障碍路线。 |
| `m1` | 低矮地形路线，报告另需实际地形接触。 |
| `m1-shifted` | 场景布置扰动，检验重新规划，仍使用原评分条件。 |

导航评分要求进入距终点 0.24 m 内保持至少 4 s，末 2 s 漂移 ≤0.12 m，无高位接触，满足车身姿态与高度限制。加入 `--lidar-fault-at 8` 可观察第 8 仿真秒丢失扫描后的保护停车，建议用 `m1`。导航可能因无法到达而判失败，停车保护看专项报告。

```bash
python3 scripts/validate_sensor_stop.py
```

专项要求 8.2 s 后指令全零，9 s 后漂移 <0.10 m，高位接触为零，查看 `sensor-stop-report.json` 的 `passed`。


## 单机与多机搜救

### 单台 SDUog

```bash
python3 scripts/run.py --map rescue --mode rescue \
  --live --realtime --hold --camera primary --timeout 1800
```

机器人根据前沿逐步搜索，使用相机识别红柱，然后接近、停稳并持续观察以确认目标。基准图应有效确认 3/3 个目标，在线可达区域的相机搜索覆盖率达到 90%，无误报、重复确认、高位接触、异常姿态或持续停滞，正常结束。确认时评分器还核对目标估计误差、真实距离与停稳漂移。

| 可选 `--map` | 用途 |
| --- | --- |
| `rescue` | 默认单机搜救。 |
| `rescue-shifted` | 更换部分目标和障碍布置，检验探索、发现和路径重规划。 |
| `rescue-empty` | 无目标。覆盖、停稳和安全条件照常判定，报告应为零确认。 |
| `rescue-passage` | 有低顶的双房间专项，需提供低姿 ONNX，见[强化学习步态与地形测试](#强化学习步态与地形测试)。 |

已有自定义单机测试世界时，可追加 `--world worlds/文件名.wbt`。文件须位于 `worlds/` 的第一层，并自行包含相应设备与评分观察器。该参数用于 `--mode rescue`，不能与 `rescue-passage` 或 `--full-search` 同用。 [前沿探索与视觉目标确认](../README.md#4-前沿探索与视觉目标确认)

### 双四足独立和协同

| 图形运行命令 | 观察与通过标准 |
| --- | --- |
| `python3 scripts/run.py --map team --mode team --live --realtime --hold --camera all --timeout 600` | 40 仿真秒链路检查。两机各移动至少 0.50 m，双向投递率 ≥95%，最小中心距 ≥0.90 m，无高位接触，并有雷达、规划和无线电记录。 |
| `python3 scripts/run.py --map team --mode team --full-search --seed 44 --swap-starts --live --realtime --hold --timeout 1400` | 双四足独立完成搜索。与下一条共用地图、种子、起点及完整任务评分。报告可能因重复确认、覆盖或超时失败，可对照轨迹与重复搜索面积。 |
| `python3 scripts/run.py --map team --mode coop --full-search --seed 44 --swap-starts --live --realtime --hold --timeout 1400` | 双四足协同完整搜索。观察栅格与覆盖共享、前沿认领和目标去重。应有 3/3 个唯一确认，并满足完整多机任务的覆盖、间距和停稳条件。 |
| `python3 scripts/run.py --map rescue --mode rescue --full-search --seed 44 --swap-starts --live --realtime --hold --timeout 1400` | 同组单机对照，保留对应的 A 起点，以同一评分检查确认、覆盖及结束状态。 |

独立模式下，两机各自维护搜索地图、覆盖、目标追踪和任务选择，仍通过无线电维护安全通行所需的队友信息。浏览器团队总览汇总各机发布的网格，所以可能显示某一台还没观测的区域。协同模式则由控制器融合在线栅格、覆盖和线索，交换任务认领并处理转交。单机视角仍随本机观测和无线电报文更新。两种模式的浏览器使用相同的团队编号规则，但重复确认由独立评分逐条统计。

`--seed` 默认 42，设置其他种子时使用 `--full-search`、`--fleet` 或 `rescue-passage`；配对实验交换起点用 `--swap-starts`。需要用原始双四足协同场景时，可以移除 `--full-search` 和起点参数，使用 `--map team --mode coop`。配对完整搜索的评分时限为 360 仿真秒。 [协同对照实验](RESULTS.md#多机器人协同对照)

### 异构队伍和轮式单机

```bash
python3 scripts/run.py --map team --mode coop --fleet flat \
  --live --realtime --hold --camera all --timeout 1400
```

下面选一项替换 `--fleet flat`。除通行专项外，都使用完整任务评分；多机场景还检查地图、覆盖共享和实际协作证据。

| `--fleet` | 观察要点 |
| --- | --- |
| `wheel` | 单台 ROSbot，独立建图、导航和识别两处红柱。 |
| `flat` | 两台 SDUog 配合 ROSbot 平地搜救，3/3。浏览器可切换三台机器人的路径和任务。 |
| `small`、`dual` | 在 Small 障碍布局分别运行异构三机和双四足，检查复杂布局下的搜索及共享。 |
| `terrain` | 地形台面和普通平地的异构搜救，观察各底盘的可达性和目标分工。 |
| `ridge`、`ridge-ramp` | 直角或带缓坡入口的凸脊搜救，观察四足通过凸脊和异构分工。 |
| `active-step`、`step-probe` | 主动跨阶搜救或台阶能力差异探测，见[地形测试](#强化学习步态与地形测试)。 |
| `handoff`、会车及恢复用例 | 见[下一节](#会车断链与任务恢复)。 |

## 会车、断链与任务恢复

### 动态避让和通信异常

```bash
python3 scripts/run.py --map team --mode coop --encounter wide \
  --live --realtime --hold --timeout 850
```

| 场景选择 | 通过标准 |
| --- | --- |
| `--encounter wide` | 双四足宽廊，观察接近、让行、通过和解除冲突，双方到终点 0.28 m 内并保持 ≥3 s。 |
| `--encounter narrow` | 双四足窄廊，一方后退让出空间，随后两机均恢复并到达停稳。是否通过还取决于场景时限。 |
| `--encounter outage` | 11–17 仿真秒内屏蔽无线电。两机保护停车，评分窗口的漂移 ≤0.08 m，链路恢复后通行并停稳。 |
| `--fleet wide`、`--fleet wide-dual` | 分别观察异构和双四足在足够空间内同时减速通过，双方流动通行重叠须 ≥1 s。 |
| `--fleet narrow` | 新通行机制的窄廊入口，须记录让行、冲突解除和终点停稳。 |

这些用例共用最小中心距 0.90 m 和零高位接触要求。每次仅选择 `--encounter` 或 `--fleet` 中的一项。 [避让与断链评分](../controllers/mission_supervisor/mission_supervisor.py)

### 任务转交、倾倒与起身净空

| 命令 | 预期及判据 |
| --- | --- |
| `python3 scripts/run.py --map team --mode coop --full-search --handoff-test --live --realtime --hold --timeout 1400` | 模拟 A 停车。B 接收未完成任务并实际确认对应目标；按完整任务评分和接替证据判定。 |
| `python3 scripts/run.py --map team --mode coop --fleet handoff --live --realtime --hold --timeout 1400` | 异构版任务转交，观察队友根据可达性接替目标。 |
| `python3 scripts/run.py --map team --mode coop --fleet recovery-open --live --realtime --hold --timeout 1400` | 开阔处物理扰动。应检测倾倒、起身、站稳、恢复普通步态并重规划续接搜救。 |
| `python3 scripts/run.py --map team --mode coop --fleet recovery-blocked --live --realtime --hold --timeout 1400` | 受限处物理扰动。净空不足时应拒绝起身并停车，由队友接替。 |
| `python3 scripts/run.py --map team --mode coop --fleet recovery-side-single --live --realtime --hold --timeout 1400` | 实验性单侧受限台架。先核对物理扰动是否产生合格侧躺，再检查选择的恢复方向及实际起身。 |
| `python3 scripts/run.py --map team --mode coop --fleet recovery-side-double --live --realtime --hold --timeout 1400` | 实验性双侧受限台架。合格侧躺后核对拒绝、停车和接替。 |

贴墙专项查看 `report.json` 的 `recovery.side_decision.directional_result`。如果是 `not_exercised`，说明物理扰动没有产生合格初态。评分要求撤力后连续稳定侧躺至少 0.22 s。用恢复阶段和事件区分未触发、拒绝及起身失败，机器人目录的 `pose.csv` 可辅助核对。 [定向起身评分](../controllers/mission_supervisor/recovery_trial.py)

## 姿态动作、起身与急停

### 键盘操作

```bash
python3 scripts/evaluate_skills.py --interactive
```

点击 Webots 三维窗口，使用主键盘数字键。技能 Display 可从 `Overlays → SDUog Overlays → Display Devices` 打开。

| 按键 | 预期动作 |
| --- | --- |
| `1`、`2` | 趴下、恢复四足站姿。 |
| `3`、`4` | 降低、升高机身；四足保持支撑。 |
| `5` | 移重并抬左前腿，随后受控落脚。 |
| `6` | 在四足支撑下抬升前身。 |
| `7` | 倒地后按当前姿态选择起身动作。 |
| 空格、`U`、`G` | 空格锁定急停，`U` 解锁。必要时用 `2` 或 `7` 站稳，再用 `G` 交回普通步态。可按 `W` 验证前行，松键停稳。 |

加 `--experimental` 可在交互台架启用键 `8` 和 `9`，分别观察分段侧滚和后腿直立实验原型。

### 单项物理评分

```bash
python3 scripts/evaluate_skills.py back --show
```

将 `back` 换成下表的一个用例。`--show` 只接受一个用例，打开 Webots 和验收面板并保留末帧；省略后可无窗口评分。常用参数有 `--seed`（默认 42）、`--timeout`（每轮墙钟上限）、`--output`（新目录）和 `--jobs 1/2/3`（多用例并行数）。

| 用例 | 测量与判据 |
| --- | --- |
| `lie` | 稳定趴姿的机身高度低于 0.15 m，随后站起。 |
| `lower`、`raise` | 稳定降低至少 45 mm 或抬高至少 18 mm。 |
| `paw`、`front` | 左前腿离地有支撑保持 ≥0.55 s，或稳定抬升前身达到 0.15 rad 的姿态门槛。 |
| `back`、`side`、`side-right`、`prone` | 从仰躺、左侧躺、右侧躺、俯卧恢复为稳定四足支撑。评分同时检查物理初态。 |
| `stop-gait`、`stop-lie`、`stop-stand`、`stop-lower`、`stop-raise`、`stop-paw`、`stop-front` | 在指定动作执行中锁定急停。锁定期间保持零前进指令与物理停稳，解锁后站立并交回普通步态。 |
| `stop-back`、`stop-side`、`stop-side-right`、`stop-prone` | 起身途中急停；解锁后还须完成起身。侧躺急停恢复仍有未通过用例。 |
| `roll`、`stop-roll` | 固定种子 42 可观察分段非腾空侧滚。完整侧滚须旋转 ≥5.75 rad，离地段至多 0.06 s，之后站稳。急停用例另核对锁定、重新起身和步态交接。 |
| `rear`、`stop-rear` | 传统后腿直立原型及急停，属于实验性用例。 |
| `rear-balance`、`stop-rear-balance` | 学习式后腿平衡及急停，必须加 `--rear-policy` 指定模型。双足保持、回落和双腿行走仍没有完整验收。 |

普通动作评分还要求控制权交回后前行至少 0.30 m 并稳定站住。学习式后腿平衡用例另核查两后足支撑、前足离地、异常接触、技能退出与步态恢复。

```bash
python3 scripts/evaluate_skills.py rear-balance \
  --rear-policy training/artifacts/rear-balance-m3r3-guided.onnx --show
```

`--rear-policy` 也可与 `--interactive --experimental` 同用，通过键 `9` 观察所选策略。 [技能验收实现](../controllers/skill_supervisor/skill_supervisor.py) · [后腿平衡实测](RESULTS.md#强化学习与高级动作)


## 强化学习步态与地形测试

### 平地低姿步态

```bash
python3 scripts/validate_low_gait.py policy \
  --policy training/artifacts/low-gait-m3r11.onnx \
  --speed .13 --seed 43 --show --output results/low-gait-policy
```

| 用例 | 操作与判据 |
| --- | --- |
| `policy` | 用发布的 ONNX 验证低姿步态。持续低姿前进至少 0.48 m，确认交替的对角足支撑，检查高度、侧漂、航向、机身和膝部接触、力矩限幅，最后恢复普通步态并停稳。 |
| `emergency` | 用相同的 `--policy` 验证低姿行走中的急停，须中止技能、锁定急停，瞬态后的位移 <0.12 m。省略 `--policy` 可测试参考步态。 |
| `course`、`reference` | 普通课程步态和无学习残差的低姿参考对照。移除 `--policy`。参考步态可能达不到低姿评分门槛。 |

每轮需用新的 `--output` 目录。速度可在 0.10–0.19 m/s 之间选择，默认 0.16 m/s。保留 `--show` 看动作，省略则自动运行。结果见 `report.json`。训练和导出见 [训练复现说明](TRAINING.md)。

### 低矮通道

```bash
python3 scripts/evaluate_terrain.py skill-tunnel \
  --low-passage training/artifacts/low-gait-m3r11.onnx --show --timeout 700
```

- `skill-tunnel` 为 274 mm 直线低顶。观察停稳降姿、连续迈步、全身离开后站起。现场核对四足完成通行，报告应显示 `robots.sduog-a.traversed` 为真，顶板接触为零。
- 换成 `skill-tunnel-low` 复核 215 mm 拒绝用例。四足应在顶板前停住，不通行且无顶板接触，结合技能状态确认触发了净空保护。
- 双房间搜救会另外检查机身与顶板重叠、钻出后站起及对侧确认。应由本机雷达触发降姿和通行，并满足单机任务的全部确认与安全条件。

```bash
python3 scripts/run.py --map rescue-passage --mode rescue \
  --low-passage training/artifacts/low-gait-m3r11.onnx \
  --live --realtime --hold --camera primary --timeout 750
```

### 主动跨阶、楼梯与碎石

```bash
python3 scripts/evaluate_terrain.py skill-step-25 \
  --step-policy training/artifacts/active-step-m3r2.onnx --show --timeout 450
```

| 用例 | 观察及判据 |
| --- | --- |
| `skill-step-25`、`skill-step-35`、`skill-step-45` | 25、35、45 mm 单级直角台阶。观察停稳、抬足跨阶、两后足在台面实际承重、普通步态恢复。 |
| `skill-stairs-25` | 连续四级 25 mm 台阶。要求通过全部台阶，后足在最高一级承重后安全交回步态。 |
| `skill-rubble` | 默认种子 42 的固定碎石。两只后足须越出最后一排石块并重新接触平地，控制器完成技能交接。 |

对踩踏式技能，查看 `learned_step_completed`、后足证据、技能期间的非足端接触和 `traversed`。两台底盘分走各自车道。专项命令接受 `--show`（一项用例和一个种子）、`--seed`（默认为 42）、`--output`（新目录）、`--jobs 1/2/3` 和 `--timeout`。无窗口时可省略 `--show`。提供 `--step-policy` 时须显式指定以上跨阶、楼梯或碎石用例；`--low-passage` 只用于两种低顶台架。

实际搜救中可运行下列场景。四足应自主识别 25 mm 台阶并完成双后足承重与步态交接，确认台面目标，ROSbot 确认平层目标。

```bash
python3 scripts/run.py --map team --mode coop --fleet active-step \
  --step-policy training/artifacts/active-step-m3r2.onnx \
  --live --realtime --hold --timeout 850
```

以下命令对照普通步态的 SDUog 和 ROSbot 对 30 mm 台面的通行能力。评分根据两者相对台阶的最远行进距离及安全条件判定。

```bash
python3 scripts/run.py --map team --mode coop --fleet step-probe \
  --live --realtime --hold --timeout 850
```

### 普通步态与底盘对照

```bash
python3 scripts/evaluate_terrain.py ramp-10 --mobility --show
```

可用下表替换 `ramp-10`。 `--mobility` 启用基于实测进展的四足运动辅助，复核原步态时移除此参数。

| 用例 | 测量重点 |
| --- | --- |
| `flat`、`creep-05`、`creep-08`、`turn` | 平地前进、0.05 或 0.08 m/s 低速运动、原地转向。检查终点、停稳、侧漂、航向和无进展持续时间。 |
| `step-15`、`step-25`、`step-35`、`stairs-15`、`stairs-25` | 未加载主动跨阶策略时的台阶与楼梯表现。 |
| `ramp-10`、`ramp-20`、`rubble` | 10° 或 20° 坡面、碎石。分别核对两台底盘的行程、姿态、接触和停稳。 |
| `ridge`、`ridge-ramp` | 有无缓坡入口时的凸脊通行，检查通过、侧向接触和姿态。 |

`evaluate_terrain.py` 退出码为 0 表示生成了对照报告，判据在各用例目录的 `report.json` 中。普通通行要求到达、末段停稳且没有超限姿态、底盘、侧壁或顶板异常接触，超限与否见 `unsafe`。直角台阶、楼梯和低顶的结果取决于测试方向、几何、支撑与起点。更复杂的低通道、散动碎石和更高台阶适合作为探索性测试。 [底盘与地形实测](RESULTS.md#复杂地形通行)


## AI 指挥与模型配置

### 先用离线 Mock

```bash
python3 scripts/demo.py --earthquake --ai mock
```

省略 `--earthquake` 可在研究站使用同样的功能。想在较小的场景练习指派，可运行下面的平地三机入口。

```bash
python3 scripts/run.py --map team --mode coop --fleet flat \
  --ai mock --adaptive-skills --realtime --hold --timeout 1400
```

Mock 不需要联网或 API Key。它根据在线地图和状态处理常用中文指令、机器人 ID、区域名以及数字坐标，也能查询近期事件。两种模式共用任务校验、人工确认和控制器回执。 `--ai off` 可在 `demo.py` 中关闭指挥界面，`run.py` 省略 `--ai` 即为无 AI 模式。

1. 打开终端提示的浏览器地址，等待机器人开始发布地图。确认 AI 区显示「离线 Mock」或已选模型名。试问「目前有哪些机器人，各自在做什么？」或「为什么 sduog-a 刚才停下了？」。
2. 展开「添加地图标注」，输入名称「入口」，点「选点」，在一块已看到的空地上点击并保存。也可用北区、南区、东区、西区、中央等在线方向区域，北为地图正 Y 方向。
3. 输入「派合适的机器人前往入口」或「让 sduog-b 搜索入口」。前者从候选机器人中按可达性和代价选择，后者指派指定机器人。也可输入「让 rosbot-c 优先搜索北区」。在任务卡核对目标和所选机器人，再点击「确认执行」。点「丢弃」可撤回待确认提案。
4. 执行中的任务可从任务卡点击「取消指派」。可再提交「让 sduog-a 恢复自主搜救」并确认。核对是否收到控制器回执。取消和恢复后的路径与速度由本机重新计算。
5. 可尝试「让 sduog-a 抬腿」。`paw` 是目前可经 AI 指派的运动技能。使用上面的平地命令时需保留 `--adaptive-skills`；两张研究站随地形技能启用相应控制模块。任务仍须满足停稳、支撑、净空及队友安全条件。ROSbot 抬腿、不可达位置及不安全的技能请求应被拒绝。
6. 在「任务与回执」核对提案、控制器接受、执行结果和失败原因。状态查询、策略建议及未确认的提案不会派发动作。「重置聊天」清空模型上下文，已有任务卡继续独立更新。

### 连接真实模型

仅需准备支持 **Chat Completions function tools** 的服务地址、模型 ID 和 API Key。建议从 `demo.py` 开始，它支持本地配置文件和终端隐藏输入。

```bash
python3 scripts/demo.py --earthquake --ai api --check-api-config
python3 scripts/demo.py --earthquake --ai api
```

第一条只检查本机配置和密钥格式，通过会提示「模型配置通过本地检查」。第二条启动 Webots 和浏览器，在浏览器发送第一条消息才验证账户鉴权及服务可用性。两条命令可独立执行，交互输入的密钥只用于该次启动。未提供自定义服务或模型时，`demo.py` 的默认配置是官方 DeepSeek 的 `https://api.deepseek.com`、`deepseek-flash` 和非思考模式。

自选服务时，先复制示例。若已经有本地配置，可直接编辑现有文件。

```bash
cp config/demo-ai.example.json config/demo-ai.local.json
```

以下是通用服务配置示例。把地址和模型 ID 换成服务商提供的实际值。

```json
{
  "base_url": "https://api.example.com/v1",
  "model": "your-tool-capable-model",
  "provider": "generic",
  "timeout": 28,
  "api_key_env": "QUADRUPED_AI_API_KEY"
}
```

| 字段 | 填写方法 |
| --- | --- |
| `base_url` | 填 API 基础地址，通常以 `/v1` 或服务商指定前缀结尾，程序会追加 `/chat/completions`。 |
| `model` | 服务商给出的准确模型 ID，应支持工具调用。 |
| `provider` | `auto` 根据地址识别官方 DeepSeek，其他地址按通用服务处理。`generic` 使用通用协议，`deepseek` 用于确实支持 DeepSeek 专用参数的接口。 |
| `timeout` | 单次模型请求等待时间，1–60 秒，默认 28 秒；和 Webots 的 `--timeout` 分别设置。 |
| `api_key_env` | 存放密钥的环境变量**名称**。缺少密钥时，交互终端会提示隐藏输入。官方 DeepSeek 地址也接受 `DEEPSEEK_API_KEY`。 |
| `extra_body`、`reasoning_passthrough` | 可选供应商参数。前者是 JSON 对象，不能覆盖模型、消息、工具和流式设置；后者是布尔值，用于需要在多轮工具调用中回传 `reasoning_content` 的接口。DeepSeek 配置默认保留该字段、默认关闭思考模式。 |

```bash
python3 scripts/demo.py --earthquake --ai api --config config/demo-ai.local.json
```

`demo.py` 默认会读取已存在的 `config/demo-ai.local.json`。临时切换可用 `--base-url` 和 `--model`，两者优先于相应环境变量；非空的 `QUADRUPED_AI_*` 环境变量优先于配置文件。 `QUADRUPED_AI_API_KEY` 优先于 `api_key_env` 指定的值。配置文件只保存模型和连接选项，`config/*.local.json` 已加入 Git 忽略范围。不要把密钥写进配置文件、命令行参数或日志。

直接用 `run.py --ai api` 时需要先设置所选服务的环境变量。下面用 Bash 隐藏输入。示例地址和模型需替换为实际配置。

```bash
export QUADRUPED_AI_BASE_URL='https://api.example.com/v1'
export QUADRUPED_AI_MODEL='your-tool-capable-model'
export QUADRUPED_AI_PROVIDER=generic
read -rsp 'API key: ' QUADRUPED_AI_API_KEY
printf '\n'
export QUADRUPED_AI_API_KEY

python3 scripts/run.py --map team --mode coop --fleet flat \
  --ai api --adaptive-skills --realtime --hold --timeout 1400

unset QUADRUPED_AI_API_KEY
```

API 模式会把聊天和所需的在线工具结果发给配置的模型服务。模型可查询与提出高层任务，人工批准后由确定性控制器执行。出错时，搜救仍由机载控制器运行；重新发送聊天前可先检查任务卡，避免手动提交重复任务。多轮验收可沿用 Mock 的六步操作，另外核对模型名、连续查询、任务工具调用和网络异常反馈。

### 模型故障排查

| 反馈 | 怎么检查 |
| --- | --- |
| 终端提示配置错误 | 检查路径、UTF-8、JSON 行列、字段类型、API 基础地址和模型 ID。也检查旧的 `QUADRUPED_AI_BASE_URL`、`QUADRUPED_AI_MODEL` 或 `QUADRUPED_AI_PROVIDER` 是否覆盖了本地配置。 |
| 鉴权失败（401/403） | 核对密钥对应的账户、服务地址和模型访问权限。 |
| 余额或额度不足（如 402） | 检查供应商账户计费和可用额度。 |
| 请求格式错误（如 400） | 检查服务和模型是否支持 function tools，并去掉不兼容的供应商额外参数。思考历史错误可重置聊天，或切回非思考模式。 |
| 模型或端点不存在（404） | 核对基础地址的前缀及模型 ID。 |
| 限流（429）、超时、网络或服务端故障（5xx） | 按界面提示检查连接、超时预算和供应商状态。临时错误在截止时间内可有限重试。 |

浏览器会区分普通聊天、状态、提案、控制器回执和模型错误。用故障提示的请求编号查看本轮 `ai/model-events.jsonl` 的上游状态、耗时和重试信息。日志不含 API Key。任务流水见 `ai/dispatch.jsonl`，控制器回执在 `ai/<机器人名>/`。指挥服务失联时，控制器会让外部指派过期并交回自主搜救。 [模型接口](../scripts/ai_model.py) · [指派执行与过期处理](../common/mission_command.hpp)

## 自动化回归与结果读取

### 选择测试入口

以下命令适合单项或整组自动化回归。图形体验优先使用前面的单场景命令。

| 命令 | 输出及通过标准 |
| --- | --- |
| `python3 scripts/check_project.py` | 检查世界和模型引用、资源哈希、训练产物接口，以及 Python 测试。也随 `bash scripts/build.sh` 运行。 |
| `python3 scripts/validate_m1.py --headless --cases m1-flat m1 m1-shifted --timeout 900` | 逐项检查导航。可用 `--include-m0` 一并执行基础验收。 |
| `python3 scripts/validate_visualization.py --headless --output results/navigation-view-check` | 验证可视化开关前后的物理结果、轨迹、感知和规划快照，以及雷达失联显示。`verification.json` 给出判定；可用 `--check-existing` 指定已完成的 `summary.json`。 |
| `python3 scripts/validate_rescue.py --headless --maps rescue rescue-shifted rescue-empty --output results/solo-check` | 逐项核对单机发现、确认、误报、覆盖和安全。 |
| `python3 scripts/validate_robustness.py --headless --case start-yaw --output results/solo-start-check` | 改变起点朝向。另有 `victim-shift` 和 `mixed-east`，可用 `--case` 选取。保留各扰动的评分和失败原因。 |
| `python3 scripts/evaluate_m23.py --jobs 1 --output results/team-comparison` | 运行配对的单机、双四足独立和协同。用 `--repeat` 增加交换起点的场景。对照记录保留失败，不以确认数替代完整任务结果。 |
| `python3 scripts/evaluate_m52.py --group coordination --seed 44 --swap-starts --jobs 1 --output results/coordination-comparison` | 对照覆盖、时间、行程、重复搜索、碰撞和通过率。`--group disaster` 用于综合场消融；`--variant` 可选单项，具体名称和图表命令见 [实验复现](RESULTS.md#复现)。 |
| `python3 scripts/validate_ai.py --backend mock --results results/ai-check` | 自动测试在线查询、任务提案、确认、取消、控制器回执和实际运动。`acceptance.json` 的 `passed` 须为真，对照 `checks.json` 与物理报告。 |

`validate_ai.py` 可选择一个变体。 `--skill-only` 检查抬腿和步态交回，`--skill-clearance` 检查不安全位置的技能拒绝，`--disaster` 检查综合场的指挥服务和技能控制权。每轮用一个新结果目录。 `--backend api` 经环境变量接入兼容服务，单独记录真实供应商和本地模拟接口的结果。

`run.py` 可在综合场中用 `--ablation distance-bids/step-reference/low-reference/no-local-search/stop-on-fall` 选一个消融变量。运行时关掉 AI，`stop-on-fall` 只用于 `disaster-recovery`。消融可能符合实验预期而未通过搜救评分。 [实验口径和结果](RESULTS.md)

### 查看评分、日志和浏览器快照

- 完整搜救、基础运动、导航和技能评分主要看 `report.json` 的 `passed`、`errors` 与运行退出码。预期拒绝的低顶台架和雷达故障用例按各自的专项判据。
- `run.json` 记录启动参数和状态，`webots.log` 用于诊断启动、通信和设备问题。单机数据在本轮根目录，团队运行的地图、控制器、位姿与技能日志分机器人保存。
- 浏览器团队确认数适合跟踪进度。正式有效确认、覆盖、重复确认、物理接触及停稳以观察器报告为准。
- 已记录实时帧的运行可以重新打开只读浏览器地图。换用终端打印的实际结果目录。

```bash
python3 scripts/live_navigation.py results/本轮目录 --open
```

回放可加 `--port` 指定端口。单机和队伍日志也可分别用 `python3 scripts/check_rescue_results.py 结果目录`、`python3 scripts/check_coop_results.py 结果目录` 核对。

### 浏览器界面回归

可选装 Firefox、geckodriver 和 Python Selenium，在对应 Webots 演示仍运行时从第二个终端执行。路径替换为实际运行目录和已安装的驱动。

| 命令 | 检查内容 |
| --- | --- |
| `python3 scripts/check_showcase_ui.py 本轮研究站目录 --driver geckodriver实际路径 --output results/showcase-ui-check` | 适用于运行中的 Mock 研究站。检查团队切换、冻结、窄屏、聊天、提案丢弃及截图。 |
| `python3 scripts/check_rescue_ui.py 本轮搜救目录 --driver geckodriver实际路径 --live --output results/rescue-ui-check` | 检查导航、目标、相机和正在更新的实时帧。协同用例可加 `--coop`，队伍切换可加 `--team`，静态回放省略 `--live`。 |

未检测到浏览器或模拟速度偏慢时，可先从终端复制面板地址手动打开。浏览器页面关闭后仿真仍由 Webots 管理，结束时关闭 Webots 窗口。
