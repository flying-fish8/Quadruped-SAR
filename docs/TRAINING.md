# 强化学习训练指南

本指南面向 Linux x86-64 CPU 环境，已在 Ubuntu 24.04、Python 3.12 和 Webots R2025a 上验证。训练在 MuJoCo 中运行，使用 Stable-Baselines3 的 PPO 学习关节目标残差。Webots 通过 ONNX Runtime 加载策略，在独立台架和搜救场景中验证物理效果。日常演示直接使用仓库内的 ONNX。

## 环境与流程检查

在仓库根目录创建虚拟环境。已安装训练环境时可直接运行下一组命令。

```bash
sudo apt install python3-venv
python3 -m venv .venv
.venv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu torch==2.8.0
.venv/bin/python -m pip install -r training/requirements.txt
```

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
.venv/bin/python -m training.run check --output results/training-model-check
.venv/bin/python -m training.run train --steps 1024 --output results/training-smoke
```

`check` 核对 12 个关节的顺序、转轴、力矩范围、足端运动学及站立接触，并在 MuJoCo 中运行课程提供的普通行走策略。查看 `check.json` 和 `course.csv`。1,024 步短训用于检查模型、训练记录和 ONNX 导出流程。使用新的输出目录运行 `check` 和 `train`。

## 训练配置

配置文件中，`seed` 指定训练种子，`envs` 指定并行环境数，`rollout_steps` 是每个环境每轮采样的步数，`timesteps` 是本次训练预算。仓库配置默认使用 4 个环境、每环境采样 256 步、PPO 小批量为 128。CPU 资源有限时可在本地配置副本中减少 `envs`。用 `--steps` 可临时覆盖训练步数。

| 任务 | 配置 | 默认步数 | 起点与导出配置 |
| --- | --- | ---: | --- |
| 平地低姿 | [config.json](../training/config.json) | 32,768 | 从头训练，`flat` |
| 低矮通道 | [passage.json](../training/passage.json) | 65,536 | 从 `low-gait-m3r1-ppo.zip` 续训，`passage` |
| 主动跨阶 | [step.json](../training/step.json) | 65,536 | 从 `low-gait-m3r11-ppo.zip` 续训，`step` |
| 后腿平衡混合课程 | [rear.json](../training/rear.json) | 98,304 | 从头训练，`rear` |
| 后足保持专项 | [rear-hold.json](../training/rear-hold.json) | 65,536 | 从头训练，`rear` |
| 质心引导后腿平衡 | [rear-guided.json](../training/rear-guided.json) | 49,152 | 从头训练，`rear-guided` |

平地和钻行任务训练速度跟踪、航向、机身高度和交替支撑。跨阶任务使用带抬足的参考轨迹，按配置混合单级台阶、楼梯和碎石。后腿课程用足端负载、姿态和支撑评估进入、保持及回落。各任务以配置中的随机化范围为准，重点检查打滑、非足端接触、关节限位和力矩。后腿平衡仍是实验性功能，验收结果见 [实验报告](RESULTS.md#强化学习与高级动作)。

以下两个续训命令各自使用仓库内的原检查点。若要把自己训练的低姿策略作为跨阶的起点，替换第二条命令的 `--resume` 路径。PPO ZIP 只从可信来源加载。

```bash
.venv/bin/python -m training.run train --config training/passage.json \
  --resume training/artifacts/low-gait-m3r1-ppo.zip --output results/train-passage

.venv/bin/python -m training.run train --config training/step.json \
  --resume training/artifacts/low-gait-m3r11-ppo.zip --output results/train-step
```

每次训练保存实际配置、生成的 `sduog.xml`、`progress.csv`、`ppo-final.zip` 和 ONNX。运行记录 `run.json` 包含累计步数及训练加导出耗时。输出还包括固定条件、随机化条件和参考步态的 MuJoCo 评估。随机种子、并行采样和接触求解都会影响训练结果，比较不同策略时应保持测试条件一致。

## 模型与策略接口

MuJoCo 模型由 [Sduog.proto](../protos/Sduog.proto) 的关节锚点、质量、惯量和碰撞原语生成。两端的关节顺序都为 FL、FR、RL、RR，每条腿依次为 hip、thigh、calf，轴方向分别是局部 +X、−Y、−Y。物理步长为 2 ms，策略以 50 Hz 更新关节目标，扭矩 PD 以 500 Hz 执行。MuJoCo 依据地面法向接触力估计支撑，Webots 使用足端力传感器和运动学信息。评估时应考虑两者在摩擦和接触求解上的差异。 [模型生成](../training/model.py)

| 策略 | 张量与输出 |
| --- | --- |
| 课程普通步态 | 两个 float32 输入分别是当前 45 维观测与 20 帧历史（展平为 900 维）。输出为 12 个动作，每腿在 `[0, -0.8, 1.6]` 的基准上加 `0.25 × 动作`。 |
| 专项残差 | float32 输入 `low_observation`，形状 `[1, 55]`。输出 `low_residual`，形状 `[1, 12]`，范围 `[-1, 1]`。低姿和跨阶按 0.16 rad 缩放，再加到参考关节目标上。 |

专项观测包含角速度、投影重力、运动意图、机身高度与速度、关节位置和速度、上次残差，以及足端支撑和技能相位。跨阶用估计的台阶高度和支撑面调整部分输入，后腿版本用技能阶段、足端负载或质心估计。因此，维数相同的策略也需要匹配各自的观测定义。 [普通步态推理](../common/rl_policy.hpp) · [技能推理接口](../common/low_gait_policy.hpp) · [后腿接口](../common/rear_balance.hpp)

导出的元数据记录 `sar.contract`、`sar.policy_hz`、`sar.joint_order` 和 `sar.skill`。部署入口检查契约版本、频率、关节顺序和张量接口。普通步态和后腿平衡的控制力矩上限为 24 N·m，学习式低姿和跨阶为 20 N·m。专项动作结束后，控制器重新初始化普通步态历史再交回控制权。

| 导出配置 | ONNX 契约 | 对应验证入口 |
| --- | --- | --- |
| `flat` | `sduog.low_gait.v1` | 平地低姿台架 |
| `passage` | `sduog.low_gait.v2` | 平地低姿、低顶台架和自主钻行 |
| `step` | `sduog.active_step.v1` | 台阶、楼梯、碎石和跨阶搜救 |
| `rear` / `rear-guided` | `sduog.rear_balance.v1` / `sduog.rear_balance.v2` | 实验性后腿平衡台架 |

## 导出与物理验证

训练结束后会自动导出 ONNX。已有检查点时，可按实际任务选择 `--profile` 单独导出。导出脚本比较 PyTorch 和 ONNX Runtime 的输出，将最大误差与 ONNX、检查点、源 PROTO 的 SHA-256 写入同名 JSON。

```bash
.venv/bin/python -m training.run export --profile passage \
  --checkpoint results/train-passage/ppo-final.zip \
  --output results/train-passage/passage-reexport.onnx

.venv/bin/python -m training.run export --profile step \
  --checkpoint results/train-step/ppo-final.zip \
  --output results/train-step/step-reexport.onnx
```

用同一策略在随机化场景中检查位移、姿态和支撑。跨阶评估可用 `--terrain step/stairs/rubble/mixed` 选择地形，单级台阶可用 `--rise` 指定米制高度。

```bash
.venv/bin/python -m training.run evaluate --policy training/artifacts/active-step-m3r2.onnx \
  --terrain mixed --randomize --seed 101 102 103 --output results/eval-step
```

Webots 需要 X 会话。无桌面时可在对应命令前加 `xvfb-run -a`。先用下面的已发布权重核对台架，再将策略路径换为自己导出的同契约 ONNX。低顶台架要求 `passage`，平地低姿台架接受 `flat` 或 `passage`。

```bash
bash scripts/build.sh

python3 scripts/validate_low_gait.py policy --speed .13 --seed 43 \
  --policy training/artifacts/low-gait-m3r11.onnx --output results/training-webots-low

python3 scripts/evaluate_terrain.py skill-tunnel --jobs 1 --timeout 700 \
  --low-passage training/artifacts/low-gait-m3r11.onnx --output results/training-webots-tunnel

python3 scripts/evaluate_terrain.py skill-step-25 --jobs 1 --timeout 450 \
  --step-policy training/artifacts/active-step-m3r2.onnx --output results/training-webots-step
```

平地评分看 `report.json` 的 `passed`，地形台架逐机查看 `traversed`、异常接触、后足证据及步态交接。训练奖励和导出一致性用于筛选策略，实际应用以 Webots 评分为准。综合场景、特定净空及实验性后腿策略的入口见 [功能操作手册](USAGE.md#强化学习步态与地形测试)。
