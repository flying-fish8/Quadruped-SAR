# 第三方资源与许可

本项目在山东大学2023级机器人工程专业课程《智能机器人技术实践 I》提供的机器人模型及基础运动策略上开发，并使用了以下第三方资源与开源软件。

## 1. 第三方资源

| 资源                   | 来源与许可                                                                                                      |
| -------------------- | ---------------------------------------------------------------------------------------------------------- |
| SDUog 四足机器人模型及基础步态策略 | 山东大学课程教学资源，公开分发授权以资源提供方许可为准                                                                                |
| 灾害场景及搜救目标            | [IEEE-SMCS 2025 搜救竞赛项目](https://github.com/IEEE-SMCS/2025-ieee-smcs-competition-phase-1)，MIT License       |
| Webots 场景模型、纹理及网格    | [Cyberbotics Webots](https://github.com/cyberbotics/webots)，遵循各资产原有许可                                      |
| ROSbot 轮式机器人模型       | 来自 IEEE 搜救竞赛项目，沿用原有 Webots 资产许可                                                                            |
| ONNX Runtime         | [Microsoft ONNX Runtime 1.20.1](https://github.com/microsoft/onnxruntime/releases/tag/v1.20.1)，MIT License |

## 2. 强化学习相关软件

| 软件                | 许可证          |
| ----------------- | ------------ |
| MuJoCo            | Apache 2.0   |
| Stable-Baselines3 | MIT          |
| PyTorch           | BSD 3-Clause |
| ONNX              | Apache 2.0   |
| ONNX Runtime      | MIT          |

上述训练依赖通过 Python 环境单独安装，具体配置方法见 [强化学习训练指南](TRAINING.md)。

## 3. 许可证与资源清单

- [IEEE MIT License](licenses/IEEE-SMCS-MIT.txt)
- [Apache 2.0 License](licenses/Apache-2.0.txt)
- [ONNX Runtime License](../vendor/onnxruntime-linux-x64-1.20.1/LICENSE)
- [ONNX Runtime 第三方声明](../vendor/onnxruntime-linux-x64-1.20.1/ThirdPartyNotices.txt)
- [IEEE 资源来源清单](ieee-upstream.json)
- [Webots 资源来源清单](webots-assets-lock.json)
- [项目资产清单](asset-manifest.json)

第三方资源遵循其各自的许可证及版权声明。项目自有代码目前尚未声明统一许可证。

感谢上述项目及课程资源提供方。

