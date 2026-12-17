# 仿真资源来源及修改

[资源清单](manifest.json)记录解包路径与 SHA-256。以下许可随源码和资源一并保留。

- [Unitree RL Lab 固定版本](https://github.com/unitreerobotics/unitree_rl_lab/blob/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/LICENCE)采用 [Apache 2.0](UNITREE_RL_LICENCE)。原版 policy.onnx 和 deploy.yaml 的 Git 对象分别为 `c50bb5f6b11d7f464ff6799a78987a12ce68fb97` 和 `54ebf64ef59121d7507a75c7dc4dce97313285cd`。项目使用本地仿真适配层。
- [unitree_ros G1](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description) 的机器人网格和基于模型生成的导航描述使用 [BSD 三条款许可](UNITREE_ROS_LICENSE)。项目对 URDF、SDF 的资源路径进行了模板化。步行 XML 的[来源](../app/locomotion/vendor/SOURCES.json)和 [unitree_mujoco 许可](../app/locomotion/vendor/unitree_mujoco_LICENSE)随包保留。
- [OpenCV Zoo NanoDet](../app/assets/nanodet/SOURCES.md)采用 [Apache 2.0](../app/assets/nanodet/LICENSE)。
- 现行[商超与街区行人](../app/assets/crowd/SOURCES.md)使用 HuNav 的五个网格及其纹理。重建了步态和停步、转身动画，并制作一套服装变体。保留 [MIT 许可](HUNAV_LICENSE)。
- [Mingfei 行人](../app/assets/pedestrians/SOURCES.md)采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)，改动包含服装配色、轨道精简和步行动画重定向。街区人物及纹理见 [HuNav MIT 许可](HUNAV_LICENSE)和[动画与交通来源](../app/assets/traffic/SOURCES.md)。
- [Gazebo Model Database 中 Nate Koenig 的 Hatchback](../app/scripts/scene_art_assets/gazebo/THIRD_PARTY.md) 使用 [CC BY 3.0](../app/scripts/scene_art_assets/gazebo/LICENSE)，材质引用改为项目相对路径。
- 控制台沿用项目提供的 CACB 设计和 [Lucide 图标](../app/web/console/lucide.LICENSE.txt)。字体见[商品字体许可](../app/assets/market_v2/OFL.txt)和[场景字体许可](../app/scripts/scene_art_assets/OFL.txt)。
- [货架回归用数据](../app/config/shelf_assortment.json)仅摘取 [unitree_slam 固定版本](https://github.com/HuaHungy/unitree_slam/tree/080dcb3793ab9534a771bd6d4502e44ebea74c85) 的 26 种商品事实字段。历史回放使用本项目仿真记录，已精简运行日志。
