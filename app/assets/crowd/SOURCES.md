# 商超顾客与街区行人

## 模型、贴图与许可

五个原始模型来自 Service Robotics Lab 的 [HuNav Gazebo wrapper 固定版本](https://github.com/robotics-upo/hunav_gazebo_wrapper/tree/566cf2455dd1fc79f1eec41e7ace996d2dd8c0ea/media/models)。保留 [MIT 许可](HUNAV_LICENSE)。沿用项目已有的 casual_man，新增 elegant_woman、elegant_man、regular_man、worker_man。纹理等比例压缩，保留透明通道。resident 与 visitor 共享女装网格，resident 使用暖色衣料。没有引入商业游戏人物、贴图、动作或代码。

## 如何使用

按项目 README 生成新实例后，在实例根目录执行 `./course start`。行人由 Gazebo 原生 actor 渲染，每个场景分别加载一楼 5 人、二楼 5 人、街区 6 人。楼层复用六个渲染槽。网页现有的行人开关继续生效。无需额外下载模型。原始压缩包中的旧行人仍用于历史记录和资源校验。

`app/config/pedestrians.json` 保留旧路线、出发相位、基础速度和停留时间。正式行人按场景选取实际区域，当前位置由碰撞体驱动。默认每次生成随机种子。需要可重复的选点时，在启动前设置 `export G1_CROWD_SEED=31415`，相同输入下每个角色有独立序列。机器人位置、其他行人和加载时序仍可影响实际路线。自定义测试轨迹使用 WalkingRoute，保持显式速度与路线。

`GET /api/district/state` 的 `npcs` 条目保留位置、速度、仿真时间和行为。新增 `destination` 表示当前区域 ID，尚未选定或车辆等情况可以为空。室内巡航速度为每仿真秒 0.70 到 0.95 米，街区为 1.00 到 1.25 米，接近目标和障碍物时另行减速。这些参数仅作用于行人。绕行复用地图通行栅格及 A*，人行横道两侧先观察来车。行人碰撞与激光雷达仍使用半径 0.30 米的圆柱体。

## 动作与重建

`app/scripts/bake_pedestrians.py` 根据各自的 31 个关节、腿长与鞋底计算膝关节逆运动学、脚跟落地、前掌蹬离、反向摆臂和躯干运动，并生成起停过渡、转身及驻足环顾。运行时由 `app/drivers/pedestrian_skin.py` 按真实位移采样。Gazebo 保留绑定姿态的根骨偏移，由 `app/codex_g1/crowd_appearance.py` 对每个人物单独补偿。压缩 DAE 首次使用时展开到当前实例的 `app/runtime/cache/crowd`。

仅在修改模型或步态时，用 NumPy、Pillow 和上述版本的 media/models 重建。源目录须包含五个 DAE 和引用的原始纹理。检查新增的纹理文件并同步更新源码快照。以下第一条命令在源码根目录执行，其余检查在重新生成的 Linux 实例目录执行。

```bash
python -B app/scripts/bake_pedestrians.py /path/to/hunav_gazebo_wrapper/media/models
```

```bash
source app/scripts/use_b.sh
python -B -m unittest discover -s app/tests -p 'test_crowd_animation.py'
python -B -m unittest discover -s app/tests -p 'test_pedestrian*.py'
python -B app/scripts/verify_crowd_camera.py evidence/crowd/straight
python -B app/scripts/verify_crowd_camera.py evidence/crowd/turn --circuit
```

后两项使用独立 Gazebo 分区和受控路段检查相机、激光与隐藏状态。网页展示当前服务器上正在运行的世界，离线回放保留交付版原始画面。
