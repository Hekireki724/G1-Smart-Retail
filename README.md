# G1 智慧商超 · 团队开发版

这里保存课程项目的可分享源码、场景和一组脱敏仿真样例。打开只读回放即可改界面和讲解商品识别。仓库不包含团队账号、远程连接配置、历史运行日志、训练数据、推理权重或完整仿真依赖。

## 第一次打开

解压源码 ZIP，或在已收到团队 Git Bundle 时从下载目录执行下面两行。已有 Git 克隆的成员直接进入仓库根目录，先检查是否包含 `tools/team/verify_snapshot.py`。

```bash
git clone -b handoff/clear-20261214 ./G1-Smart-Retail-20261214.bundle G1-Smart-Retail
cd G1-Smart-Retail
```

在仓库根目录使用 Python 3.10 或更高版本。Windows 可将下列命令中的 `python3` 换成 `py -3`。只读页面只用 Python 标准库和自带的前端文件，不需要 npm、网络、SSH、GPU 或 ROS。

```bash
python3 -B tools/team/verify_snapshot.py
python3 -B tools/readonly/replay.py --build G1.html
```

双击生成的 `G1.html`。静态页面嵌入当前工作区的控制台、图片和只读数据，断网也能打开。修改 `app/web/console` 里的样式、布局或交互后重新执行第二行。第一行用于核对初始交付清单，编辑文件之后校验会提示文件已改变。

开发时也可运行 `python3 -B tools/readonly/replay.py --port 8765`，在浏览器打开 [本机只读页面](http://127.0.0.1:8765/)。按 Ctrl+C 退出。修改代码后需停止并重开。端口如已占用，改用其他空闲端口，并相应调整浏览器地址。

| 方式 | 可以做什么 | 已知边界 |
|---|---|---|
| 离线展示 | 团队另行分发的相册 ZIP 解压后双击 index.html。也可单独打开上面生成的 G1.html | 相册为静态证据。仓库回放使用固定帧，不显示实时机器人运动 |
| 本地开发 | 切换清透、银雾、实色以及科研和展示模式。检查选品、地图、头机识别详情、响应式布局和只读状态 | 写入与控制被拦截，不执行购物、导航、对话、复位或停止。不会回落到远程实例 |
| 完整联调 | 有授权的成员配置独立运行目录，接入本机模拟器，验证行走、跨层、双臂取放、配送、识别与停止 | 需补齐外部资源和环境。未在干净克隆目录运行整机仿真 |

[只读样例](tools/readonly/sample)里的外景是收银订单历史帧，头机来自独立的仿真识别样本 DET-01。地图、任务和位置为界面测试输入。这些数据来自不同时间，不应据此判断机器人当前状态或任务是否完成。

## 复核目标识别

[头机原图](tools/readonly/sample/source.jpg)与[同帧识别图](tools/readonly/sample/head.png)的散列记录在 [state.json](tools/readonly/sample/state.json) 的 detector 字段。固定时间为 Gazebo 样例时间 6.14 秒。商品使用 ArUco 标签加相机标定和 PnP 估计三维位置。Q 是几何质量分，人员检测则使用 NanoDet 的 person 类置信度。

本地装有 NumPy 和包含 aruco.ArucoDetector 的 OpenCV 时，运行下列命令可对同一输入重新计算商品框。无需机器人、服务或神经网络权重。验证环境用 Python 3.12、NumPy 2.5.4 和 OpenCV 5.0.0。已有合适环境可直接跳到最后一行。如需新建轻量开发环境，可尝试下列 conda-forge 安装方式。它只覆盖商品检测和几何检查，异平台包可用性及结果需在目标机复核。

```bash
conda create -n g1-review -c conda-forge python=3.12 numpy=2.5.4 py-opencv=5.0.0 pillow=13.0.0 pyyaml=6.0.3
conda activate g1-review
python -B tools/team/detect_sample.py
```

预期识别出两件洗涤剂和一件纸巾。脚本会输出商品编号、像素框、相机坐标与 Q，并核对归档中的商品编号和位置。两像素容差只用于离线复核。若缺少 aruco，请使用带此模块的 OpenCV 构建。

同时复现商品和行人识别需要 [NanoDet 来源与 SHA-256](app/assets/nanodet/SOURCES.md) 中的权重。在已补齐资源的 Linux 联调副本运行 `python -B app/scripts/replay_detection.py 输入图片路径 新输出目录`。仅对原 G1 头机标定对应的画面使用公制定位结果，其他来源图片的距离不能作依据。

## 代码与测试

| 目录 | 用途 |
|---|---|
| app/web/console、app/web/camera-http.js | 真实页面、液态选中条、任务面板、同帧识别反馈与图像解码 |
| app/codex_g1、app/drivers、navigation | 导航、控制、避障、摄像机、任务、定位、库存和仿真驱动 |
| app/runtime/district/scenes | 一楼、二楼和街区的场景模板、静态布局和占据图预览 |
| app/assets/market_v2、app/scripts/market_visuals | 枫林街预制网格、材质图集和构建源码 |
| app/config、app/launch | 媒体、货架、步态和启动参数 |
| app/tests、tools/team、tools/readonly | 完整工程的测试源码、开发快照工具与独立回放 |

在 Linux 或 WSL 中可用标准库单独验证四项库存交接测试。安装 NumPy、Pillow 后再检查场景净空与激光几何。以下命令不启动 Gazebo。

```bash
PYTHONPATH=app python3 -B -m unittest app.tests.test_shopping_inventory
python3 -B app/scripts/check_market.py
```

独立的 `tools/team/verify_snapshot.py` 检查初始源码散列、三处装配配方、52 个可抓取货位以及 DET-01 原图与输出的匹配。其他原工程测试按模块保留，一些依赖 ROS、Gazebo、浏览器、不同楼层地图或历史取货记录，未随快照提供所有运行输入。不要将只读回放的测试结果当成动态订单验收。

建议各成员在自己的克隆中用 `git switch -c feature/my-ui` 创建各自的任务分支，按模块提交并经评审合并。多个 worktree 可以隔离代码编辑，联调还需使用不同的端口、ROS 域、Gazebo 分区与运行目录。多人共用同一张显卡时应协调仿真时段。Bundle 克隆的 origin 指向本地文件，远程仓库就绪后用 `git remote set-url origin <团队私有仓库地址>` 改为团队地址，先 fetch 核对基线再协作。

## 完整联调准备

仅用于课程仿真。原运行环境使用 Linux x86-64、Python 3.12、ROS 2 Jazzy、ros_gz_sim 与 ros_gz_bridge、Gazebo Sim 8.10 / OGRE 2、EGL 图形驱动和 ONNX Runtime。完整联调需要 Linux 的进程、文件锁和图形支持。Windows 可直接查看回放，WSL 中的硬件图形能力需另行实测。

1. 查看 [Linux 核心构建版本](tools/team/conda-linux.txt) 并在具备对应包来源的新环境准备模拟器。这是原环境的关键版本记录，不是跨平台自动安装包。将 `tools/team/instance.example.json` 复制为本地 `instance.json` 后设置路径。相对路径从配置文件所在目录解析。选择无空格的 Linux 绝对路径或简单相对路径。
2. 按 [外部输入清单](tools/team/external-inputs.json) 向课程维护者申请已授权的联调资源。将 overlay 的各文件按原相对目录放在 external_root 下，将商品场景根和 G1 网格根分别设置为 scene_dir 和 mesh_dir。外部文件按 SHA-256 核验，网格与场景纹理逐项检查存在性。占据图数据、库存数据、模型权重、部分角色资产及导航模型不会自动下载。设备性能和模型版本由运行者单独验证。
3. 设置 conda_prefix 为运行环境路径。选择各自独立的四个回环端口、ROS 域及以 g1_team_ 开头的 Gazebo 分区。先生成纯模板副本，单独核查路径与端口。此模式不补充外部依赖，不可用于仿真。需要联调时用下方第三行创建全新目录，缺文件或摘要错误会列出清单并中止。

```bash
cp tools/team/instance.example.json instance.json
python3 -B tools/team/configure_instance.py instance.json --templates-only --output ../g1-preview
python3 -B tools/team/configure_instance.py instance.json --output ../g1-live
```

4. 在已激活的 Linux 运行环境中按下面三个锁定清单安装本地 Python 模块。请使用项目批准的包来源。模块分目录安装，避免把 Python 可执行文件、密钥或账号文件写入版本库。对话功能另需本机有权使用的 Codex CLI，以及可用的 G1_CODEX_BIN 和 G1_CODEX_MODEL 设置，账号凭据由个人独立管理。

```bash
python -m pip install --no-deps --target ../g1-live/app/runtime/locomotion/python -r tools/team/requirements-locomotion.txt
python -m pip install --no-deps --target ../g1-live/app/runtime/media/python -r tools/team/requirements-media.txt
python -m pip install --no-deps --target ../g1-live/navigation/python_lib -r tools/team/requirements-navigation.txt
```

5. 核实实例独占资源并确认联调授权后，进入生成的目录运行 `./course start`，以 `./course status` 检查就绪状态，结束后用 `./course stop` 关闭该实例。界面地址使用回环主机和 instance.json 中的 local_web_port。默认媒体档为 local，主相机 2304×1728，头机 1280×960，负载过高时可尝试 G1_MEDIA_PROFILE=local_smooth。服务只监听本机，不提供外部隧道或远端自动部署。

模板内的 @G1_PROJECT@、@G1_MESH@、@G1_SCENE@、@G1_CONDA@ 占位符由配置脚本在新副本中替换。遇到贴图或模型缺失先核对外部清单、大小写与版本，切勿直接使用未配置的源目录启动。更改源码后重新生成新目录。实例创建工具按初始快照中的路径选择文件，新增文件需同步更新清单。

## 来源和授权范围

本快照供授权项目组成员在私有仓库中协作。未另行授予项目内容的公开再分发权。保留第三方标注与许可，原作者的授权范围不随项目用途扩大。

- 控制台使用课程提供的 CACB 清透设计、动效和 [Lucide 图标](app/web/console/lucide.LICENSE.txt)。字体子集保留 [FenglinSC](app/assets/market_v2/OFL.txt) 与 [MarketLabels](app/scripts/scene_art_assets/OFL.txt) 的 OFL 文件。
- 早期场景装饰来自 [Gazebo Model Database](app/scripts/scene_art_assets/gazebo/THIRD_PARTY.md)，作者、版本、修改说明、[许可](app/scripts/scene_art_assets/gazebo/LICENSE)和[摘要](app/scripts/scene_art_assets/gazebo/sources.json)随附。
- G1 仿真模型由项目脚本从 Unitree 刚体描述生成，保留 [Unitree MuJoCo 许可](app/locomotion/vendor/unitree_mujoco_LICENSE)和[权重、配置及上游来源](app/locomotion/vendor/SOURCES.json)。上游步态策略文件需另获授权。商品货架参数来源版本记录在 [shelf_assortment.json](app/config/shelf_assortment.json)，第三方上游仓库未打包。
- 行人算法的上游来源及 [Apache 2.0](app/assets/nanodet/LICENSE)、[角色](app/assets/pedestrians/SOURCES.md)与[车辆](app/assets/traffic/SOURCES.md)的来源说明随附。对应权重及角色、车辆模型均需独立准备。
