# G1 智慧商超 · ROS 2 与 Gazebo

Unitree G1 在两层超市及住宅街区内导航、避让行人、视觉定位、双臂取货和交付。包含科研调试与成果展示两种界面、清透和银雾材质、第一人称识别、二维地图与任务控制。

本版包含应用源码、导航与步行模型、两套 ONNX 权重、地图和路线、库存、机器人网格、商超街景、人物和车辆。仿真资源随仓库提供，无需共享服务器、SSH 隧道、Git LFS 或另行向组员索要模型。运行完整仿真需要在本机安装 Linux 软件环境和图形驱动。请勿连接实体设备。

## 下载与快速体验

点击 **Code → Download ZIP** 并完整解压，或执行下列命令。多人协作推荐各自在克隆中创建分支。

```bash
git clone https://github.com/Hekireki724/G1-Smart-Retail.git
cd G1-Smart-Retail
git switch -c feature/my-change
```

从根目录运行以下命令。需要 Python 3.10 或更新版本及标准库的 lzma 模块，在 Windows 可以用 `py -3` 替换 `python3`。

```bash
python3 -B tools/team/verify_snapshot.py
python3 -B tools/readonly/replay.py --build G1.html
```

第一行核对初始快照、压缩资源、三处场景、52 个货位和识别图像指纹。编辑代码之后第一行会报告变更。双击第二行生成的 G1.html 即可断网体验控制台。修改页面后重新生成。也可用 `python3 -B tools/readonly/replay.py --port 8765` 在本机浏览，Ctrl+C 停止。前端无需 npm。

| 用途 | 入口 | 数据与限制 |
|---|---|---|
| 离线展示 | G1.html | 取货主视角、DET-01 头机与地图为不同样本。固定帧只读，拦截控制请求 |
| 本地开发 | app/web/console、tools/readonly | 可切换材质与模式、检查选品、放大地图及识别读数。商品复算用 tools/team/detect_sample.py |
| 真实仿真 | 独立实例的 ./course | Gazebo 物理、传感器、商品和行人检测、导航、双臂、收银、住宅配送。完整步骤见下文 |

## 完整仿真安装

基准环境为 Linux x86-64、Python 3.12、ROS 2 Jazzy、Gazebo Sim 8.10、OGRE 2、EGL。需要可工作的图形驱动和 Conda。建议使用原生 Linux、无空格的英文路径。Windows 原生适合看回放。WSL2 下的 EGL 和显卡性能需在目标机验证。无需将服务器安装目录复制到本地。

### 1. 准备环境

[linux-64.lock](tools/team/linux-64.lock) 是基准环境的 864 个公开 Conda 包链接和摘要，覆盖 conda-forge 与 RoboStack Jazzy。另见[核心版本](tools/team/conda-linux.txt)。第一次安装需要访问上游包源，依赖可用性随时间变化。

```bash
conda create -n g1-retail --file tools/team/linux-64.lock
conda activate g1-retail
python -B tools/team/verify_snapshot.py
bash tools/team/setup_linux.sh ../g1-live
```

安装脚本解包并校验模型，将模板里的路径解析到独立实例，按三个版本清单分别安装步态、媒体和导航模块，然后做离线自检。输出目录必须全新，脚本不会启动仿真。依赖安装中断时可保留已有目录，换新输出目录重试。不要在源码目录直接运行 course。

默认端口为 10280、10281、10283、20381，ROS 域 42，Gazebo 分区 g1_team_local_42。多人共用主机时给每人分配独立目录、端口、ROS 域及 Gazebo 分区。把 [instance.example.json](tools/team/instance.example.json) 复制为 instance.json，按需编辑，再执行 `bash tools/team/setup_linux.sh ../my-g1 instance.json`。conda_prefix 留空时使用当前环境。配置脚本单独运行 `python -B tools/team/configure_instance.py --templates-only --output ../preview` 可跳过 ROS 环境检查并验证离线资源，此方式不安装依赖。

### 2. 启动、操作和停止

确认当前机器图形资源可用，在生成的目录中执行下列命令。

```bash
cd ../g1-live
./course start
./course status
```

浏览器打开 [本机控制台](http://127.0.0.1:20381/)，自定义端口时相应修改。确认连接、头机、地图和库存正常。建议先检查一楼导航，再检查跨层电梯、取货至收银台，最后测试住宅配送。任务停止按钮用于停止当前任务。结束联调时在同一实例目录执行 `./course stop`。

主相机 local 档为 2304×1728，头机为 1280×960。负载过高时可在启动前选择 `export G1_MEDIA_PROFILE=local_smooth`。采样参数不等于实测帧率。自然语言入口另需本机已登录的 Codex CLI，启动前设置 G1_CODEX_BIN 为可执行文件绝对路径和 G1_CODEX_MODEL 为本人可用模型。无需为普通购物和导航按钮配置聊天账号。

### 可选的服务器仿真加速

在已经生成的独立实例里使用 Linux x86-64、Python 3.12、zstd 和 taskset。首次为实例准备 [Gazebo Rendering 8.3.0](https://github.com/gazebosim/gz-rendering/pull/1302)，仅写入实例的 `app/runtime/cache/render-8.3.0`，保留许可证。下载包和关键库均校验 SHA-256，不更改共享 Conda 环境。离线时可用 `--package /path/to/libgz-rendering8-8.3.0-hee9eb32_0.conda` 替换 `--download`。

```bash
source app/scripts/use_b.sh
python -B app/scripts/prepare_fast_renderer.py --download
G1_SIM_CPUS=24-39 bash app/scripts/start_fast.sh start
./course status
```

示例 CPU 列表适用于测试服务器的 GPU 3。其他机器先用 `nvidia-smi topo -m` 和 `grep Cpus_allowed_list /proc/self/status` 查看本地性和允许范围，选同一 NUMA 节点的一组物理核心。已有实例用 `start` 只检查状态。空闲时将 `start` 换成 `reload` 可应用新配置并重建场景，库存与机器人位置将重置。恢复原画质和调度可在空闲时执行 `G1_MEDIA_PROFILE=local_smooth ./course reload`。

快速档将观察画面调至 1440×1080，头机保留 1280×960，两者按仿真时间采样 10 Hz。合并行人骨骼更新，保留独立碰撞体、路线和步态。物理步长仍是 2 毫秒，行走、持货、避障和制动限值不变。快速档按现实时间每轮导航等待 7 毫秒，靠台和持货等待 12 毫秒，配合更快的仿真反馈。普通档仍分别等待 20 和 40 毫秒。服务器负载、行人位置、抓取重试都会影响实际耗时。任务记录中用 `legs[0].execution.actual_path_length_m / wall_seconds` 比较首段导航速度，用 `finished_at - started_at` 比较整单时间。

松手后页面提示正在确认放稳和收臂，完成时自动解除任务占用。商品会保留在收银台。重复演示前，在一楼「手动双臂」中选「商品归位（重置演示）」并选择占台商品。

### 货架取货与持货行走

一楼取货层的层板中心仍为 0.68 米，上层中心改为 1.11 米，中心间距由 40 厘米增至 43 厘米。上层陈列、价签、支架、碰撞体和渲染网格一起调整，下层取货点保持原位。更新后请按上文重新生成实例，以免只替换控制器而继续加载旧货架。

伸臂前同时核对双足支撑和商品位置。可动关节模式下，若骨盆沿朝向领先双足中心超过 2.5 厘米，超出的距离会等量从 54.3 厘米的支撑中心可达范围扣除，最多扣除 1 厘米。超出范围时双臂保持空闲，完整订单沿用原先的空手重新靠架检查。

双掌稳定合拢后，控制器记录商品中心与掌心中点的实测偏差，在 0.24 秒内逐渐加载夹持力。抽离过程中平滑消除偏差，按包装深度和实测后退距离限制回伸与抬升，离架后再恢复正常持货姿态。商品保留重力和碰撞。

关节行走时对持货原地转向的位置反馈限幅，空手到达所选货架预点附近、前后激光和转向指令有效时也限制原地转向的位置反馈，避免位置补偿使双足停在原地。返回收银台途中，持货步态在转弯时保持低速，待朝向接近下一段通道后平滑恢复巡航。进入收银台预停通道时，朝向沿通道前视，避免追逐近处的停靠点而突然急转。实际制动和到位判断仍依据原目标。前后激光雷达均按仿真时间以 25 Hz 请求扫描。观测时效阈值保持不变，数据失效时会停车并记录各传感器的观测年龄。碰撞、抓取失败和无进展停车检查仍然有效。

持货横穿收银台前的通道时，接近中心线的最后 85 厘米内，对低速前进中的转向反馈及其积分限幅，避免小幅修正长时间累积为大幅转向。原地转身、雷达制动和通道外停车判据保持不变。

持货接近收银台的直行段，如果双脚持续着地、底盘几乎静止且朝向已经对正，控制器会在 1.25 仿真秒后短暂停步一次，让步态跟踪器重新起步。整个过程不重置无进展计时，地图、雷达和行人检查继续生效。末步若双脚仍着地，骨盆已领先双足中心超过 6 厘米且还在向前移动，根据前进速度和超出距离最多提前 12 毫米制动，保留原有净空和停稳检查。

从商店出口进入街道后，机器人需要先转向人行道。持货关节模式下，初次起步的朝向误差要先收敛到 7° 以内。转身时根据足部支撑位置限制步态反馈。对准后，前进速度上限从每秒 0.18 米开始，随离开起步点的距离逐渐提高。雷达、行人预测和弯道限速可以进一步降低速度。这个起步条件只在每段室外配送路线开始时使用，后续转弯和重规划保留原来的避障逻辑。

配送到住宅时，可动关节模式会在中央斑马线及两端转弯区提前降速。在宽 2.30 米的标线区内，持货行走的前进速度指令至多为 0.215 米每秒，遇到行人或更低限速时仍按更低值执行。室外关节配送在计算临时绕行路线时，会额外避开距不可通行边界不足 20 厘米的网格，为持货转身留出余量。过窄时继续由行人预测和障碍保护控制，保留无进展停车检查。

室外持货时会根据剩余转角降低前进速度。停车或原地转向时，若躯干前倾且机身仍向足部支撑中心前方移动，限制旧停车位置累积的反向补偿。室外让行时若仍持续前倾，在步态策略输入端把反向补偿限制在每秒 0.025 米以内，并对转身反馈限幅。这项保护只影响停止平移时的步态反馈，不恢复已过期的速度指令。临近住宅时，如果路径末端要求先斜向远离收货架、随即折返，控制器会检查人行道直线与靠架路线的交点。仅在两段均可通行、转角有至少 20 厘米净空且仍留有至少 1 米的直行段时使用交点，保留行人预测和动态绕行。住宅收货架前的直行、最后短步与常规停靠共用横向偏差小于 6 厘米的条件。若已对正、双脚着地且持续 0.9 仿真秒接近静止，离操作位仍差 3.7 至 12 厘米时，请求一次短步。仍受前后雷达、行人和停稳判据约束。

取货专项验证使用隔离的 Gazebo 货架和可动关节。26 种商品各测两个货位，52 次均能取出并持稳。矿泉水和果汁分别增加三组偏移站位，六次也均通过。故意挡住上方空间时，两次尝试后按预期报错，未误报取货成功。这些测试仅覆盖取货环节。

矿泉水对比试验让机器人从标称位置向前靠近 2 厘米，每 2 毫秒采样一次。以夹持开始时瓶心为原点，前 0.2 秒内瓶心最大水平位移从 24.12 毫米降到 0.27 毫米。这里测量的是接住水瓶时的突动，后续主动抽离的位移另计。

在生成的独立实例里可以复测取货和带货行走。第一条命令从比标称位置前移 2 厘米的站位取水，第二条从果汁货架走向收银台。两项均使用 Gazebo 物理仿真，结果写到指定文件。请先让该实例停止接单。

```bash
source app/scripts/use_b.sh
export PYTHONPATH="$PWD/app/runtime/media/python:$PYTHONPATH"
export G1_MEDIA_PROFILE=local_fast G1_MOTION_MODE=articulated
python -B app/scripts/test_course_arm_physics.py --motion articulated --product course_mineral_water --setback -0.02 --pick-only --output "$PWD/water-test.json"
python -B app/scripts/verify_loaded_aisle.py "$PWD/juice-test.json" --mode articulated --product course_juice
```

### 行人和街区交通

[行人资源与验收方法](app/assets/crowd/SOURCES.md)涵盖六套人物外观、步态重建、选点和测试。正式顾客按实际区域自主选点、浏览和让行，街区行人走人行道和斑马线。在启动实例前可用 `export G1_CROWD_SEED=31415` 固定选点种子。网页原有的行人开关继续生效。

### 3. 离线回归

在生成的 Linux 实例中，使用以下命令。双臂网格测试还需要支持 C++17 的编译器。测试使用固定输入或进程内模拟接口，未向控制端下单。

```bash
source app/scripts/use_b.sh
python -B app/scripts/check_simulation_inputs.py
python -B app/scripts/check_market.py
(cd app/tests && python -B -m unittest discover -p 'test_*.py')
(cd app/web && python -B -m unittest test_g1_chat)
(cd navigation && python -B -m unittest test_navigation_session test_mcp_session)
```

原交付版在原 Linux 依赖环境和全新实例目录验证了 243 个测试、锁腿与关节腿模型装配、三个场景、16 名行人、52 个货位、CPU 步态与识别推理、历史回放入口。未在新笔记本从网络安装整个环境，未重跑整机 Gazebo 订单。实例版本与本机环境不符时先检查 conda_prefix、图形驱动和依赖版本。改完代码后生成新的实例。新增源码需同步更新 tools/team/snapshot.json 中的路径和摘要。

## 文件与素材

| 目录 | 内容 |
|---|---|
| app/web、app/codex_g1、app/drivers | 前端、控制、任务、传感器与视觉算法 |
| navigation、app/locomotion | 导航 URDF、锁腿 SDF、导航会话、G1 步态模型与策略 |
| app/data、app/runtime/district/scenes | 基础地图与路线、一楼、二楼、室外场景、占据图及库存 |
| app/assets、simulation | 枫林街材质和模型、NanoDet、分卷压缩资源和许可 |
| app/tests/samples、evidence | 识别样本、制动测试的数值字段、历史验收回放和筛选后的统计 |
| tools/team、tools/readonly | 环境、配置、校验、商品复算与单文件回放 |

[资源索引](simulation/manifest.json)包含 103 个文件及 SHA-256。所有 assets.tar.xz 分卷都需要保留。配置工具会自动拼接、校验、逐项写入，包含 40 个机器人网格、行人动画、车辆、商品原始场景及材质。[原外部输入清单](tools/team/external-inputs.json)中列出的文件现均已纳入仓库。应用没有写入个人登录凭据、SSH 配置或共享服务器绝对路径。

商品识别采用 ArUco 角点与 PnP，Q 表示几何质量。行人使用 NanoDet 置信度。在已激活的环境中，从仓库根目录执行 `python -B tools/team/detect_sample.py` 可复算同一仿真头机画面的两件洗涤剂和一件纸巾。历史动作记录与当次识别样本分别取自不同仿真。

## 来源和许可

仓库所有者已明确授权公开项目。本说明替代早期团队快照中关于仅限私有协作的备注。项目自有部分保留原作者权利，公开可访问不改变第三方素材的许可条件。详见[第三方来源、版本与改动](simulation/NOTICES.md)。
