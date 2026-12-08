# 独立轮式里程计与雷达SLAM示范

## 起点提示偏差复验（2026-12-07）

保持算法、修正后的地图、seed42和初始不确定度（位置标准差0.5米、航向标准差15度）不变，测试均值提示相对地图原点约1.4米、正负约15度的偏差。改变的是提示，车辆仍从原实际起点出发，不代表已验证其他物理起点或任意位置恢复。

| 提示均值[x米,y米,yaw弧度] | 仿真时长 | 位置RMSE（米） | 末5秒RMSE（米） |
|---|---:|---:|---:|
| [1,-1,0.26] | 12秒 | 0.387 | 0.245 |
| [-1,1,-0.26] | 12秒 | 0.408 | 0.250 |
| [-1,1,-0.26] | 60秒整圈 | 0.350 | 0.097 |

三次运行均通过既有实验检查，均使用训练运行固定坐标关系。选短程较差一组完成整圈：178.60米进度、2985共同位姿、596成功更新、最大更新间隔0.3秒；末端位置误差0.148米，航向RMSE1.346度。启动阶段最大位置误差1.346米，未因初始误差大而重新对齐轨迹或排除启动样本；此结果不保证任意更差提示都能找回，也不能忽略初始大误差。三次为独立运行，非逐帧配对A/B；没有为了测试改变算法或放宽0.5米尾段检查值。

结果目录为`generated/amcl_prior_offset_positive_20261207/`、`generated/amcl_prior_offset_negative_20261207/`、`generated/amcl_prior_offset_negative_full_20261207/`，保留源码哈希清单、输入地图哈希、原始报告和轨迹。复现较粗提示整圈，在下节AMCL复验命令中添加`--initial-pose -1 1 -0.26`并使用新的输出目录即可。该轮无算法源码变化，54项测试所覆盖的源码版本保持不变。

## 修正未知区域后的AMCL整圈复验（2026-12-07）

昨天中断的复验已重新完整运行，未覆盖中断目录。使用保留未知区域的地图、seed42、3m/s、60秒和同样的起始均值/不确定度；场景配置与训练运行一致，评估固定训练坐标关系，不重新拟合本次轨迹。

| 项目 | 结果 |
|---|---:|
| 展开中心线进度 | 178.60米，整圈完成 |
| 精确时间戳共同位姿 | 2985 |
| 位置RMSE / 最大 / 末端 | 0.316 / 0.674 / 0.145米 |
| 末5秒位置RMSE | 0.074米 |
| 航向RMSE | 0.866度 |
| 成功定位更新 / 最大间隔 | 596次 / 0.3秒 |

运行、整圈、覆盖率、定位连续性、保存文件哈希及末段实验门限检查全部通过，验证器退出0；未知475423、空闲220200、占据5105个栅格，保留地图语义。54项测试通过。末段检查值0.5米不是组长验收标准，也不表示全程误差均小于0.5米；10–20秒和20–30秒段RMSE分别0.431、0.451米，仍有改进空间。这是同seed的独立复验，不将0.330→0.316解读为地图阈值修复带来的严格精度提升。其他场景、无先验恢复和导航仍待验证；较粗起点提示的追加结果见本页开头。

原始目录`generated/localization_amcl_unknown_full_20261207/`包含报告、轨迹/误差图、定位更新时刻与源码/包版本清单。交互运行使用下节的`run_slam.sh`命令，启动前关闭其他同domain的SLAM会话。

复现（地图和训练轨迹来自2026-12-06完整训练）：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 60 --wall-timeout 1200 --require-lap --level-ground --localizer amcl --localize-map generated/slam_full_localization_training_20261206/saved_state_unknown_preserved/pose_graph --reference-trajectory generated/slam_full_localization_training_20261206/estimated_trajectory.npz --output generated/amcl_unknown_preserved_check
python3 scripts/plot_slam_localization.py generated/amcl_unknown_preserved_check
```

## 可选AMCL地图定位入口

2026-12-06整圈同输入对比完成：seed42、3m/s、60秒、178.60米，2985个共同时间戳位姿，仅使用训练运行确定的地图坐标关系；600对扫描逐数值核对一致。两种定位使用同一轮式输入、同一建图运行导出的位姿图/栅格图和相同初始均值，AMCL另带明确的不确定度。

| 指标 | slam_toolbox定位 | AMCL定位 |
|---|---:|---:|
| 位置RMSE（米） | 0.538 | 0.330 |
| 最大位置误差（米） | 0.721 | 0.605 |
| 末端误差（米） | 0.372 | 0.150 |
| 末5秒RMSE（米） | 0.536 | 0.083 |
| 航向RMSE（度） | 0.594 | 0.838 |

AMCL位置RMSE降低约39%，40–50秒段由0.687米降到0.204米；但10–20秒段由0.270米增到0.432米，整体航向RMSE也变差，不能声称每个指标均改善。AMCL成功更新596次，最大间隔0.3秒，末5秒通过原实验检查值0.5米；这不等于全程每一点都小于0.5米。基线末5秒未过，比较脚本总退出1，全部候选及输入一致性、地图文件完整性检查通过。轮式积分位置RMSE为1.333米，仅用作同运行参考。

结果在`generated/localization_amcl_full_20261206/`，包含报告、两版轨迹、扫描一致性计数、定位更新时刻、源码哈希清单与对比图；地图来源为`generated/slam_full_localization_training_20261206/saved_state/`。这是单seed、单次同输入整圈结果，不替代其他场景、不同起始提示和重复随机粒子运行的验证。默认后端仍保留slam_toolbox。

注意该次同输入实验使用历史导出地图。随后发现其YAML的`free_thresh: 0.25`把PGM灰度205（未知）读成空闲。保存脚本已改为显式0.196/0.65阈值，原实验文件不修改；另存`.../saved_state_unknown_preserved/`副本，只修正YAML阈值，栅格图片及位姿图保持原样。实际地图服务加载验证保留475423个未知、220200个空闲和5105个占据栅格，未知与占据掩码逐像素对应；再次以新参数导出，像素完全一致。集成报告在`generated/map_roundtrip_unknown_20261206/`。此修复保证地图语义正确，不把定位改善归因于阈值变化；修正地图后的独立运行单独记录。

2026-12-06用户暂停时，修正地图后的独立整圈复验在约32秒主动中断，目录`generated/localization_amcl_unknown_full_20261206/`保留持久日志、源码清单和`interrupted.json`，该次不能记为通过；次日重新完成的复验见本页开头。

新增`localizer:=amcl`实验模式，使用保存的`occupancy.yaml`及其栅格图匹配新扫描；建图仍由slam_toolbox完成，默认定位后端也仍是slam_toolbox。AMCL需要`ros-humble-nav2-amcl`、`ros-humble-nav2-map-server`和`ros-humble-nav2-lifecycle-manager`。地图文件位于`map_file`前缀所在目录，预处理方式必须与建图一致：

```bash
./run_slam.sh localization:=true localizer:=amcl level_ground:=true map_file:=/absolute/path/pose_graph initial_x:=0.5 initial_y:=-0.5 initial_yaw:=0.1
```

新`initial_pose`节点只把手动给定的均值和不确定度送入AMCL的SetInitialPose服务：位置标准差0.5米、航向标准差15度，不读取真值。这避免把“大致位置”当作完全确定的单点。服务接口与参数行为核对自[Nav2 Humble AMCL实现](https://raw.githubusercontent.com/ros-navigation/navigation2/humble/nav2_amcl/src/amcl_node.cpp)。地图服务与生命周期节点放在输出话题对应命名空间，候选TF帧与基线分开。

`validate_slam.py --compare-amcl`要求`--localize-map`和`--reference-trajectory`，同时运行原定位与AMCL，使用相同轮式里程计和点云，并逐时间戳核对转换后的扫描数值；两边均使用固定训练地图坐标关系。候选单独记录定位更新间隔、分段误差和末5秒实验门限。比较中基线精度检查仍保留，因此即使候选通过，基线未过也会使总退出码为1，须查看分项检查。

先按下节整圈保存步骤生成`generated/full_localization_training`，再复现比较：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 60 --wall-timeout 1500 --require-lap --level-ground --compare-amcl --localize-map generated/full_localization_training/saved_state/pose_graph --reference-trajectory generated/full_localization_training/estimated_trajectory.npz --output generated/amcl_full_comparison
python3 scripts/plot_slam_localization.py generated/amcl_full_comparison
```

## 整圈保存后定位：运行通过，精度检查未通过（2026-12-06）

先以seed42、3m/s、60秒校平建图，完成178.80米进度；2986个匹配位姿，建图位置RMSE0.247米、最大0.407米、末端0.087米。地图在60.26秒保存，建图进程全部退出后，另起仿真与定位进程，读取该地图；两次场景配置相同。定位仍给提示`[0.5,-0.5,0.1]`，评估固定使用训练运行首位姿关系，不对定位轨迹重新拟合。

独立定位60秒、178.60米完成整圈：600条扫描、3000条轮式里程计、2985个共同位姿，475次成功定位更新，成功更新最大间隔0.8秒。地图文件SHA256未变，运行、整圈、位姿覆盖及成功更新间隔检查通过；**末5秒RMSE 0.662米，超过实验检查值0.5米，验证器因此退出1，不能记为整圈定位效果通过**。

| 定位位置误差 | 米 |
|---|---:|
| 全程RMSE | 0.759 |
| 最大 | 1.218 |
| 末端 | 0.166 |
| 末5秒RMSE | 0.662 |

| 时间段（秒） | 位置RMSE（米） |
|---|---:|
| 0–10 | 0.506 |
| 10–20 | 0.186 |
| 20–30 | 0.446 |
| 30–40 | 0.906 |
| 40–50 | 1.168 |
| 50–60 | 0.879 |

航向误差在后半圈也有增长，约50秒处为1.78度；末端误差变小不能掩盖此前漂移，亦不据此断言已确认闭环事件。后续需排查扫描匹配与历史地图约束，根因和修复尚未验证。0.5米与最大更新间隔1秒均为实验检查值，非组长正式验收标准。54项测试通过。

结果分别在`generated/slam_full_localization_training_20261206/`、`generated/slam_full_localization_check_20261206/`，包含报告、持久控制台日志、源码哈希清单、位姿轨迹和定位更新时刻；训练目录还保存占据图与位姿图。复现：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 60 --wall-timeout 1200 --require-lap --level-ground --save-state --output generated/full_localization_training
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 60 --wall-timeout 1200 --require-lap --level-ground --localize-map generated/full_localization_training/saved_state/pose_graph --reference-trajectory generated/full_localization_training/estimated_trajectory.npz --output generated/full_localization_check
# 即使精度检查退出1，报告与轨迹仍保存，可单独绘图。
python3 scripts/plot_slam_localization.py generated/full_localization_check
```

绘图脚本需要NumPy和Matplotlib，仅用于离线展示，不参与定位。

## 保存地图后的定位入口

2026-12-06实测：先以seed42、3m/s、15秒校平方式建图并保存，关闭该建图进程；另起仿真和定位进程，使用同一场景、同一路段的新扫描，给定初始提示`[0.5,-0.5,0.1]`。12秒内匹配586个位姿、成功处理102次定位更新，前进33.76米，文件SHA256不变。位置RMSE全程0.508米、末5秒0.338米、末端0.283米；末5秒通过实验值0.5米，**全程RMSE仍大于0.5米**。原始目录`generated/slam_localization_training_20261206/`与`generated/slam_localization_leveled_20261206/`，54项测试通过。

先前对2026-12-02原版整圈地图的独立定位试验，全程RMSE0.728米、末5秒1.012米、末端1.501米，效果不足，保留于`generated/slam_localization_20261206/`。两次使用不同建图结果和独立仿真，不能作为严格单因素A/B比较。新地图仅覆盖约45米路段，上述定位也只验证已覆盖的短路段；尚未验收整圈重定位、任意位置恢复或明确闭环事件，默认校平仍关闭。

同一启动文件增加`localization:=true`，切换为slam_toolbox的定位节点；必须提供不带扩展名的位姿图前缀，`.posegraph`和`.data`缺失时直接报错。`initial_x`、`initial_y`、`initial_yaw`是保存地图坐标系内的大致位置和航向（米、弧度），不是新建图原点；点云预处理必须与建图时一致。例如，对校平方式保存的地图：

```bash
./run_slam.sh localization:=true level_ground:=true map_file:=/absolute/path/pose_graph initial_x:=0.5 initial_y:=-0.5 initial_yaw:=0.1
```

只接入现有仿真时使用`ros2 launch baja_demo_slam mapping.launch.py`并传相同定位参数，不启动第二个仿真。该模式需要大致初始位置提示，不支持无先验全局搜索的验收声明。[上游定位实现](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/humble/src/slam_toolbox_localization.cpp)使用附近历史扫描匹配，成功处理后发布`/pose`；本项目验证器据此检查在线定位更新。

验证器的`--localize-map`同时要求`--reference-trajectory`：使用建图运行第一对位姿确定固定地图到真值变换，本次运行不重新对齐。检查保存文件哈希不变、共同位姿覆盖率、定位处理输出以及末5秒RMSE；默认0.5米是本项目实验检查值，不是组长规定的验收门限。`--save-state`可在单节点建图结束前保存地图和位姿图，不能与双节点比较或定位模式混用。

复现实验（先建图，进程正常退出后再运行定位命令）：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 15 --wall-timeout 360 --level-ground --save-state --output generated/localization_training
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 42 --speed 3 --sim-seconds 12 --wall-timeout 360 --level-ground --localize-map generated/localization_training/saved_state/pose_graph --reference-trajectory generated/localization_training/estimated_trajectory.npz --output generated/localization_check
```

建图运行的保存报告曾因未等待第一条里程计而把sim_seconds记为0，此字段不能当作实际保存时刻；该运行是在验证器达到15秒之后才执行保存。保存脚本现已修正为必须收到里程计，验证器也显式传入最小仿真时刻。早期实验没有改写原报告。

## 随机场景短程复验（2026-12-06）

验证器新增`--seed`并传给仿真，报告保存seed、速度、时长和模式；双算法比较额外检查候选地图和共同时间戳位姿覆盖率。seed7、99分别运行3m/s、12秒，原版与校平版使用同次仿真输入，每次585个共同位姿、仅首位姿SE(2)对齐，所有运行检查通过。

| 随机场景 | 轮式位置RMSE（米） | 原版SLAM（米） | 校平SLAM（米） |
|---|---:|---:|---:|
| seed7，12秒 | 0.022 | 0.500 | 0.117 |
| seed99，12秒 | 0.057 | 0.554 | 0.121 |

两次校平相对原版RMSE降低约77%、78%，但这两段轮式积分仍优于SLAM。这里验证的是两个随机场景的短程表现，不是完整整圈、长坡泛化或重定位验证；地面校平仍默认关闭。结果目录为`generated/slam_seed7_20261206/`和`generated/slam_seed99_20261206/`，包含report.json、轨迹NPZ、两版地图及节点日志。全套53项测试通过。

复现任一短程比较：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --seed 7 --speed 3 --sim-seconds 12 --wall-timeout 360 --compare-level-ground --output generated/slam_seed7
```

## 地面校平整圈同输入比较（2026-12-06）

原版和校平版在同一场景、同一次仿真中同时读取相同轮式里程计与点云。候选使用独立坐标帧和输出话题，建图默认参数完整复制到候选节点名，仅启用地面校平预处理。只比较两边都有精确时间戳TF的2985个位姿；各自仅首位姿SE(2)对齐，不拟合整条轨迹。

| 位置误差（米） | 轮式里程计 | 原版SLAM | 校平版SLAM |
|---|---:|---:|---:|
| RMSE | 0.891 | 0.599 | 0.176 |
| 最大值 | 1.373 | 1.142 | 0.278 |
| 末端 | 0.431 | 0.791 | 0.175 |

60秒、3m/s、默认seed42整圈及匹配覆盖检查通过；53项测试重新通过。这次整圈结果支持校平模式改善该场景的漂移；不等于多场景、实车或闭环事件已经验证。此前不同次运行的轮式里程计误差不同，因此不将分开重跑当作严格A/B证据。

预处理从点云拟合占主导的近水平地面，使用相对地面高度排除地面点，再旋转回波到估计水平面；不读取真值姿态。地面证据不足时回退原处理。该假设在长坡、侧倾坡、缺少地面观测时可能不成立，默认仍关闭，可显式启用：

```bash
./run_slam.sh level_ground:=true
```

复现实验：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --speed 3 --sim-seconds 60 --wall-timeout 1200 --require-lap --compare-level-ground --output generated/slam_same_inputs_full
```

原始结果位于`generated/slam_same_inputs_full_20261206/`：report.json、两版轨迹NPZ、candidate_map.png、comparison.png、comparison_summary.json和run_manifest.json。清单记录源码SHA256及软件版本，控制台日志也保存在generated目录。两版共用传感器输入，但占据栅格质量尚未做真值地图定量比较。

## 整圈运行与误差评估（2026-12-02）

默认场景3m/s、60秒仿真实测完成一圈；独立真值轨迹的展开中心线进度178.60米，赛道152.83米。共2986个位姿按相同采集时间戳查询SLAM TF，与真值比较，仅使用首个位姿做SE(2)坐标对齐，不拟合后续轨迹、不拟合尺度。

- 在线位置误差RMSE 0.586米、最大1.119米、最后匹配位姿1.001米；航向误差RMSE 0.319度。
- 最终地图940×785、0.1米分辨率，5720个占据栅格、218100个完全空闲栅格。
- 时长、扫描、轮式里程计、地图更新/增长、估计变换、整圈和匹配位姿覆盖检查通过；这些检查不包含未约定的定位精度门限。
- 保存了PGM/YAML占据图以及约61MiB的位姿图相关文件，均在generated目录、不入Git。保存的位姿图另起节点加载并发布地图检查通过；该加载检查采用默认0.05米分辨率重栅格化，不代表定位或导航已验证。

本次没有从节点输出中核实明确的闭环检测事件，不能将“车辆绕完一圈”写成“已证明闭环校正成功”。原始记录在`generated/slam_full_lap_20261202/`：report.json、map.png、estimated_trajectory.npz、position_error.png及saved_state/。位置误差在起伏路面附近出现明显变化，后续需比较轮式积分基线并排查姿态/地面投影。

全套51项测试通过。复现整圈：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --speed 3 --sim-seconds 60 --wall-timeout 1200 --require-lap --output generated/slam_full_lap
```

评估器在独立domain82运行，只有评估器读取真值；算法仍仅读取轮式里程计、点云与静态安装TF。首个位姿对齐只是度量坐标规范，不反馈给算法。

保存运行中的地图和位姿图：在相同ROS domain中运行`python3 scripts/save_slam_state.py --output generated/saved_slam`。脚本显式对`/slam/map`调用nav2地图保存工具，并调用slam_toolbox位姿图序列化服务。[上游SaveMap实现](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/humble/src/map_saver.cpp)未把本项目地图话题重映射传给子工具，故不能直接依赖默认/map保存流程。

使用slam_toolbox的Humble异步建图节点。安装`ros-humble-slam-toolbox`，执行`./build.sh`，再运行：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ./run_slam.sh
```

入口同时启动后台仿真、已有感知算法、轮式里程计桥、SLAM适配器、建图节点和地图RViz。默认ROS domain 83、Gazebo partition baja_slam，避免与普通run.sh的时钟/TF混用，不要在同一domain重复启动。

## 输入与坐标

- AckermannSteering的`/model/test_vehicle/wheel_odometry`桥接到`/sensors/wheel/odom`，来自轮式运动积分，区别于独立OdometryPublisher的`/ground_truth/odom`。
- `/slam/odom`及`wheel_odom→slam_base_link`使用轮式积分。原插件消息虽写frame_id=map，这里按积分原点命名wheel_odom，不使用平台map真值变换。
- 三维点云只查询base_link←lidar_link的静态安装变换；过滤地面和近车体点，取每个角度最近回波，生成720束`/slam/scan`，未观测方向保留inf。
- SLAM发布`slam_map→wheel_odom`与`/slam/map`。估计坐标链与平台真值`map→base_link`分开，避免一个帧被两个定位来源控制。
- 算法不订阅真值、物体清单或seed。平台仍用真值循迹和感知评分，车辆运动不是SLAM导航控制。

## 实测和限制

2026-12-02：6包构建成功，全套49项测试通过。独立8秒实测收到扫描、轮式里程计、SLAM位置变换及持续更新的地图。地图512×326、0.1米分辨率，保存时853个占据栅格、41335个完全空闲栅格，已知区域随运动增加，短程链路检查全部通过。

结果：`generated/slam_smoke_20261202/`的report.json、map.png、map.npz及日志，不录rosbag。复现：

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_slam.py --sim-seconds 8 --wall-timeout 180 --output generated/slam_smoke
```

当前已增加上述整圈建图、在线误差测量和短程提示式地图定位；闭环事件、地图一致性、整圈重定位和导航尚待验证。二维投影假设局部近似平面，起伏、倾斜、16线稀疏回波和地面盲区会影响结果。轮式积分未模拟真实编码器噪声，不能把仿真结果当作实车精度。地图来自传感器观测，不是载入场景设计地图。

接入已有仿真时，在同一domain/partition运行`ros2 launch baja_demo_slam mapping.launch.py`，默认不启动第二个仿真。父环境若用了Fast DDS配置，建图进程应继承相同配置。
