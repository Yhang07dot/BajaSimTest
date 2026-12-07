# 点云几何示范算法

## 最新整圈运行验收（2026-12-02）

默认seed42、3m/s、60秒仿真：行驶177.92米，参考赛道长152.83米，展开中心线投影确认至少完成一圈，所有运行检查通过。最大/平均循迹偏差0.196/0.092米；收到600帧点云、1199帧图像（1200条相机信息），点云10.001Hz，图像接收比99.92%。590帧进入评分，评分器报告算法缺帧0、非法消息0。

三维检出F1分74.40（precision63.49%、recall89.84%）；边线F1分55.95（precision97.39%、coverage39.25%）。这说明链路完成默认场景整圈运行；误报和边线覆盖仍有明显改进空间，不代表正式精度验收或其他seed整圈均通过。分类仍为unknown_obstacle；独立SLAM已完成短程建图检查，见[SLAM说明](slam.md)，闭环与定位精度尚待验证。

`generated/full_lap_headless_20261202/`保留report.json、trajectory.npz、trajectory.png、前视JPEG、单帧点云与日志（不入Git）。全套47项测试通过，新增起终点跨越与折返轨迹测试。

```bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/validate_live.py --algorithm baja_demo_perception --seed 42 --speed 3 --sim-seconds 60 --wall-timeout 900 --require-lap --preview --output generated/full_lap_check
```

`--require-lap`额外检查闭环中心线的展开进度，不能仅以累计路程代替绕圈。`--preview`只覆盖保存一张最新前视JPEG，不录rosbag。`--gui`可打开Gazebo和DEBUG RViz，但本机实测图形模式约5%实时速度；这次图形尝试在约4.7秒主动停止，不能记为通过，随后采用后台完整物理/传感器模式完成上述整圈。

新增包：`src/algorithms/baja_demo_perception`。保留原空模板的行为。

## 运行

目标环境沿用仓库要求：Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic及兼容桥接包。

```bash
./build.sh
./run.sh --algorithm baja_demo_perception
# 另一终端
./score.sh
```

不能同时启动`--example`或另一算法发布者。算法只订阅点云及TF，使用采集时刻的变换，将结果发布在base_link；不读取场景、seed、真值话题。无法取得变换时跳过该帧并节流告警，评分会相应记录缺帧。

算法使用近水平地面RANSAC、离地高度过滤、体素降采样和欧氏聚类。低矮紧凑目标至少形成五个观测的连续链时才作为边界背景排除；按左右侧和观测间距分段，输出地面折线。其余聚类输出可见点外接框，类别unknown_obstacle、固定示范置信度0.5（未校准）。

## 离线验证

Windows PowerShell，在仓库根目录：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy scipy PyYAML pytest
.\.venv\Scripts\python.exe -m pytest -q tests/test_demo_perception.py
```

2026-12-01本机结果：算法离线测试9项通过，Linux全套测试34项通过。包括大小端与行填充、非有限点过滤、旋转和平移、合成箱体与两侧锥桶链、空输入及地面不足、孤立小障碍保留、稀疏回波、竖直分层回波、弯道和重复点处理。离线测试使用独立合成点集。

WSL2实测：Ubuntu 22.04.5、ROS 2 Humble、Gazebo Harmonic，5个包构建成功；Intel Iris Xe通过D3D12硬件加速。3秒仿真检查已通过，收到16×2000点云和1280×720图像，运动、循迹、评分话题正常。该短测试不代表整圈、多seed或正式识别验收。Gazebo及两个RViz窗口已实际打开并检查。

聚类使用XY距离，避免将远处目标不同激光线的回波拆成多框；小锥桶允许单点参与链支持，仍需至少五个目标支持边线。边线沿近邻树的最长连通路径排序，避免弯道、横向边界按x排序时错连；最大连接距离仍限制为1.1米，不跨大间隙连线。

## 短片段配对比较

2026-12-01在同一个实时场景中并行运行修改前后两个算法；独立评分订阅真值与两组预测，仅比较七类输入消息时间戳全部一致的交集，共19帧。算法本身没有真值输入。修改前为XY聚类半径0.28米及按x排序；修改后为0.18米及近邻树路径排序。

| 指标 | 修改前 | 修改后 |
|---|---:|---:|
| TP / FP / FN | 109 / 88 / 18 | 109 / 72 / 18 |
| 三维检出F1×100 | 67.28 | 70.78 |
| 边线几何F1×100 | 51.48 | 55.12 |
| 边线覆盖率 | 36.61% | 40.18% |
| 边界锥桶误报数 | 88 | 71 |

运行结果保存于`generated/ab_paired/comparison.json`（不入库）。这只是默认seed的短片段、并且只含完整配对帧，不能代表整圈效果、丢帧表现、多seed泛化或正式验收。仍未实现语义分类，不能将检出分当成分类分。

## 当前限制与下一步

### 大传感器消息与退出清理（2026-12-02）

发现Gazebo CLI、server、GUI位于同一会话的不同进程组。清理改为遍历本次`start_new_session=True`创建的会话内各组，分阶段发送信号；不按进程名称全局终止。回归测试覆盖子进程另建组、启动器先退出、忽略软信号以及其他会话不受影响，全套45项通过。实际GUI完整退出仍应单独复核，不以单元测试代替。

新增`validate_live.py --seed`，可重复测试其他随机场景。此前seed7以1m/s完成5秒、seed99以3m/s完成12秒（约33.6米，进入首个弯道），传感器/运动/评分检查均通过，无非法消息；但此前接收到的图像和点云帧数偏少。

会话清理实际GUI检查：启动Gazebo和两个RViz约20秒后停止本次launch，5.34秒退出，launch返回0、无超时，目标Gazebo会话内残留进程组为空。该单次检查保存在`generated/gui_shutdown_20261202/shutdown.json`；不等于已验证所有驱动/异常退出情况。

该次关闭中EVALUATION RViz仍出现std::system_error及退出码-6；因此通过的是Gazebo会话清理检查，不是所有GUI组件无异常。RViz退出异常仍待排查。

Fast DDS默认共享内存段512KiB，小于1280×720×3=2,764,800字节的一帧RGB图像。[Fast DDS官方说明](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)指出段大小小于消息时有数据丢失风险。新增`config/fastdds_large_data.xml`将传感器节点的SHM段配置为32MiB，并保留内建传输。

`run.sh`仅在Fast DDS RMW且用户未指定任何Fast DDS配置文件时启用；其他RMW及显式配置不覆盖。可用`BAJA_FASTDDS_LARGE_DATA=0 ./run.sh ...`禁用。这是进程环境配置，不修改系统内核网络参数。

同seed7、同速度1m/s和5秒仿真下，接收图像从1帧增加到99帧（camera_info为100），点云从12帧增加到50帧，点云仿真频率约10Hz。新报告检出分79.60、边线分57.65、无缺失结果帧，全部运行检查通过。由于参与评分帧数已变化，这不是严格配对算法精度比较，也不代表整圈性能。

默认启动流程复测seed99、3m/s、12秒：收到120帧点云、239帧图像、240条相机信息；检出分67.90、边线分54.55，算法缺帧0，全部运行检查通过。两场景的分数不同，不能以最好场景替代总体性能。`validate_live.py`另报告`sensor_delivery`，避免把“至少收到一帧”误解为传感器传输完整；分数也不能替代传输完整率。

复现命令：

```bash
source install/setup.bash
python3 scripts/validate_live.py --algorithm baja_demo_perception --seed 7 --speed 1 --sim-seconds 5 --wall-timeout 120 --output generated/seed7_check
python3 scripts/validate_live.py --algorithm baja_demo_perception --seed 99 --speed 3 --sim-seconds 12 --wall-timeout 180 --output generated/seed99_check
```

### 可选前视相机辅助

新增`fusion.py`，仅使用前视Image/CameraInfo和传感器TF，把低矮紧凑聚类投影到图像。依据赛道公开的左蓝右红约定提供边界证据，不读取scene.json或真值。图像需与点云相差不超过0.10秒，标定尺寸、相机坐标、投影深度和3×3邻域颜色均需有效；缺失或过期时回退纯点云。橙色障碍锥桶不作为红边界。大物体不能仅凭颜色被排除为边界。

颜色可信时可支持不足五个锥桶的短边线，并排除有明确颜色证据的边界锥桶；仍不跨1.1米以上观测间隙画线。该方法依赖当前赛道颜色约定，不代表真实环境通用分类，也不能解决所有遮挡。

ROS参数`use_camera`控制辅助，默认true。单独启动纯点云算法可用`ros2 run baja_demo_perception perception --ros-args -p use_sim_time:=true -p use_camera:=false`，此时仿真不要再用`--algorithm`或`--example`启动另一发布者。

相机辅助新增6项离线回归（投影、RGB/BGR及行填充、橙/灰拒绝、时间容差、短边界及大目标保留）；全套44项测试通过，5个包构建成功。实时日志确认已接入时间匹配的图像。当前同帧实测结果和适用范围以运行报告为准，不能只根据测试通过声称精度提升。

2026-12-02相机辅助同输入比较：90秒墙钟采集得到19帧完整配对，另10帧未完整配对、不计入成绩。纯点云与相机辅助的TP均64、FN均6，FP从125降到100，检出分49.42→54.70；边线分33.41→41.28，边线覆盖21.49%→27.26%，精确率75.00%→85.06%。边界锥桶误报119→94。数据为默认seed的一个短片段，不能与前面不同片段的绝对分数直接比较；也不代表整圈、其他颜色环境、图像丢失下的整体成绩。报告位于`generated/paired_camera_20261202/comparison.json`。

2026-12-02第二轮：边界先按空间连通性组成整段，再使用最近观测点判断该段左右侧，避免右侧边线转到正y方向时被拆成左边线。新增左右对称的跨轴弯道测试；当前算法测试11项、全套38项通过。单平面地面估计和断开边界段的左右判断仍有限制。

同日图形模式重启检查仍出现退出超时及RViz异常退出。进程组清理的测试和无界面检查通过，不足以声明GUI退出问题已修复；这项缺陷仍待排查。本次确认旧进程退出后才重新启动窗口。

同一实时片段8帧精确配对：修改前后TP=56、FP=58、FN=0；三维检出分均65.88。边线分39.83→41.84，准确率均100%，覆盖率24.87%→26.46%。另有6帧没有完整配对，未参与上述分数；此结果不是整圈、多seed或吞吐结论。

新增可复用比较脚本。在仿真运行旧算法的情况下修改磁盘上的示范算法，然后在另一个已source的终端执行：

```bash
python3 scripts/compare_demo_live.py --seconds 60 --output generated/paired_demo
```

脚本启动新版候选节点，将输出重映射到独立话题，保留可视化中的旧算法。只有真值、旧/新目标及旧/新边线时间戳全部一致的帧才参与比较，结果写入comparison.json。脚本是独立评估工具，可以读取真值；识别算法本身不读取真值。没有配对帧时以错误退出；重复运行不会切换显示中的算法。比较后仍需重新启动仿真加载磁盘新版。

2026-12-02补充：修复Gazebo退出清理，不再依赖可能阻塞的关闭服务；按本次创建的进程组分阶段发送SIGINT/TERM/KILL，在ROS launch超时预算内退出。新增真实POSIX子进程回归测试，覆盖启动器先退出及子进程忽略软信号的情况。全套36项测试通过；WSL2下3秒无界面仿真检查通过，退出后未发现Gazebo/算法残留。图形模式退出与完整整圈验收仍待进一步确认。

- 当前主机通过WSL2运行Linux仿真，速度明显低于实时；尚未完成整圈、多seed和速度验收。
- 近似单平面无法可靠覆盖凹坑、起伏和坡度突变；稀疏远距离锥桶可能断链，按y符号划分左右侧在复杂弯道仍可能判错。不能保证边界物标无误报。
- 框只包围可见点，没有遮挡尺寸补全或语义分类；小目标可能因点数不足漏检，密集目标可能合并。固定置信度不代表识别概率。
- 已有短时评分与传感器数据，但样本很少，不作为正式精度或吞吐结论。上线前必须在目标环境运行下列完整验收，并检查invalid_messages、missing_frames、分类以外的检出分与边线分。

```bash
source install/setup.bash
./test.sh
python3 scripts/validate_live.py --algorithm baja_demo_perception --sim-seconds 170 --output generated/demo_validation
```

应在多个seed和弯道核对误报、漏报及边线连接，再决定地面分块、融合相机或学习方法。独立SLAM现已完成短程初步建图，后续需验证整圈闭环和漂移；平台的真值循迹仍不构成SLAM。
