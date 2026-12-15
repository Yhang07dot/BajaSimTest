# baja_demo_perception

纯几何的演示算法，同时完成本轮两道题：

- 三维目标检测：`/perception/objects_3d`（`vision_msgs/Detection3DArray`）
- 道路左右边线：`/perception/road_boundaries`（`baja_sim_interfaces/RoadBoundaryArray`）

只订阅 `/sensors/lidar/points` 和 TF，不读取 `scene.json`、seed 物体坐标或任何
`/ground_truth/*` 话题。相机只用于人工查看，不参与检测。

## 算法流程

1. 按 `point_step/row_step` 解码点云，过滤非有限点；
2. 用采集时刻的 TF 把 `lidar_link` 点转到 `base_link`（TF 不可用时退化为静态安装高度）；
3. 用近路区域的高度直方图众数估计局部地面；
4. 取地面以上 0.06..0.45 m 的低矮回波，聚类成小簇，再按 1.8 m 邻接关系串成
   边界锥桶链；长度不足、过密的组件丢弃；
5. 过滤边界链附近的点，对剩余地面以上点做水平单链聚类，取三维外接框；
6. 用尺寸/高度启发式给出 `person / cone / barrel / box`，边界链按左右输出为
   多条折线。

## 运行

```bash
cd BajaSimTest
./build.sh
./run.sh --headless --algorithm baja_demo_perception
# 另一个终端
./score.sh
```

默认 `cloud_qos=best_effort`，与当前主链的 `cloud_bridge` 发布端匹配。
如果平台发布端改成 Reliable，可以显式使用可靠订阅（否则会收不到数据）：

```bash
ros2 launch baja_demo_perception perception.launch.py cloud_qos:=reliable
```

## 本机结果

主链原样（点云 best-effort，1.0 m/s，seed=42）：

| 指标 | 数值 |
|---|---|
| 已评分帧 / 缺帧 | 934 / 255 |
| 三维检出 P / R / F1 | 0.832 / 0.466 / 0.597 |
| 语义分类 F1 | 0.389 |
| 边线 P / R / F1 | 0.772 / 0.248 / 0.375 |
| 平均中心误差 | 0.239 m |
| 平均尺寸误差 | 0.210 m |
| 平均结果延迟 | 0.062 s |

缺帧来自主链点云的 best-effort QoS：平台和算法各自订阅同一话题，CPU 负载下会
丢掉约 20% 帧，评测把没有对应结果的帧算成漏检。算法对收到的每一帧都发布结果。
本机把点云发布/订阅改成 Reliable + depth 10 后，同一算法为 1090 帧、0 缺帧，
三维 F1 0.714、边线 F1 0.475。这是一个独立的平台改进项，不混在本算法分支里。

## 测试

```bash
./test.sh
```

新增 8 个纯几何测试：点云行填充解码、聚类、地面估计、边界链、混入边界点后的
目标检测、分类先验和空输入。当前共 33 项测试通过。

## 限制

- 依赖平地/近地假设；起伏路面、凹坑和边界锥桶会造成误检；
- 远处目标点数很少，召回率受雷达线数限制；
- 不使用相机语义，`traffic_light_red` / `speed_limit_20` 没有专门检测；
- 边线只输出检测到的锥桶链，覆盖率有限，未做曲线拟合；
- 框架假设 `base_link` 下的地面高度约为 −0.457 m，不同车辆模型需要重新标定。
