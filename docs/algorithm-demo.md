# 感知算法示范实现（三维检测 + 道路边线）

本分支实现 `docs/tasks.md` 中两项任务的可运行示范算法，替换原模板的空数组输出。
算法只使用传感器数据（激光雷达点云），不订阅任何真值话题。

- 分支：`feature/perception-detection`
- 入口：`src/algorithms/baja_algorithm_template/baja_algorithm_template/`
  - `detector.py` —— 三维目标检测
  - `boundary.py` —— 道路左右边线估计
  - `node.py` —— ROS 2 节点，发布两个话题

## 演示效果

![感知演示](images/perception_demo.png)

图中：深色矩形为自车（EGO，原点），灰色为 16 线激光雷达点云，紫色框为检出的
Person 目标，蓝线/红线分别为估计的左/右道路边线。坐标系为 `base_link`
（x 向前、y 向左）。

## 算法设计

### 题目一：三维目标检测（`/perception/objects_3d`）

1. **解码**：从有组织点云（height=16 / width=2000，x/y/z 为 float32，offset
   0/4/8，point_step=20）按字段偏移读取，丢弃非有限值。
2. **坐标变换**：`lidar_link → base_link`，z 平移 +1.043 m（雷达相对车体安装
   高度）。实际应以 TF 为准，此处为无 TF 时的回退。
3. **地面滤除**：`base_link` 平地地面约 −0.457 m，保留高于地面 0.12 m 的点。
4. **ROI**：前方 x∈[0.8, 60] m、|y|<6 m。
5. **聚类**：KDTree 邻域（eps=0.5 m）建图，并查集合并连通分量，每簇≥4 点。
6. **分类**：按簇的 AABB 尺寸/高度分层判别
   `cone / box / barrel / person / traffic_light_red`，几何能力不足时输出
   `unknown_obstacle`。
7. **边界锥桶抑制**：路边蓝红边界锥桶是背景，在 |y|≈6 m 形成密集带，
   对 `|y|∈[5.7,6.3]` 且高度 <0.5 m 的簇直接丢弃，避免误检计 FP。
8. **输出**：`vision_msgs/Detection3DArray`，框中心（几何中心）、尺寸、类别、
   置信度，`header` 使用原始采集时间戳、`frame_id=base_link`；无目标时发布空数组。

### 题目二：道路边线几何估计（`/perception/road_boundaries`）

1. 取点云中低矮点（`base_link` z∈[−0.40, 0.10] m，即锥桶锥体），限制在
   x∈[2, 30] m、|y|≤16 m（排除环道对面路段）。
2. 沿 x 每 1 m 分箱；每箱内按 y 聚类（间距 >0.7 m 断开）。
3. **连续性追踪**：从近端出发，左右各自选择距上一位置最近的簇，并保持
   `left_y > right_y`，从而在弯道处不串侧、不跳到孤立目标锥桶；单侧失去
   支撑即断开（不跨未知区域连线）。
4. 输出 `baja_sim_interfaces/RoadBoundaryArray`，`side=LEFT/RIGHT`，点按曲线
   顺序排列，z 取地面高度；多段用多条 `RoadBoundary` 表达。

## 实测结果

一次 50 s 仿真（默认 seed=42，`scripts/validate_live.py`）评分：

| 指标 | 数值 |
|---|---|
| 三维检出 Precision | 94.3% |
| 三维检出 Recall | 15.8% |
| 三维检出 F1 | 27.1 |
| 语义分类分 | 16.7 |
| 边线几何分 | 26.0 |

说明：检出精确率高、召回偏低。主要瓶颈是仿真点云发布频率约 5.8 Hz，
评分按帧统计导致缺帧（本次 84 帧有效 / 29 缺帧），缺帧即计漏检；提高传感器
发布频率或延长仿真可显著提升召回。边线分从模板的 0 提升到 26，近端几何
稳定，远端受点云稀疏与急弯影响仍有断裂。

## 运行方法

```bash
cd BajaSimTest
./build.sh
./run.sh --algorithm baja_algorithm_template        # 带 GUI
./run.sh --headless --algorithm baja_algorithm_template  # 无界面
# 另开终端看分数
./score.sh
```

## 已知限制

- `lidar_link→base_link` 用固定 z 偏移，未接 TF；车体大幅俯仰时会引入误差。
- 边线在急弯/远端点云稀疏处会断段，覆盖率有限。
- 分类基于几何尺寸启发式，box 与 barrel 在低分辨率点云下易混。
- 未做跟踪，`id` 留空。
