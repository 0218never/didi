# 无人机集群：任务分配 + 路径规划 —— 参考资源清单

- 版本：v1
- 生成时间：2026-12-14（Asia/Shanghai）
- 用途：作为**其他 AI 的输入上下文**。本文件只含「链接」与「选型建议」，不含实施计划、不含里程碑。
- 内容边界：只收录开源仓库 / 官方文档 / 公开数据集站点；未收录商业产品。
- 未验证项：star 数、最近提交时间、构建可用性（生成时无法直连 GitHub 页面）。

---

## 0. 给消费方 AI 的读取约定

1. 本文件是**候选池**，不是依赖清单；不要假设其中任何一项已安装或可用。
2. 只使用本文件出现的 URL；如需清单外资源，明确标注为「清单外补充」。
3. 第 7 节的选型建议是**偏好**，不是约束；若用户需求与建议冲突，以用户需求为准。
4. 引用某项目前，先声明其语言与框架依赖（第 1–5 节已给出），避免把 ROS1 项目当作纯 Python 库使用。
5. 若链接失效，按「分类 + 关键词」重新检索，不要凭记忆构造仓库地址。
6. 术语映射：用户口中的「派单」= task allocation / assignment / MAPF；「路径规划」= trajectory planning / collision avoidance。

---

## 1. 仿真底座（simulation）

| 项目 | 链接 | 语言 / 依赖 | 作用与备注 |
|---|---|---|---|
| gym-pybullet-drones | https://github.com/utiasDSL/gym-pybullet-drones | Python, PyBullet, Gym | 多机四旋翼同场仿真，接口轻，适合算法快速迭代 |
| Flightmare | https://github.com/uzh-rpg/flightmare | C++, Unity, ROS | 高保真渲染 + 灵活物理，适合视觉/感知任务 |
| AirSim | https://github.com/microsoft/AirSim | C++, Unreal | 通用载具仿真，多机支持一般，更新已放缓 |
| XTDrone | https://github.com/robin-shaun/XTDrone | Python, PX4, Gazebo, ROS1 | 中文文档，多机仿真教学常用 |
| Prometheus | https://github.com/amov-lab/Prometheus | C++, ROS, PX4 | 自主无人机框架，含集群编队模块，中文生态 |
| PX4-Autopilot | https://github.com/PX4/PX4-Autopilot | C++ | 飞控固件 + SITL，多机 swarm 的标准底座 |
| gz-sim | https://github.com/gazebosim/gz-sim | C++ | Gazebo 新版物理仿真 |
| rotors_simulator | https://github.com/ethz-asl/rotors_simulator | C++, ROS1, Gazebo | 经典多旋翼仿真，常配 MAVROS |
| crazyswarm2 | https://github.com/IMRCLab/crazyswarm2 | C++, Python, ROS2 | 无人机集群测试床，多机通信/同步的工程范本 |
| crazyswarm | https://github.com/USC-ACTLab/crazyswarm | Python, ROS1 | 上一代集群测试床，代码量小、结构清晰 |
| Webots | https://github.com/cyberbotics/webots | C++ | 通用机器人仿真，含无人机模型 |

## 2. 集群路径规划与避障（planning）

| 项目 | 链接 | 语言 / 依赖 | 作用与备注 |
|---|---|---|---|
| ego-planner | https://github.com/ZJU-FAST-Lab/ego-planner | C++, ROS1 | ESDF-free 梯度规划，单机版 |
| ego-planner-swarm | https://github.com/ZJU-FAST-Lab/ego-planner-swarm | C++, ROS1 | 去中心化集群规划，与本主题最直接对应 |
| Fast-Planner | https://github.com/HKUST-Aerial-Robotics/Fast-Planner | C++, ROS1 | 前端搜索 + 后端 B 样条优化，影响力大 |
| grad_traj_optimization | https://github.com/HKUST-Aerial-Robotics/grad_traj_optimization | C++, ROS1 | 多机轨迹联合梯度优化 |
| MADER / RMADER | https://github.com/mit-acl/mader | C++, ROS1 | 去中心化多机避障 + 死锁消解 |
| mav_trajectory_generation | https://github.com/ethz-asl/mav_trajectory_generation | C++, ROS1 | 多项式轨迹生成工具链 |
| OMPL | https://github.com/ompl/ompl | C++ | 通用采样式运动规划（RRT* / PRM 等） |
| teb_local_planner | https://github.com/rst-tu-dortmund/teb_local_planner | C++, ROS | 局部轨迹优化（TEB） |
| OctoMap | https://github.com/OctoMap/octomap | C++ | 占据栅格地图，规划常用中间件 |

## 3. 任务分配 / 多机调度（allocation）

| 项目 | 链接 | 语言 / 依赖 | 作用与备注 |
|---|---|---|---|
| RHCR | https://github.com/Jiaoyang-Li/RHCR | C++ | Lifelong MAPF，滚动时域冲突消解，最接近“持续来单、持续派单” |
| MAPF Benchmarks | https://movingai.com/benchmarks/mapf.html | 数据集 | 标准地图与算例，便于横向对比 |
| OR-Tools | https://github.com/google/or-tools | C++, Python | CP-SAT / VRP，任务-载具指派与时间窗约束 |
| PyVRP | https://github.com/PyVRP/PyVRP | Python | VRP 求解器，Python 侧易集成 |
| VROOM | https://github.com/VROOM-Project/vroom | C++ | 车辆路径优化引擎，可做多车多任务 |
| SciPy linear_sum_assignment | https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.linear_sum_assignment.html | Python | 匈牙利算法，二分图最优指派基线 |
| PettingZoo | https://github.com/Farama-Foundation/PettingZoo | Python | 多智能体环境 API 标准 |
| MARLlib | https://github.com/Replicable-MARL/MARLlib | Python | 多智能体强化学习算法库 |
| MAPPO (on-policy) | https://github.com/marlbenchmark/on-policy | Python | 多智能体 PPO 参考实现 |
| RL4CO | https://github.com/ai4co/rl4co | Python | 组合优化强化学习（VRP 等） |

## 4. 通信与控制（control）

| 项目 | 链接 | 语言 / 依赖 | 作用与备注 |
|---|---|---|---|
| MAVROS | https://github.com/mavlink/mavros | C++, ROS | MAVLink ↔ ROS 桥接，多机命名空间管理 |
| MAVSDK | https://github.com/mavlink/MAVSDK | C++, Python | 高层无人机 API，含多机控制 |
| ArduPilot | https://github.com/ArduPilot/ardupilot | C++ | 含 SITL 与 swarm 脚本，PX4 之外的另一路线 |

## 5. 数据、地图与文档（data & docs）

| 资源 | 链接 | 说明 |
|---|---|---|
| PX4 文档 | https://docs.px4.io | SITL、多机、offboard 控制 |
| Crazyswarm2 文档 | https://imrclab.github.io/crazyswarm2/ | 集群测试床的安装与架构说明 |
| Gazebo 文档 | https://gazebosim.org/docs | gz-sim 用法 |
| OpenStreetMap | https://www.openstreetmap.org | 城市/园区路网与地图底图 |
| Geofabrik 下载 | https://download.geofabrik.de | OSM 数据分区域下载 |
| 阿木实验室 | https://www.amovlab.com | 中文无人机开发与集群编队资料 |

---

## 6. 术语与对应关系（供 AI 对齐）

| 业务说法 | 学术/工程术语 | 本清单对应项目 |
|---|---|---|
| 派单 / 抢单 | task allocation, assignment, bipartite matching | OR-Tools, SciPy, RHCR |
| 空车调度 / 热区调度 | repositioning, rebalancing | RHCR, MARLlib |
| 路径规划 | path planning, trajectory optimization | ego-planner, Fast-Planner, OMPL |
| 不撞车 / 防冲突 | collision avoidance, deadlock resolution | MADER, ego-planner-swarm, RHCR |
| 合乘 / 拼单 | ridepooling, ride-sharing（无人机场景多为 multi-pickup） | PyVRP, VROOM |
| 仿真回放 | simulation replay, visualization | gym-pybullet-drones, Flightmare |

## 7. 选型建议

- **纯 Python、要快速出结果**：`gym-pybullet-drones` + `SciPy`/`OR-Tools` + `PettingZoo`。无需 ROS，试错成本最低。
- **重点在“集群不碰撞 + 轨迹平滑”**：`ego-planner-swarm` 或 `mader`；两者都是 ROS1、C++，需接受工程门槛。
- **重点在“持续来单 + 实时分配”**：`RHCR`（Lifelong MAPF）思路最贴合；小规模可直接用 `OR-Tools` CP-SAT。
- **重点在“真实动力学 + 后续上真机”**：`PX4-Autopilot` + `Gazebo`（`gz-sim` 或 classic）+ `MAVROS`，参考 `XTDrone` / `Prometheus` / `crazyswarm2` 的工程组织。
- **重点在“学习型调度策略”**：`PettingZoo` 定义环境，`MARLlib` / `MAPPO` 训练；环境实现抄 `gym-pybullet-drones`。
- **需要标准算例做对比**：`movingai` 的 MAPF benchmark，避免自造数据集导致结论不可比。
- **不建议**：把 `AirSim` 当集群主力（多机与维护状态都偏弱）；把 `Webots` 当高保真飞行动力学（它是通用机器人仿真）。

## 8. 已知坑（caveats）

- **ROS 版本**：`ego-planner*`、`Fast-Planner`、`mader`、`rotors_simulator`、`crazyswarm` 以 **ROS1** 为主；`crazyswarm2`、`gz-sim` 走 **ROS2**。混用前先确认目标环境。
- **Gazebo 代际**：classic（`gazebo_ros`）与新版 `gz-sim` 插件/启动文件不兼容，别指望 copy 配置就能跑。
- **坐标系与单位**：PX4/MAVROS 用 NED + FRD，ROS 常用 ENU + FLU；规划器多为 ENU。转换错误是最常见的“飞反了”。
- **时间同步**：多机仿真需统一时钟（`use_sim_time`），否则轨迹跟踪会漂。
- **算力**：`Flightmare`/`AirSim` 需 GPU + Unity/Unreal；纯 CPU 环境优先 `gym-pybullet-drones` 或 `gz-sim` 无渲染模式。
- **许可证**：多为 MIT/BSD/Apache-2.0，但个别项目含非商用条款；二次分发前逐项确认。
- **仿真到实飞**：仿真里“无碰撞”不代表可飞，需留安全距离、限速、失效保护；MPC/规划器的假设常在实机上失效。

---

## 9. 机器可解析版本

同名目录下的 `drone-swarm-refs.json` 与本文件条目一一对应，字段见该文件 `schema`。
