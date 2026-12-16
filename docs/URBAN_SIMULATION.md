# 三维城市仿真的模型与操作约定

## 调度与命令

浏览器与 HTTP 服务共享一个中央 `UrbanSimulationEngine`。命令按输入顺序在下一时步边界执行，因此 HTTP 202 表示已进入命令队列，尚未保证订单准入。待处理命令达到容量上限时立即返回 HTTP 429。实际准入依据等待订单数，高水位停止准入、低水位恢复，已分派订单不占等待队列容量。准入拒绝与 HTTP 命令队列拒绝是两类不同结果。

分派使用既有成本矩阵与求解器选择：`config.solver` 可为 `python`（默认，匈牙利算法）、`greedy`（按代价从小到大贪心匹配）或可选的 `scipy`（需安装 SciPy）、`ortools`（需安装 OR-Tools，使用 CP-SAT 求解最小代价指派）。求解器只改变匹配算法，不改变成本函数、准入、承诺或重分配逻辑。未知取值在创建引擎时抛出 `ValueError`。可选的 OR-Tools 策略通常比匈牙利算法慢，主要用于基准对比。

默认承诺期 24 时步、冷却期 5 时步。承诺到期后，空闲无人机能至少改善两个体素的取客距离时可以交接。停滞订单也可重入队列，但等待队列已满时保留现有归属。订单一旦取客便保持送达责任。服务接受障碍增删并重规划，阻断的已接订单可以持续等待，移除障碍可能恢复推进。没有无限负载下的完成保证。

障碍还可以按未来时步预约：`UrbanSimulationEngine.schedule_obstacles(events)` 接受事件列表，每个事件包含一个大于当前时步的整数 `effective_tick` 以及可选的 `add`/`remove` 体素列表。事件在队列中作为 `obstacle_schedule` 输入排队，并在对应时步的 `_apply` 开始时按输入顺序执行：若 `add` 单元格此时有无人机占用，则跳过整个事件并记录 `obstacles_rejected`；否则先移除后添加，使既有路线失效并记录带 `effective_tick` 的 `obstacles_updated`。规划会在时域内将未来障碍计入时间索引占用，因此无人机在到达该时步前就会避开；路线复用校验与提交前的连续分离保护也使用到达时步的占用。未包含时域内预约事件的会话保持原有规划调用路径。`POST /api/obstacles` 在请求体含整数 `effective_tick` 时改为预约障碍，返回 HTTP 202 与 `status: "obstacle_schedule_queued"`；不含该键时行为不变。快照中的 `scheduled_obstacles` 列出尚未执行的预约事件。回放日志中的 `obstacle_schedule` 输入会按同一时步边界重新预约。

### Extension interfaces

分派策略、三维准入策略与三维机队规划器均通过 `drone_swarm_sim.policies` 中的命名注册表扩展，默认内置 `python`、`greedy`、可选依赖可用时的 `scipy` 与 `ortools`，准入策略 `hysteresis`，以及默认的 `space_time_astar` 与可选的 `prioritized_astar` 机队规划器。自定义实现只替换对应算法，不改变成本矩阵、准入、承诺或重分配逻辑：

```python
from drone_swarm_sim.policies import (
    register_admission_policy, register_assignment_policy, register_fleet_planner,
)

class MyAssignmentPolicy:
    def solve(self, costs, context=None):
        return []  # 返回 (行, 列) 匹配

class MyAdmissionPolicy:
    def decide(self, waiting, limit, resume_at, paused):
        return (False, paused)  # 返回 (是否准入下一订单, 决策后的暂停状态)

class MyFleetPlanner:
    def plan(self, planner, requests, *, horizon, blocked=(), max_expansions=50000,
             blocked_by_tick=None, minimum_separation_m=0., stats=None, heuristic=None):
        return [[start] for start, _ in requests]  # 示例：各机原地等待

register_assignment_policy("my_assignment", MyAssignmentPolicy())
register_admission_policy("my_admission", MyAdmissionPolicy())
register_fleet_planner("my_fleet", MyFleetPlanner())
```

自定义分派策略的 `solve(costs, context)` 可读取只读约定下的 `context` 字典以实现不同的分派准则，内置策略忽略该参数（可选市场/博弈策略除外，见下文风险感知说明）。二维路径（`assign_tasks`）提供的键为 `mode`（`"2d"`）、`grid`、`now`、`idle_drones`、`waiting_tasks`、`unreachable`、`discounts`、`distances`、`rewards`、`priorities`、`deadline_ticks`、`deadlines`、`remaining_ticks`、`late_penalties` 与 `delivery_distances`；三维引擎提供的键为 `mode`（`"3d"`）、`engine`、`tick`、`planner`、`idle_drones`、`orders`、`unreachable`、`urgency_weight`、`distances`、`rewards`、`priorities`、`deadline_ticks`、`deadlines`、`remaining_ticks`、`late_penalties`、`weights` 与 `delivery_distances`。其中 `deadline_ticks` 为相对时步（未设置为 null），`deadlines` 为绝对截止时步，`remaining_ticks` 为相对当前时步的剩余量（可为负），`late_penalties` 为固定罚金，`delivery_distances` 为每个排队订单起点到终点的静态最短路（二维格数/三维静态体素时步数，不可达时为 null）；既有键保持不变。不传 `context` 的旧调用仍按 `None` 工作。

### Market-based dispatch

可选的`auction`与`contract_net`分派策略由`drone_swarm_sim/market.py`提供并注册，只在会话显式选择时启用；未选择其中任一时，默认 `python`/`greedy` 行为、成本矩阵、准入、承诺与重分配逻辑均不变。可用 `python run_session_server.py --solver auction` 或 `--solver contract_net` 选择（离线脚本与`compare_urban_policies.py --policies ...`同理）。

- **Reward**：订单的 `reward` 字段（`add_order(..., reward=...)`，默认 0）参与简单利润模型。取客投标使用 context 中的原始 `distances`（缺失时退回 `costs`）；未启用时限风险时 `profit = reward - pickup bid`，启用时利润会扣除下文保守的预期逾期罚金。`reward > 0` 且利润为负的无人机-任务对视为经济上不可行；`reward == 0` 时不启用利润过滤，保持仅按成本分派。
- **Feedback**：共享的声誉辅助函数读取 context 中 `engine._tasks` 的既有任务历史（只读，不修改引擎）：某无人机无历史时声誉 1.0，否则为其已分配任务中完成数与分配数之比映射到 `0.5 + 0.5 * completed / assigned`。投标按声誉调整，最差声誉最多加价 15%；常量集中在 `market.py`（`MAX_REPUTATION_PENALTY`、`REPUTATION_BASE` 等）便于替换。
- **Auction**：顺序密封投标首价拍卖。等待订单按优先级降序、再按队列顺序处理；每单选择当前空闲且可行无人机中声誉调整后投标最低者（同价按行号），无可行/盈利投标则跳过该单，中标无人机退出后续轮次。
- **Contract net**：迭代合同网。每轮每架剩余空闲无人机最多向一个可行任务投标，选择偏好为利润最高（`reward == 0` 时取最低投标）；每个任务管理者将任务授予其投标者中最低投标者，已授予的无人机与任务退出下一轮；某轮无授予即终止。两者均确定性破平，不重复分配、不返回不可达对，并遵循利润过滤。

这些是受开源示例启发的简化研究实现，未复制其代码：[multi-agent-auction-task-allocation](https://github.com/alizangeneh/multi-agent-auction-task-allocation)、[drone-swarm-coordination](https://github.com/jmcentire/drone-swarm-coordination)、[oulu-wildfire-drones](https://github.com/Arritmic/oulu-wildfire-drones)、[formally-verified-learnable-process-intelligence](https://github.com/pcoz/formally-verified-learnable-process-intelligence)（含多智能体合同网示例）。如需复用其中任何代码，必须另行检查各项目许可证。

使用按时步预约障碍时，自定义三维机队规划器必须接受 `blocked_by_tick` 关键字参数，其值为相对时步到占用体素集合的映射；此时引擎调用规划器会传入 `blocked=()` 与完整的时间索引占用，而默认 `space_time_astar` 规划器已支持该参数。没有时域内预约事件时不会传入该关键字，旧规划器仍可工作。

内置准入策略 `hysteresis` 复现历史行为：等待数达到 `queue_limit` 后暂停准入，等待数降至 `resume_at` 及以下后恢复。自定义准入策略的 `decide(waiting, limit, resume_at, paused)` 返回 `(admit_next_order, paused_after_decision)`，只替换每个订单的准入判断，不改变取消、障碍、任务记录或事件语义。

命令行通过 `--plugin-module`（可重复）在构造服务或运行离线仿真前导入注册模块，随后 `--solver`、`--admission-policy` 与 `--fleet-planner` 接受任意已注册名称：

```powershell
python run_session_server.py --plugin-module my_plugins --solver my_assignment --admission-policy my_admission --fleet-planner my_fleet
python run_simulation.py --plugin-module my_plugins --solver my_assignment
```

会话日志在 `options` 中记录 `fleet_planner` 与 `admission_policy`，配置中记录 `solver`。回放时必须在调用 `from_session_log` 前再次导入同一插件并注册同名策略，否则未知名称会抛出 `ValueError`；旧的、不含 `admission_policy` 键的日志仍使用默认 `hysteresis`。

#### Launcher discovery and extension modules

图形启动器不硬编码策略列表，而是在渲染页面和构建会话命令时读取实时注册表：`drone_swarm_sim.policies` 的分派策略、机队规划器与准入策略，`drone_swarm_sim.trajectory` 的轨迹平滑器（`--trajectory`，默认 `linear`），`drone_swarm_sim.dynamics` 的动力学模型（`--dynamics`，默认 `none`），`drone_swarm_sim.collision` 的碰撞模型（`--collision-model`，默认 `voxel`，当前为 `voxel` 与 `continuous`），`drone_swarm_sim.resources` 的资源模型（`--resource-model`，默认 `none`，内置 `none` 与 `basic`），以及 `drone_swarm_sim.pricing` 的定价模型（`--pricing-model`，默认 `manual`，内置 `manual` 与 `ride_hailing`）。通过 `register_assignment_policy`、`register_fleet_planner`、`register_admission_policy`、`register_trajectory_smoother`、`register_dynamics_model`、`register_resource_model` 或 `register_pricing_model` 新注册的名称会自动出现在启动器下拉中；碰撞模型列表实时读取 `collision_model_names()`，定价模型列表实时读取 `pricing_model_names()`，这些函数新增名称时无需修改启动器。页面为碰撞模型标注“不启用 / 体素”与“连续 AABB”，并说明连续层目前只用于轨迹/物理运动校验，规划器仍基于体素网格。资源模型区域提供载荷容量（kg）、电池容量（Wh）、空载能耗（Wh/m）、载荷能耗系数、电量储备比例（0–1）与静止充电速率（Wh/时步）六个数值输入，分别对应服务端的 `--resource-payload-capacity-kg`、`--resource-battery-capacity-wh`、`--resource-energy-per-meter-wh`、`--resource-payload-energy-factor`、`--resource-battery-reserve-fraction` 与 `--resource-idle-recharge-wh-per-tick`。订单定价区域提供定价模型下拉（默认 `manual` 标注“不启用/手动”）以及基础价、每米价格、每千克重量附加费与每单位优先级附加比例四个数值输入，分别对应服务端的 `--pricing-base-fare`、`--pricing-per-meter`、`--pricing-weight-fee-per-kg` 与 `--pricing-priority-surcharge`；这些输入仅在定价模型非 `manual` 时校验并传给会话服务器，自动定价会用公式计算值覆盖订单传入的 `reward`，二维模式仅支持 `manual`。默认 `voxel`、`none` 与 `manual` 不传任何新参数，保持旧版启动命令与行为不变。`run_launcher.py --plugin-module MODULE` 会在创建启动器服务前导入插件模块，使插件先完成注册。Windows 下项目根目录的 `launch.cmd` 是一键入口（不提供 `.exe` 构建），它优先使用 `.venv\Scripts\python.exe`，并可透传启动器参数。

不属于上述类别、需要独立 CLI 开关的额外模块可通过 `drone_swarm_sim.launcher_modules` 注册，启动器会在“扩展模块”区域渲染复选框并拼接 `flag`/`arg`；`available=False` 的条目显示为禁用并标注“未实现”，选中未实现或未知模块会抛出 `ValueError`：

```python
from drone_swarm_sim.launcher_modules import register_launcher_module

register_launcher_module({
    "id": "my_extra",
    "label": "自定义扩展",
    "description": "向会话服务器传入 --my-extra-flags value。",
    "flag": "--my-extra-flags",
    "arg": "value",
    "available": True,
})
```

该开关必须由 `run_session_server.py` 实际支持；启动器只负责把参数加入子进程命令，不改变仿真算法或服务端默认行为。

### Game-theoretic / stable matching assignment

`stable_matching` 分派策略由 `drone_swarm_sim/game_theory.py` 提供并注册为可选求解器，只在会话显式选择时启用；默认 `python` 行为、成本矩阵、准入、承诺与重分配逻辑均不变。可用 `python run_session_server.py --solver stable_matching` 选择，离线脚本与 `compare_urban_policies.py --policies ...` 同理。注册新分派策略后无需修改 `run_launcher.py`，策略名会自动出现在启动器求解器下拉中。

该策略把空闲无人机与等待任务的一对一分配视为合作式博弈，使用 Gale–Shapley 延迟接受算法（deferred acceptance）求稳定匹配：任务容量为 1，每架无人机最多匹配一个任务，全程没有支付转移。可行边与市场化策略一致：必须可达（低于 `unreachable` 哨兵值）；`reward > 0` 时还须满足 `reward - pickup_distance >= 0`，`reward == 0` 时保持仅按成本分派。

- **无人机偏好**：`priority` 降序（数值越高越优先），然后利润 `reward - pickup_distance` 降序，然后取客距离升序，最后任务 id 升序；上下文未提供任务 id 时退回列号。
- **任务偏好**：取客距离升序，然后无人机 id 升序；上下文未提供无人机 id 时退回行号。本策略不使用声誉调整。
- **算法与输出**：无人机按偏好表依次提出申请，每个任务暂留当前最优申请者并拒绝其余申请者，被拒无人机继续向下一可行任务申请，直到没有可行任务；最终返回按 `(行, 列)` 排序的匹配。

优先级用于表达调度紧急度，利润用于过滤亏损订单，因此二者会影响无人机偏好；当 context 携带截止时间风险数据时，利润会扣除保守的预期逾期罚金（见“风险感知的市场与博弈分派”）。稳定匹配只保证不存在双方都愿意改配的阻塞对，不保证总取客成本最小，也不等同于完整的贝叶斯博弈或 Stackelberg 博弈：模型假设完全信息、无策略性投标、无支付；声誉反馈属于后续集成范围。

算法文献：Gale, D., & Shapley, L. S. (1962), "College Admissions and the Stability of Marriage", *The American Mathematical Monthly*, 69(1), 9–15。本实现受上文列出的开源任务分配/合同网示例启发，未复制其代码；复用其中任何代码前须按各项目许可证另行检查。

## 路径、尺寸与运动

坐标顺序为 `[x, y, z]`。规划节点使用体素索引，场景与运动参数使用米。默认体素 1 米、高度上限 20 米、无人机半径 0.15 米。半径必须为正且不超过半个体素。建筑采用保守轴对齐包围盒，规划时考虑半径净空。

机队使用三维空间时间 A*，预留顶点和反向边，另对同一时步内的两机相对线段解析求最小间距。每个实际提交的运动还经过独立保护，要求中心距至少为两倍半径。失败时保持位置并记录事件。优先级、有限时域与搜索预算使其不具备完备性或全局最优性。

每步只沿一个坐标轴移动一个体素或等待。统一归一化时间采用 `s(u)=10u³−15u⁴+6u⁵`，每个端点的速度和加速度均为零，连接后的运动满足 C2 连续。所有无人机同步使用同一插值，因此解析相对线段检查覆盖整个插值时段。名义速度上限为 2 米/秒、加速度上限为 4 米/秒²。步长为 L 米时，模拟时长至少为 `max(1.875 L / 2, sqrt((10 sqrt(3) / 3) L / 4))`。墙钟 Hz 和页面播放速度仅控制播放推进，不应当作实机速度。

独立的 `/api/urban/plan` 几何路径与圆角平滑预览不带机队连续分离证书。实际会话的机队运动以引擎提交结果为准。这些限制只描述理想模型，未包括飞控、载荷、能源、定位误差或真实飞行安全认证。

独立的 `POST /api/urban/fleet-plan` 接受 1 至 16 条 `requests`，时域 `horizon` 为 1 至 256，沿用 200,000 体素规划体积与 20,000,000 元素工作量上限。该端点只是路径预览，不带订单、会话或实际运动提交语义。

### Prioritized space-time planning

可选的 `prioritized_astar` 机队规划器由 `drone_swarm_sim/prioritized_fleet.py` 的 `plan_fleet_prioritized(...)` 提供，并通过 `drone_swarm_sim.policies` 注册为 `prioritized_astar`。它只在显式选择时启用：`UrbanSimulationEngine(..., fleet_planner="prioritized_astar")`、`python run_session_server.py --fleet-planner prioritized_astar`，或启动器“机队规划器”下拉（名称由注册表实时读取）；默认仍为 `space_time_astar`，默认行为不变。

与默认的“空间时间 A* + 失败后联合重规划”不同，优先规划按输入优先级顺序逐机在 `(voxel, tick)` 时间扩展图上做单机 A*，只对已成功规划的较早路线预留顶点、反向边和连续分离空间，不做联合重规划。失败请求在整个时域内停在起点，其起点在后续规划中对所有时步保留；规划结束后，若已成功的较早路线与任一失败者的静止起点在顶点或连续间距上冲突，则保守丢弃该路线，并把丢弃传播到由此产生的静止起点冲突，直到稳定。返回结果与默认规划器一样是每个请求一条 `horizon+1` 路线或 `None`，可直接作为机队规划器替换项；共享 `max_expansions` 预算按请求确定性分配，失败/丢弃统计沿用 `search_expansions`、`astar_searches`、`astar_failures`、`precheck_rejections`、`budget_exhaustions`、`budget_dropped_routes` 等键，并新增 `prioritized_failures`。

局限：优先规划不保证完备或全局最优；一个请求失败可能使先前成功路线被丢弃，从而产生比默认重规划更保守的结果。它目前是可比较的替代规划器，不会自动替换默认 `space_time_astar`。优先规划的标准文献可参考 Silver, D. (2005), "Cooperative Pathfinding", in *AI Game Programming Wisdom 3*；仓库已列出的开源参考项目（multi-agent-auction-task-allocation、drone-swarm-coordination、oulu-wildfire-drones、formally-verified-learnable-process-intelligence）可作为相关实现背景，未新增未经核实的链接。

### Smooth trajectories

三维会话可选启用以平滑曲线表示每个时步内的连续运动。默认 `linear` 不改变任何既有位置、调度、准入、分派、规划或安全语义；此时不生成曲线，快照 `planner.trajectory` 与会话日志 `options.trajectory` 均记录 `linear`，旧日志缺少该键时按 `linear` 回放。通过 `UrbanSimulationEngine(..., trajectory="catmull_rom")` 或 `python run_session_server.py --trajectory catmull_rom` 可选择内置的向心 Catmull-Rom 曲线；也可通过 `drone_swarm_sim.trajectory` 的 `register_trajectory_smoother` 注册自定义 `sample(previous, start, end, following, *, samples=16)` 实现。

曲线只描述同一时步端点之间的连续表示，端点必须精确等于该时步的起止体素位置；等待（起止相同）保持常数点。引擎在接受前逐点检查静态建筑与当前及到达时步动态障碍的并集（体素浮点坐标以 `floor(value + 0.5)` 取格），并按相同时刻采样检查所有无人机间距不小于两倍半径。任一曲线未通过时，整个时步退回既有直线运动，不发布部分曲线，并累加 `trajectory_fallbacks`；全部通过时在引擎 `last_trajectories` 提供世界坐标采样，服务端 `motion_frames` 的对应无人机条目附加可选 `curve` 列表，并累加 `trajectory_curves`。没有曲线时运动帧与旧格式一致。三维页面沿用同一五次时间缓动在 `curve` 相邻样本间线性插值显示位置与朝向；曲线缺失或格式无效时退回起止点直线插值。此层不取代直线安全保护，也不实现飞行动力学模型；后续动力学模块可在同一平滑曲线表示之上扩展。

### Optional dynamics limits

三维会话可选启用按名称注册的动力学限值模块，默认 `dynamics="none"` 不执行任何额外检查，位置、调度、准入、分派、规划与安全语义完全不变。通过 `UrbanSimulationEngine(..., dynamics="limits", dynamics_max_speed_m_s=2.0, dynamics_max_acceleration_m_s2=4.0)` 或 `python run_session_server.py --dynamics limits --dynamics-max-speed 2.0 --dynamics-max-acceleration 4.0` 选择内置 `limits` 模型。限制值必须为有限正数；快照 `planner` 与会话日志 `options` 记录 `dynamics`、`dynamics_max_speed_m_s` 与 `dynamics_max_acceleration_m_s2`，缺少这些键的旧日志按 `none`、2.0、4.0 回放。也可通过 `drone_swarm_sim.dynamics` 的 `register_dynamics_model` 注册自定义 `check(path, *, duration_s, max_speed_m_s, max_acceleration_m_s2)` 实现，并用 `--plugin-module` 在回放前重新注册。

`limits` 是保守的切向限值保护：对每个时步的世界坐标运动路径（有已接受平滑曲线时用曲线采样，否则用起止直线；等待为单点零长度路径）计算折线长度，并用 `motion.duration_for_limits` 比较该长度在给定速度/加速度上限下所需的最小时步与引擎 `duration_seconds`。检查在直线安全保护与平滑曲线确定之后执行。若任一无人机路径超限：有平滑曲线时先整步退回直线运动并清除该时步曲线（不发布被拒绝的曲线），累加 `dynamics_fallbacks`；若直线路径仍超限，则整队保持原位、清除曲线与路线，发出 `fleet_held`（`reason="dynamics_guard"`），累加 `dynamics_holds`，且最小间距等统计仍按实际提交的静止位置更新。该模型不考虑曲率、姿态、推力或能耗，不是完整刚体动力学模型，也不改变既有连续分离保护与断言。

### Optional continuous collision layer

三维会话可选启用连续世界坐标占用校验层：`UrbanSimulationEngine(..., collision_model="continuous")` 或 `python run_session_server.py --collision-model continuous`。默认 `collision_model="voxel"` 保持所有既有位置、调度、准入、分派、规划与安全语义不变；未知名称在创建引擎时抛出 `ValueError`。快照 `planner.collision_model` 与会话日志 `options.collision_model` 记录该选择，缺少该键的旧日志按 `voxel` 回放，服务端 `motion_frames` 的 `curve` 语义不变。

`drone_swarm_sim.collision.ContinuousSceneMap` 提供独立的世界米制占用查询：场景范围为 `x ∈ [0,width]`、`y ∈ [0,height]`、`z ∈ [0,max_altitude]`，范围外视为占用；建筑按 `x/y/width/depth/height` 构造轴对齐包围盒并按 `clearance_m` 膨胀；动态阻塞体素 `(i,j,k)` 转为世界 AABB `[i*size,(i+1)*size]` 等并按同一净空膨胀。`is_point_free`、`is_segment_free`（精确 slab 线段-AABB 相交，含触碰，带小容差）与 `is_polyline_free` 均接受世界坐标并可传入 `blocked_cells`；非法或非有限的点/线段/多段线与阻塞单元会抛出 `ValueError`。模块还提供 `collision_model_names()` 供未来注册表或启动器使用。

启用连续模式后，引擎在每个时步提交前额外校验实际将提交的运动：对平滑曲线使用其世界坐标采样折线，对直线运动与等待使用起止点折线，均针对建筑 AABB 以及当前时步与到达时步动态阻塞体素集合的并集检查。曲线若仅因连续占用失败，沿用既有整步回退语义：直线通过时退回直线，累加 `trajectory_fallbacks` 与 `continuous_collision_fallbacks`，被拒绝的曲线不计入 `trajectory_curves` 且不发布到 `last_trajectories`；直线同样失败时整队保持原位、清除曲线与路线，发出 `fleet_held`（`reason="continuous_occupancy_guard"`），累加 `continuous_collision_holds`，并沿用实际静止位置重新计算分离断言与最小间距统计。动力学限值检查仍在连续保护与平滑曲线确定之后执行，其回退到直线时使用的直线路径已通过同一连续占用检查。

建筑仍只是保守轴对齐包围盒（与体素规划器一致），会高估实际占用体积；不是原始网格、多边形或旋转体的精确碰撞检测，也不做扫掠体积或真实飞控认证。规划器仍只在体素图上搜索路径，连续层目前只作为已规划运动的提交前安全校验与查询接口，不是连续空间路径规划器；连续规划与几何路径优化属于后续工作。

### Optional payload and battery resources

三维会话可选启用按名称注册的载荷/电池资源层：`UrbanSimulationEngine(..., resource_model="basic")` 或 `python run_session_server.py --resource-model basic`。默认 `resource_model="none"` 不启用资源核算，位置、调度、准入、分派、规划、能量与安全语义均保持旧版行为不变；未知模型名称在创建引擎或服务时抛出 `ValueError`，缺少资源选项的旧日志按 `none` 回放。注册表由 `drone_swarm_sim.resources` 提供：`resource_model_names()`、`get_resource_model(name)`、`register_resource_model(name, model)` 与 `unregister_resource_model(name)`，内置 `none` 与 `basic`。也可通过 `--plugin-module` 在回放前重新注册自定义模型。

`basic` 模型默认参数与对应引擎关键字/CLI 开关如下（校验失败会抛出 `ValueError`）：

| 参数 | 默认值 | 引擎关键字 | CLI 开关 |
| --- | --- | --- | --- |
| 载荷容量 | 5 kg | `resource_payload_capacity_kg` | `--resource-payload-capacity-kg` |
| 电池容量 | 500 Wh | `resource_battery_capacity_wh` | `--resource-battery-capacity-wh` |
| 空载能耗 | 1 Wh/m | `resource_energy_per_meter_wh` | `--resource-energy-per-meter-wh` |
| 载荷能耗系数 | 0.1 /kg | `resource_payload_energy_factor` | `--resource-payload-energy-factor` |
| 派单电量储备比例 | 0.1 | `resource_battery_reserve_fraction` | `--resource-battery-reserve-fraction` |
| 静止充电速率 | 2 Wh/时步 | `resource_idle_recharge_wh_per_tick` | `--resource-idle-recharge-wh-per-tick` |

所有参数必须为有限数（拒绝 bool、NaN 与 inf）；容量、单位距离能耗、载荷系数与充电速率为非负值，储备比例必须在 `[0, 1]`。负载重量 `w` 的移动能耗倍率为 `1 + payload_energy_factor * w`，空载为 1；任务预计能量为取客段空载能量加送达段负载能量，即 `mission_energy = energy_per_meter_wh * (pickup_m + delivery_m * (1 + payload_energy_factor * weight_kg))`，其中取客与送达距离使用米制静态最短路。派单可行性在构建成本矩阵时判定：`weight_kg > payload_capacity_kg` 或 `battery_wh < mission_energy + battery_reserve_fraction * battery_capacity_wh` 的无人机-任务对记为不可达/不可行，所有内置分派策略与插件策略都会跳过，计入 `resource_infeasible_pairs`。订单取客前按空载计能，取客后才按任务 `weight_kg` 计能。

派单可行性仅基于静态估计与储备比例；实际绕行、障碍或等待后的路径可能超出预计能量，因此运行期另有保护。每个时步在轨迹、连续碰撞与动力学保护之后、最终提交前，引擎检查每个实际移动的无人机是否满足 `battery_wh >= step_energy(distance_m, weight_kg)`；任一无人机电量不足时整队安全保持原位，清除已确定的曲线与路线，发出 `fleet_held(reason="resource_guard")`、累加 `resource_holds`，并像其他整队保护一样按静止位置重新计算分离断言与最小间距统计。被保持的时步中静止无人机仍按 `idle_recharge_wh_per_tick` 充电（不超过电池容量），因此电量不足的无人机可先等待充电后恢复；移动无人机按实际提交的移动距离消耗能量，电池不会被扣成负数。充电只发生在静止时步，没有机场/充电桩建模。

启用模型时，快照 `drones[*]` 增加 `battery_wh`、`battery_capacity_wh`、`payload_capacity_kg` 与 `payload_weight_kg`；`planner` 与会话日志 `options` 始终记录 `resource_model` 与上面六个 `resource_*` 设置，旧日志缺少这些键时按 `none` 与默认值回放。订单可选字段 `weight_kg`（默认 `0.0`）必须为有限非负数（拒绝 bool、NaN、inf 与负数），贯穿共享 `Task` 模型、三维 `add_order`、会话输入与 `order_created` 事件、`from_session_log` 回放以及 `POST /api/orders`；省略字段的旧订单、旧请求体与旧日志按 `0.0` 处理。三维引擎会随快照和日志保留任务重量与电池状态，回放确定性不变。

二维兼容性：二维 `SimulationEngine.add_order`、二维日志/事件回放与共享 `Task` 也接受并保存 `weight_kg`，但本层不在二维模式执行载荷/电池约束；`POST /api/orders` 在二维模式同样原样保存该字段。`create_server(..., mode="2d", resource_model=<非 none>)` 会抛出明确 `ValueError`，二维行为仅支持 `resource_model="none"`。

示例：

```powershell
python run_session_server.py --resource-model basic
python run_session_server.py --resource-model basic --resource-payload-capacity-kg 3 --resource-battery-capacity-wh 200 --resource-energy-per-meter-wh 1.2 --resource-payload-energy-factor 0.15 --resource-battery-reserve-fraction 0.2 --resource-idle-recharge-wh-per-tick 4
```

```json
POST /api/orders
{
  "origin": [0, 0, 0],
  "destination": [3, 0, 0],
  "weight_kg": 1.5
}
```

当前限制：所有无人机共享同一组引擎级容量/能耗配置，暂不支持按无人机异构的载荷或电池配置；不模拟电池化学、温度、老化、充电曲线、风、海拔或速度对能耗的影响；仅静止充电，不支持移动充电或基础设施；只对已提交的逐时步移动核算能耗，不预留返航或额外安全裕度（派单储备比例是唯一的估计裕度）；该层不是飞行安全认证模型。

### Optional ride-hailing order pricing

三维会话可选启用按名称注册的订单定价层：`UrbanSimulationEngine(..., pricing_model="ride_hailing")` 或 `python run_session_server.py --pricing-model ride_hailing`。默认 `pricing_model="manual"` 不改变旧行为：`add_order` 直接使用调用方提供的 `reward`（缺省 0.0），调度、准入、分派、规划与安全语义均保持旧版行为不变。未知模型名称或无效设置会在创建引擎或服务时抛出 `ValueError`；旧会话日志缺少定价字段时按 `manual` 与默认参数回放。注册表由 `drone_swarm_sim.pricing` 提供：`pricing_model_names()`、`get_pricing_model(name)`、`register_pricing_model(name, model)`、`unregister_pricing_model(name)`，内置 `manual` 与 `ride_hailing`；自定义模型需提供 `quote(delivery_distance_m, weight_kg, priority, supplied_reward=0.0)`，也可通过 `--plugin-module` 在回放前重新注册。预设模型 `manual` 返回调用方传入的 `reward`；`ride_hailing` 使用简化网约车式报价，二者均无状态、确定性且不修改引擎状态。图形启动器同样实时读取该注册表，提供定价模型下拉与四个 `pricing_*` 数值输入；默认 `manual` 时不传任何定价参数，新注册的模型刷新页面后会自动出现。

`ride_hailing` 默认参数与对应引擎关键字/CLI 开关如下（校验失败会抛出 `ValueError`）：

| 参数 | 默认值 | 引擎关键字 | CLI 开关 |
| --- | --- | --- | --- |
| 基础价 | 5.0 | `pricing_base_fare` | `--pricing-base-fare` |
| 每米价格 | 0.2 | `pricing_per_meter` | `--pricing-per-meter` |
| 每千克重量附加费 | 2.0 | `pricing_weight_fee_per_kg` | `--pricing-weight-fee-per-kg` |
| 每单位优先级附加比例 | 0.2 | `pricing_priority_surcharge` | `--pricing-priority-surcharge` |

所有参数必须为有限非负数（拒绝 bool、NaN、inf 与负数）。报价公式为：

```text
reward = max(0, (base_fare + per_meter * delivery_distance_m
                 + weight_fee_per_kg * weight_kg)
                * (1 + priority_surcharge * priority))
```

其中 `delivery_distance_m` 是订单送达段起点 `origin` 到终点 `destination` 的静态最短路径长度（体素最短距离乘以 `voxel_size_m`，单位米），不考虑取货段、动态障碍绕行或等待；`weight_kg` 必须为有限非负数（与资源层共用校验）；`priority` 在 `ride_hailing` 报价中必须为非负整数。结果直接返回 Python `float`，本层不做四舍五入，序列化时由调用方边界决定。`ride_hailing` 忽略调用方传入的 `reward`，`manual` 则忽略距离/重量/优先级并使用传入值。

三维 `add_order` 在 `pricing_model` 非 `manual` 时，于入队前按上述静态送达距离与订单重量、优先级计算 `reward`，并覆盖调用方提供的值；端点仍需通过原有的空闲/静态可达校验，静态不可达时按既有逻辑抛出 `ValueError`。`manual` 模式下调用方提供的 `reward` 校验与行为完全不变。会话输入记录实际生效的 `reward`（自动模式下为计算值），`pending_orders`、订单快照与 `result()`/`revenue` 显示同一最终值；本轮不新增事件。`planner` 与会话日志 `options` 始终记录 `pricing_model` 与四个 `pricing_*` 设置，`from_session_log` 重放时恢复模型与设置；旧日志缺少这些键时按 `manual` 与默认值处理，输入中的 `reward` 会被原样使用/校验。自动定价日志中若移除定价选项，会按 `manual` 使用已记录的（计算后）`reward` 回放，结果保持一致。

`POST /api/orders` 继续接受 `reward`、`weight_kg` 与 `priority`，旧请求体与默认 `manual` 模式的响应行为不变；当服务以非 `manual` 模型启动时，成功响应额外回显 `pricing_model` 与自动计算后的 `reward`。服务端 `create_server` 接受 `pricing_model` 与四个 `pricing_*` 参数并校验后传给三维引擎；二维模式未实现该定价层，`create_server(..., mode="2d", pricing_model=<非 manual>)` 会抛出明确 `ValueError`，CLI 在二维模式下使用非 `manual` 模型同样失败而不是静默忽略。

#### 报价 API 与浏览器“自动报价”

引擎新增只读的 `UrbanSimulationEngine.quote_order(origin, destination, *, weight_kg=0.0, priority=0)`：它按与 `add_order` 相同的端点空闲/越界、静态可达、重量与优先级校验计算报价，不创建订单、不写入会话输入/事件、不推进时步、不改变订单或统计。自动定价时返回：

```json
{
  "pricing_model": "ride_hailing",
  "reward": 12.3,
  "delivery_distance_m": 3.0,
  "weight_kg": 2.0,
  "priority": 1,
  "manual": false
}
```

其中 `delivery_distance_m` 是与 `add_order` 共用的静态最短送达段距离（体素最短距离乘以 `voxel_size_m`），`reward` 与随后用相同参数调用 `add_order` 时实际生效的值一致。手动定价（`manual`）下没有自动报价：该调用返回 `reward: null` 与 `manual: true`，但仍给出 `delivery_distance_m`；`add_order` 仍只使用调用方提供的 `reward`，行为不变。报价不要求也不读取 `reward`、`task_id`、时限或罚金字段。

三维服务新增 `POST /api/quote`，请求体使用与 `/api/orders` 相同的 `origin`、`destination`、`weight_kg` 与 `priority` 解析/校验规则。自动定价成功时返回 `200` 与上述报价 JSON；手动定价时返回 `409`，响应包含 `pricing_model: "manual"`、`manual: true`、`reward: null`、`delivery_distance_m`、`error` 中文提示与 `code: "pricing_manual"`，而不是未处理的异常。二维模式下该接口返回 `400`，错误信息说明报价仅支持三维模式（`order quotes require 3d mode`）。与其他 `/api/*` 端点一致，本服务不提供鉴权或 CSRF 机制，应仅绑定回环地址使用；报价请求只读，不会创建订单或影响排队。

浏览器会话页在订单表单收益输入附近新增“自动报价”按钮（`#quote`）。点击后使用当前取货点/配送点、`weight_kg` 与 `priority` 调用 `POST /api/quote`，将返回的 `reward` 填入收益输入框，并在消息区显示收益、送达距离与定价模型。页面根据 `state.planner.pricing_model` 刷新按钮状态：手动定价时禁用按钮并提示需手填收益，二维模式禁用，接口返回 `409` 且 `code: "pricing_manual"` 时也提示自动报价不可用；这些情况都不会阻止或改变订单提交。原有收益、时限、罚金、重量字段与手动提交行为保持不变。

示例：

```powershell
python run_session_server.py --pricing-model ride_hailing
python run_session_server.py --pricing-model ride_hailing --pricing-base-fare 3 --pricing-per-meter 0.5 --pricing-weight-fee-per-kg 1.5 --pricing-priority-surcharge 0.4
```

```json
POST /api/orders
{
  "origin": [0, 0, 0],
  "destination": [3, 0, 0],
  "priority": 1,
  "weight_kg": 2.0
}
```

当前限制：这是用于实验的简化 Didi 式报价，不是真实市场出清模型；只按送达段静态距离、重量与优先级计价，不计取货段、实际绕行、等待/完成时间、拥堵、时段、天气、动态加价（surge）、供需竞争、竞价、补贴或用户支付意愿，也不参与匹配决策；价格与调度策略解耦，仅影响订单 `reward`/收益统计。会话浏览器页面（`city.js`/`service_ui.html`）只提供“自动报价”按钮与手动定价/二维模式禁用提示，不提供定价模型或参数设置；定价模型选择与参数配置仍仅通过命令行和图形启动器表单提供。二维引擎与二维服务不支持自动报价接口。

## 订单时限与罚金

二维会话引擎、二维离线 `run_simulation` 与三维 `UrbanSimulationEngine` 的订单均可选携带以下字段；`Task` 中默认值在括号内：

| 字段 | 含义 |
| --- | --- |
| `deadline_ticks`（`None`） | 相对 `arrival_time` 的截止时步，非负整数或 null；`None` 表示无截止时间 |
| `late_penalty`（`0.0`） | 固定逾期罚金，有限非负数；大于 0 时必须提供 `deadline_ticks` |
| `penalty_applied`（`0.0`） | 已收取罚金金额，由引擎写入，每单最多一次 |
| `penalty_reason`（`None`） | 收取原因：`late_completion` 或 `expired` |

`deadline_ticks` 必须是非负整数（拒绝 bool、float 与负数），`late_penalty` 必须是有限非负数（拒绝 bool、NaN、inf 与负数）；正罚金缺少截止时间会抛出 `ValueError`。`add_order(..., deadline_ticks=None, late_penalty=0.0)` 校验并排队这两个字段；`POST /api/orders` 接受同名可选字段。省略字段的旧订单与旧日志按 `None`/`0.0` 回放，默认行为与旧版一致。

时限语义：完成或过期时刻恰好等于 `arrival_time + deadline_ticks` 视为按时，严格晚于截止时步才算逾期。订单完成时若逾期，收取 `late_penalty` 并设置 `penalty_reason="late_completion"`；等待订单过期时若已逾期，收取同一罚金并设置 `penalty_reason="expired"`；取消与拒绝不自动收取。`apply_timeout_penalty` 等共享逻辑保证已收费订单不会重复收费，并在收费时发出 `order_penalized` 事件，包含 `task_id`、`amount` 与 `reason`。二维 `order_created` 事件、输入日志以及三维会话日志的订单输入均记录时限/罚金设置，`from_session_log`、二维 `from_event_log` 与离线请求路径会保留它们。

指标（二维会话 `result()`、三维 `result()`/快照 `summary` 与二维离线 `summary`）新增：

- `revenue`：已完成订单的 `reward` 之和（毛收入）；未完成、取消、拒绝或过期订单不计入。
- `penalties`：全部订单 `penalty_applied` 之和，包含完成逾期与过期逾期。
- `net_profit`：`revenue - penalties`。
- `late_completed_tasks`：完成时刻晚于自己截止时间的已完成订单数。
- `penalized_tasks`：`penalty_applied > 0` 的订单数。

`reward=0` 保持中性，不额外产生费用。请求示例：

```json
POST /api/orders
{
  "origin": [0, 0, 0],
  "destination": [1, 0, 0],
  "reward": 5.0,
  "deadline_ticks": 10,
  "late_penalty": 2.0
}
```

未提供新字段的请求体、响应与旧会话日志保持原有语义；提供时订单响应会回显 `deadline_ticks` 与 `late_penalty`。当前限制：罚金为一次性固定金额，不按超时时步累计；不改变准入、承诺与重分配逻辑；默认 `python`/`greedy`/`scipy`/`ortools` 分派策略仍不读取时限风险（context 中的时限/罚金数据仅由下文可选市场与博弈分派策略使用）；本轮未增加页面表单字段。

### 风险感知的市场与博弈分派

可选的市场策略 `auction`、`contract_net` 与博弈策略 `stable_matching` 会把订单截止时间与逾期罚金纳入分派可行性/利润，而不只用于事后指标。二维与三维分派 context 均新增 `delivery_distances`（见上节），`market.py` 提供共享辅助函数 `expected_late_penalty`、`expected_penalty_matrix` 与 `effective_rewards`，为每个（无人机行，任务列）计算风险：

1. **估计任务时长**：`pickup_distance + delivery_distance`，两者均为静态最短路（二维为格数，三维为静态体素时步数）。
2. **预期逾期罚金**：当该订单的 `late_penalty > 0`、`remaining_ticks` 有效且估计时长**严格大于**剩余截止时步时，预期罚金为 `late_penalty`；估计时长恰好等于剩余时步视为按时，预期罚金为 0（与 `is_task_late` 的严格边界一致）。`remaining_ticks` 为负时任何非负估计时长都会产生罚金。
3. **有效奖励/可行性**：`effective_reward = reward - expected_penalty`；`reward > 0` 的可行边要求 `reward - expected_penalty - pickup_distance >= 0`，`reward == 0` 保持旧版仅按成本分派（不施加罚金过滤）。`auction` 用该可行性筛选候选（仍按优先级与最低投标选择），`contract_net` 与 `stable_matching` 的利润排序使用有效奖励。
4. **缺失数据与向后兼容**：订单没有截止时间/罚金，或 context 缺少 `delivery_distances`、`remaining_ticks`、`late_penalties`，或距离不可达、为 null/无效时，预期罚金为 0，策略选择与旧版完全一致；不会因缺少字段而报错。

近似与局限：该模型只用静态最短路估计任务时长，不考虑交通、排队、等待、重分配/交接延迟、绕行或时间不确定性，也不按超时时步累计罚金；它不声称能精确预测实际送达时间或是否逾期，只是保守的决策筛选与利润修正。风险逻辑仅覆盖 `auction`、`contract_net` 与 `stable_matching` 三个可选策略；`python`、`greedy`、`scipy`、`ortools` 求解器以及成本矩阵、准入、承诺与重分配逻辑均保持不变。

## 指标定义

以下为三维快照 `summary` 中的键。时间指标的单位是仿真时步。

| 键 | 定义 |
| --- | --- |
| `response_time_avg` | 订单到达至取客时间的均值，包含已取客但尚未送达订单。无样本为 null |
| `response_time_p95` | 相同样本的最近秩 95% 分位数。无样本为 null |
| `completion_rate` | 已完成订单 / 已准入订单。取消和未完成的已准入订单仍在分母，无准入时为 0 |
| `admission_rate` | 已准入订单 / 引擎已登记订单，无订单时为 0。HTTP 队列外被 429 拒绝的命令不属于已登记订单 |
| `path_efficiency` | 已完成订单各段静态最短接驾距离与静态最短送达距离之和 / 这些订单实际移动距离之和。每次分配形成一段接驾，起点为分配时无人机位置，终点为释放归属时的实际位置或最终取客点。等待不累计移动距离，未完成订单不进入此比值。零实际距离且有完成订单为 1，否则无样本为 null |
| `minimum_separation_m` | 会话记录的全时步解析最小机间距，单位米 |
| `busy_utilization` | 累计有订单的无人机时步 / 总无人机时步 |
| `trajectory_conflicts` | 连续分离冲突计数的兼容键，不代表任务最终一定完成 |
| `revenue` | 已完成订单 `reward` 之和（毛收入） |
| `penalties` | 全部订单 `penalty_applied` 之和，包含完成逾期与过期逾期 |
| `net_profit` | `revenue - penalties` |
| `late_completed_tasks` | 完成时刻晚于截止时间的已完成订单数 |
| `penalized_tasks` | `penalty_applied > 0` 的订单数 |

评价时同时查看准入、取消、拒绝、剩余订单、搜索失败与安全保持，避免仅用准入完成率衡量总需求服务效果。路径基线按实际接驾交接分段计算静态最短距离，停滞后释放也在实际位置结算，原地等待贡献零距离。每段基线不超过该段实际飞行距离，因此有样本时比值位于 [0, 1]，无需截断。该基线不代表动态阻挡下能达到的最优路径。

## 同步、日志与回放

`GET /api/state` 获取快照，`GET /api/events?after=N&epoch=E` 拉取事件，`GET /api/stream` 返回有限批次 SSE。SSE 支持 `Last-Event-ID` 的 `epoch:seq` 格式。重置使 epoch 递增，客户端应丢弃旧游标。它采用有限响应后重连，页面也保留约 200 毫秒轮询更新，不是无限挂起的广播连接。

界面可下载会话 JSON，`GET /api/session` 也返回包含场景、初态、配置、选项与输入时刻的日志。在项目目录按以下方式复现，文件名按实际下载文件调整。

```python
import json
from pathlib import Path
from drone_swarm_sim.urban_session import UrbanSimulationEngine

log = json.loads(Path('session.json').read_text(encoding='utf-8'))
engine = UrbanSimulationEngine.from_session_log(log)
snapshot = engine.snapshot()
print(snapshot['tick'], snapshot['summary'])
```

## 数据与复现实验

`python scripts/prepare_city_data.py` 校验随项目保存的原始 OSM 响应后离线重建样本。源自固定提交的 osmtogeojson 测试夹具，时间戳为 2014-03-13，包含 3 个完整建筑轮廓，明确舍弃 6 个缺节点建筑。高度全部假定 9 米，5 个起降点为合成。投影使用局部等距圆柱近似，范围很小，不能当作测绘成果。原始多边形用于显示，保守包围盒用于碰撞。源 URL、SHA-256、日期与假设在 `source_city_provenance.json`，选择结果在 `source_city_import.json`。保留 ODbL 署名与适用的衍生数据库义务，详见 [第三方声明](../THIRD_PARTY_NOTICES.md)。

### CityJSON / 3DBAG 导入

`drone_swarm_sim/cityjson.py` 提供可复用的 CityJSON 导入器，既接受标准 CityJSON 文档（顶层 `type: "CityJSON"`、`CityObjects`、`vertices` 与可选 `transform`），也接受 3DBAG 的 OGC API FeatureCollection 包装（`features` 内含 `CityObjects`/`vertices`，`metadata` 内含 `transform`/`type`/`version`）。`is_cityjson_data` 识别 CityJSON 家族数据；`cityjson_to_scene` 返回确定性的 `(scene_dict, provenance)`；`scene_from_cityjson` 或 `load_cityjson_scene` 返回通过 `UrbanScene` 校验的场景，并默认生成合成起降点。`run_session_server.py` 的 `--scene` 可直接加载 CityJSON 文件，仍使用 `--voxel-size` 与 `--max-altitude`；`run_launcher.py` 的自定义场景路径也接受这类文件（例如 3DBAG 包装 `scenarios/delft_raw.json`）。

```powershell
python run_session_server.py --scene scenarios/delft_raw.json --voxel-size 5 --max-altitude 50
python run_session_server.py --scene scenarios/my_city.city.json --voxel-size 1 --max-altitude 50
```

`scripts/prepare_delft.py` 复用同一导入器，仅固定 3DBAG 源文件校验和、来源与检索信息，且保持 `scenarios/delft.json` 和 `scenarios/delft_provenance.json` 的字节输出不变。二维入口 `drone_swarm_sim/main.py --scenario` 仍只接受二维网格场景；CityJSON 与 UrbanScene 文件会提示改用 `run_session_server.py --scene`。

第二个真实 3DBAG 区域为 `scenarios/delft_84300.json`：它来自 bbox `84300,446850,84360,446925` 的选定 API 响应，包含 19 个 Building 与 19 个 BuildingPart，局部场景尺寸为 106.28 m × 160.207 m，推荐 5 m 体素与 50 m 高度。运行 `python scripts/prepare_delft_84300.py` 可从逐字节保存的 `scenarios/delft_84300_raw.json` 离线重建场景与 `scenarios/delft_84300_provenance.json`；脚本先校验固定 SHA-256，来源 URL 取自原始响应的 `self` 链接。该响应是无下一页链接的选定 API 包围盒切片，只包含返回的 19 个建筑，不是完整城市测量或当前城市实况；既有 `scenarios/delft.json` 与 `scripts/prepare_delft.py` 保持不变，3DBAG 的 CC BY 4.0 署名与许可要求见 [第三方声明](../THIRD_PARTY_NOTICES.md)。

限制与假设：

- 仅导入 `Building` 的 LoD0 足迹，以及 `Building`/`BuildingPart` 的 LoD2.2 `Solid`（也接受 `MultiSurface`/`CompositeSurface`）面；其他 LoD 与几何类型被忽略。没有网格面但存在高度属性（3DBAG 的 `b3_h_dak_max - b3_h_maaiveld`，或通用 `height`/`measured_height`）时保留足迹并令 `roof_faces` 为空；缺少足迹，或既无网格又无高度属性时抛出 `ValueError`。
- 直接应用 CityJSON 声明的 `transform`（scale/translate），不做经纬度重投影；每个建筑网格最低 Z 归一化为 0，并独立放在局部平地，不模拟地形与绝对高程差。
- 碰撞体仍为保守轴对齐包围盒（AABB），会高估占用体积；`footprint`、`footprint_polygons` 与 `roof_faces` 保留源多边形环（含洞）仅用于显示和检查，不参与占用判定。
- 高度取网格 Z 跨度与可用高度属性估计的较大值，属于保守近似；起降点与配送为合成仿真假设，不是测绘或航空导航数据。
- 署名与许可证义务属于数据源。3DBAG 响应会自动记录 `CC BY 4.0` 的署名与许可 URL；其他 CityJSON 源在未显式提供 attribution/license 时不会被误标为 3DBAG，使用时须自行保留其来源、署名和许可证信息并遵守适用条款。详见 [第三方声明](../THIRD_PARTY_NOTICES.md)。

测试和基准命令见 [主说明](../README.md)。基准报告记录参数和本机耗时，不能证明所有城市、机队规模或随机种子均无冲突并最终完成。服务属于本地单用户研究工具，无生产认证与访问控制。

同一输入轨迹的分派策略对比使用 `python compare_urban_policies.py`：该脚本以同一种子生成一条订单轨迹，在相同场景、机队与配置下分别运行 `python`、`greedy` 与可选 `scipy`、`ortools`，校验各策略的输入订单事件一致，并输出 `outputs/urban_policy_comparison.json` 与 `.md`；未安装 SciPy 时仅跳过 `scipy` 策略并记录原因，未安装 OR-Tools 时仅跳过 `ortools` 策略并记录原因。

更完整的策略/规划器/特征对比使用 `python compare_urban_strategies.py`：脚本在真实城市场景 `scenarios/source_city.json`（默认 5 m 体素 / 150 m 高度）与 `scenarios/delft.json`（默认 5 m / 50 m）上，为每个实验组生成一条含 `priority`、`reward`、`weight_kg`、`deadline_ticks` 与 `late_penalty` 的确定性共享订单轨迹，并比较：

- 全部分派策略：`python`、`greedy`、`auction`、`contract_net`、`stable_matching`，以及可导入的 `scipy`/`ortools`（不可用时记录跳过原因）；
- 两个已注册机队规划器：`space_time_astar` 与 `prioritized_astar`（固定分派策略）；
- 特征预设：基线、`basic` 资源模型、`ride_hailing` 定价与截止时步/罚金风险。资源/定价预设保持分派策略不变；由于只有可选市场/博弈分派策略读取截止风险，风险预设显式切换到风险感知求解器。

每组内场景、机队、订单轨迹与其他配置保持不变，只改变所列组件；报告包含输入轨迹 SHA-256、组内同轨迹校验、完成/生成订单、完成率、收入、罚金、净利、逾期与受罚订单、`resource_holds`、安全相关字段、路线/搜索失败以及本机每时步 p95/max 耗时，写入 `outputs/urban_strategy_comparison.json` 与 `.md`。默认对每个场景验证一条会话日志回放，可用 `--no-verify-replay` 关闭。限制：每组只有一条确定性轨迹（可用 `--seeds` 增加种子）；耗时是本机局部观测而非性能保证；资源与定价为简化研究模型；报告不改变任何模拟默认值或算法。可选 `--scenes`、`--ticks`、`--orders`、`--drones`、`--assignment-policies`、`--fleet-planners`、`--no-features` 等参数。
