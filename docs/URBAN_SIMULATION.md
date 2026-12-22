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

图形启动器不硬编码策略列表，而是在渲染页面和构建会话命令时读取实时注册表：`drone_swarm_sim.policies` 的分派策略、机队规划器与准入策略，`drone_swarm_sim.trajectory` 的轨迹平滑器（`--trajectory`，默认 `linear`），`drone_swarm_sim.dynamics` 的动力学模型（`--dynamics`，默认 `none`），`drone_swarm_sim.collision` 的碰撞模型（`--collision-model`，默认 `voxel`，当前为 `voxel` 与 `continuous`），`drone_swarm_sim.resources` 的资源模型（`--resource-model`，默认 `none`，内置 `none` 与 `basic`），以及 `drone_swarm_sim.pricing` 的定价模型（`--pricing-model`，默认 `manual`，内置 `manual` 与 `ride_hailing`）。通过 `register_assignment_policy`、`register_fleet_planner`、`register_admission_policy`、`register_trajectory_smoother`、`register_dynamics_model`、`register_resource_model` 或 `register_pricing_model` 新注册的名称会自动出现在启动器下拉中；碰撞模型列表实时读取 `collision_model_names()`，定价模型列表实时读取 `pricing_model_names()`，这些函数新增名称时无需修改启动器。页面为碰撞模型标注“不启用 / 体素”与“连续 AABB”，并说明连续层目前只用于轨迹/物理运动校验，规划器仍基于体素网格。资源模型区域提供载荷容量（kg）、电池容量（Wh）、空载能耗（Wh/m）、载荷能耗系数、电量储备比例（0–1）与静止充电速率（Wh/时步）六个数值输入，分别对应服务端的 `--resource-payload-capacity-kg`、`--resource-battery-capacity-wh`、`--resource-energy-per-meter-wh`、`--resource-payload-energy-factor`、`--resource-battery-reserve-fraction` 与 `--resource-idle-recharge-wh-per-tick`。订单定价区域提供定价模型下拉（默认 `manual` 标注“不启用/手动”）以及基础价、每米价格、每千克重量附加费与每单位优先级附加比例四个数值输入，分别对应服务端的 `--pricing-base-fare`、`--pricing-per-meter`、`--pricing-weight-fee-per-kg` 与 `--pricing-priority-surcharge`；这些输入仅在定价模型非 `manual` 时校验并传给会话服务器，自动定价会用公式计算值覆盖订单传入的 `reward`，二维模式仅支持 `manual`。碰撞模型默认 `voxel`、资源模型默认 `none`、定价模型默认 `manual`，选择这些默认项时不传对应新参数；3D 默认地图模式现为连续地图，详见下文。`run_launcher.py --plugin-module MODULE` 会在创建启动器服务前导入插件模块，使插件先完成注册。Windows 下项目根目录的 `launch.cmd` 是一键入口（不提供 `.exe` 构建），它优先使用 `.venv\Scripts\python.exe`，并可透传启动器参数。

地图模式与旧版体素兼容：启动器新增“地图模式”下拉，3D 默认 `continuous`（连续地图，世界米制坐标），`voxel` 为旧版体素兼容选项；2D 模式仅支持 `voxel`，显式提交 2D + `continuous` 会被 `build_command` 拒绝。默认 3D 启动命令显式传入 `--map-mode continuous`，不会传入连续服务拒绝的体素专用参数（`--voxel-size`）；非默认的 `--trajectory`、`--dynamics` 以及非默认动力学限值（`--dynamics-max-speed`、`--dynamics-max-acceleration`）在连续模式下也会传给服务。输入机队规划器切换、准入策略切换或不受支持的碰撞模型时，启动器在启动前以明确的 `ValueError` 拒绝。连续模式下页面禁用并提示体素尺寸、机队规划器、准入策略与碰撞模型切换，但轨迹平滑器与动力学模型可选；场景推荐只自动填入最大高度与推荐无人机数量，不套用体素尺寸推荐，因此默认连续模式选择 `source_city.json` 等含体素推荐值的场景不会触发服务端拒绝。显式选择 `voxel` 时保留体素尺寸、轨迹/动力学与规划器切换等旧版行为，并继续保留 3D 体积 200000 体素上限检查。连续地图参数区域提供 `tick_seconds`（`--tick-seconds`，默认 1.0）、`max_speed_m_s`（`--max-speed`，默认 2.0）、`dynamics_max_speed_m_s`（`--dynamics-max-speed`，默认 2.0）、`dynamics_max_acceleration_m_s2`（`--dynamics-max-acceleration`，默认 4.0）、`planner_sample_count`（`--planner-sample-count`，默认 384）、`planner_seed`（`--planner-seed`，默认 0）与可选 `planning_horizon`（`--planning-horizon`，留空使用服务端默认），仅在 `continuous` 模式且取值非默认时传入，并要求时步/速度/动力学限值为有限正数、采样数为非负整数、随机种子为整数、规划时域为正整数。`voxel`/2D 模式下这些输入禁用且不会提交。为兼容旧版程序化调用，未显式提供 `map_mode` 但传入非默认体素尺寸或机队规划器时仍按 `voxel` 模式构建命令；网页表单始终显式提交 `map_mode`。

启动器“运营与结算（连续地图）”区域（仅启动器表单，不代表浏览器会话页面新增面板）提供以下可选控件，仅在 `continuous` 3D 模式启用，`voxel`/2D 模式下禁用并在 `build_command` 中拒绝非默认值：

- **设施/充电与 pad 容量**：`facility_model` 下拉从 `facility_model_names()` 读取（默认 `none` 不启用设施/充电，`basic` 启用），非 `none` 时传入 `--facility-model <名称>`；`pad_capacity` 是正整数输入（默认 1，未显式声明 `capacity` 的场景 pad 使用该默认槽位数），非默认时传入 `--pad-capacity N`。`pad_capacity` 非法（0、负数、小数、bool 或非数字文本）在启动前以 `ValueError` 拒绝。
- **应急模型**：`emergency_model` 下拉从 `emergency_model_names()` 读取（默认 `none`，`basic` 为低电量应急返航/备降），非 `none` 时传入 `--emergency-model <名称>`。本地校验 `basic` 的前置条件：`resource_model` 必须非 `none`，且 `facility_model` 必须为 `basic`；不满足时给出明确的 `ValueError`，不会启动会话。
- **结算/成本模型与费率**：`settlement_model` 下拉从结算模型名称（`SETTLEMENT_MODEL_NAMES`，`none`/`basic`）读取，默认 `none` 不启用；选择非 `none` 时传入 `--settlement-model <名称>` 以及全部八项费率参数。八个数值输入及其默认值来自 `DEFAULT_SETTLEMENT_RATES`：`settlement_energy_per_meter`（`--settlement-energy-per-meter`，默认 0.002）、`settlement_battery_depreciation_per_meter`（`--settlement-battery-depreciation-per-meter`，默认 0.001）、`settlement_charging_fee_per_order`（`--settlement-charging-fee-per-order`，默认 0.25）、`settlement_maintenance_fee_per_order`（`--settlement-maintenance-fee-per-order`，默认 0.30）、`settlement_pad_fee_per_order`（`--settlement-pad-fee-per-order`，默认 0.20）、`settlement_insurance_fee_per_order`（`--settlement-insurance-fee-per-order`，默认 0.10）、`settlement_labor_fee_per_order`（`--settlement-labor-fee-per-order`，默认 0.40）与 `settlement_commission_rate`（`--settlement-commission-rate`，默认 0.15）。费率必须是有限非负数，`commission_rate` 还必须在 `[0, 1]`；非法值在启动前以 `ValueError` 拒绝。结算模型为 `none` 时八项费率不校验也不传入；因此默认 `none` 与旧版命令不产生任何 `--settlement-*` 参数。
- **无人机 profile JSON 文件**：可选文本输入 `drone_profiles_file` 对应 `--drone-profiles-file <路径>`，仅在连续 3D 模式且 `resource_model` 非 `none` 时允许，否则在启动前以明确的 `ValueError` 拒绝。相对路径相对于启动器项目根目录；启动器会校验文件存在、可读、为有效 JSON 且顶层是 JSON 列表、每个元素是 JSON 对象，缺失或格式错误时在表单提交/构建命令阶段报告。完整格式与服务端校验见下文“连续三维引擎的异构无人机资源配置”：列表顺序对应无人机编号，元素数必须等于 `--drones`；每个对象可覆盖六个 `resource_*` 设置（`payload_capacity_kg`、`battery_capacity_wh`、`energy_per_meter_wh`、`payload_energy_factor`、`battery_reserve_fraction`、`idle_recharge_wh_per_tick`）并可选字符串 `label`，省略字段继承资源模型参数，未知字段、字段取值和元素数量由会话服务器在启动时进一步校验并报错。

这些新控件在默认值下不改变启动命令：默认连续命令不包含上述任何新参数，旧版 `voxel`/2D 的默认命令也保持不变。启动器只负责组织参数，不实现设施、应急、结算或异构资源算法，也不新增浏览器会话页面面板；生命周期与动态障碍 API 不在此区域接入。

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

### Continuous path planner and sequential fleet scheduling

`drone_swarm_sim/continuous_planner.py` 提供独立的连续空间路径规划器 `ContinuousPathPlanner`：输入输出均为世界米制坐标，碰撞查询使用 `ContinuousSceneMap`，路由不需要体素网格或按体素尺寸采样。该模块已被连续会话引擎使用，但**尚未接入**旧 `UrbanSimulationEngine` 的默认体素规划路径；默认三维引擎仍使用体素规划器，所有默认行为保持不变。

```python
from drone_swarm_sim.continuous_planner import ContinuousPathPlanner

planner = ContinuousPathPlanner(
    scene, max_altitude_m=20, clearance_m=0.2,
    sample_count=384, neighbor_count=12, seed=0, max_expansions=20000)
path = planner.plan((0.5, 0.5, 2.0), (10.0, 13.5, 2.0))  # 世界坐标折线或 None
routes = planner.plan_fleet(
    [((0.5, 0.5, 2.0), (10.0, 13.5, 2.0))],
    horizon=64, max_step_m=1.0, minimum_separation_m=0.5)
```

- **静态路线图（PRM/可见性图）**：构造时用确定性 Halton 低差异序列（基 2、3、5，并由 `seed` 派生 Cranley-Patterson 偏移）生成自由空间样本，加入 `scene.pads` 中的自由起降点，过滤掉被占用的点；随后在均匀空间哈希上寻找每个节点最近的可见邻居（欧氏距离排序、节点索引破平），仅当 `is_segment_free` 通过时连边，避免对所有节点对枚举边。构造完成后节点、邻接表和只读计数（`node_count`、`edge_count`、`pad_node_count`、`nodes`）不可变，相同输入与 `seed` 产生完全相同的路线图。
- **`plan(start, goal, *, max_expansions=None)`**：端点必须为有限三维世界坐标、在场景边界内且不被占用，否则抛出 `ValueError`；直连线段自由时直接返回 `[start, goal]`。否则临时连接起点和终点到可见路线图节点，使用欧氏边代价、欧氏启发式与扩展预算运行 A*，最后做确定性视线 shortcut，返回包含精确起终点且每段均无碰撞的折线，或预算内无解时返回 `None`。路线图是静态自由空间抽象；建筑是保守 AABB 而非网格精确表示，因此结果对真实建筑轮廓是保守的。
- **`plan_fleet(requests, *, horizon, max_step_m, minimum_separation_m, stats=None)`**：请求按输入优先级顺序处理，每条为 `(start, goal)` 世界点；起点必须自由、互不相同且两两间距不小于 `minimum_separation_m`（否则 `ValueError`），目标被占用或不可达则记为失败。先为每个请求规划一条固定空间路径，再在 `0..horizon` 内搜索起始延迟（全速延迟均不安全时再尝试更慢速度），要求每个 tick 的位置以及相邻 tick 之间的连续线段都与更早的成功路线、以及失败请求的静止起点保持最小间距；每个 tick 的直线段都经过碰撞校验，`max_step_m` 限制每 tick 沿路径的位移，到达后保持目标点，无法在时域内到达则失败。失败请求在整个时域停在起点并预留给后续请求；规划结束后，与任何失败静止起点冲突的较早成功路线会被保守丢弃并传播到稳定，因此返回的成功路线之间以及与失败静止者之间都两两安全。返回每条 `horizon+1` 个位置或 `None`。`stats` 可选地累加 `planned`、`failed`、`retried_delays`、`path_failures` 与 `dropped_routes`。

局限：这是简单的顺序计时规划，不是全局最优或完备的连续多机路径规划；每条请求的空间路径在避让他机前已固定，无法为避开其他无人机而重新做空间绕行，因此可能比时间索引联合搜索更保守。它假设静态建筑 AABB，不支持动态障碍、平滑曲线、动力学限值或真实飞行安全认证；它已由连续会话引擎用于连续路径执行与调度，但尚未集成到默认体素模式。后续阶段再统一切换默认模式。

### Continuous 3D session engine (phase 1)

`drone_swarm_sim/continuous_session.py` 提供独立的连续坐标三维会话引擎 `ContinuousUrbanSimulationEngine`（会话模式名 `continuous_3d`）。它是连续地图迁移阶段 1 的首版，现已接入启动器默认 3D 模式（启动器默认发送 `--map-mode continuous`，仍可选旧版 `voxel` 兼容选项）；服务与浏览器也可通过显式开关接入（见下文“Continuous map service and browser UI”）。旧 `UrbanSimulationEngine` 及其所有默认值保持不变，显式选择 `voxel` 地图模式时仍使用体素引擎。本引擎不使用体素网格地图，不使用 `voxel_size_m` 或体素索引表示无人机位置/订单端点，也不要求路径或运动轴对齐。

```python
from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import demo_urban_scene

engine = ContinuousUrbanSimulationEngine(
    demo_urban_scene(),
    SimulationConfig(drone_count=2, arrival_rate=0, queue_limit=8, max_wait=None),
    planner_sample_count=384, planner_seed=0, planning_horizon=None)
engine.add_order((0.5, 0.5, 2.0), (10.0, 13.5, 2.0), reward=5.0,
                 deadline_ticks=60, late_penalty=1.0)
snapshot = engine.step()
```

- **构造与状态**：接受 `scene`、`config` 以及 `starts`、`max_altitude_m=20.0`、`radius_m=0.15`、`tick_seconds=1.0`、`max_speed_m_s=2.0`、`commitment_ticks=24`、`cooldown_ticks=5`、`pending_limit=None`、`max_expansions=20000`、`planner_sample_count=384`、`planner_seed=0`、`planning_horizon=None`、`trajectory="linear"`、`dynamics="none"`、`dynamics_max_speed_m_s=2.0`、`dynamics_max_acceleration_m_s2=4.0`、`facility_model="none"`、`pad_capacity=1`，以及与旧引擎同名的资源与定价关键字（见下文）。内部用 `ContinuousPathPlanner`（`clearance_m=radius_m`）及其 `ContinuousSceneMap`；`starts` 为连续三维世界点，必须自由、互异且两两间距不小于 `2*radius_m`，数量等于 `drone_count`。`starts=None` 时依次从场景 pad、再按路线图节点顺序确定性选取满足间距的自由点，数量不足时抛出 `ValueError`。无人机的 `position`、`trail`、任务 `origin`/`destination` 及快照 `path` 都是米制世界坐标（Python float）；快照 `mode` 为 `continuous_3d`，不含 `grid` 键，`planner` 不含 `voxel_size_m`；快照顶层 `obstacles` 与 `scheduled_obstacles` 始终存在（默认空列表），记录的是独立于场景建筑渲染的世界 AABB 障碍状态，不是体素障碍（见“连续三维引擎的动态世界 AABB 障碍”小节）。
- **订单生命周期**：`add_order(...)`、`cancel_order(...)` 进入命令队列，在下一时步边界按输入顺序应用；沿用共享 `Task`、`Drone` 与 `validate_reward`/`validate_economics`/`validate_weight` 校验，默认字段与事件名保持与旧引擎一致。等待订单使用 `queue_limit`/`resume_at` 的 `hysteresis` 准入；`max_wait` 控制等待过期；优先级加等待年龄参与队列排序；承诺期、冷却期以及基于步数估计的基础改派已实现。迟到/过期使用共享 `apply_timeout_penalty` 与 `is_task_late` 语义并发出 `order_penalized`。订单端点只允许自由、在界内；静态可达性在派单时用缓存的 `planner.plan` 查询判定，不可达订单不会被分配并等待过期/队列规则（与旧引擎在 `add_order` 时就拒绝不可达端点不同）。
- **派单与估计**：只用空闲无人机与等待订单构建成本矩阵，距离为确定性**步数估计** `ceil(欧氏距离 / max_step_m)`（`max_step_m` 在 `dynamics="none"` 时为 `max_speed_m_s * tick_seconds`，启用动力学时为下文所述的安全步长）。欧氏距离是任意无碰撞路径长度的下界，因此该估计是所需时步的下界估计，**不是精确路径代价**；建筑、其他无人机和时序延误会令实际路线更长。`context` 提供 `distances`（原始取客步数估计）、`rewards`、`priorities`、`deadline_ticks`、`deadlines`、`remaining_ticks`、`late_penalties`、`weights`、`delivery_distances`（同样以步数估计，不可达为 `None`）与 `unreachable` 大整数哨兵；不可达/交付段不可达的无人机-任务对记为哨兵值，任何可行匹配的总代价都低于它。求解通过既有 `dispatch._solve` 与策略注册表（`python`、`greedy`、`auction`、`contract_net`、`stable_matching`，以及已安装依赖时的 `scipy`、`ortools`）。
- **运动**：每个时步把全部无人机的目标（空闲者原地）交给 `ContinuousPathPlanner.plan_fleet`，`max_step_m` 默认等于 `max_speed_m_s * tick_seconds`（启用动力学时的推导见下条）、`minimum_separation_m = 2*radius_m`；时域取 `max(planning_horizon 或默认 64, 2*最大步数估计 + 2*无人机数)`，即配置值是下限而非上限。提交每条路线的第一个步进，失败请求原地保持；提交前另有独立的连续占位与线段最小间距保护，未通过时整队保持并发出 `fleet_held(reason="continuous_separation_guard")`。空闲无人机仅原地等待，没有完整的让位/重定位策略。
- **平滑轨迹与动力学限值（已移植，P0 PLN-02）**：接受与旧引擎同名的 `trajectory="linear"`、`dynamics="none"`、`dynamics_max_speed_m_s=2.0`、`dynamics_max_acceleration_m_s2=4.0`，分别通过 `drone_swarm_sim.trajectory` 与 `drone_swarm_sim.dynamics` 的既有注册表校验（未知名称或非有限/非正限值抛出 `ValueError`）。默认 `linear`/`none` 不生成曲线、不添加检查，位置、调度、准入、派单、规划与安全语义完全不变；`planner` 与会话日志 `options` 记录 `trajectory`、`dynamics`、`dynamics_max_speed_m_s`、`dynamics_max_acceleration_m_s2`，缺少这些键的旧日志按 `linear`/`none`/2.0/4.0 回放。非 `linear` 时，每步用所选平滑器从权威世界坐标起止点、`trail[-2]` 与规划路线的下一点生成 16 个世界坐标采样；每条曲线用 `ContinuousSceneMap.is_polyline_free` 做静态建筑/边界碰撞校验，并按相同时刻检查全部无人机（无曲线者按静止处理）间距不小于 `2*radius_m`。任一曲线失败则整步退回直线运动，不发布也不计数被拒曲线，并累加 `trajectory_fallbacks`；全部通过并最终提交后，在 `last_trajectories` 提供 `drone_id -> 采样点列表`（每步开始时清空），并累加 `trajectory_curves`。非 `none` 动力学在连续占位/分离保护与轨迹确定之后，按 `tick_seconds`、`dynamics_max_speed_m_s`、`dynamics_max_acceleration_m_s2` 校验最终提议运动（有曲线用曲线采样，否则起止直线；等待为单点）：曲线超限先整步退回直线并累加 `dynamics_fallbacks`；直线仍超限则整队保持原位、清除路线与曲线、发出 `fleet_held(reason="dynamics_guard")` 并累加 `dynamics_holds`（不增加 `safety_holds`）。`max_step_m` 在 `dynamics="none"` 时保持 `max_speed_m_s * tick_seconds`；启用动力学时取 `min(max_speed_m_s * tick_seconds, dynamics_max_speed_m_s * tick_seconds / MAX_EASING_SPEED, dynamics_max_acceleration_m_s2 * tick_seconds**2 / MAX_EASING_ACCELERATION)`，使规划器每步直线位移在五次静止到静止缓动下不超过配置限值，而曲线绕行仍可能因路径更长触发回退。资源保护在轨迹/动力学保护之后执行，任一保护保持整队时都会清空曲线；最终提交的运动仍满足原有连续占位/分离保护。快照 `planner` 记录上述选项；当本步有已接受曲线时快照额外包含 `last_trajectories`（世界坐标列表），否则省略该键，会话回放可确定性复现曲线与统计。
- **资源（已移植）**：接受与旧引擎同名的 `resource_model="none"`、`resource_payload_capacity_kg=5.0`、`resource_battery_capacity_wh=500.0`、`resource_energy_per_meter_wh=1.0`、`resource_payload_energy_factor=0.1`、`resource_battery_reserve_fraction=0.1`、`resource_idle_recharge_wh_per_tick=2.0`，通过共享 `drone_swarm_sim.resources` 校验与解析，默认 `none` 不改变原有行为。启用时每架无人机电池初始化为容量，快照 `drones[*]` 增加 `battery_wh`、`battery_capacity_wh`、`payload_capacity_kg` 与 `payload_weight_kg`；`planner` 与会话日志 `options` 始终记录 `resource_model` 与六个 `resource_*` 设置，旧日志缺少这些键时按 `none` 与默认值回放。派单时以连续步数估计折算的米制距离（`步数估计 * max_step_m`，分别用于取货段与送达段）估算任务能量：任务 `weight_kg` 超过载荷容量，或剩余电量不足以覆盖 `mission_energy + reserve_fraction * battery_capacity_wh` 的无人机-任务对记为不可达哨兵，所有分派策略均跳过并计入 `resource_infeasible_pairs`。这些距离/能量是近似估计而非精确无碰撞路径长度，实际绕行可能更长。运行期按实际提交的连续移动距离计能（取货前空载、取货后按任务重量），静止时按 `resource_idle_recharge_wh_per_tick` 充电且不超过容量；若某无人机无法支付下一提交步，则在连续占位/分离保护之后整队保持原位、清空路线、发出 `fleet_held(reason="resource_guard")`、累加 `resource_holds`，被保持的时步中静止无人机仍充电以便恢复，电池不会被扣成负数。连续三维引擎另支持按无人机覆盖上述六个资源设置的 `drone_profiles`（不传时行为与上面完全一致），格式、继承、CLI 与范围见下文“连续三维引擎的异构无人机资源配置”。
- **定价（已移植）**：接受 `pricing_model="manual"`、`pricing_base_fare=5.0`、`pricing_per_meter=0.2`、`pricing_weight_fee_per_kg=2.0`、`pricing_priority_surcharge=0.2`，通过共享 `drone_swarm_sim.pricing` 校验与解析，默认 `manual` 保持调用方 `reward` 不变。非 `manual` 时 `add_order` 用连续送达段的静态欧氏直线距离（`origin` 到 `destination`，米）与重量、优先级计算 `reward`，覆盖调用方提供的值；这与旧引擎使用体素静态最短路径长度不同。`quote_order(origin, destination, *, weight_kg=0.0, priority=0)` 提供只读报价，返回 `{pricing_model, reward, delivery_distance_m, weight_kg, priority, manual}`：`manual` 时 `reward=None`、`manual=True`；非 `manual` 时 `reward` 与随后 `add_order` 计算的一致。与旧引擎的差异是连续引擎 `add_order` 只在派单时检查静态可达性而不在创建时拒绝不可达端点，因此 `quote_order` 只校验端点自由/在界、重量与整数优先级（自动定价模型另行要求优先级非负），不额外要求送达段静态可达。`planner` 与 `options` 记录 `pricing_model` 与四个 `pricing_*` 设置；旧日志缺省为 `manual`，记录的输入 `reward` 在回放时保留。
- **结果、快照与回放**：`result()` 提供订单状态计数、准入/拒绝/过期/取消、共享经济指标（`revenue`、`penalties`、`net_profit`、`late_completed_tasks`、`penalized_tasks`）、`minimum_separation_m`（按连续线段解析最小间距）、连续距离分类、规划与资源统计（`resource_holds`、`resource_infeasible_pairs`）、轨迹/动力学统计（`trajectory_curves`、`trajectory_fallbacks`、`dynamics_holds`、`dynamics_fallbacks`，与旧引擎同名）以及动态障碍统计（`obstacles_added`、`obstacles_removed`、`obstacle_events`、`obstacle_rejections`）；路径效率使用实际移动时步数与步数下界估计，因此仍有样本时不超过 1。`snapshot()` 返回连续位置、订单与规划器信息（含轨迹/动力学选项与 `max_step_m`）以及 `obstacles`/`scheduled_obstacles`；`session_log` 为 `schema_version=1`、`mode="continuous_3d"`，含场景、配置、初始 `starts`、输入、事件、构造选项与障碍状态。`from_session_log(log, ticks=None)` 重建相同路线图、配置与状态并确定性重放；支持的输入子集为 `order`、`cancel`、`drone_status`、`obstacles` 与 `obstacle_schedule`。资源、定价、轨迹与动力学设置随日志重放，输入记录的 `reward` 与重量保持确定性。
- **本阶段有意未移植**：旧体素动态障碍（连续引擎使用世界 AABB 动态障碍，见下节）、碰撞模型/机队规划器切换、空闲让位/重定位、需求生成，以及默认 CLI/默认模式切换（启动器默认 3D 已接入连续模式，服务与浏览器可通过显式开关接入，见下一节）；连续引擎的轨迹/动力学选项已通过服务（`create_server` 参数与 `motion_frames` 的 `curve` 输出）、CLI（`--trajectory`、`--dynamics`、`--dynamics-max-speed`、`--dynamics-max-acceleration`）与启动器的 continuous 模式接入；未知名称或非正限值仍由引擎校验拒绝。旧引擎的完整承诺/改派语义（如精确的两体素改善阈值与拥堵让位）未逐项移植，当前只是基于步数估计的简化版本；也不支持 `config.reuse_routes`、`config.yield_idle` 的语义。显式选择 `voxel` 地图模式时仍使用体素引擎。

测试：`python -m unittest discover -s tests -p "test_continuous_session.py" -v`、`python -m unittest discover -s tests -p "test_continuous_resource_pricing.py" -v` 与 `python -m unittest discover -s tests -p "test_continuous_trajectory_dynamics.py" -v`。

### 连续三维引擎的动态世界 AABB 障碍（P0 SAF-01）

连续引擎支持动态障碍，表示形式是**世界坐标轴对齐包围盒（AABB）**，不进行任何体素/网格转换：添加项为 `{"id": "o1", "min": [x, y, z], "max": [x, y, z]}`，`id` 为最长 128 字符的非空字符串且稳定，六个坐标为有限数，每个轴严格 `min < max`（非空盒），整个盒必须位于场景边界内（`0<=min` 且 `max<=width/height/max_altitude_m`）；`id` 在一批添加中必须唯一。障碍是独立的仿真对象，与用户可见的场景建筑（`scene.buildings` / `urban_scene`）分开存储和展示，不是建筑列表的一部分。

**引擎 API 与事务。** `engine.update_obstacles(add=(), remove=())` 校验后把即时命令作为 `type="obstacles"` 排入输入队列，下一次 `step()` 开始时生效，返回受理时 tick；`remove` 接受障碍 id 字符串或 `{"id": ...}` 映射，单批添加 id 不得重复，同一事务内先移除后添加，因此同一 id 可同时出现在两列表中用于原子替换盒体（替换后的盒体仍须通过无人机重叠等校验），移除未知 id 为无操作，空更新为合法排队无操作。`engine.schedule_obstacles(events)` 接受非空事件列表 `{"effective_tick": int, "add": [...], "remove": [...]}`，`effective_tick` 必须严格大于当前 tick；整个列表提交时原子校验，任何错误抛出 `ValueError` 且不排队任何输入；合法时作为一个 `type="obstacle_schedule"` 输入排队，下一时步写入未来日程，并在“起始 tick 等于 `effective_tick` 的那一步”开始时按日程顺序应用（与旧体素引擎的时步边界约定一致：推进到 tick T 后快照尚不含到期于 T 的事件，再一步才生效）。调度时**不**检查未来障碍是否与当前无人机重叠，也不为未来时刻预留无人机。

所有几何/边界校验在提交或应用时都使用 `clearance_m = radius_m` 膨胀的盒子，与建筑净空语义一致。即时添加若在提交时已接触/包住任一当前无人机，直接以 `ValueError` 拒绝（沿用旧体素 `update_obstacles` 的同步拒绝语义）；在应用时再次检查，若届时重叠则整笔事务跳过并发出 `obstacles_rejected(reason="occupied_by_drone")`。到期事件若其添加盒与当时的任一无人机相交/相切，也会整笔拒绝并发出 `obstacles_rejected(obstacle_ids=[...], reason="occupied_by_drone", effective_tick=..., source="scheduled", drone_ids=[...])`，不会应用该事件；被拒绝的事件不重试。添加 id 在应用时（同一事务移除之后）仍处于活动状态时，整笔事务以 `obstacles_rejected(reason="duplicate_id")` 拒绝，不覆盖已有障碍；同一事务内的移除先于添加生效。拒绝只累加 `obstacle_rejections`，活动障碍集合保持不变。

**规划与安全。** `ContinuousSceneMap` 新增 `set_dynamic_obstacles(obstacles)`（及构造参数 `obstacles=()`、只读 `dynamic_obstacles`/`dynamic_boxes`），`is_point_free`/`is_segment_free`/`is_polyline_free` 自动把活动世界 AABB（按 `clearance_m` 膨胀）与建筑、旧体素阻塞单元一起检查。`ContinuousPathPlanner.set_dynamic_obstacles(obstacles)` 先原子替换活动集合，集合确有变化时按原场景、采样数和种子确定性重建整张路线图（pad 节点、Halton 采样节点及可见性边），因此移除障碍会恢复完全相同的原始路线图和路线；集合不变时是空操作。引擎在每次已接受的活动集合变化后刷新规划器并清空可达性缓存（`_reachability_cache`），且每步派单/`plan_fleet` 都按当前活动集合重新规划；提交前原有的连续占位/线段最小间距保护以及轨迹、动力学、资源、设施保护继续作用于最终提交运动。规划模型是“活动障碍 + 逐时步重规划”，**没有**连续动态时间索引路线图或对尚未激活的未来障碍的提前绕行/前瞻。`route_invalidated` 会为持有路径的无人机发出。活动障碍的路线、障碍点和路径在快照中以米制世界坐标给出。

**事件、统计、快照与回放。** 通过校验并改变状态的事务发出 `obstacles_updated`（`add` 为盒记录列表、`remove` 为请求移除 id 列表、`add_ids`、`remove_ids`、`effective_tick`、`source="immediate"|"scheduled"`）；日程写入发出 `obstacles_scheduled`（`events`、`effective_ticks`）；拒绝发出 `obstacles_rejected`（`obstacle_ids`、`reason`、`effective_tick`、`source`、`drone_ids`）；相关无人机有路径时先发 `route_invalidated(drone_id, task_id, reason="obstacles_updated")`。`result()`/`stats` 追加 `obstacles_added`、`obstacles_removed`（实际变更数）、`obstacle_events`（已应用更新事务数）、`obstacle_rejections`。快照顶层 `obstacles` 为按 id 排序的活动盒列表 `[{"id","min":[x,y,z],"max":[x,y,z]}]`，`scheduled_obstacles` 为按 `effective_tick` 排序的未执行事件列表；无 `grid` 或体素障碍字段。`session_log` 记录 `obstacles`/`scheduled_obstacles` 供观察，但回放以 `inputs` 为准：`from_session_log` 在原 tick 通过 `update_obstacles`/`schedule_obstacles` 重放 `obstacles` 与 `obstacle_schedule` 输入，因此活动集合、未来日程、拒绝、路线失效、事件与统计均可确定性重建；不含障碍输入/字段的旧日志按无障碍（两个快照列表为空、四个统计为 0）回放。障碍运行期状态不进入 `config_fingerprint`，默认无障碍运行的指纹/行为保持不变。默认旧 `UrbanSimulationEngine` 的体素障碍 API 与默认值完全未改。

**订单端点被障碍阻断的策略。** 障碍生效时不会把任何无人机移入障碍。若等待订单的取货点或送达点被活动障碍覆盖：该订单对派单不可行（保留 `waiting`，不会分配无人机），按既有 `max_wait` 规则过期或待障碍移除后重新可行；`add_order`/`quote_order` 对已激活障碍覆盖的端点仍按自由/在界校验拒绝新建/报价。若已分配无人机前往的下一目标（取货前为 origin、取货后为 destination）被新障碍覆盖：`plan_fleet` 安全失败，该机原地保持、`blocked_reason="goal_occupied"`、`route_failures` 累加并发出 `route_blocked`（每个阻塞片段首次），订单保持 `to_pickup`/`delivering`，不会静默完成或失败，障碍移除后的下一时步自动恢复规划并继续执行。若障碍移除后路线恢复，普通 `order_expired` 已终止的等待订单不会复活。

**服务 API。** 连续 3D 模式（`map_mode="continuous"`）的 `POST /api/obstacles` 不再拒绝，而使用上述世界 AABB 格式：`{"add":[{"id":"o1","min":[x,y,z],"max":[x,y,z]}], "remove":["o2"]}`；不含 `effective_tick` 时调用 `engine.update_obstacles`，返回 HTTP 202 与 `{"tick", "status":"obstacles_queued", "tick_received", "effective_tick"}`；含整数 `effective_tick` 时调用 `engine.schedule_obstacles([{"effective_tick": tick, "add": ..., "remove": ...}])`，返回 HTTP 202 与 `{"tick", "status":"obstacle_schedule_queued", "tick_received", "effective_tick"}`。非法字段/坐标/边界/重复 id/重叠当前无人机/过去或非整数 `effective_tick` 等经引擎校验返回 HTTP 400 `{"error","code":"invalid_input"}`，且不排队；旧体素三维与二维请求体格式（添加/移除体素坐标列表）保持不变。浏览器页面尚未提供连续模式障碍表单（控件仍禁用，见下节；待办），当前只能通过引擎 API、服务 HTTP API 或脚本使用。未实现非 AABB 形状（球体/凸多面体/多边形）、移动障碍物或天气层。测试见 `tests/test_continuous_obstacles.py`。

### P0 observability: order/decision/safety ledgers, metric dictionary and config fingerprint

本节只覆盖连续三维引擎的可观测性基础（建议书 `ORD-04`、`DSP-06`、`SAF-05`、`SIM-04/06` 的配置指纹部分与 `EXP-02`）。它不包含起降位/充电位、资源成本结算、动态障碍、场景库或其他 P0 项，也不改变派单、准入、规划、运动或安全语义。

**决策事件。** 连续引擎在每次 `step()` 的派单调用后发出一个 `dispatch_decided` 事件（即使没有空闲无人机或没有等待订单），在看到规划/安全结果后发出一个 `planning_decided` 事件；即每个时步各最多一个、不会无界增长。`dispatch_decided` 包含 `solver`、`idle_count`、`waiting_count`、候选矩阵维度 `candidate_rows`/`candidate_columns`/`candidate_pairs`、实际分派 `selected_count`/`selected_pairs`、不可行对 `infeasible_pairs`、`outcome`（`assigned`/`no_assignment`）、`reason`（无空闲时为 `no_idle_drones`，无等待订单时为 `no_waiting_orders`，有候选但无可分配对时为 `no_feasible_assignment`，否则为 null）与 `decision_ms`。`planning_decided` 包含 `fleet_planner="continuous_sequential"`、`horizon`、`request_count`、规划器原始结果 `planned_count`/`failed_count`、是否被连续分离/资源保护保持的 `held` 与 `decision_ms`；具体的 `fleet_held`、`route_blocked` 事件与既有语义不变。`decision_ms` 是用 `time.perf_counter` 测量的墙钟耗时：派单覆盖候选矩阵构建、求解与分派，规划覆盖 `plan_fleet` 调用；它不属于确定性状态。为保持确定性比较，`event_log` 属性与快照 `recent_events` 是不含 `decision_ms` 的投影；完整耗时仍可从 `events_since()`、`session_log["engine_events"]`、`/api/events`、`/api/session` 与 `decision_ledger()` 获取。回放时，`from_session_log` 会按发出顺序复用日志 `engine_events` 中记录的决策耗时，使会话事件日志、决策账本延迟与快照仍可逐字段比较；缺少这些决策事件的旧日志会重新测量耗时，状态与指标不受影响。

**账本模块。** `drone_swarm_sim/ledger.py` 提供仅依赖标准库的纯函数，不修改传入的事件、任务记录或统计：

- `build_order_ledger(events, *, tasks=None, ticks=None)`：按 task id 把 `order_created`/`order_admitted`/`order_rejected`/`order_assigned`/`order_reassigned`/`order_requeued`/`commitment_expired`/`order_picked_up`/`order_completed`/`order_cancelled`/`order_expired`/`order_penalized` 等事件组成链；`orders` 按 task id 排序、链内事件保持输入顺序。`funnel` 统计到达各阶段（`created`、`admitted`、`assigned`、`picked_up`、`completed`、`cancelled`、`expired`、`rejected`）的唯一订单数，`raw_event_counts` 统计原始事件数。`conservation` 给出 `created = admitted + rejected + unaccounted` 与 `admitted = completed + cancelled + expired + active` 两个守恒式、固定顺序的 `checks` 与带 task id 的 `issues`；重复的单次事件、缺失创建/准入/取客/完成事件、冲突终态、终态后仍出现非法事件、任务记录与事件状态不一致、畸形事件或缺失 task id 都会被显式标记，而不是静默忽略。可选 `tasks` 既可以是 `Task` 对象也可以是映射；仅存在于任务记录而无事件的订单会被标记为 `missing_events`。终态订单的 `order_penalized` 允许出现在终态之后。
- `build_decision_ledger(events)`：抽取 `dispatch_decided`/`planning_decided`，规范化记录并给出 `by_type`、`aggregate`（调用数、选中数、不可行数、失败数、保持数、延迟统计 `latency_ms` 与 `per_tick`）以及按 `solver`/`fleet_planner` 聚合的 `by_policy`。缺失或非数值耗时会被记为 issue 并跳过该样本，不会崩溃。
- `build_safety_ledger(events, *, ticks=None, completed_orders=None, stats=None)`：统计 `fleet_held`（按 reason 分解）、`safety_holds`、`continuous_occupancy_holds`、`resource_holds`、`route_blocked`、`order_penalized`、`planning_failures` 等安全相关计数与罚金合计；`fleet_held(reason="continuous_separation_guard")` 计入 `safety_holds` 与 `continuous_occupancy_holds`，`fleet_held(reason="resource_guard")` 计入 `resource_holds`。`rates.per_1000_ticks` 与 `rates.per_1000_completed_orders` 分别除以时步数与完成订单数再乘 1000；分母缺失或为 0 时显式为 `None`，不会伪装成 0。`completed_orders` 未提供时从 `order_completed` 事件推导（日志没有任何订单事件时为 `None`）；可选 `stats` 会把引擎安全统计原样放入 `engine_stats`，便于与事件计数对账（例如 `route_failures` 是逐机逐时步计数，而 `route_blocked` 是每个阻塞片段一次）。
- `build_ledgers(...)` 组合三者。旧二维/体素引擎的事件日志可使用订单/安全构建器（决策账本为空）；连续引擎是决策事件的当前生产者。

**引擎只读视图。** `ContinuousUrbanSimulationEngine` 新增只读方法 `order_ledger()`、`decision_ledger()`、`safety_ledger()` 与组合 `ledger()`（包含 `schema_version`、`mode`、`engine`、`tick`、`config_fingerprint` 与三本账本），全部从当前 `_events`/`_tasks`/`_stats` 派生，不修改引擎状态。`safety_ledger()` 将当前完成订单数和引擎统计传入构建器。

**配置指纹。** `ContinuousUrbanSimulationEngine.config_fingerprint` 是 `sha256:` 前缀的确定性 SHA-256，输入为 `_canonical_json` 生成的规范 JSON（键排序、紧凑分隔符、`ensure_ascii=True`、拒绝 NaN/Inf），包含：`FINGERPRINT_SCHEMA_VERSION`（当前为 2，加入连续引擎轨迹/动力学选项后递增）、`ENGINE_VERSION`（当前 `continuous_3d_v1`）、`SCHEMA_VERSION`、`mode`、场景字典、`SimulationConfig` 全部字段、确定性初始 `starts`、全部构造选项（`max_altitude_m`、`radius_m`、`tick_seconds`、`max_speed_m_s`、承诺/冷却/命令上限、规划器采样数/种子/最大扩展/时域、`trajectory`/`dynamics` 名称与动力学限值）、规划器与机队规划器选择（`continuous_prm_sequential`/`continuous_sequential`）、`solver`、`admission_policy` 以及资源模型和定价模型的名称与参数。它不包含墙钟时间、随机 ID、运行状态、事件或账本内容，因此相同配置的引擎在推进前后指纹一致，而配置、求解器、场景、资源或定价选择变化会改变指纹。指纹写入快照顶层与 `planner.config_fingerprint`、会话日志顶层 `config_fingerprint`（同时记录 `engine_version`），`ledger()` 也携带它。缺少这些键的旧日志仍可回放：回放按重建的输入重新计算指纹，日志中存储的指纹仅作记录，不用于拒绝旧日志或不同版本日志。

**指标字典。** `drone_swarm_sim/metrics.py` 提供机器可读 `METRIC_DICTIONARY`（别名 `METRICS`）、`metric_names()`、`get_metric(name)` 与 `validate_metric_dictionary()`。每项包含 `name`、`definition`、`formula`、`numerator`/`denominator`（不适用时为 null）、`unit`、`scope`（`2d`/`3d`/`continuous`/`session`）、`wall_clock` 与 `sources`（来源引擎/账本路径及可选性）。字典覆盖订单漏斗/完成/准入、响应时间、利用率、路径效率、收入/罚金/净利、安全保持/冲突、决策延迟、以及启用资源层时才存在的电池/载荷字段；只有决策耗时类指标标记 `wall_clock=true`。`tests/test_p0_ledgers.py` 校验字典 schema，并用小型真实连续、体素三维与二维引擎运行核对所声明的字段存在（可选字段按启用条件跳过）。`validate_metric_dictionary()` 只校验字典结构与 scope 一致性，不运行引擎。

**服务端点 `GET /api/ledger`。** 新增只读端点，在与其他 `/api/*` 相同的状态锁内生成并深拷贝返回，不改变模拟状态、不新增命令语义，也不提供鉴权（与其他端点一致，应仅绑定回环地址）。连续模式下返回 `engine.ledger()` 的精确结构：`schema_version=1`、`mode="continuous_3d"`、`engine`、`tick`、`config_fingerprint`、`order_ledger`、`decision_ledger`、`safety_ledger`。二维/体素模式返回最小兼容账本：`schema_version`、`mode`（`3d_legacy` 或 `2d_legacy`）、`engine_mode`、`tick`、`config_fingerprint: null`、`ledger_source: "event_log"` 与三本由既有事件/任务/统计派生的账本；旧引擎不发出决策事件，因此 `decision_ledger.aggregate.calls` 为 0。既有 `/api/state`、`/api/session`、`/api/events`、`/api/stream` 等契约不变。

测试：`python -m unittest discover -s tests -p "test_p0_ledgers.py" -v`。

### Continuous map service and browser UI (phase 2, opt-in)

服务可通过 `python run_session_server.py --map-mode continuous` 选择连续会话引擎（要求 `--mode 3d`）；启动器 3D 默认已使用连续模式，服务/CLI 仍支持 `--map-mode voxel` 切回体素。连续服务的快照包含 `map_mode: "continuous"`、`planner.coordinate_space: "world_m"`、`planner.max_altitude_m` 与 `planner.radius_m`，不含 `grid` 或 `voxel_size_m` 键；顶层 `obstacles`/`scheduled_obstacles` 始终存在（世界 AABB 状态，默认空列表，不是体素障碍）；`/api/orders` 与 `/api/quote` 接受三维世界米制坐标，`/api/obstacles` 接受世界 AABB 格式并支持 `effective_tick` 日程（见“连续三维引擎的动态世界 AABB 障碍”小节），`/api/urban/plan` 与 `/api/urban/fleet-plan` 仍以 400 拒绝连续请求。服务端为无人机提供 `world_position`/`world_path`（与 `position`/`path` 同为世界坐标），`motion_frames` 的起止点也直接使用世界坐标。`create_server` 在连续模式下接受 `trajectory`、`dynamics`、`dynamics_max_speed_m_s`、`dynamics_max_acceleration_m_s2` 并传入连续引擎；非默认轨迹下 `motion_frames` 的无人机条目附带 16 个世界坐标采样的 `curve`（与体素模式同格式、已做 JSON 安全转换）。连续模式另提供人工状态端点 `GET/POST /api/drones/{id}/status`（见“连续三维引擎的人工无人机生命周期状态”小节），页面尚未提供对应表单。

浏览器页面（`service_ui.html` + `static/city.js`）根据 `state.map_mode === "continuous"` 切换行为，同一页面继续支持体素三维与二维模式：

- 坐标输入、随机有效订单、连续加单、地图选点与自动报价均以世界米制坐标工作；连续模式允许小数输入，并把坐标输入的 `max` 设为场景宽、高与高度上限。随机/选点会在自由高度上采样，并拒绝场景边界外、高度越界或落入建筑 AABB（含 `radius_m` 净空）的点。
- 3D 渲染直接使用服务提供的 `world_position`/`world_path` 与 `trail` 世界坐标，不二次换算；2D 回退视图同样按场景米制坐标绘制，不假设存在 `state.grid`。`window.__simulationView.mapMode` 暴露当前模式供浏览器测试使用。
- 动态障碍控件在连续模式下禁用并显示提示（服务端连续 AABB 障碍 API 已可用，但浏览器尚未提供对应表单/渲染，见 SAF-01 小节；页面若提交旧体素格式障碍仍会被 400 拒绝）；路由显示、订单选择、订单取消、自动报价、订单提交与 `motion_frames` 插值保持可用。页面标题区显示连续地图与世界坐标范围，不再显示体素尺寸。
- 限制：连续模式仍受连续引擎既有约束（不支持碰撞模型/机队规划器切换与需求生成；世界 AABB 动态障碍已支持引擎与服务 API，浏览器控件待做；平滑轨迹与动力学限值已可使用）；启动器 3D 默认使用连续模式，显式选择旧版体素地图模式可切回体素，服务也接受 `--map-mode continuous`/`voxel` 与创建参数 `map_mode` 切换。浏览器测试 `scripts/browser_continuous.cjs` 覆盖该模式（含 `--trajectory catmull_rom` 的 `motion_frames` 曲线与页面曲线动画校验）。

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

派单可行性仅基于静态估计与储备比例；实际绕行、障碍或等待后的路径可能超出预计能量，因此运行期另有保护。每个时步在轨迹、连续碰撞与动力学保护之后、最终提交前，引擎检查每个实际移动的无人机是否满足 `battery_wh >= step_energy(distance_m, weight_kg)`；任一无人机电量不足时整队安全保持原位，清除已确定的曲线与路线，发出 `fleet_held(reason="resource_guard")`、累加 `resource_holds`，并像其他整队保护一样按静止位置重新计算分离断言与最小间距统计。被保持的时步中静止无人机仍按 `idle_recharge_wh_per_tick` 充电（不超过电池容量），因此电量不足的无人机可先等待充电后恢复；移动无人机按实际提交的移动距离消耗能量，电池不会被扣成负数。未启用连续三维设施模型时，充电只发生在静止时步，没有机场/充电桩建模（连续三维可选 `facility_model="basic"` 见“连续三维引擎的起降位/充电位设施运营”小节，该模式下通用静止充电被禁用）。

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

当前限制：体素三维引擎中所有无人机仍共享同一组引擎级容量/能耗配置；连续三维引擎已支持按无人机配置资源（`drone_profiles`，见下一小节）；不模拟电池化学、温度、老化、充电曲线、风、海拔或速度对能耗的影响；默认层仅静止充电，不支持移动充电或基础设施（连续三维可选设施层见“连续三维引擎的起降位/充电位设施运营”小节）；只对已提交的逐时步移动核算能耗，不预留返航或额外安全裕度（派单储备比例是唯一的估计裕度）；该层不是飞行安全认证模型。

#### 连续三维引擎的异构无人机资源配置（P0 FLT-01 部分）

仅连续三维引擎支持按无人机覆盖资源设置。构造参数为 `drone_profiles=None`；`create_server(..., drone_profiles=...)` 仅在 `map_mode="continuous"`（`mode="3d"`）时接受，体素三维与二维模式会抛出明确的 `ValueError`。不传该参数时与旧行为逐字段一致：所有无人机共享引擎级资源模型与六个 `resource_*` 设置，会话日志 `options`、快照顶层与 `planner` 都没有 `drone_profiles` 键，配置指纹也保持不变。传入 profile 时要求 `resource_model` 是已启用的模型（不能为 `none`），并且模型提供 `configured(**settings)`（内置 `basic` 满足；不支持按机配置的自定义模型会被明确拒绝），否则不能静默忽略覆盖值。

每个 profile 是一个映射或属性对象（如 `SimpleNamespace` 或普通对象），按无人机索引顺序一一对应，序列长度必须等于 `config.drone_count`，不能多也不能少。支持的字段为资源层六个设置 `payload_capacity_kg`、`battery_capacity_wh`、`energy_per_meter_wh`、`payload_energy_factor`、`battery_reserve_fraction`、`idle_recharge_wh_per_tick`，以及可选的纯信息字段 `label`（字符串，仅用于识别/显示）。未知字段会被拒绝；缺失字段继承该次构造的引擎级 `resource_*` 设置（不是固定默认值）。校验与 `validate_resource_settings` 相同：所有设置必须是有限数（拒绝 bool、NaN、inf），容量/能耗/系数/充电速率为非负，`battery_reserve_fraction` 在 `[0, 1]`；标签必须是字符串。验证失败、长度不符、profile 不是映射/对象、没有启用资源模型或模型不支持按机配置时都会抛出带上下文的 `ValueError`；CLI 会把文件/校验错误作为参数错误（退出码 2）报告。`drone_swarm_sim.resources.normalize_drone_profiles(profiles, drone_count=..., defaults=...)` 提供同一套校验/继承实现。

CLI 用 `--drone-profiles-file FILE` 从 JSON 文件加载（仅在 continuous 且 `--resource-model` 非 `none` 时可用；否则参数错误）：文件必须是 JSON **列表**，其中每个元素是一个 profile 对象，元素数必须等于 `--drones`，顺序即无人机编号顺序。文件读取/JSON 解析错误、不是列表、元素不是对象都会给出明确错误。`run_session_server.load_drone_profiles(path)` 可单独调用。示例（`--drones 2`）：

```json
[
  {"label": "light", "payload_capacity_kg": 2.0},
  {
    "label": "heavy",
    "payload_capacity_kg": 5.0,
    "battery_capacity_wh": 800.0,
    "energy_per_meter_wh": 1.2,
    "payload_energy_factor": 0.15,
    "battery_reserve_fraction": 0.2,
    "idle_recharge_wh_per_tick": 6.0
  }
]
```

```powershell
python run_session_server.py --map-mode continuous --mode 3d --drones 2 --resource-model basic --drone-profiles-file profiles.json
```

引擎为每架无人机构建独立的资源模型（通过资源注册表与合并后的设置解析，`basic` 即 `BasicResourceModel`），并让六个设置全部按无人机生效：初始电量等于该机 `battery_capacity_wh`；派单可行性按该机的载荷容量、能耗、载荷系数与储备比例判断；运行期 `can_step` 守卫、按实际移动距离/载荷计能、静止充电速率与充电上限（该机电池容量）均使用该机配置。因此同一订单可以只对高载荷/长续航无人机可行，低容量无人机对记为 `resource_infeasible_pairs`；不同电池的无人机耗电与充电速度也可不同。`session_log["options"]["drone_profiles"]` 保存**已合并的生效 profile 列表**（六个设置齐全，`label` 仅在提供时出现），可经 JSON 往返；回放时原样恢复这些 profile，指纹也包含它们。旧日志缺少 `drone_profiles` 键时按未提供 profile 回放（使用引擎级 `resource_*` 默认/记录值）；从带 profile 的日志中删除该键也会按无 profile 回放，不会报错。

启用资源层时，快照 `drones[*]` 的 `battery_capacity_wh` 与 `payload_capacity_kg` 显示该无人机的实际容量，`battery_wh` 显示该机当前电量；有 `label` 的无人机另带 `profile_label`。仅在提供 profile 时，快照顶层与 `planner` 各额外包含 `drone_profiles`（生效 profile 列表）；`planner` 中的 `resource_*` 仍是引擎级默认/回退设置。`engine.drone_profiles` 为归一化后的生效列表（未提供时为 `None`）。

范围与缺口：本轮只覆盖上述六个资源设置（以及信息性标签）。机队仍共享全局的速度/`max_speed_m_s`、`tick_seconds`、`trajectory` 与 `dynamics` 设置；尚未实现按无人机异构的速度/动力学/轨迹、换电等设施运营、返航备降、以及资源成本结算；人工维护/故障/停飞状态命令见后文“连续三维引擎的人工无人机生命周期状态”小节，但没有自动故障注入。起降位/充电位的最低限度运营见下一小节（可选、默认关闭）。图形启动器已在“运营与结算（连续地图）”区域接入可选 profile 文件路径（仅连续模式且启用资源模型时传入 `--drone-profiles-file`），并保留共享的资源数值输入；CLI、`create_server` 与引擎 API 同样支持。浏览器会话页面没有接入 profile 文件选择。资源模型/标签不引入新的收益或成本计算。

#### 连续三维引擎的起降位/充电位设施运营（P0 设施子集，opt-in）

本节只实现连续三维引擎上的最低限度设施/充电运营模型；默认关闭，不改变既有连续与体素引擎的默认行为。本节本身不包含维护/故障注入、电池换电、充电曲线、成本/结算、动态障碍或启动器/浏览器接线；人工维护/故障/停飞状态及其与设施的协调见下一小节。

构造关键字 `facility_model="none"`（默认，仅接受 `"none"` 或 `"basic"`）与 `pad_capacity=1`（无显式 `capacity` 的 pad 的默认槽位数）。`"none"` 不解析 `scene.pads` 的设施字段，空闲无人机仍在原地等待，静止无人机仍按旧资源层语义充电，起降点选择与所有日志/指纹字段的含义保持原行为（会话日志与计划器仍记录 `facility_model="none"`、`pad_capacity=1`；配置指纹 schema 版本为 3）。`"basic"` 启用本节的设施层。`create_server(..., facility_model=..., pad_capacity=...)` 仅在 `map_mode="continuous"` 且 `mode="3d"` 时接受非 none 的设施模型；体素三维与二维会抛出明确的 `ValueError`。CLI 增加 `--facility-model {none,basic}` 与 `--pad-capacity N`；在非 continuous 模式使用非 none 设施模型或非默认 `--pad-capacity` 会作为参数错误（退出码 2）拒绝。图形启动器已在“运营与结算（连续地图）”区域提供设施/充电模型与 pad 容量输入（默认值不传参，非连续模式禁用并拒绝非默认值）；浏览器会话页面尚未接入这两个开关，仍可通过引擎 API、`create_server` 与 CLI 使用。

**Pad 归一化。** `drone_swarm_sim.facilities.normalize_facilities(pads, default_capacity=...)` 将 `scene.pads` 归一化为按场景顺序排列的字典列表，字段为：`id`（非空字符串；省略时生成确定性的 `pad-<场景索引>`；重复 id 拒绝）、`position`（有限的三维 `(x, y, altitude)` 世界坐标）、`capacity`（正整数，缺省取构造参数 `pad_capacity`，显式 pad 值优先）、`available`（真正的 `bool`，默认 `True`）与 `charging`（真正的 `bool`，默认 `True`，表示该 pad 是否允许充电）。已知字段严格校验：坐标必须有限且拒绝 bool，`capacity` 必须是正的 `int`，标志必须是 `bool`；未知字段一律忽略且不进入归一化状态（可保留 `label` 等场景元数据）。`drone_swarm_sim.facilities.facility_model_names()` 返回内置模型名，`validate_facility_model`/`validate_pad_capacity` 提供同一套校验。`"basic"` 还要求每个归一化 pad 的位置在连续地图中自由且在高度范围内，否则构造时抛出带 pad id 的 `ValueError`。`available` 与 `charging` 在本轮是静态属性（快照可读，无运行时变更接口）。`pad_capacity` 只作为缺省槽位数，不会覆盖 pad 显式声明的 `capacity`。

**Home pad 分配。** `"basic"` 下按无人机索引顺序贪心分配：每架无人机取得距离其初始位置最近、`available=True` 且仍有剩余容量的 pad 作为 home pad；距离相同按场景 pad 顺序破平。没有足够可用槽位时该无人机 `home_pad=None`（空闲时原地等待、永不充电，快照 `lifecycle="idle"`），不会报错。显式 `starts` 保持不变，只用于就近分配；`starts=None` 时先取可用 pad 位置（不可用 pad 不作为起点）、再取规划器节点作为起点，因此 pad 起点会与其 home pad 对齐。home 分配是静态的：任务/返回/充电不会释放或重新分配 home 归属，pad 的 `available`/`charging` 也不会在运行中变化。

**生命周期与占用。** 快照 `drones[*]` 在 `"basic"` 下额外包含 `lifecycle` 与 `home_pad`；既有 `status` 保持原义（`idle`/`to_pickup`/`delivering`）以兼容 UI。`lifecycle` 取值：`idle`（空闲且无 home pad）、`returning`（空闲、有 home pad 且尚未在其位置）、`docked`（空闲且位于自己的 home pad）、`charging`（停在 home pad 且正在充电）、`to_pickup` 与 `delivering`（有任务时，与 `status` 对应）。空闲且有 home pad 的无人机以 home pad 位置为规划目标；有任务的无人机仍以任务取货点/送达点为规划目标。所有空闲无人机（包括 `returning`、`docked`、`charging`）都保持可派单，没有额外充电门控：一旦被派单，其充电立即结束（`charge_finished(reason="assigned_task")`），占用名额在派单时释放（即使随后被规划器挡住而未实际移动）；被取消或刚完成任务的无人机若空闲则重新按 home 状态归类。到达 home pad 的那一时步记为 `docked`，下一时步若保持静止才开始/继续充电。

Pad 占用/预留是派生的确定状态：`occupants` 为当前 `docked` 的无人机（按 drone_id 排序），`reservations` 为当前空闲、有 home 且不在 home 位置的无人机（`returning`，按 drone_id 排序），快照另含静态的 `home_drones`。home 分配已保证占用/预留总数不超过该 pad 的 `capacity`；`_sync_facility_state` 在 docking 时仍显式检查容量。连续安全约束（`2*radius_m` 分离）始终优先：一个 pad 只有一个世界坐标点，同一时刻至多一架无人机能物理停靠在该点。因此 `capacity>1` 只表示允许多架无人机共享该 home/预留槽位；额外的 home 持有者会保持 `returning` 并在远处等待（规划器把已被占用的 pad 目标判为不安全/不可达），不会叠放在 pad 上，也不会被当作 docked 或充电。这里没有公平队列、FIFO 或抢占调度：通常要等当前占用者起飞离开后其他持有者才能靠近，不是完整的 pad 排队模型。

**充电。** 仅当同时满足：资源层已启用（`resource_model != "none"`）、无人机 `idle` 且位于自己的 home pad、本时步未移动（`moved=False`）、该 pad `available=True` 且 `charging=True`、且其资源模型的有效 `idle_recharge_wh_per_tick > 0` 时，才在该时步末端充电；若无人机处于 `maintenance`/`faulted`/`grounded` 不可用状态，即使已 docked 也不充电。充电量由**该无人机**的资源模型决定（全局 `resource_idle_recharge_wh_per_tick` 或 `drone_profiles` 的覆盖值），按 `recharge()` 线性增加并截断到该机 `battery_capacity_wh`；本轮没有 per-pad 充电速率覆盖。电量为 0 的充电速率、`charging=False` 的 pad、不可用 pad、非 home pad、非静止状态或不可用无人机都不产生充电事件也不增加电量。`"basic"` 下旧资源层“任意静止即充电”的通用行为被禁用：停在不属于自己 home 的 pad（即使该 pad 可充电）或在别处被保持/等待的无人机不会充电。电池达到容量时发出一次 `charge_finished(reason="battery_full")`，之后保持 `docked` 且不会重复产生 `charge_started`/`charge_finished`。

**事件。** `"basic"` 下新增（均带 `drone_id`、`pad_id`、`tick` 与 `reason`，充电事件另带 `battery_wh`/`battery_capacity_wh`/`charge_rate_wh_per_tick` 等数据）：`pad_reserved`（空闲且有 home 的无人机不在 home，开始返航预留，reason=`returning_home`）、`pad_released`（预留因 `docked` 或 `assigned_task` 结束）、`docked`（reason=`at_home`）、`departed`（reason=`assigned_task` 或 `left_home`）、`charge_started`（reason=`docked`）、`charge_finished`（reason=`battery_full`、`assigned_task` 或 `left_home`/undocked）。事件只在状态变化时发出；构造时的初始 home 分配/初始 docked/reserved 状态直接体现在快照与 `home_pads` 中，不发出初始事件（首个时步起才按变化发事件）。默认 `"none"` 不发出任何设施事件。

**快照、日志、指纹与回放。** 启用 `"basic"` 时快照顶层额外包含 `facilities`（按场景 pad 顺序的状态列表，每项含 `id`、`position`、`capacity`、`available`、`charging`、`occupants`、`reservations`、`home_drones`）与 `home_pads`（按无人机索引的 pad id 或 null）；快照顶层始终包含 `facility_model`，`planner` 始终包含 `facility_model` 与 `pad_capacity`，`"basic"` 时 `planner` 另含归一化的 `facility_pads` 与 `home_pads`。仅启用 `"basic"` 且没有提交过生命周期命令时，`snapshot()["drones"]` 的 `lifecycle`/`home_pad` 才按本节原有规则出现；生命周期命令会额外引入 `lifecycle`（见下一小节）。`session_log["options"]` 始终记录 `facility_model` 与 `pad_capacity`；`"basic"` 时 `session_log` 顶层另含 `home_pads` 与 `facility_pads` 供核对（回放时 home 分配由场景、`starts` 与选项确定性重算，而不是信任日志里的派生字段）。配置指纹（`FINGERPRINT_SCHEMA_VERSION=3`）新增 `facility` 块（模型与 `pad_capacity`；`"basic"` 时还包括归一化 pads 与 home 分配），因此设施模型、pad 标志/容量与默认槽位数变化都会改变指纹，而默认 `"none"` 之间仅 `pad_capacity` 不同也会因记录选项不同而指纹不同。旧日志缺少 `facility_model`/`pad_capacity` 选项时按 `none` 与 1 回放；从 basic 日志中删除这些选项会回放为 `none`（不再生成设施状态/事件）。

**与资源保护共存及已知限制。** 资源层的派单可行性估计、运行期 `can_step` 保护与 `fleet_held(reason="resource_guard")` 语义保持不变；`"basic"` 下资源保持整队原位时，已 docked 且静止且处于 `available` 的无人机仍按上述规则充电（因此可供能恢复），而 `returning`、执行任务中的无人机或处于 `maintenance`/`faulted`/`grounded` 的无人机即使被迫静止也不会充电；电池不会被扣为负。返航/执行任务未预留额外电池裕度：若无人机在返航途中电量不足以支付下一步，会被资源保护永久保持且无法充电（死锁），这既是安全行为也是本子集的已知限制；调度估计仍会检查任务电量储备，但不检查返航电量。上述返航电量缺口在启用 opt-in `emergency_model="basic"` 后由下一节的返回储备/应急监视处理；默认 `none` 下仍是本设施层的历史行为。未实现：自动/概率维护或故障注入（人工状态命令见下一小节）、充电/换电曲线或温度/老化模型、成本与充电结算、动态 pad 可用性/容量或预约变更、pad 排队公平性/优先级/VIP 抢占、per-pad 充电速率、按无人机异构的 home pad 策略、启动器与浏览器接线；本模型不是飞行安全认证模型。测试见 `tests/test_facility_model.py`。

#### 连续三维引擎的人工无人机生命周期状态（P0 生命周期子集）

本节在连续三维引擎中增加**人工**运行状态（operational status），默认所有无人机为 `available`，不改变既有调度、资源、设施与体素引擎的默认行为。状态由调用方通过引擎 API 或服务端点显式提交，不包含概率故障、自动低电量/应急改航（该能力由 opt-in `emergency_model` 小节单独提供）、维护成本结算或浏览器表单。

**引擎 API。** `engine.set_drone_status(drone_id, status, *, duration_ticks=None, reason="")` 校验后返回受理时的 `engine.tick`。`status` 可为 `maintenance`、`faulted`、`grounded` 或 `available`；`idle` 与 `repaired` 是 `available` 的别名（引擎内部与快照始终规范化为 `operational_status="available"`）。`duration_ticks` 仅允许用于 `maintenance`，必须是正的 `int`（拒绝 bool）；省略或 `None` 表示保持到显式恢复。`faulted`/`grounded` 不支持时长并保持到显式恢复（传入 `duration_ticks` 会被拒绝）。`reason` 必须是长度不超过 256 的字符串，可省略为空字符串。`drone_id` 必须是当前存在的整数索引。命令与订单一样排队进入 `_pending` 并写入 `_inputs`（输入类型 `"drone_status"`，含 `drone_id`、`status`、`duration_ticks`、`reason`），在**下一次 `step()`** 的 `_apply` 中按输入顺序生效；提交后、步进前快照仍显示旧状态。`engine.lifecycle_state(drone_id)` 返回该机当前的可读生命周期记录（也用于 `GET /api/drones/{id}/status`）。

**任务与校验。** 对仍有活动任务（`drone.task_id is not None`）的无人机提交任何状态命令会立即抛出 `ValueError`，不进入输入/队列，也不改变任务归属、取件/送达状态或任务时钟；必须等任务完成（或取消后再空闲）才能修改状态。若在排队与生效之间出现活动任务，应用阶段会保留任务归属并仅发出 `drone_status_ignored(reason="active_task")`。对当前已是同一状态的请求是幂等的：应用时发出 `drone_status_ignored(reason="unchanged")`，不重置 `since`、不延长/替换已有维护时长、不改变原因。所有命令在提交时和生效时均被确定性校验。

**时间语义。** 命令生效时 `operational_since_tick = tick + 1`（即下一次快照可见的 tick）；`maintenance` 的 `operational_until_tick = since_tick + duration_ticks`。引擎在步末 `self.tick += 1` 之后、下一次设施同步之前检查 `maintenance` 到期：当 `tick >= until_tick` 时自动恢复为 `available`，`cause="duration_expired"`，并清除 `until`/`reason`（原因只保留在结束事件中）。到期检查发生在该步派单之后，因此到期的那一时步仍不参与派单/返程/充电，下一时步才重新可派单。`faulted` 与 `grounded` 没有到期检查，只能由 `available`/`repaired` 命令恢复。`available` 的 `operational_reason` 为空字符串；`maintenance`/`faulted`/`grounded` 保存最近一次命令的原因。

**快照字段。** 每个连续快照的 `drones[*]` 始终新增 `available`（bool）、`operational_status`、`operational_since_tick`、`operational_until_tick`（无到期时为 `null` 或整数）与 `operational_reason`；顶层新增 `unavailable_drones`（当前非 `available` 的 drone_id 升序列表）。既有任务派生 `status` 保持原义：不可用的空闲无人机仍为 `idle`。`lifecycle` 在 `facility_model="basic"` 下照旧存在；未启用设施时仅在提交过至少一条生命周期命令后出现（此前快照结构不变）。存在不可用状态时 `lifecycle` 返回该状态（`maintenance`/`faulted`/`grounded`），否则保持既有设施/任务标签（`idle`/`returning`/`docked`/`charging`/`to_pickup`/`delivering`）。`config_fingerprint` 与 `FINGERPRINT_SCHEMA_VERSION` 不因运行期生命周期命令或状态改变（状态不属于配置）；无生命周期命令时指纹与之前完全一致。

**调度与运动。** `_dispatch` 的空闲候选与承诺超时重分配候选都只包含 `operational_status="available"` 的无人机；不可用无人机仍在快照中、仍被规划器保持原位（目标为当前位置），不进入候选矩阵，不增加 `idle_count`。`planning_decided.request_count` 仍为全队数量。任务完成/取消后的空闲无人机如不可用也不会被派单。规划/连续分离/轨迹/动力学/资源守卫的既有语义不变：不可用无人机保持原地、不产生轨迹曲线，也不会因资源守卫被移走。

**与设施协调。** 不可用无人机不参与返航（即使有 home pad 也停在当前位置），且 `_sync_facility_state` 会：若它正在充电，发出 `charge_finished(reason=<maintenance|faulted|grounded>)` 并清除该机充电标志、停止充电；若它正在返航预留，发出 `pad_released(reason="unavailable", operational_status=<status>)` 并释放预留；已 `docked` 的无人机**保留其 pad occupant 名额**（因此 `occupants` 与容量账本保持一致），但既不再充电也不会被派单。它恢复 `available` 后：在 home 且仍为 occupant 的可重新进入充电序列；不在 home 的重新发出 `pad_reserved(reason="returning_home")` 并开始返航。不可用期间通用静止充电（`facility_model="none"` 的旧资源层）同样被禁用；恢复为 `available` 后按原规则恢复。资源层的 `fleet_held(reason="resource_guard")`、电量扣减/上限与派单可行性估计均不变；不可用无人机为空闲静止也不会充电（因此不会因静止“回血”）。

**事件与审计。** 有效状态变化发出 `drone_status_changed`，含 `tick`（处理转换的引擎 tick）、`drone_id`、`from_status`、`to_status`、`reason`、`cause`（`"command"` 或 `"duration_expired"`）、`duration_ticks`、`until_tick`、`since_tick`；到期结束事件另带 `ended_duration_ticks` 与 `ended_until_tick`，并保留原维护 `reason`。被忽略的命令发出 `drone_status_ignored`，含 `drone_id`、`requested_status`、`current_status`、`reason`（`"unchanged"` 或 `"active_task"`）与 `command_reason`。两类事件都出现在 `event_log`、`events_since()`、会话日志 `engine_events` 与账本中。`engine.lifecycle_ledger()` / `engine.ledger()["lifecycle_ledger"]` 提供按输入顺序的状态变化历史、按 drone 分组的 `by_drone`、被忽略命令与计数（`status_changes`、`maintenance_starts`、`maintenance_finishes`、`faults`、`groundings`、`restorations`、`duration_expirations`、`ignored_commands`）；`safety_ledger()["counts"]` 另外累计 `status_changes`、`maintenance_starts`、`maintenance_finishes`、`groundings`、`restorations`，`faults` 也计入进入 `faulted` 的状态变化。

**服务端点。** `POST /api/drones/{drone_id}/status` 请求体为 `{"status": "...", "duration_ticks": <可选正整数>, "reason": "<可选字符串>"}`，经与引擎 API 相同的校验；成功返回 `202` 与 `{"drone_id", "status": "status_change_queued", "requested_status", "operational_status", "duration_ticks", "reason", "tick_received", "effective_tick"}`（`effective_tick` 为受理时的当前 tick，命令在下一次步进生效）。非法 drone_id/状态/时长/原因或活动任务拒绝返回 `400 {"error", "code": "invalid_input"}`；队列满返回 `429 {"error", "code": "capacity"}`。`GET /api/drones/{drone_id}/status` 只读返回 `{"tick", "drone": <lifecycle_state>}`；`/api/state` 的每个 drone 自动包含上述可用性字段；只有 `map_mode="continuous"` 与 `mode="3d"` 支持这些端点，体素/二维返回 `400`。`GET /api/ledger` 的连续模式结果新增 `lifecycle_ledger` 键。`/api/session` 的日志会记录排队的 `drone_status` 输入与两类状态事件，`from_session_log`（以及 `replay_continuous_session_log`）按 `(effective_tick, input_seq)` 确定性重放；不含 `drone_status` 输入/事件的旧日志回放时所有无人机默认为 `available`。旧会话日志无需新字段即可回放。

**范围与限制。** 本轮只实现人工状态注入及其调度/设施/资源/审计协调；不含概率或自动故障注入、按飞行时长/温度退化的维护策略、维护成本或停机成本结算、换电、状态命令的浏览器表单或启动器入口、任务进行中的安全中止/重新分派；活动任务期间的状态命令一律拒绝并保留任务归属。自动低电量归航/应急改航由下一个 opt-in `emergency_model` 小节单独实现，本生命周期层自身不触发它。不可用无人机在资源耗尽时仍保持原地而不产生额外“救援”行为，这是本子集的已知边界。测试见 `tests/test_drone_lifecycle.py`。

#### 连续三维引擎的低电量应急返航/备降基础（P0 子集，opt-in）

本节在连续三维引擎上增加**默认关闭**的低电量应急返航/备降基础，不实现天气、空域、故障触发改航、成本变化、动态障碍或 UI/启动器接线。它复用既有设施/充电位、资源和生命周期层，不改变体素/2D 引擎。`emergency_model="none"`（默认）保持所有既有行为、事件与指纹不变；`"basic"` 必须同时启用 `resource_model != "none"` 且 `facility_model="basic"`，否则引擎构造、`create_server` 与 CLI 都会抛出/报告明确错误（CLI 退出码 2）。`drone_swarm_sim/emergency.py` 提供 `emergency_model_names()`（`none`/`basic`）与 `validate_emergency_model`。

**能量估计与派单返回储备。** 对无人机当前电量 `B`、该机资源模型 `m`（`drone_profiles` 覆盖优先），定义：

- `pickup_m = ceil(drone_position → task.origin 的欧氏距离 / max_step_m) * max_step_m`（已取件时为 0）；`delivery_m = ceil(task.origin → task.destination / max_step_m) * max_step_m`（已取件时起点改用当前定位）。
- 返回腿：从 `task.destination` 出发，优先自己的 home pad（若 `available` 且规划器静态可达），否则取按欧氏距离排序（场景顺序破平）的最近可用且静态可达 pad；`return_m = ceil(destination → pad / max_step_m) * max_step_m`，`return_wh = m.step_energy(return_m, 0)`（空载）。
- `required = m.mission_energy(pickup_m, delivery_m, weight_kg) + m.battery_reserve_fraction * m.battery_capacity_wh + return_wh`。没有任何可用/静态可达返回 pad 时 `required = None`（视为不可行）。

`emergency_model="basic"` 下派单可行性保留原有载重/任务能量/储备规则，并要求 `B` 在扣除 `return_wh` 后仍能通过该机 `can_mission(...)`；因此不会给无法估计返航的任务派单，且 `resource_infeasible_pairs` 照常累加。返回腿用**向上取整的欧氏直线距离**，是比直线本身保守、但不是无碰撞实际航迹长度；不把当前 pad 排队/容量计入派单估计，实际绕行仍可能超过估计并由运行期监视器兜底。每步（排队命令应用后、派单/规划前）对可用无人机重新计算 `required`：预取件任务使用当前定位到取货点；已取件任务只计算当前定位到送达点的剩余配送腿，再加储备与该机从送达点返回可用 pad 的估计。

**预取件任务：中止、改派排队与返航。** 当 `required is None` 或 `B < required`（容差 1e-9 Wh）时，立即对订单执行安全中止：调用 `_finish_pickup_leg` 保留已累计的 `pickup_distance_m`/`pickup_shortest_length` 等计量，清空无人机的 `task_id` 与 `picked_up`，清空 `task.drone_id`/`assigned_time`/`commitment_expiry_tick`，设置 `cooldown_ticks` 冷却，发出 `order_requeued(reason="emergency_low_battery", old_drone_id, new_drone_id=None, battery_wh, battery_capacity_wh, required_energy_wh)`；不增加 `reassigned_tasks`，改用 `emergency_requeues`。然后按实际电量/容量选 pad：home 优先，若 home 在当前电量下不可达（或容量满/静态不可达）则选电量可达且静态可达的最近可用 pad（容量计入 occupants+reservations）；选中则预留/占用并在后续时步按既有规划器飞往该 pad，否则进入 hold。重排后的订单仍按原优先级/到期/罚金规则参与后续派单；它的 `pickup_shortest_length` 会继续累计，任务没有虚假完成或失败。

**已取件任务：保守继续、备降、充电后续送。** 已取件订单不重排、不改归属、不缩短任务。若 `B` 仍能覆盖剩余配送 + 储备 + 从送达点返回可用 pad 的估计（同一 `required` 公式，取件腿为 0），继续正常配送。否则，按**当前电量实际可达**选择最近的可用 pad（不特别优先 home，仍需静态可达和容量槽位），保留原 `drone.task_id`/`picked_up`/`pickup_time`/距离计量，发出 `emergency_landing(reason="low_battery", task_id, pad_id, alternate_pad, ...)` 并飞往该 pad；到达后订单保持 `delivering` 且归属不变，不触发完成或失败。无人机占用该 pad 的 occupant 槽位（不计入 `home_drones`；若该 pad 恰好是 home 也只是占用，不 dock），若 pad `available` 且 `charging` 则按该机资源模型在此时充电；当电量重新达到“剩余配送 + 储备 + 从送达点返回可用 pad”时，释放 pad 占用/停止充电并恢复配送到原 `task.destination`，最终由正常到达逻辑完成。没有可用 pad 可达时，在原地保持并发出 `emergency_hold(reason="no_usable_pad", task_id, picked_up=True, ...)`，不移动、不扣电、不改归属、不虚假完成；hold 在本阶段是终态（没有自动恢复/人工救援入口）。

**空闲低电量：备降与保持。** 对没有任务且可用的无人机，若其 home pad 仍可正常返航（可用、静态可达、容量槽位可用、电量足够支付 home 估计距离），保持原设施返航/充电行为。若 home 存在但当前电量不足或 home 不可用/静态不可达/无空槽，则选择当前电量可达、静态可达、有空槽的最近可用 pad（不特别优先 home）作为备降：预留→到达后占用该 pad、成为 `emergency_state="landed"`；若 pad 可充电则按该机资源模型充电（`charge_started(reason="emergency_landed")`），电量足够返航时释放占用并飞回自己的 home（`emergency_state="returning"`），到达 home 后由设施层正常 `docked`/充电。没有任何 pad 可达时发出一次 `emergency_hold(reason="no_usable_pad", task_id=None, ...)`，原地保持并释放原 home 预留；没有 home 的空闲无人机仍保持既有设施“原地等待”语义，不自动备降。hold 事件每个 episode 只发一次，统计也只加一次。

**容量、占用、事件与生命周期协调。** 应急目标的选取在运行期检查 `capacity - occupants - reservations`（计入自身已有预留），选中先 `pad_reserved`（reason=`emergency_return`/`emergency_landing`），到达时释放预留并加入目标 pad 的 `occupants`（home 的无任务返航仍交给既有设施 dock 路径）；离开时停止充电并发出 `departed`/`charge_finished`，因此 `facilities[*].occupants/reservations` 与容量账本保持一致。事件：`emergency_return`（空闲/预取件改航决策）、`emergency_landing`（已取件备降决策）、`emergency_pad_arrived`（到达应急 pad；`alternate_pad` 表示是否非自己的 home）、`emergency_hold`（无可用 pad），决策/到达/hold 事件包含 `drone_id`、`task_id`（或 `null`）、`pad_id`（适用时）、`reason`（`low_battery` 或 `no_usable_pad`）、`battery_wh`、`battery_capacity_wh`、`required_energy_wh`，决策还带 `energy_to_pad_wh`/`distance_to_pad_m`。快照的 `drones[*]` 仅在 `basic` 下新增 `emergency_state`（`returning`/`landed`/`holding`/`null`）与 `emergency_pad`。统计/结果键：`emergency_returns`（决策次数）、`emergency_landings`（已取件备降决策次数）、`emergency_alternate_landings`（实际到达非 home pad 的次数）、`low_battery_holds`、`emergency_requeues`；`safety_ledger()["counts"]`（及 `engine_stats`）按对应事件/统计给出 `emergency_returns`、`emergency_landings`、`emergency_alternate_landings`、`emergency_pad_arrivals`、`emergency_requeues` 与 `low_battery_holds`。应急改航只改规划目标和/或任务归属，仍经过同一套目标规划、轨迹、连续分离、动力学、资源 `can_step` 与整队保持守卫；不会绕开碰撞或电池保护，不会把电池扣为负；不可用无人机不派单、不充电、不移动，在途应急目标会被取消并释放预留，已占用 pad 的不可用无人机保留 occupant 但停止充电。planning/dispatch 决策事件与回放仍为确定性的；应急事件只依赖电量、路径与配置状态。

**日志、指纹、服务与 CLI。** `session_log["options"]` 始终记录 `emergency_model`，快照顶层与 `planner` 也记录它；仅 `basic` 时配置指纹 payload 增加 `emergency` 块（`FINGERPRINT_SCHEMA_VERSION` 仍为 4），默认 `none` 的既有指纹不变。旧日志缺该键时回放为 `none`；`basic` 日志的应急事件由输入、电量与路径确定性重放（不记录人工改电量）。`create_server(..., emergency_model="none"|"basic")` 仅在连续 3D 模式接受非 none，体素/2D 抛 `ValueError`；要求资源模型启用且设施 `basic`，否则明确报错。`run_session_server.py` 新增 `--emergency-model {none,basic}`，在非 continuous 模式使用、或 `basic` 缺少 `--resource-model`/`--facility-model basic` 时以退出码 2 报参数错误。图形启动器已在“运营与结算（连续地图）”区域提供应急模型下拉（`--emergency-model`），并在本地校验上述资源模型/设施模型前置条件；浏览器会话页面 UI 尚未接入该开关。

**范围与限制。** 不包含天气/空域/故障触发的改航或任务取消策略、概率故障注入、动态 pad 可用性/容量/预约、pad 排队公平性或跨机交接、备降后改派给另一架无人机的取件后任务救援、换电、充电曲线、额外成本结算或 UI 接线。返航能量仍用取整欧氏直线近似，实际绕行（例如建筑迫使的长航迹）可能使同一任务反复出现“派单—低电量—重排”抖动；本子集不学习绕行代价，也不保证订单一定完成。hold 是终态、不会自动恢复；容量用尽时无人机可能等待/备降失败而 hold；没有 home 的空闲无人机不自动备降。`emergency_model="basic"` 是 P0 基础安全策略，不是飞行安全认证；不声称完整实现 PLN-04 或 SAF-03。测试见 `tests/test_emergency_return.py`。

#### 连续三维引擎的按单成本结算基础（P0 MKT-04 部分，opt-in）

本节只覆盖连续三维引擎的**简化成本/结算基础**：可配置成本项、按单结算账本、引擎/结果指标，以及构造参数、会话选项、指纹、服务与 CLI 的接线。默认 `settlement_model="none"`，不改变任何既有结果字段、事件、快照或体素/二维行为；不实现应急改航、动态障碍、维护排程、维护/故障停机成本或任意真实财务模型。

**模型与费率。** 新模块 `drone_swarm_sim/settlement.py`（仅标准库）提供名称注册表 `none`（默认）与 `basic`、`validate_settlement_model`、`validate_settlement_rates`、`resolve_settlement_model`、`build_settlement_ledger`。所有费率必须是有限非负实数（拒绝 bool、字符串、NaN/Inf 与负数；零合法并可关闭对应成本项），`commission_rate` 还必须在 `[0, 1]`。默认费率仅为示意性的 `sim_currency` 仿真货币单位：

| 成本项 | 费率键（引擎/CLI 前缀 `settlement_`） | 默认值 | 单位/公式 |
| --- | --- | --- | --- |
| 能源 | `energy_per_meter` | 0.002 | 每米；`energy_per_meter * distance_m` |
| 电池折旧 | `battery_depreciation_per_meter` | 0.001 | 每米；`battery_depreciation_per_meter * distance_m` |
| 充电 | `charging_fee_per_order` | 0.25 | 每个**已完成**订单固定费用 |
| 维护 | `maintenance_fee_per_order` | 0.30 | 每个已完成订单固定费用 |
| 起降位/垂直起降场费 | `pad_fee_per_order` | 0.20 | 每个已完成订单固定费用 |
| 保险 | `insurance_fee_per_order` | 0.10 | 每个已完成订单固定费用 |
| 人工/监控 | `labor_fee_per_order` | 0.40 | 每个已完成订单固定费用 |
| 平台佣金 | `commission_rate` | 0.15 | 已确认收入的比例；`commission_rate * reward` |

`distance_m = pickup_distance_m + delivery_distance_m`，是连续引擎在任务处于取货段/配送段时**实际已提交移动**的累计距离（米），沿重分配保留在同一任务上；与 `deadline_ticks`/`late_penalty` 无关。`Task` 新增 `pickup_distance_m` 与 `delivery_distance_m`（默认 `0.0`），只有连续引擎会累加；体素/二维旧任务直接读取默认值。即使 `settlement_model="none"`，连续引擎也累加该距离（不改变任何既有结果或事件语义）。

**按单公式。** 对每个已完成订单：

```
energy_cost                = energy_per_meter * distance_m
battery_depreciation_cost  = battery_depreciation_per_meter * distance_m
charging_cost              = charging_fee_per_order
maintenance_cost           = maintenance_fee_per_order
pad_fee_cost               = pad_fee_per_order
insurance_cost             = insurance_fee_per_order
labor_cost                 = labor_fee_per_order
direct_cost                = energy_cost + charging_cost + maintenance_cost
                           + battery_depreciation_cost + pad_fee_cost
                           + insurance_cost + labor_cost
platform_commission        = commission_rate * reward
total_cost                 = direct_cost + platform_commission
owner_net                  = reward - penalties - direct_cost - platform_commission
platform_profit            = platform_commission        # 未建模平台自身成本
overall_profit             = reward - penalties - direct_cost
                           = owner_net + platform_profit
```

`penalties` 是任务已实际计入的 `penalty_applied`（超时罚金最多一次，语义不变）。每条结算记录包含 `task_id`、`status`、`completed`、`quoted_reward`、`reward`、`penalties`、`pickup_distance_m`、`delivery_distance_m`、`distance_m`、七个成本项、`direct_cost`、`platform_commission`、`platform_commission_rate`、`total_cost`、`owner_net`、`platform_profit`、`overall_profit` 以及 `formulas` 公式字符串；不含任何墙钟值。

**示例。** 设 `reward=100`、`penalties=10`、`distance_m=10`，费率为 `energy_per_meter=0.5`、`battery_depreciation_per_meter=0.25`、充电/维护/起降位/保险/人工费为 `1/2/0.5/0.25/3`、`commission_rate=0.2`：能源成本 5、电池折旧 2.5、固定费用合计 6.75，`direct_cost=14.25`，`platform_commission=20`，`total_cost=34.25`，`owner_net=55.75`，`platform_profit=20`，`overall_profit=75.75`。

**完成与未完成订单。** 只有到达终态（`completed`、`cancelled`、`expired`、`rejected`）的任务进入结算账本；等待/已分派/配送中的任务暂不结算。未完成订单 `reward=0`，因此 `platform_commission=0`；仅按实际飞行距离收取能源与电池折旧，五项按单固定费用为 0；已产生的 `penalties` 照常计入；`owner_net=overall_profit=-penalties-direct_cost`，`platform_profit=0`。结算账本按 task id 排序，`summary` 汇总 `settled_tasks`、`settled_completed_tasks`、`settled_distance_m`、`revenue`、`penalties`、各成本项、`direct_cost`、`platform_commission`、`total_cost`、`owner_net`、`platform_profit`、`overall_profit`。

**引擎 API 与指标。** `ContinuousUrbanSimulationEngine(..., settlement_model="none"|"basic", settlement_energy_per_meter=..., ...)` 新增模型与八个费率关键字；`settlement_rates` 为规范化费率字典，各项亦可从 `settlement_<rate>` 属性读取。只读 `engine.settlement_ledger()` 从当前任务状态与费率确定性派生（`enabled`、`model`、`rates`、`records`、`summary`、`formulas`、`treatment`、`notes`），并作为 `ledger()["settlement_ledger"]` 暴露；默认 `none` 时账本 `enabled=false`、无记录、汇总为 0。开启 `basic` 时 `result()`（以及快照 `summary`）**追加** `settled_tasks`、`settled_completed_tasks`、`settled_distance_m`、`energy_cost`、`charging_cost`、`maintenance_cost`、`battery_depreciation_cost`、`pad_fee_cost`、`insurance_cost`、`labor_cost`、`direct_cost`、`platform_commission`、`total_cost`、`owner_net`、`platform_profit`、`overall_profit` 与 `settlement_model`；其数值与账本 `summary` 一致。既有 `revenue`、`penalties` 与 `net_profit` 的定义保持不变：`net_profit = revenue - penalties` 是**未扣除直接成本与佣金**的旧口径；结算感知口径请使用 `overall_profit`（总收入-罚金-直接成本，含平台佣金）或 `owner_net`。`metrics.py` 的机器可读字典为上述字段增加可选条目（仅 continuous scope，来源标记 `optional=true`）。

**选项、指纹、回放与兼容。** 结算模型与全部已解析费率写入 `session_log["options"]`（键为 `settlement_model` 与 `settlement_<rate>`）、快照顶层 `settlement_model` 与 `planner.settlement_model`/`planner.settlement_<rate>`、`config_fingerprint` 的 `settlement` 块（`FINGERPRINT_SCHEMA_VERSION` 升至 4）。默认 `none` 与显式 `none` 的指纹相同；开启或修改任一费率会改变指纹。`from_session_log`/`replay_continuous_session_log` 把旧日志缺失的结算选项按 `none` 与默认费率回放，订单/事件/回调状态一致；新日志可按原模型与费率精确回放，结算账本与结果逐字段一致。

**服务与 CLI。** `create_server(..., settlement_model=..., settlement_energy_per_meter=..., ...)` 将模型与费率传入连续引擎；非 `continuous` 的体素三维/二维模式显式拒绝非 `none` 结算模型以及非默认的结算费率（`ValueError`），默认调用不变。`GET /api/ledger` 的连续结果保留原有字段并新增 `settlement_ledger`；体素/二维的最小兼容账本不变。`run_session_server.py` 新增 `--settlement-model {none,basic}` 与 `--settlement-<rate>`（kebab-case，如 `--settlement-commission-rate`）标志，帮助文本标注仅 continuous；在体素/二维使用 `--settlement-model basic` 或非默认费率标志、无效模型或越界/NaN 费率会得到 argparse 退出码 2 与明确错误。默认调用不传结算参数、保持 `none`。图形启动器也已在“运营与结算（连续地图）”区域接入结算模型与八项费率（仅非 none 结算模型时传入 `--settlement-model` 与全部费率；浏览器会话页面没有结算面板）。

**限制。** 这是简化会计基础，不是真实财务模型：没有税费、没有市场定价的保险、没有分时电价/融资、没有平台自身运营成本模型（`platform_profit` 仅等于佣金），维护/故障停机成本、按飞行小时/温度退化的电池成本、换电与充电调度成本均未纳入；固定费用按"每个已完成订单"计，不按实际占用时间；未完成订单只计距离可变成本与已发生罚金。维护/故障生命周期状态本身不产生成本。结算账本不发出单条事件，完全由任务状态与配置派生，因此不会改变事件日志、调度、准入、规划、轨迹、动力学、资源或设施语义。测试见 `tests/test_settlement.py`：`python -m unittest discover -s tests -p "test_settlement.py" -v`。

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

上表是三维快照 `summary` 的指标定义；机器可读的统一字典见 `drone_swarm_sim/metrics.py` 的 `METRIC_DICTIONARY`，它还包含 2D、连续引擎、账本字段（订单漏斗、决策耗时、安全事件率）与资源层可选电池字段，并给出每个指标的公式、分子/分母、单位、适用范围及是否为墙钟耗时。修改指标或结果字段时应同步更新字典与 `tests/test_p0_ledgers.py` 的字段核对。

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

## 场景库与无头实验（P0 EXP-01 / SIM-06）

`scenarios/library.json` 是版本化的 P0 实验场景清单（`schema_version: 1`，`library_version: p0-exp-01-v1`），根目录的 `run_scenario_library.py` 是仅使用 Python 标准库的无头确定性运行器。运行器只调用现有连续/体素引擎、规划器与只读账本，不修改模拟默认值、旧版体素语义、浏览器、启动器或服务，也不包含天气、自动故障、通信或空域功能。

### 运行与产物

```powershell
python run_scenario_library.py --help
python run_scenario_library.py --list
python run_scenario_library.py --quick
python run_scenario_library.py
python run_scenario_library.py --scenario continuous_dynamic_obstacles,legacy_voxel_baseline --repeat 2
python run_scenario_library.py --manifest scenarios/library.json --output outputs/scenario_library_report.json
```

- 默认按清单顺序运行全部 `implemented` 场景，写出 `outputs/scenario_library_report.json`、同名的 `.md`，以及 `outputs/scenario_library_report_events/<id>.jsonl`（每个场景的确定性事件日志，即 `engine.event_log`）。`--no-events` 关闭事件日志，`--events-dir DIR` 改变目录。
- `--quick` 在未给 `--scenario` 时只运行清单中标记 `quick: true` 的子集；`--scenario` 可重复或逗号分隔，显式选择时不受 `quick` 过滤。`--repeat N` 用同一份已解析配置重复运行并比较确定性摘要，默认 1。`--manifest`、`--output` 可替换清单与 JSON 报告路径，`.md` 始终写在 JSON 同目录同名位置。
- 清单中 `planned` 条目永不运行，在报告的 `skipped` 中以 `status: "planned"` 和 `reason` 列出；被 `--scenario`/`--quick` 排除的已实现场景为 `filtered_out`；若场景声明 `scipy`/`ortools` 求解器而当前 Python 未安装对应可选依赖，状态为 `skipped_optional_solver`（原因明确，不计为失败）。参数/清单错误由 `load_manifest`/CLI 抛 `ScenarioLibraryError` 或退出码 2 报告；单个场景运行或期望校验失败会在 `runs[*].status` 中记为 `failed`/`error`，不会阻止其他场景继续。
- 当前 `python` 环境实测：未安装可选 SciPy/OR-Tools 时清单不声明它们，因此全部已实现场景可运行；报告中的耗时仅是本机 `engine.step()` 局部墙钟观测。

### 清单字段与确定性订单轨迹

每个 `implemented` 场景记录：`id`、`name`、`description`、`family`、`status`、`engine`（`continuous` 或旧版 `voxel`）、`scene`（相对清单目录的 UrbanScene JSON；运行器不支持 GeoJSON/CityJSON 输入并会明确报错）、`seed`、`ticks`、`fleet: {count, starts?}`（`starts` 缺省时由引擎确定性选择）、`engine_options`（传给对应引擎构造器的选项，只允许该引擎支持的键；例如 `facility_model`/`emergency_model`/`settlement_model`/`drone_profiles`/`trajectory`/`dynamics` 或体素侧 `voxel_size_m`/`fleet_planner`/`admission_policy`）、`config`（`SimulationConfig` 的可选字段 `planning_horizon`/`queue_limit`/`resume_at`/`max_wait`/`solver`/`reuse_routes`/`yield_idle`；`drone_count`/`ticks`/`seed`/`arrival_rate=0` 由运行器从顶层字段设置）、`orders`、可选的 `injections`、`expect`、`notes`、`tags`、`quick`。清单顶层另有 `order_trace_notes` 与 `injection_notes` 说明格式。

`orders` 的 `count` 必须等于 `schedule`（`[tick, 订单数]` 列表）的计数总和；`endpoint_pool_size >= 2`；`prefer_scene_pads` 为真时先用场景中自由的 pad 位置填充端点池；`hub_every > 0` 时每第 `hub_every` 单（按序号）从端点池第一个点出发。运行器先用引擎自身创建规划器，再确定性采样端点：连续引擎从 `planner.nodes` 中取通过 `ContinuousSceneMap.is_point_free` 且不在任何已声明障碍体积（按 `radius_m` 外扩）内的节点；旧体素引擎取最大 6 连通自由分量的体素。采样与订单生成使用两个独立 RNG，种子为 `sha256(scenario_id|seed|"endpoints" 或 "orders")` 的前 8 字节，不使用全局随机状态或 `hash()`。每单随机抽取顺序固定为 `priority`、`weight_kg`、`deadline_ticks`、`reward`（仅 `random_uniform` 时抽取）、`late_penalty`；`cycle` 按订单序号取用、不消耗随机数。每个订单在创建前仍由引擎校验端点自由/在界，触发器的实际轨迹由引擎日志中的订单输入对照生成轨迹验证。

`priority`/`reward`/`weight_kg`/`deadline_ticks`/`late_penalty` 均使用取值配方对象：`{"mode":"fixed","value":...}`、`{"mode":"cycle","values":[...]}`、整数型 `random_int`（`min`/`max`，`priority` 与 `deadline_ticks` 可用）、数值型 `random_uniform`（`min`/`max`/`decimals`，`reward`/`weight_kg`/`late_penalty` 可用）；`reward` 另支持 `distance_formula`（`base + per_meter*distance_m + weight_fee_per_kg*weight_kg`，再乘 `1 + priority_surcharge*priority`，保留 6 位；距离在连续引擎为静态欧氏米，旧体素为曼哈顿体素距离乘 `voxel_size_m`）；`late_penalty` 另支持 `fraction_of_reward`（`min_fraction`/`max_fraction`/`decimals`）。`deadline_ticks` 的 `fixed/cycle` 值可为 `null`（无截止）；实际罚金为正而截止为空会在生成轨迹时明确失败。与定价模型的关系沿用引擎语义：`manual` 使用运行器给出的 `reward`；`ride_hailing` 会按引擎公式重写 `reward`，因此该场景的已记录订单哈希会与生成轨迹哈希不同，运行器把奖励重定价视为预期并只比较其余字段。

### 注入、检查与报告

`injections.obstacles` 的每项在 `at_tick` 调用一次 `engine.update_obstacles(add, remove)`（在该时步 `step()` 开始时生效）。连续引擎的 `add` 是 `{"id","min":[x,y,z],"max":[x,y,z]}` 世界 AABB 列表、`remove` 是 id 字符串列表；旧体素引擎的 `add`/`remove` 是 `[x,y,z]` 体素列表。`injections.obstacle_schedule` 的每项在 `queue_tick`（默认 0）单独调用 `engine.schedule_obstacles([{effective_tick, add, remove}])`，`effective_tick` 必须严格晚于 `queue_tick`。`injections.drone_status` 的每项在 `at_tick` 调用连续引擎 `set_drone_status(drone_id, status, duration_ticks=..., reason=...)`；队列时被拒绝的命令（例如无人机正在执行任务）记入 `injections.skipped` 并使该场景失败，应用时被忽略的命令仍以 `drone_status_ignored` 事件可见。`pending_limit` 若显式声明，运行器在运行前检查每时步排队的订单+注入命令总数不超过它。注入只在时步开头发出；订单在同一时步的注入之后入队。所有声明过的障碍体积（含未来日程）在采样端点前排除，因此订单不会创建在将来会被障碍覆盖的端点上。

运行器对每个场景记录统一的 `metrics` 键（某引擎/层不可用时为 `null`）：订单生成/准入/完成/拒绝/取消/过期/等待/在途、准入率与完成率、响应时间、收入/罚金/净利、启用结算时的 `settled_*`、七项成本、`direct_cost`、`platform_commission`、`total_cost`、`owner_net`、`platform_profit`、`overall_profit`、资源与能量（`resource_holds`、`resource_infeasible_pairs`、电池界限检查）、应急（返航/备降/备降非 home/低电量保持/改派）、障碍（新增/移除/事件/拒绝）、由事件派生的设施与生命周期计数（`facility_events`、`charge_started`、`lifecycle_status_changes`、`lifecycle_ignored_commands`）、安全/间距、规划/搜索计数和距离分类。`engine_result` 保留引擎原始结果字段；`event_counts` 给出事件类型直方图。

每个场景的 `checks` 至少验证：记录订单输入与生成轨迹一致（定价重写例外）、订单漏斗计数守恒、从事件日志重建的订单账本守恒且无 issues、连续引擎的引擎只读账本视图与重建结果一致、记录的碰撞/顶点/边/分离冲突为零、`minimum_separation_m >= 2*radius_m`（无多机样本时为显式通过原因）、启用资源层时电池处于 `[0, capacity]`、启用 `settlement_model=basic` 时结果字段与结算汇总一致且 `overall_profit = owner_net + platform_profit`、`total_cost = direct_cost + platform_commission` 等恒等式成立、清单 `expect` 的最小值满足。`--repeat N` 时还会比较 `run_digest`（确定性结果、`engine.event_log` 哈希、生成轨迹哈希、引擎配置指纹与结算汇总的 SHA-256；墙钟耗时和决策延迟不进入摘要）。运行器不从会话日志重新推进引擎；确定性由账本重建和可选重复运行校验，`from_session_log` 回放继续由各引擎测试覆盖。

每个 `runs[*]` 记录 `status`/`failure_reasons`/`checks`、解析后的 `config`、`hashes`（场景、场景文件、种子、配置、生成与记录轨迹、事件日志、运行摘要、连续引擎 `config_fingerprint`；旧体素引擎的指纹为 `null`，配置哈希仍给出）、`trace`（订单及端点池）、`injections`（排队/跳过及运行期效果计数）、`metrics`、`engine_result`、`event_counts`、`ledger` 摘要（订单守恒、安全计数/速率、决策聚合、生命周期历史、结算汇总）、`timings` 与 `determinism`。

### 当前覆盖（实现与计划）

| 场景 id | 家庭 | 引擎与启用的层 |
| --- | --- | --- |
| `continuous_normal_baseline` | normal_baseline | continuous，默认调度/手动定价，无约束层 |
| `continuous_peak_surge` | peak_surge | continuous，有界准入队列、突发订单、截止时步/迟到罚金 |
| `continuous_heterogeneous_fleet` | heterogeneous_fleet | continuous，`resource_model=basic` + 4 个 `drone_profiles` |
| `continuous_facility_charging` | facility_charging | continuous，`resource_model=basic` + `facility_model=basic`，home pads |
| `continuous_low_battery_emergency` | low_battery_emergency | continuous，资源+设施+`emergency_model=basic` |
| `continuous_dynamic_obstacles` | dynamic_obstacles | continuous，即时 AABB 插入/移除 + 未来日程 AABB |
| `continuous_settlement_cost` | settlement_cost | continuous，`settlement_model=basic` + `ride_hailing` 定价 + 资源层 |
| `continuous_lifecycle_maintenance` | lifecycle_maintenance | continuous，资源+设施+人工维护命令及自动到期 |
| `legacy_voxel_baseline` | legacy_voxel_baseline | `voxel` 旧引擎兼容基线（默认规划器/准入/线性轨迹/体素碰撞） |
| `continuous_scale_stress` | scale_stress | continuous，6 机/26 单/100 时步的有界压力档 |

清单同时以 `status: "planned"` 如实列出但**不能运行**的家庭：`bad_weather`（无天气场/天气对速度、能耗、可用性的耦合）、`drone_fault`（只有人工 `maintenance`/`faulted`/`grounded`/`available` 命令，没有自动/概率故障注入、检测与故障触发改派；`continuous_lifecycle_maintenance` 只覆盖现有手工子集）、`pad_outage`（pad 的 `available`/`charging` 只是构造时静态属性，没有运行时关闭/容量变更接口或排队模型）、`no_fly_zone`（无空域区/临时管制/审批模型）、`comm_loss`（无通信网络、时延/丢包或断链降级模型）、`multi_operator`（机队为单一运营主体，无 `operator_id` 归属、竞争/声誉或多方分账）。这些条目的 `reason` 字段给出同样说明；运行器不会把它们当作已覆盖或静默跳过。

### 如何新增场景

在 `scenarios/library.json` 的 `scenarios` 里加入一个 `status: "implemented"` 的对象（或先以 `planned` 加 `reason` 登记尚不可运行的家庭），至少给出上列必填字段、一个合法订单配方及可选的 `injections`/`expect`。`engine_options` 只能用目标引擎支持的键（见清单与各引擎构造器文档），`scene` 必须是相对清单目录的 UrbanScene JSON。先运行 `python run_scenario_library.py --list` 与 `--scenario <id>` 检查该场景；再运行 `python -m unittest discover -s tests -p "test_scenario_library.py" -v`（快速测试只用合成的小场景，不运行完整清单）。修改场景参数会改变 `scenario_sha256`、`config_sha256`、`trace_sha256`（如涉及订单生成）和引擎 `config_fingerprint`（连续引擎），报告与后续对比不应跨这些变化直接比较数值。限制：所有场景结果都是小场景/少机队的种子化算法仿真，不能当作城市规模、真实天气或真实飞行安全结论；`continuous_scale_stress` 是约 6 机/26 单的有限压力档，不是性能保证；时间指标只用于同机比较。
