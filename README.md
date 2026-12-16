# 城市无人机接送仿真

本项目提供默认的实时三维城市仿真，以及保留的二维离线实验。中央调度器自动接单、分派无人机、接客并送达，浏览器可以持续加单、取客前取消订单、增加和移除障碍。它是研究仿真，未连接真实飞机。

## 启动三维界面

需要 Python 3.10 或更新版本和支持 WebGL 的现代浏览器。在项目目录运行以下命令，后端仅使用 Python 标准库，无须安装 pip 或 npm 依赖。

```powershell
python run_session_server.py --port 8080
```

打开 <http://127.0.0.1:8080>。服务初始暂停，点击“开始”推进仿真。可以先提交订单，再单步检查状态。暂停后提交的命令将在下一时步生效。Three.js r170 模块与许可证已随项目本地提供，正常运行无须 CDN。

1. 通过地图选择起终点，或输入三维体素索引 `[x, y, z]`。面板和场景中的米制位置由体素尺寸换算。
2. 提交订单或连续加单。中央系统判定准入后自动分派，订单依次进入取客、送达和完成状态。
3. 尚未取客的订单可以取消。已取客的订单保持送达归属。
4. 添加或移除动态障碍后，在下一时步检查重规划与事件。已有订单可能安全等待，移除阻断障碍后才继续。
5. 使用暂停、单步、速度控制、重置和下载会话日志复现实验。重置会清除当前会话。

`--hz` 控制墙钟每秒推进次数，页面播放速度与物理运动参数分开。默认 2 Hz。服务默认仅绑定 `127.0.0.1`，适用于本机单用户，无登录认证，不应直接暴露到公网。

三维会话的分派求解器由 `--solver` 选择，可选 `python`（默认）、`greedy` 与可选依赖的 `scipy`、`ortools`，例如 `python run_session_server.py --solver greedy`。准入策略由 `--admission-policy` 选择，默认 `hysteresis`。求解器只改变匹配算法，不改变成本函数与准入、承诺逻辑。自定义分派策略、准入策略和三维机队规划器可通过 `--plugin-module` 导入的模块注册，并由 `--solver`、`--admission-policy`、`--fleet-planner` 按名称选用；回放包含自定义策略的会话前须再次导入同一模块。详见[扩展接口](docs/URBAN_SIMULATION.md#extension-interfaces)。

另有可选的`auction`（顺序拍卖）与`contract_net`（迭代合同网）市场化分派策略，使用订单 `reward` 做简单利润过滤并结合声誉反馈；只在显式选择时启用，例如 `python run_session_server.py --solver auction` 或 `--solver contract_net`，两者都不选时默认行为不变。详见[市场化分派](docs/URBAN_SIMULATION.md#market-based-dispatch)。

还可选用 `stable_matching` 博弈论/稳定匹配分派策略：使用 Gale–Shapley 延迟接受算法对空闲无人机与等待任务做一对一匹配，任务容量为一、无支付；无人机按优先级、利润、取客距离和任务 id 形成偏好，任务按取客距离和无人机 id 形成偏好，可行边沿用 `reward` 利润过滤。仅在显式选择时启用（例如 `python run_session_server.py --solver stable_matching`），默认行为不变。详见[博弈论 / 稳定匹配分派](docs/URBAN_SIMULATION.md#game-theoretic--stable-matching-assignment)；通过 `register_assignment_policy` 注册的分派策略也会自动出现在启动器求解器下拉中。

上述 `auction`、`contract_net` 与 `stable_matching` 还会在可选分派 context 携带 `delivery_distances`、`remaining_ticks` 与 `late_penalties` 时纳入保守的时限风险：预估任务时长（静态取客距离 + 静态送达距离）**严格**超过剩余截止时步才把一次性 `late_penalty` 计入预期罚金（恰好等于仍按时），并以 `reward - expected_penalty - pickup_distance >= 0` 过滤可行边、以有效利润排序；`reward == 0` 仍仅按成本分派，缺少这些字段或订单无时限/罚金时行为与旧版完全一致。该估计不含交通、排队、等待或交接延迟，也不按超时时步累计，不声称精确预测逾期；仅这三个可选市场/博弈策略使用风险调整，默认 `python`/`greedy` 与可选 `scipy`/`ortools` 均不变。详见[风险感知的市场与博弈分派](docs/URBAN_SIMULATION.md#风险感知的市场与博弈分派)。

三维机队还可选用 `prioritized_astar` 优先空间时间 A* 规划器：按输入优先级顺序逐机做时间扩展 A*，失败无人机原地停留且其起点在后续规划中始终被保留，规划结束后保守丢弃与失败静止起点冲突的较早路线并传播至稳定。通过 `UrbanSimulationEngine(..., fleet_planner="prioritized_astar")` 或 `python run_session_server.py --fleet-planner prioritized_astar` 选择，也会自动出现在启动器机队规划器下拉中；默认仍为 `space_time_astar` 且默认行为不变。它是可比较的替代实现，不完备，一个较晚失败可能丢弃较早路线。详见[优先空间时间规划](docs/URBAN_SIMULATION.md#prioritized-space-time-planning)。

三维会话还可选用平滑轨迹层：`python run_session_server.py --trajectory catmull_rom`，默认 `linear` 保持既有行为不变；平滑曲线只作为同一时步端点之间的连续表示，并通过占用与机间距校验，失败时整步退回直线运动。详见[平滑轨迹](docs/URBAN_SIMULATION.md#smooth-trajectories)。

三维会话还可选用动力学限值模块：`python run_session_server.py --dynamics limits`（`--dynamics-max-speed`、`--dynamics-max-acceleration` 默认 2.0 m/s 与 4.0 m/s²），默认 `--dynamics none` 保持既有行为不变。`limits` 对每步世界坐标路径做保守的切向速度/加速度上限校验：平滑曲线超限时整步退回直线，直线仍超限时整队保持原位，并分别记录 `dynamics_fallbacks` 与 `dynamics_holds`。模型按注册表名称选择，可通过 `register_dynamics_model` 替换；它不考虑曲率与姿态，不是完整刚体动力学模型。详见[可选动力学限值](docs/URBAN_SIMULATION.md#optional-dynamics-limits)。

三维会话还可选用连续场景占用层：`python run_session_server.py --collision-model continuous`，默认 `voxel` 保持既有行为不变。连续模式在提交每步运动前按世界坐标米制检查建筑包围盒与动态阻塞体素 AABB（按净空膨胀）：平滑曲线失败时退回直线，直线也失败时整队保持原位并记录 `continuous_collision_holds`；建筑仍为保守 AABB，规划器目前仍搜索体素图。详见[可选连续碰撞层](docs/URBAN_SIMULATION.md#optional-continuous-collision-layer)。

## 载荷与电池资源模型

三维会话还可选用按名称注册的载荷/电池资源层：`python run_session_server.py --resource-model basic`，默认 `--resource-model none` 不启用资源限制，位置、调度、准入、分派、规划与安全语义均保持既有行为不变；缺少资源选项的旧日志按 `none` 回放。`basic` 模型为朴素线性模型，默认参数为：载荷容量 5 kg、电池容量 500 Wh、空载能耗 1 Wh/m、载荷能耗系数 0.1/kg、派单电量储备比例 0.1、静止充电 2 Wh/时步。可通过 CLI 开关 `--resource-payload-capacity-kg`、`--resource-battery-capacity-wh`、`--resource-energy-per-meter-wh`、`--resource-payload-energy-factor`、`--resource-battery-reserve-fraction`、`--resource-idle-recharge-wh-per-tick`，或 `UrbanSimulationEngine(..., resource_model="basic", resource_payload_capacity_kg=..., ...)` 配置；也可通过 `drone_swarm_sim.resources.register_resource_model` 替换模型。

能耗公式：空载单位距离能耗为 `energy_per_meter_wh`；负载重量 `w` 时移动能耗倍率为 `1 + payload_energy_factor * w`；任务预计能量为取客段空载能量加送达段负载能量，即 `energy_per_meter_wh * (pickup_m + delivery_m * (1 + payload_energy_factor * weight_kg))`。派单要求 `weight_kg <= payload_capacity_kg` 且电池不少于该预计能量加 `battery_reserve_fraction * battery_capacity_wh`；不满足的无人机-任务对在成本矩阵中视为不可达，所有分派策略都会跳过。实际绕行可能超出静态预计并触发运行期保护：某个已提交移动电量不足时整队安全保持原位、清除曲线与路线、记录 `fleet_held(reason="resource_guard")` 与 `resource_holds`，且保持时静止无人机仍按 `idle_recharge_wh_per_tick` 充电以便恢复。订单可选字段 `weight_kg`（默认 0.0，有限非负数）贯穿 `Task`、三维 `add_order`、会话输入/事件日志、回放与 `POST /api/orders`；二维会话也保存该字段用于共享兼容但不做资源约束。无人机快照中的电池/载荷字段（`battery_wh`、`battery_capacity_wh`、`payload_capacity_kg`、`payload_weight_kg`）仅在启用时出现；`planner` 与会话日志选项始终记录 `resource_*` 设置。限制：所有无人机共享引擎级容量配置，暂不支持按机异构配置；仅静止充电；不是完整电池化学或动力系统模型；`create_server` 在二维模式拒绝 `resource_model != "none"`。详见[可选载荷与电池资源](docs/URBAN_SIMULATION.md#optional-payload-and-battery-resources)。

## 订单自动定价模型

三维会话可选启用按名称注册的订单定价层，用送达距离、重量与优先级自动生成订单 `reward`：`python run_session_server.py --pricing-model ride_hailing`；默认 `--pricing-model manual` 保持旧行为，即直接使用调用方传入的 `reward`。`ride_hailing` 默认参数为基础价 5.0、每米 0.2、每千克重量附加费 2.0、每单位优先级附加比例 0.2，可用 `--pricing-base-fare`、`--pricing-per-meter`、`--pricing-weight-fee-per-kg`、`--pricing-priority-surcharge` 或 `UrbanSimulationEngine(..., pricing_model="ride_hailing", pricing_base_fare=..., ...)` 配置。公式为 `max(0, (base_fare + per_meter * delivery_distance_m + weight_fee_per_kg * weight_kg) * (1 + priority_surcharge * priority))`，其中 `delivery_distance_m` 为取货点到送达点的静态最短送达段距离（米），结果不做四舍五入。所有参数必须为有限非负数并拒绝 bool、NaN、inf；`ride_hailing` 还要求 `priority` 为非负整数。非 `manual` 模式下 `add_order` 会用公式覆盖调用方传入的 `reward`；`manual` 模式行为不变。`POST /api/orders` 仍接受 `reward`、`weight_kg` 与 `priority`，自动定价时响应会回显计算后的 `reward` 与 `pricing_model`。`planner` 与会话日志 `options` 记录 `pricing_model` 与四个 `pricing_*` 设置，输入日志记录实际生效的 `reward`；缺少这些字段的旧日志默认按 `manual` 回放。注册表由 `drone_swarm_sim.pricing` 提供：`pricing_model_names()`、`get_pricing_model(name)`、`register_pricing_model(name, model)`、`unregister_pricing_model(name)`，内置 `manual` 与 `ride_hailing`（模型需提供 `quote(delivery_distance_m, weight_kg, priority, supplied_reward=0.0)`）。二维模式未实现自动定价：`create_server(..., mode="2d", pricing_model=<非 manual>)` 会抛出明确 `ValueError`，CLI 在二维模式下使用非 `manual` 模型同样会被拒绝。限制：只考虑送达段静态距离，不计算取货段、等待、拥堵、时段、动态加价、竞价或真实市场出清；不是完整网约车定价系统。会话页订单表单新增“自动报价”按钮，调用 `POST /api/quote` 按当前取货点、配送点、重量与优先级填入收益并显示送达距离与定价模型；手动定价时按钮禁用并提示需手填收益，二维模式下报价接口返回明确错误；报价只读，不创建订单，手动提交与既有字段行为不变。详见[可选网约车式订单定价](docs/URBAN_SIMULATION.md#optional-ride-hailing-order-pricing)。

## 订单时限与罚金

订单可选设置相对到达时刻的 `deadline_ticks`（非负整数）与一次性 `late_penalty`（有限非负数；正罚金必须同时提供截止时间）。未设置时沿用 `deadline_ticks=None`、`late_penalty=0.0`，行为与旧版一致。完成或过期时刻恰好等于 `arrival_time + deadline_ticks` 算按时，严格晚于才算逾期：完成逾期收取 `late_penalty` 并记原因 `late_completion`；等待订单过期且已超过截止时间收取同一罚金并记原因 `expired`；取消与拒绝不收取。每单最多收取一次，并发出含 `task_id`、`amount`、`reason` 的 `order_penalized` 事件。二维与三维会话的 `result()`/`summary` 新增 `revenue`（已完成订单 reward 之和）、`penalties`、`net_profit`（revenue - penalties）、`late_completed_tasks` 与 `penalized_tasks`。罚金为固定金额，不按超时时步累计；本轮未增加页面表单字段，可通过 `add_order(...)` 或 `POST /api/orders` 使用。详见[订单时限与罚金](docs/URBAN_SIMULATION.md#订单时限与罚金)。

## 本地启动器

除直接运行 `run_session_server.py` 外，还可以使用仅依赖 Python 标准库的图形化启动器，选择场景、策略与模块后一键启动会话服务器。Windows 下双击或命令行运行项目根目录的 `launch.cmd` 即可；它是本项目的“一键启动”入口，会优先使用 `.venv\Scripts\python.exe`，否则尝试 `python` 或 `py -3`，找不到可用解释器时给出提示，失败时暂停窗口。项目不提供 `.exe` 构建：

```powershell
.\launch.cmd
```

也可以直接运行 Python 入口：

```powershell
python run_launcher.py
```

默认在 <http://127.0.0.1:8090> 打开启动页面；`--port` 可修改启动器端口，`--no-browser` 不自动打开浏览器，`--ready-timeout` 设置等待会话就绪的秒数。页面可选择三维/二维模式、`scenarios/` 中识别出的三维场景（`urban_demo.json`、`delft.json`、`delft_84300.json`、`source_city.json`，含“默认”选项与自定义路径输入；自定义路径也支持 CityJSON 与 3DBAG FeatureCollection）、分派求解器、机队规划器、准入策略、轨迹平滑器、动力学模型、碰撞模型、资源模型与订单定价模型，并调整会话端口、无人机数量、频率、体素尺寸、最大高度、队列上限和最大等待等数值参数。资源模型区域还提供载荷容量（kg）、电池容量（Wh）、空载能耗（Wh/m）、载荷能耗系数、电量储备比例（0–1）与静止充电速率（Wh/时步）六个数值输入；它们仅在资源模型非 `none` 时校验并传给会话服务器。订单定价区域提供定价模型下拉（默认 `manual`，标注“不启用/手动”）以及基础价、每米价格、每千克重量附加费和每单位优先级附加比例四个数值输入；它们仅在定价模型非 `manual` 时校验并分别以 `--pricing-base-fare`、`--pricing-per-meter`、`--pricing-weight-fee-per-kg`、`--pricing-priority-surcharge` 传给会话服务器，自动定价会用公式计算值覆盖订单传入的 `reward`。

选择已带元数据的场景时，启动页面会读取其推荐参数并自动填入，例如 `source_city.json` 推荐体素 5 m、最大高度 150 m，`delft.json` 与 `delft_84300.json` 均推荐体素 5 m、最大高度 50 m；手动把体素尺寸/最大高度设置到导致 3D 体积超过 200000 体素时，启动器会在启动前拒绝并给出推荐值，不再把无效参数交给会话服务器。

启动器的策略下拉不硬编码名称，而是在渲染页面和构建命令时实时读取注册表：`drone_swarm_sim.policies` 的分派策略、机队规划器与准入策略，`drone_swarm_sim.trajectory` 的轨迹平滑器，`drone_swarm_sim.dynamics` 的动力学模型，`drone_swarm_sim.collision` 的碰撞模型（`collision_model_names()`，当前为 `voxel` 与 `continuous`），`drone_swarm_sim.resources` 的资源模型（`resource_model_names()`，内置 `none` 与 `basic`），以及 `drone_swarm_sim.pricing` 的定价模型（`pricing_model_names()`，内置 `manual` 与 `ride_hailing`）。因此新增并注册的策略、平滑器、动力学模型、资源模型或定价模型（例如通过插件模块注册）会自动出现在页面选项中，无需修改启动器；刷新页面即可看到当前进程内新注册的名称。平滑器默认 `linear`、动力学模型默认 `none`、碰撞模型默认 `voxel`、资源模型默认 `none`、定价模型默认 `manual`，页面标注为“不启用”（定价模型标注“不启用/手动”），仅在选择非默认项时才分别传入 `--trajectory <名称>`、`--dynamics <名称>`、`--collision-model <名称>`、`--resource-model <名称>` 或 `--pricing-model <名称>`；已选名称若未注册会被拒绝。选择非 `manual` 定价模型时会同时传入四个定价参数，其中任一参数非法（bool、负数、NaN、inf）都会在启动前被拒绝。碰撞模型目前只用于轨迹/物理运动校验，规划器仍基于体素网格；资源模型为 `basic` 时会同时传入六个资源参数。需要独立命令行开关的其他模块可通过 `drone_swarm_sim.launcher_modules.register_launcher_module` 注册，启动器会在“扩展模块”区域自动渲染对应复选框，并按 `flag`/`arg` 拼接参数；`available=False` 的条目会禁用并标注“未实现”，选中时会被拒绝。

```python
from drone_swarm_sim.launcher_modules import register_launcher_module

register_launcher_module({
    "id": "my_extra",
    "label": "自定义扩展",
    "description": "向会话服务器传入 --my-extra-flags value。",
    "flag": "--my-extra-flags",
    "arg": "value",
    "available": True,  # 服务端尚未实现时设为 False，页面会禁用该复选框
})
```

启动器自身支持可重复的 `--plugin-module MODULE`：它在创建 HTTP 服务前导入指定 Python 模块，使插件可以先注册策略、平滑器、动力学模型、资源模型、定价模型或扩展启动器模块。例如 `python run_launcher.py --plugin-module my_plugins`。点击“一键启动会话”后，启动器以 `sys.executable` 和 `run_session_server.py` 启动子进程（不使用 shell），等待 `http://127.0.0.1:<会话端口>/api/state` 就绪后跳转到会话页面；若启动失败，则显示日志文件路径与日志末尾。会话日志默认写入 `outputs/launcher_session.log`，非默认会话端口写入 `outputs/launcher_session_<端口>.log`。启动器本身不修改仿真算法或默认配置，只有服务端实际接受并实现的参数才会被加入启动命令；定价模型为默认 `manual` 时不会加入任何定价参数，启动命令与旧版保持一致。

## 使用带来源的建筑样本

```powershell
python scripts/prepare_city_data.py
python run_session_server.py --scene scenarios/source_city.json --voxel-size 5 --max-altitude 150 --port 8080
```

原始数据是固定于 2014 年 3 月的 OpenStreetMap 测试样本，仅包含 3 个完整建筑轮廓，另外 6 个缺节点建筑被明确排除。所有建筑高度均假定为 9 米，5 个起降点为合成。该样本不能代表当前城市实况。原始文件、来源、校验和、导入报告和派生 GeoJSON 均在 `scenarios/source_city*` 中。数据适用 ODbL，详见 [第三方声明](THIRD_PARTY_NOTICES.md)。默认 `urban_demo.json` 为合成场景。

第二个真实 3DBAG 区域为 `scenarios/delft_84300.json`，来自选定 API 包围盒响应 `scenarios/delft_84300_raw.json`（bbox `84300,446850,84360,446925`，19 个返回建筑，无下一页链接）。可用 `python scripts/prepare_delft_84300.py` 离线重建场景与来源文件 `scenarios/delft_84300_provenance.json`，脚本先校验固定 SHA-256 `43ba2cbd34691d6bd332831b35903f4836e1d071aaf54cfc77e608c7cc41c2d0`。该响应是选定区域的 API 返回切片，不是完整城市测量；原始 3DBAG 数据适用 CC BY 4.0，署名与许可信息见来源文件与 [第三方声明](THIRD_PARTY_NOTICES.md)。既有 `scenarios/delft.json` 与 `scripts/prepare_delft.py` 保持不变。

也可以传入 GeoJSON，地理经纬度使用 `--coordinates wgs84`，米制局部坐标使用 `--coordinates local`。体素尺寸和高度上限应覆盖建筑与飞行空间，同时避免过大的体素总量。

## 二维实验仍然可用

```powershell
python run_session_server.py --mode 2d --port 8080
python run_simulation.py --scenario scenarios/default.json --output outputs/default
python run_simulation.py --scenario scenarios/fleet20.json --output outputs/fleet20
python run_simulation.py --scenario scenarios/peak.json --queue-limit 0 --output outputs/unbounded
python run_simulation.py --help
```

离线运行产生 HTML 回放、SVG 与 JSON。二维队列允许 `--queue-limit 0` 关闭上限，三维在线队列要求正上限。离线二维与实时三维的指标名称及分母有区别，不能直接混用。

## 验证与性能实验

```powershell
python -m unittest discover -s tests -v
python benchmark.py
python benchmark_urban.py --ticks 120 --seeds 3
python compare_urban_policies.py
python compare_urban_strategies.py
node --check scripts/browser_smoke.cjs
```

基准输出位于 `outputs`，用于本机与固定参数之间比较。运行时、搜索失败和未完成工作需要一同阅读，不应据单次实验推断任意负载均可收敛。实际测试数量以当次测试输出为准。

`compare_urban_policies.py` 用同一随机种子生成一条订单轨迹，在相同场景、机队与配置下分别运行 `python`、`greedy` 与可选 `scipy`、`ortools` 以及 `auction`、`contract_net` 分派策略，校验各策略记录的输入订单事件逐条一致，并比较准入、完成、响应时间、飞行距离、搜索失败与安全保持等指标。报告写入 `outputs/urban_policy_comparison.json` 与 `outputs/urban_policy_comparison.md`，其中包含输入轨迹的 SHA-256 和本机局部耗时；在安装 SciPy 的 `.venv` 中运行会包含 `scipy`，否则该策略会明确标记为跳过；`ortools` 同理，未安装 OR-Tools 时会明确标记为跳过。可用 `python compare_urban_policies.py --policies python,greedy,scipy,ortools,auction,contract_net` 指定策略。

`compare_urban_strategies.py` 在真实城市场景 `scenarios/source_city.json`（5 m 体素 / 150 m 高度）与 `scenarios/delft.json`（5 m / 50 m）上做可复现的策略对比。每个实验组生成一条含 `priority`、`reward`、`weight_kg`、`deadline_ticks` 与 `late_penalty` 的共享订单轨迹，分别比较全部分派策略（`python`、`greedy`、`auction`、`contract_net`、`stable_matching` 及可用的 `scipy`/`ortools`）、两个已注册机队规划器（`space_time_astar`、`prioritized_astar`）和特征预设（基线、`basic` 资源模型、`ride_hailing` 定价、截止时步/罚金风险）。每组内场景、机队与轨迹固定，只改变所比较的组件；报告记录输入轨迹 SHA-256、同轨迹校验、完成与生成订单、完成率、收入、罚金、净利、逾期与受罚订单、资源/安全/路线失败指标及本机每时步耗时。输出为 `outputs/urban_strategy_comparison.json` 与 `outputs/urban_strategy_comparison.md`。脚本主体仅使用标准库，未安装 SciPy/OR-Tools 时对应分派策略会明确标记跳过；在 `.venv` 中运行可包含这些可选求解器。可用 `--scenes`、`--seeds`、`--ticks`、`--orders`、`--drones`、`--assignment-policies`、`--fleet-planners`、`--no-features`、`--no-verify-replay` 等参数。限制：每组只有一条确定性轨迹（可用 `--seeds` 增加种子）；耗时仅是本机局部观测；资源与定价为简化研究模型；截止时步/罚金风险只由可选市场/博弈分派策略读取，因此风险预设会切换到风险感知求解器。

可选 SciPy 二维求解器使用固定的 NumPy 1.26.4 和 SciPy 1.15.3，适用 Python 3.10–3.12。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-scipy.txt
.\.venv\Scripts\python.exe run_simulation.py --scenario scenarios/fleet20.json --solver scipy --output outputs/scipy
```

可选 OR-Tools 分派策略使用固定版本 OR-Tools 9.13.4784 的 CP-SAT 求解器（Apache-2.0），仅作为可选依赖安装，不随项目提供。CP-SAT 在本问题的耗时通常高于默认匈牙利算法，适合用于基准对比而非默认路径。

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-ortools.txt
.\.venv\Scripts\python.exe run_simulation.py --scenario scenarios/fleet20.json --solver ortools --output outputs/ortools
.\.venv\Scripts\python.exe run_session_server.py --solver ortools --port 8080
```

可选浏览器冒烟脚本属于开发验证，需要 Node.js、Windows 上已安装的 Edge 以及 Playwright。它会启动独立的 8877 端口服务，并输出报告和截图，不属于用户运行依赖。

```powershell
npm install --prefix outputs/browser-tools playwright@1.57.0
node scripts/browser_smoke.cjs
```

## 版本管理与 CI

本目录使用 Git 管理，默认分支为 `main`。`.github/workflows/tests.yml` 覆盖 Ubuntu 上 Python 3.10 / 3.12 标准库测试及 Python 3.10 可选 SciPy 测试，未宣称覆盖 Linux 浏览器。常用本地命令：

```powershell
git status
git add .
git commit -m "describe the change"
```

`.venv/`、`outputs/browser-tools/`、`__pycache__/`、`.idea/` 与日志文件由 `.gitignore` 排除。项目自身尚未选择 LICENSE，发布前需由所有者确定。

详细模型、指标和局限见 [三维运行说明](docs/URBAN_SIMULATION.md) 与 [实现清单](IMPLEMENTATION_PLAN.md)。
