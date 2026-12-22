"""Fast, dependency-free tests for run_launcher.py (no session server spawned)."""
from __future__ import annotations

import json
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from unittest import mock

import run_launcher
from drone_swarm_sim import launcher_modules, policies, pricing, resources, trajectory


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class _DummyTrajectorySmoother:
    def sample(self, previous, start, end, following, *, samples=16):
        return [start, end]


class _DummyAssignmentPolicy:
    def solve(self, costs, context=None):
        return []


class _DummyAdmissionPolicy:
    def decide(self, waiting, limit, resume_at, paused):
        return True, paused


class _DummyPricingModel:
    def quote(self, delivery_distance_m, weight_kg, priority, supplied_reward=0.0):
        return 0.0


class _DummyResourceModel:
    def mission_energy(self, pickup_m, delivery_m, weight_kg):
        return 0.0

    def can_mission(self, battery_wh, pickup_m, delivery_m, weight_kg):
        return True

    def step_energy(self, distance_m, weight_kg):
        return 0.0

    def can_step(self, battery_wh, distance_m, weight_kg):
        return True

    def recharge(self, battery_wh, ticks=1):
        return battery_wh


class SceneDiscoveryTests(unittest.TestCase):
    def test_discovers_urban_scene_json_files(self) -> None:
        scenes = run_launcher.discover_scenes()
        self.assertIn("scenarios/urban_demo.json", scenes)
        self.assertIn("scenarios/delft.json", scenes)
        self.assertIn("scenarios/source_city.json", scenes)
        for scene in scenes:
            self.assertTrue((run_launcher.ROOT / scene).is_file(), scene)
            with (run_launcher.ROOT / scene).open(encoding="utf-8-sig") as handle:
                data = json.load(handle)
            self.assertTrue(run_launcher.is_urban_scene_data(data), scene)

    def test_excludes_2d_scenarios_and_non_scene_json(self) -> None:
        scenes = run_launcher.discover_scenes()
        for name in ("default.json", "fleet20.json", "peak.json",
                     "delft_provenance.json", "source_city_import.json", "source_city_osm_raw.json"):
            self.assertNotIn(f"scenarios/{name}", scenes)

    def test_urban_demo_sorted_first(self) -> None:
        scenes = run_launcher.discover_scenes()
        self.assertTrue(scenes)
        self.assertEqual(scenes[0], "scenarios/urban_demo.json")

    def test_is_urban_scene_data_rejects_other_shapes(self) -> None:
        self.assertFalse(run_launcher.is_urban_scene_data({"grid": [], "starts": [], "requests": []}))
        self.assertFalse(run_launcher.is_urban_scene_data({"width": 1, "height": 1, "buildings": {}}))
        self.assertFalse(run_launcher.is_urban_scene_data({"width": 0, "height": 1, "buildings": []}))
        self.assertFalse(run_launcher.is_urban_scene_data([]))
        self.assertTrue(run_launcher.is_urban_scene_data({"width": 10, "height": 10, "buildings": []}))

    def test_scene_recommendations_from_scene_and_metadata_files(self) -> None:
        source = run_launcher.scene_recommendations("scenarios/source_city.json")
        self.assertEqual(source.get("voxel_size"), 5)
        self.assertEqual(source.get("max_altitude"), 150)
        self.assertEqual(source.get("drones"), 5)
        delft = run_launcher.scene_recommendations("scenarios/delft.json")
        self.assertEqual(delft.get("voxel_size"), 5)
        self.assertEqual(delft.get("max_altitude"), 50)
        self.assertEqual(run_launcher.scene_recommendations("scenarios/urban_demo.json"), {})

    def test_page_exposes_scene_recommendation_data_attributes(self) -> None:
        page = run_launcher.render_page()
        self.assertIn('data-voxel-size="5"', page)
        self.assertIn('data-max-altitude="150"', page)
        self.assertIn("推荐 体素 5 m / 高度 150 m", page)
        self.assertIn("scene.addEventListener('change',apply)", page)

    def test_page_exposes_collision_and_resource_controls(self) -> None:
        page = run_launcher.render_page()
        for expected in (
            'name="collision_model"', 'value="voxel"', 'value="continuous"',
            "voxel（不启用 / 体素）", "continuous（连续 AABB）",
            'name="resource_model"', 'value="none"', 'value="basic"',
            "none（不启用）",
            'name="resource_payload_capacity_kg"', 'value="5"',
            'name="resource_battery_capacity_wh"', 'value="500"',
            'name="resource_energy_per_meter_wh"', 'value="1"',
            'name="resource_payload_energy_factor"', 'value="0.1"',
            'name="resource_battery_reserve_fraction"',
            'name="resource_idle_recharge_wh_per_tick"',
            "规划器仍基于体素网格",
        ):
            self.assertIn(expected, page, expected)

    def test_page_exposes_continuous_default_map_mode_controls(self) -> None:
        page = run_launcher.render_page()
        for expected in (
            'name="map_mode"',
            '<option value="continuous" selected>continuous（默认，连续地图）</option>',
            '<option value="voxel">voxel（旧版 3D 体素兼容）</option>',
            'name="tick_seconds"', 'name="max_speed_m_s"',
            'name="dynamics_max_speed_m_s"',
            'name="dynamics_max_acceleration_m_s2"',
            'name="planner_sample_count"', 'name="planner_seed"',
            'name="planning_horizon"',
            "连续地图参数",
            "--tick-seconds", "--max-speed", "--planner-sample-count",
            "--planner-seed", "--planning-horizon",
            "--dynamics-max-speed", "--dynamics-max-acceleration",
            "三维 continuous 与 voxel 模式均支持",
            "连续地图模式固定为 space_time_astar",
            "连续地图模式固定为 hysteresis",
            "连续地图模式不使用体素尺寸",
            "syncMapMode",
        ):
            self.assertIn(expected, page, expected)

    def test_page_exposes_pricing_controls(self) -> None:
        page = run_launcher.render_page()
        for expected in (
            'name="pricing_model"', 'value="manual"', 'value="ride_hailing"',
            "manual（不启用/手动）",
            'name="pricing_base_fare"', 'value="5"',
            'name="pricing_per_meter"', 'value="0.2"',
            'name="pricing_weight_fee_per_kg"', 'value="2"',
            'name="pricing_priority_surcharge"',
            "覆盖订单传入的 reward",
        ):
            self.assertIn(expected, page, expected)

    def test_page_exposes_operations_and_settlement_controls(self) -> None:
        page = run_launcher.render_page()
        for expected in (
            "运营与结算（连续地图）",
            'name="facility_model"',
            "facility_model_names()",
            '<option value="none" selected>none（不启用设施/充电）</option>',
            "basic（启用设施/充电）",
            'name="pad_capacity"',
            'min="1"',
            "起降位默认容量",
            'name="emergency_model"',
            "emergency_model_names()",
            "none（不启用）",
            "basic（低电量应急返航/备降）",
            'name="settlement_model"',
            "basic（按单成本结算）",
            'name="drone_profiles_file"',
            'placeholder="例如 profiles.json"',
            "元素数必须等于无人机数量",
            "voxel/2D 模式下这些控件被禁用",
            "'facility_model','pad_capacity','emergency_model','settlement_model'",
            "'drone_profiles_file'",
        ):
            self.assertIn(expected, page, expected)
        for key, flag, label, default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            self.assertIn(f'name="{key}"', page, key)
            self.assertIn(label, page, label)
            self.assertIn(flag, page, flag)
            self.assertIn(
                f'<input id="{key}" name="{key}" type="number" '
                f'value="{run_launcher._format_number(default)}"',
                page,
                key,
            )


class BuildCommandTests(unittest.TestCase):
    @staticmethod
    def _value(command: list[str], flag: str) -> str:
        index = command.index(flag)
        return command[index + 1]

    def test_default_command_matches_server_defaults(self) -> None:
        command = run_launcher.build_command({})
        self.assertEqual(command[0], sys.executable)
        self.assertEqual(command[1], str(run_launcher.SERVER_SCRIPT))
        self.assertEqual(self._value(command, "--mode"), "3d")
        self.assertEqual(self._value(command, "--map-mode"), "continuous")
        self.assertNotIn("--scene", command)
        self.assertEqual(self._value(command, "--port"), "8080")
        self.assertEqual(self._value(command, "--drones"), "5")
        self.assertEqual(self._value(command, "--hz"), "2")
        # Continuous mode does not use the voxel grid, so voxel-only flags and
        # non-default continuous overrides stay out of the default command.
        self.assertNotIn("--voxel-size", command)
        self.assertEqual(self._value(command, "--max-altitude"), "20")
        self.assertEqual(self._value(command, "--queue-limit"), "32")
        self.assertEqual(self._value(command, "--max-wait"), "120")
        self.assertEqual(self._value(command, "--solver"), "python")
        self.assertEqual(self._value(command, "--fleet-planner"), "space_time_astar")
        self.assertEqual(self._value(command, "--admission-policy"), "hysteresis")
        self.assertNotIn("--trajectory", command)
        self.assertNotIn("--dynamics", command)
        self.assertNotIn("--collision-model", command)
        self.assertNotIn("--resource-model", command)
        self.assertNotIn("--pricing-model", command)
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon"):
            self.assertNotIn(flag, command)
        for _key, flag, *_rest in run_launcher.RESOURCE_NUMERIC_FIELDS:
            self.assertNotIn(flag, command)
        for _key, flag, *_rest in run_launcher.PRICING_NUMERIC_FIELDS:
            self.assertNotIn(flag, command)

    def test_operations_and_settlement_defaults_omit_all_new_flags(self) -> None:
        defaults = {
            "facility_model": "none",
            "pad_capacity": "1",
            "emergency_model": "none",
            "settlement_model": "none",
            "drone_profiles_file": "",
        }
        for key, _flag, _label, default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            defaults[key] = run_launcher._format_number(default)
        for options in ({}, {"map_mode": "continuous"}, defaults):
            with self.subTest(options=options):
                command = run_launcher.build_command(options)
                self.assertEqual(self._value(command, "--map-mode"), "continuous")
                for flag in (
                    "--facility-model", "--pad-capacity", "--emergency-model",
                    "--settlement-model", "--drone-profiles-file",
                ):
                    self.assertNotIn(flag, command, flag)
                for _key, flag, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS:
                    self.assertNotIn(flag, command, flag)

    def test_facility_emergency_and_pad_capacity_flags(self) -> None:
        command = run_launcher.build_command({"facility_model": "basic"})
        self.assertEqual(self._value(command, "--facility-model"), "basic")
        self.assertNotIn("--pad-capacity", command)
        self.assertNotIn("--emergency-model", command)

        command = run_launcher.build_command({"pad_capacity": "3"})
        self.assertEqual(self._value(command, "--pad-capacity"), "3")
        self.assertNotIn("--facility-model", command)

        command = run_launcher.build_command({
            "facility_model": "basic",
            "pad_capacity": "2",
            "emergency_model": "basic",
            "resource_model": "basic",
        })
        self.assertEqual(self._value(command, "--facility-model"), "basic")
        self.assertEqual(self._value(command, "--pad-capacity"), "2")
        self.assertEqual(self._value(command, "--emergency-model"), "basic")
        self.assertEqual(self._value(command, "--resource-model"), "basic")

    def test_settlement_model_passes_all_rates_with_defaults(self) -> None:
        command = run_launcher.build_command({"settlement_model": "basic"})
        self.assertEqual(self._value(command, "--settlement-model"), "basic")
        for key, flag, _label, default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            self.assertEqual(
                self._value(command, flag), run_launcher._format_number(default),
                key,
            )

    def test_settlement_rates_map_to_each_flag(self) -> None:
        values = {
            "settlement_energy_per_meter": "0.011",
            "settlement_battery_depreciation_per_meter": "0.012",
            "settlement_charging_fee_per_order": "0.013",
            "settlement_maintenance_fee_per_order": "0.014",
            "settlement_pad_fee_per_order": "0.015",
            "settlement_insurance_fee_per_order": "0.016",
            "settlement_labor_fee_per_order": "0.017",
            "settlement_commission_rate": "0.18",
        }
        command = run_launcher.build_command({
            "settlement_model": "basic", **values,
        })
        for key, flag, _label, _default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            self.assertEqual(self._value(command, flag), values[key], key)

    def test_zero_settlement_rates_are_valid(self) -> None:
        command = run_launcher.build_command({
            "settlement_model": "basic",
            **{key: "0" for key, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS},
        })
        for _key, flag, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS:
            self.assertEqual(self._value(command, flag), "0", flag)

    def test_default_settlement_model_omits_and_ignores_rate_settings(self) -> None:
        for value in ("", "none", None):
            with self.subTest(settlement_model=value):
                command = run_launcher.build_command({
                    "settlement_model": value,
                    "settlement_energy_per_meter": "-1",
                    "settlement_commission_rate": "2",
                })
                self.assertNotIn("--settlement-model", command)
                for _key, flag, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS:
                    self.assertNotIn(flag, command, flag)

    def test_drone_profiles_file_is_forwarded_with_enabled_resource_model(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profiles.json"
            path.write_text(
                json.dumps([{"label": f"drone-{index}"} for index in range(5)]),
                encoding="utf-8",
            )
            command = run_launcher.build_command({
                "resource_model": "basic",
                "drone_profiles_file": str(path),
            })
            self.assertEqual(
                Path(self._value(command, "--drone-profiles-file")).resolve(),
                path.resolve(),
            )
            command = run_launcher.build_command({
                "resource_model": "basic",
                "drone_profiles_file": "",
            })
            self.assertNotIn("--drone-profiles-file", command)

    def test_drone_profiles_file_must_exist_and_be_a_json_list(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "missing.json"
            with self.assertRaises(ValueError) as caught:
                run_launcher.build_command({
                    "resource_model": "basic",
                    "drone_profiles_file": str(missing),
                })
            self.assertIn("不存在", str(caught.exception))

            for name, content in (
                ("invalid.json", "{not json"),
                ("object.json", '{"label": "not-a-list"}'),
                ("entries.json", '["not-an-object"]'),
            ):
                path = Path(directory) / name
                path.write_text(content, encoding="utf-8")
                with self.subTest(name=name):
                    with self.assertRaises(ValueError):
                        run_launcher.build_command({
                            "resource_model": "basic",
                            "drone_profiles_file": str(path),
                        })

    def test_operations_options_are_rejected_outside_continuous_mode(self) -> None:
        for mode_options in ({"map_mode": "voxel"}, {"mode": "2d"}):
            for extra in (
                {"facility_model": "basic"},
                {"pad_capacity": "2"},
                {"emergency_model": "basic"},
                {"settlement_model": "basic"},
                {"drone_profiles_file": "profiles.json"},
            ):
                with self.subTest(mode_options=mode_options, extra=extra):
                    with self.assertRaises(ValueError) as caught:
                        run_launcher.build_command({**mode_options, **extra})
                    self.assertIn("连续地图模式", str(caught.exception))

    def test_voxel_and_2d_default_operations_values_stay_legacy(self) -> None:
        for options in (
            {"map_mode": "voxel"},
            {"mode": "2d"},
            {"mode": "2d", "map_mode": "voxel"},
        ):
            with self.subTest(options=options):
                command = run_launcher.build_command({
                    **options,
                    "facility_model": "none",
                    "pad_capacity": "1",
                    "emergency_model": "none",
                    "settlement_model": "none",
                    "drone_profiles_file": "",
                })
                self.assertEqual(self._value(command, "--map-mode"), "voxel")
                for flag in (
                    "--facility-model", "--pad-capacity", "--emergency-model",
                    "--settlement-model", "--drone-profiles-file",
                ):
                    self.assertNotIn(flag, command, flag)
                for _key, flag, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS:
                    self.assertNotIn(flag, command, flag)

    def test_emergency_basic_prerequisites_are_validated_locally(self) -> None:
        with self.assertRaises(ValueError) as caught:
            run_launcher.build_command({"emergency_model": "basic"})
        self.assertIn("resource_model", str(caught.exception))

        with self.assertRaises(ValueError) as caught:
            run_launcher.build_command({
                "emergency_model": "basic", "resource_model": "basic",
            })
        self.assertIn("facility_model", str(caught.exception))

        with self.assertRaises(ValueError) as caught:
            run_launcher.build_command({
                "emergency_model": "basic", "facility_model": "basic",
            })
        self.assertIn("resource_model", str(caught.exception))

        command = run_launcher.build_command({
            "emergency_model": "basic",
            "resource_model": "basic",
            "facility_model": "basic",
        })
        self.assertEqual(self._value(command, "--emergency-model"), "basic")
        self.assertEqual(self._value(command, "--resource-model"), "basic")
        self.assertEqual(self._value(command, "--facility-model"), "basic")

    def test_drone_profiles_file_requires_enabled_resource_model(self) -> None:
        for resource_model in ("", "none", None):
            with self.subTest(resource_model=resource_model):
                with self.assertRaises(ValueError) as caught:
                    run_launcher.build_command({
                        "drone_profiles_file": "profiles.json",
                        "resource_model": resource_model,
                    })
                self.assertIn("resource_model", str(caught.exception))

    def test_rejects_unknown_operations_models_and_invalid_values(self) -> None:
        for options in (
            {"facility_model": "does_not_exist"},
            {"emergency_model": "does_not_exist"},
            {"settlement_model": "does_not_exist"},
            {"pad_capacity": "0"},
            {"pad_capacity": "-1"},
            {"pad_capacity": "1.5"},
            {"pad_capacity": "many"},
            {"pad_capacity": True},
        ):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)

        for key, _flag, _label, _default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            for value in ("-0.1", "nan", "inf", "not-a-number", True):
                with self.subTest(key=key, value=value):
                    with self.assertRaises(ValueError):
                        run_launcher.build_command({
                            "settlement_model": "basic", key: value,
                        })
        for value in ("1.5", "2", -0.1):
            with self.subTest(commission_rate=value):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({
                        "settlement_model": "basic",
                        "settlement_commission_rate": value,
                    })

    def test_operations_registries_supply_defaults_and_names(self) -> None:
        self.assertEqual(run_launcher.facility_model_names(), ["none", "basic"])
        self.assertEqual(run_launcher.emergency_model_names(), ["none", "basic"])
        self.assertEqual(run_launcher.settlement_model_names(), ["none", "basic"])
        self.assertEqual(run_launcher.DEFAULT_PAD_CAPACITY, 1)

    def test_maps_every_option(self) -> None:
        command = run_launcher.build_command({
            "mode": "2d",
            "scene": "scenarios/delft.json",
            "solver": "auction",
            "fleet_planner": "space_time_astar",
            "admission_policy": "hysteresis",
            "trajectory": "catmull_rom",
            "dynamics": "limits",
            "port": "8123",
            "drones": "7",
            "hz": "4.5",
            "voxel_size": "2.5",
            "max_altitude": "50",
            "queue_limit": "16",
            "max_wait": "60",
        })
        self.assertEqual(self._value(command, "--mode"), "2d")
        self.assertEqual(self._value(command, "--map-mode"), "voxel")
        self.assertEqual(self._value(command, "--scene"), "scenarios/delft.json")
        self.assertEqual(self._value(command, "--solver"), "auction")
        self.assertEqual(self._value(command, "--trajectory"), "catmull_rom")
        self.assertEqual(self._value(command, "--dynamics"), "limits")
        self.assertEqual(self._value(command, "--port"), "8123")
        self.assertEqual(self._value(command, "--drones"), "7")
        self.assertEqual(self._value(command, "--hz"), "4.5")
        self.assertEqual(self._value(command, "--voxel-size"), "2.5")
        self.assertEqual(self._value(command, "--max-altitude"), "50")
        self.assertEqual(self._value(command, "--queue-limit"), "16")
        self.assertEqual(self._value(command, "--max-wait"), "60")

    def test_session_port_alias_and_2d_zero_queue(self) -> None:
        command = run_launcher.build_command({"session_port": 9000, "mode": "2d", "queue_limit": 0})
        self.assertEqual(self._value(command, "--port"), "9000")
        self.assertEqual(self._value(command, "--queue-limit"), "0")

    def test_market_and_plugin_policy_names_are_accepted(self) -> None:
        for solver in ("greedy", "auction", "contract_net", "python"):
            command = run_launcher.build_command({"solver": solver})
            self.assertEqual(self._value(command, "--solver"), solver)

    def test_default_scene_keywords_omit_scene_flag(self) -> None:
        for scene in ("", "default", "默认", None):
            command = run_launcher.build_command({"scene": scene})
            self.assertNotIn("--scene", command)

    def test_rejects_invalid_ports(self) -> None:
        for port in ("0", "65536", "70000", "-1", "abc", 0, 70000, 1.5, True):
            with self.subTest(port=port):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"port": port})

    def test_rejects_invalid_numbers(self) -> None:
        cases = (
            {"drones": "0"}, {"drones": "65"}, {"drones": "many"}, {"drones": "-2"},
            {"hz": "0"}, {"hz": "121"}, {"hz": "fast"}, {"hz": "nan"},
            {"voxel_size": "0.1"}, {"voxel_size": "101"}, {"voxel_size": "tiny"},
            {"max_altitude": "0"}, {"max_altitude": "201"},
            {"queue_limit": "-1"}, {"queue_limit": "0", "mode": "3d"}, {"queue_limit": "x"},
            {"max_wait": "-1"}, {"max_wait": "1.5"},
        )
        for options in cases:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)

    def test_rejects_invalid_mode_and_unknown_strategies(self) -> None:
        for options in (
            {"mode": "4d"},
            {"solver": "does_not_exist"},
            {"fleet_planner": "does_not_exist"},
            {"admission_policy": "does_not_exist"},
        ):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)

    def test_rejects_bad_scene_paths(self) -> None:
        for scene in ("scenarios/does_not_exist.json", "scenarios/default.json",
                      "scenarios/peak.json", "README.md", "scenarios/delft_provenance.json"):
            with self.subTest(scene=scene):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"scene": scene})

    def test_accepts_geojson_custom_scene(self) -> None:
        command = run_launcher.build_command({"scene": "scenarios/urban_sample.geojson"})
        self.assertEqual(self._value(command, "--scene"), "scenarios/urban_sample.geojson")

    def test_source_city_default_continuous_ignores_voxel_recommendation(self) -> None:
        command = run_launcher.build_command({"scene": "scenarios/source_city.json"})
        self.assertEqual(self._value(command, "--map-mode"), "continuous")
        self.assertEqual(self._value(command, "--scene"), "scenarios/source_city.json")
        self.assertNotIn("--voxel-size", command)
        self.assertEqual(self._value(command, "--max-altitude"), "20")

    def test_source_city_voxel_volume_is_rejected_with_recommendation(self) -> None:
        with self.assertRaises(ValueError) as caught:
            run_launcher.build_command({
                "map_mode": "voxel", "scene": "scenarios/source_city.json",
            })
        message = str(caught.exception)
        self.assertIn("200000", message)
        self.assertIn("推荐", message)

    def test_source_city_accepts_recommended_voxel_and_altitude(self) -> None:
        command = run_launcher.build_command({
            "map_mode": "voxel",
            "scene": "scenarios/source_city.json",
            "voxel_size": 5,
            "max_altitude": 150,
        })
        self.assertEqual(self._value(command, "--scene"), "scenarios/source_city.json")
        self.assertEqual(self._value(command, "--voxel-size"), "5")
        self.assertEqual(self._value(command, "--max-altitude"), "150")

    def test_unknown_module_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            run_launcher.build_command({"modules": ["no_such_module"]})

    def test_default_trajectory_and_dynamics_omit_flags(self) -> None:
        for value in ("", "linear", None):
            with self.subTest(trajectory=value):
                command = run_launcher.build_command({"trajectory": value})
                self.assertNotIn("--trajectory", command)
        for value in ("", "none", None):
            with self.subTest(dynamics=value):
                command = run_launcher.build_command({"dynamics": value})
                self.assertNotIn("--dynamics", command)

    def test_trajectory_and_dynamics_build_server_flags(self) -> None:
        command = run_launcher.build_command(
            {"map_mode": "voxel", "trajectory": "catmull_rom", "dynamics": "limits"}
        )
        self.assertEqual(self._value(command, "--trajectory"), "catmull_rom")
        self.assertEqual(self._value(command, "--dynamics"), "limits")
        self.assertNotIn("--smooth-trajectory", command)
        self.assertNotIn("--dynamics-model", command)

    def test_explicit_voxel_map_mode_preserves_legacy_command(self) -> None:
        command = run_launcher.build_command({
            "map_mode": "voxel",
            "voxel_size": "2.5",
            "trajectory": "catmull_rom",
            "dynamics": "limits",
            "fleet_planner": "prioritized_astar",
            "collision_model": "continuous",
        })
        self.assertEqual(self._value(command, "--map-mode"), "voxel")
        self.assertEqual(self._value(command, "--voxel-size"), "2.5")
        self.assertEqual(self._value(command, "--trajectory"), "catmull_rom")
        self.assertEqual(self._value(command, "--dynamics"), "limits")
        self.assertEqual(self._value(command, "--fleet-planner"), "prioritized_astar")
        self.assertEqual(self._value(command, "--collision-model"), "continuous")
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon"):
            self.assertNotIn(flag, command)

    def test_legacy_options_without_map_mode_keep_voxel_compatibility(self) -> None:
        for options in (
            {"fleet_planner": "prioritized_astar"},
            {"voxel_size": "5"},
        ):
            with self.subTest(options=options):
                command = run_launcher.build_command(options)
                self.assertEqual(self._value(command, "--map-mode"), "voxel")
        for options in (
            {"max_altitude": "50"},
            {"collision_model": "continuous"},
            {"solver": "auction"},
        ):
            with self.subTest(options=options):
                command = run_launcher.build_command(options)
                self.assertEqual(self._value(command, "--map-mode"), "continuous")

    def test_2d_map_mode_rejects_continuous_and_uses_voxel(self) -> None:
        command = run_launcher.build_command({"mode": "2d"})
        self.assertEqual(self._value(command, "--map-mode"), "voxel")
        self.assertIn("--voxel-size", command)
        for options in (
            {"mode": "2d", "map_mode": "continuous"},
            {"mode": "2d", "map_mode": "bogus"},
            {"mode": "3d", "map_mode": "bogus"},
        ):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)
        # 2D/legacy ignores continuous-only settings instead of forwarding
        # flags the service would reject outside continuous mode.
        command = run_launcher.build_command({
            "mode": "2d",
            "tick_seconds": "2",
            "max_speed_m_s": "5",
            "planner_sample_count": "64",
            "planner_seed": "3",
            "planning_horizon": "10",
        })
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon"):
            self.assertNotIn(flag, command)

    def test_continuous_numeric_flags_and_defaults(self) -> None:
        defaults = run_launcher.build_command({"map_mode": "continuous"})
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon"):
            self.assertNotIn(flag, defaults)
        command = run_launcher.build_command({
            "map_mode": "continuous",
            "tick_seconds": "0.5",
            "max_speed_m_s": "3.5",
            "planner_sample_count": "128",
            "planner_seed": "7",
            "planning_horizon": "20",
        })
        self.assertEqual(self._value(command, "--map-mode"), "continuous")
        self.assertEqual(self._value(command, "--tick-seconds"), "0.5")
        self.assertEqual(self._value(command, "--max-speed"), "3.5")
        self.assertEqual(self._value(command, "--planner-sample-count"), "128")
        self.assertEqual(self._value(command, "--planner-seed"), "7")
        self.assertEqual(self._value(command, "--planning-horizon"), "20")
        # Blank/missing continuous fields fall back to the server defaults.
        command = run_launcher.build_command({
            "map_mode": "continuous",
            "tick_seconds": "",
            "max_speed_m_s": None,
            "planner_sample_count": "",
            "planner_seed": None,
            "planning_horizon": "",
        })
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon"):
            self.assertNotIn(flag, command)

    def test_rejects_invalid_continuous_values(self) -> None:
        cases = (
            {"tick_seconds": "0"}, {"tick_seconds": "-1"}, {"tick_seconds": "nan"},
            {"tick_seconds": "inf"}, {"tick_seconds": "fast"},
            {"tick_seconds": True},
            {"max_speed_m_s": "0"}, {"max_speed_m_s": "-0.1"},
            {"max_speed_m_s": "nan"}, {"max_speed_m_s": "inf"},
            {"planner_sample_count": "-1"}, {"planner_sample_count": "1.5"},
            {"planner_sample_count": "many"},
            {"planner_seed": "1.5"}, {"planner_seed": "seed"},
            {"planning_horizon": "0"}, {"planning_horizon": "-1"},
            {"planning_horizon": "1.5"}, {"planning_horizon": "later"},
        )
        for options in cases:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"map_mode": "continuous", **options})

    def test_continuous_rejects_unsupported_voxel_only_options(self) -> None:
        cases = (
            {"fleet_planner": "prioritized_astar"},
        )
        for options in cases:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"map_mode": "continuous", **options})
        name = "test_continuous_admission"
        policies.register_admission_policy(name, _DummyAdmissionPolicy())
        try:
            with self.assertRaises(ValueError):
                run_launcher.build_command({
                    "map_mode": "continuous", "admission_policy": name,
                })
        finally:
            policies.unregister_admission_policy(name)

    def test_continuous_accepts_trajectory_and_dynamics_flags(self) -> None:
        command = run_launcher.build_command({
            "map_mode": "continuous",
            "trajectory": "catmull_rom",
            "dynamics": "limits",
        })
        self.assertEqual(self._value(command, "--trajectory"), "catmull_rom")
        self.assertEqual(self._value(command, "--dynamics"), "limits")
        self.assertNotIn("--dynamics-max-speed", command)
        self.assertNotIn("--dynamics-max-acceleration", command)
        # Without an explicit map_mode, 3D defaults to continuous and still
        # forwards the selected trajectory/dynamics model.
        default_command = run_launcher.build_command({
            "trajectory": "catmull_rom", "dynamics": "limits",
        })
        self.assertEqual(self._value(default_command, "--map-mode"), "continuous")
        self.assertEqual(self._value(default_command, "--trajectory"), "catmull_rom")
        self.assertEqual(self._value(default_command, "--dynamics"), "limits")
        for options in (
                {"trajectory": "does_not_exist"},
                {"dynamics": "does_not_exist"}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"map_mode": "continuous", **options})

    def test_continuous_dynamics_limit_flags(self) -> None:
        defaults = run_launcher.build_command({
            "map_mode": "continuous", "dynamics": "limits",
        })
        self.assertNotIn("--dynamics-max-speed", defaults)
        self.assertNotIn("--dynamics-max-acceleration", defaults)
        command = run_launcher.build_command({
            "map_mode": "continuous",
            "dynamics": "limits",
            "dynamics_max_speed_m_s": "3.5",
            "dynamics_max_acceleration_m_s2": "6",
        })
        self.assertEqual(self._value(command, "--dynamics-max-speed"), "3.5")
        self.assertEqual(self._value(command, "--dynamics-max-acceleration"), "6")
        for options in (
                {"dynamics_max_speed_m_s": "0"},
                {"dynamics_max_speed_m_s": "nan"},
                {"dynamics_max_acceleration_m_s2": "-1"},
                {"dynamics_max_acceleration_m_s2": "fast"}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"map_mode": "continuous", **options})

    def test_continuous_collision_model_validation(self) -> None:
        command = run_launcher.build_command({
            "map_mode": "continuous", "collision_model": "continuous",
        })
        self.assertEqual(self._value(command, "--collision-model"), "continuous")
        with mock.patch.object(
            run_launcher.collision, "collision_model_names",
            return_value=["voxel", "continuous", "bogus_collision"],
        ):
            with self.assertRaises(ValueError):
                run_launcher.build_command({
                    "map_mode": "continuous",
                    "collision_model": "bogus_collision",
                })

    def test_rejects_unknown_trajectory_and_dynamics(self) -> None:
        for options in (
            {"trajectory": "does_not_exist"},
            {"dynamics": "does_not_exist"},
        ):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)

    def test_collision_and_resource_defaults_omit_flags(self) -> None:
        for value in ("", "voxel", None):
            with self.subTest(collision_model=value):
                command = run_launcher.build_command({"collision_model": value})
                self.assertNotIn("--collision-model", command)
        for value in ("", "none", None):
            with self.subTest(resource_model=value):
                command = run_launcher.build_command({"resource_model": value})
                self.assertNotIn("--resource-model", command)
                for _key, flag, *_rest in run_launcher.RESOURCE_NUMERIC_FIELDS:
                    self.assertNotIn(flag, command)

    def test_collision_and_resource_build_server_flags(self) -> None:
        command = run_launcher.build_command({
            "collision_model": "continuous",
            "resource_model": "basic",
            "resource_payload_capacity_kg": "5.5",
            "resource_battery_capacity_wh": "750",
            "resource_energy_per_meter_wh": "1.2",
            "resource_payload_energy_factor": "0.15",
            "resource_battery_reserve_fraction": "0.25",
            "resource_idle_recharge_wh_per_tick": "4",
        })
        self.assertEqual(self._value(command, "--collision-model"), "continuous")
        self.assertEqual(self._value(command, "--resource-model"), "basic")
        self.assertEqual(self._value(command, "--resource-payload-capacity-kg"), "5.5")
        self.assertEqual(self._value(command, "--resource-battery-capacity-wh"), "750")
        self.assertEqual(self._value(command, "--resource-energy-per-meter-wh"), "1.2")
        self.assertEqual(self._value(command, "--resource-payload-energy-factor"), "0.15")
        self.assertEqual(self._value(command, "--resource-battery-reserve-fraction"), "0.25")
        self.assertEqual(self._value(command, "--resource-idle-recharge-wh-per-tick"), "4")

    def test_resource_model_uses_resource_defaults_when_values_omitted(self) -> None:
        command = run_launcher.build_command({"resource_model": "basic"})
        self.assertEqual(self._value(command, "--resource-payload-capacity-kg"), "5")
        self.assertEqual(self._value(command, "--resource-battery-capacity-wh"), "500")
        self.assertEqual(self._value(command, "--resource-energy-per-meter-wh"), "1")
        self.assertEqual(self._value(command, "--resource-payload-energy-factor"), "0.1")
        self.assertEqual(self._value(command, "--resource-battery-reserve-fraction"), "0.1")
        self.assertEqual(self._value(command, "--resource-idle-recharge-wh-per-tick"), "2")

    def test_rejects_unknown_collision_and_resource_models(self) -> None:
        for options in (
            {"collision_model": "does_not_exist"},
            {"resource_model": "does_not_exist"},
        ):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(options)

    def test_rejects_invalid_resource_values(self) -> None:
        cases = (
            {"resource_payload_capacity_kg": "-1"},
            {"resource_battery_capacity_wh": "-5"},
            {"resource_energy_per_meter_wh": "nan"},
            {"resource_payload_energy_factor": "inf"},
            {"resource_battery_reserve_fraction": "1.5"},
            {"resource_battery_reserve_fraction": "-0.1"},
            {"resource_idle_recharge_wh_per_tick": "abc"},
            {"resource_payload_capacity_kg": True},
        )
        for options in cases:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command({"resource_model": "basic", **options})

    def test_registered_resource_model_appears_dynamically(self) -> None:
        name = "test_custom_resource"
        resources.register_resource_model(name, _DummyResourceModel())
        try:
            self.assertIn(f'value="{name}"', run_launcher.render_page())
            command = run_launcher.build_command({"resource_model": name})
            self.assertEqual(self._value(command, "--resource-model"), name)
        finally:
            resources.unregister_resource_model(name)
        self.assertNotIn(f'value="{name}"', run_launcher.render_page())
        with self.assertRaises(ValueError):
            run_launcher.build_command({"resource_model": name})

    def test_pricing_defaults_omit_flags(self) -> None:
        for value in ("", "manual", None):
            with self.subTest(pricing_model=value):
                command = run_launcher.build_command({"pricing_model": value})
                self.assertNotIn("--pricing-model", command)
                for _key, flag, *_rest in run_launcher.PRICING_NUMERIC_FIELDS:
                    self.assertNotIn(flag, command)

    def test_pricing_builds_server_flags(self) -> None:
        command = run_launcher.build_command({
            "pricing_model": "ride_hailing",
            "pricing_base_fare": "3",
            "pricing_per_meter": "0.5",
            "pricing_weight_fee_per_kg": "1.5",
            "pricing_priority_surcharge": "0.4",
        })
        self.assertEqual(self._value(command, "--pricing-model"), "ride_hailing")
        self.assertEqual(self._value(command, "--pricing-base-fare"), "3")
        self.assertEqual(self._value(command, "--pricing-per-meter"), "0.5")
        self.assertEqual(self._value(command, "--pricing-weight-fee-per-kg"), "1.5")
        self.assertEqual(self._value(command, "--pricing-priority-surcharge"), "0.4")

    def test_pricing_uses_pricing_defaults_when_values_omitted(self) -> None:
        command = run_launcher.build_command({"pricing_model": "ride_hailing"})
        self.assertEqual(self._value(command, "--pricing-base-fare"), "5")
        self.assertEqual(self._value(command, "--pricing-per-meter"), "0.2")
        self.assertEqual(self._value(command, "--pricing-weight-fee-per-kg"), "2")
        self.assertEqual(self._value(command, "--pricing-priority-surcharge"), "0.2")

    def test_rejects_unknown_pricing_model_and_invalid_values(self) -> None:
        with self.assertRaises(ValueError):
            run_launcher.build_command({"pricing_model": "does_not_exist"})
        cases = (
            {"pricing_base_fare": "-1"},
            {"pricing_base_fare": "nan"},
            {"pricing_base_fare": "inf"},
            {"pricing_per_meter": "abc"},
            {"pricing_per_meter": -0.1},
            {"pricing_weight_fee_per_kg": True},
            {"pricing_priority_surcharge": "inf"},
        )
        for options in cases:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    run_launcher.build_command(
                        {"pricing_model": "ride_hailing", **options}
                    )

    def test_manual_pricing_ignores_settings(self) -> None:
        command = run_launcher.build_command({
            "pricing_model": "manual", "pricing_base_fare": "-1",
        })
        self.assertNotIn("--pricing-model", command)
        for _key, flag, *_rest in run_launcher.PRICING_NUMERIC_FIELDS:
            self.assertNotIn(flag, command)

    def test_registered_pricing_model_appears_dynamically(self) -> None:
        name = "test_custom_pricing"
        pricing.register_pricing_model(name, _DummyPricingModel())
        try:
            self.assertIn(f'value="{name}"', run_launcher.render_page())
            command = run_launcher.build_command({"pricing_model": name})
            self.assertEqual(self._value(command, "--pricing-model"), name)
            self.assertEqual(self._value(command, "--pricing-base-fare"), "5")
        finally:
            pricing.unregister_pricing_model(name)
        self.assertNotIn(f'value="{name}"', run_launcher.render_page())
        with self.assertRaises(ValueError):
            run_launcher.build_command({"pricing_model": name})

    def test_registered_trajectory_smoother_appears_dynamically(self) -> None:
        name = "test_custom_smoother"
        trajectory.register_trajectory_smoother(name, _DummyTrajectorySmoother())
        try:
            self.assertIn('value="test_custom_smoother"', run_launcher.render_page())
            command = run_launcher.build_command({"map_mode": "voxel", "trajectory": name})
            self.assertEqual(self._value(command, "--trajectory"), name)
        finally:
            trajectory.unregister_trajectory_smoother(name)
        self.assertNotIn('value="test_custom_smoother"', run_launcher.render_page())
        with self.assertRaises(ValueError):
            run_launcher.build_command({"trajectory": name})

    def test_registered_assignment_policy_appears_dynamically(self) -> None:
        name = "test_custom_assignment"
        policies.register_assignment_policy(name, _DummyAssignmentPolicy())
        try:
            self.assertIn('value="test_custom_assignment"', run_launcher.render_page())
            command = run_launcher.build_command({"solver": name})
            self.assertEqual(self._value(command, "--solver"), name)
        finally:
            policies.unregister_assignment_policy(name)
        self.assertNotIn('value="test_custom_assignment"', run_launcher.render_page())

    def test_launcher_module_registers_checkbox_and_flag(self) -> None:
        spec = {
            "id": "test_available_module",
            "label": "测试扩展",
            "description": "测试用扩展模块。",
            "flag": "--test-flag",
            "arg": "test-value",
            "available": True,
        }
        launcher_modules.register_launcher_module(spec)
        try:
            page = run_launcher.render_page()
            self.assertIn('name="modules"', page)
            self.assertIn('value="test_available_module"', page)
            self.assertNotIn('value="test_available_module" disabled', page)
            self.assertIn("测试扩展", page)
            command = run_launcher.build_command({"modules": ["test_available_module"]})
            self.assertEqual(self._value(command, "--test-flag"), "test-value")
            self.assertEqual(command[-2:], ["--test-flag", "test-value"])
        finally:
            launcher_modules.unregister_launcher_module("test_available_module")
        self.assertNotIn('value="test_available_module"', run_launcher.render_page())
        with self.assertRaises(ValueError):
            run_launcher.build_command({"modules": ["test_available_module"]})

    def test_unavailable_launcher_module_is_disabled_and_rejected(self) -> None:
        launcher_modules.register_launcher_module({
            "id": "test_unavailable_module",
            "label": "未实现扩展",
            "description": "",
            "flag": "--test-unavailable",
            "arg": None,
            "available": False,
        })
        try:
            page = run_launcher.render_page()
            self.assertIn('value="test_unavailable_module" disabled', page)
            self.assertIn("未实现", page)
            with self.assertRaises(ValueError):
                run_launcher.build_command({"modules": ["test_unavailable_module"]})
        finally:
            launcher_modules.unregister_launcher_module("test_unavailable_module")

    def test_launcher_module_registry_validation(self) -> None:
        with self.assertRaises(ValueError):
            launcher_modules.register_launcher_module({"id": "", "flag": "--x"})
        with self.assertRaises(ValueError):
            launcher_modules.register_launcher_module({"id": "test_bad_flag", "flag": ""})
        with self.assertRaises(ValueError):
            launcher_modules.register_launcher_module("not-a-mapping")
        with self.assertRaises(ValueError):
            launcher_modules.unregister_launcher_module("no_such_launcher_module")
        self.assertNotIn("test_bad_flag",
                         [spec["id"] for spec in launcher_modules.launcher_module_specs()])

    def test_form_options_merge_custom_scene_and_modules(self) -> None:
        form = {
            "mode": ["3d"], "map_mode": ["voxel"], "scene": ["scenarios/delft.json"],
            "scene_custom": ["scenarios/urban_demo.json"],
            "solver": ["greedy"], "fleet_planner": ["space_time_astar"],
            "admission_policy": ["hysteresis"], "trajectory": ["catmull_rom"],
            "dynamics": ["limits"], "modules": ["test_form_module"],
            "port": ["8090"], "drones": ["6"], "hz": ["3"],
            "voxel_size": ["2"], "max_altitude": ["30"],
            "queue_limit": ["10"], "max_wait": ["45"],
        }
        launcher_modules.register_launcher_module({
            "id": "test_form_module", "label": "表单扩展", "description": "",
            "flag": "--test-form-flag", "arg": None, "available": True,
        })
        try:
            options = run_launcher.options_from_form(form)
            self.assertEqual(options["map_mode"], "voxel")
            self.assertEqual(options["scene"], "scenarios/urban_demo.json")
            self.assertEqual(options["trajectory"], "catmull_rom")
            self.assertEqual(options["dynamics"], "limits")
            self.assertEqual(options["modules"], ["test_form_module"])
            command = run_launcher.build_command(options)
            self.assertEqual(self._value(command, "--scene"), "scenarios/urban_demo.json")
            self.assertEqual(self._value(command, "--solver"), "greedy")
            self.assertEqual(self._value(command, "--trajectory"), "catmull_rom")
            self.assertEqual(self._value(command, "--dynamics"), "limits")
            self.assertIn("--test-form-flag", command)
        finally:
            launcher_modules.unregister_launcher_module("test_form_module")

    def test_form_options_map_mode_defaults(self) -> None:
        self.assertEqual(
            run_launcher.options_from_form({"mode": ["3d"]})["map_mode"], "continuous"
        )
        self.assertEqual(
            run_launcher.options_from_form({"mode": ["2d"]})["map_mode"], "voxel"
        )
        self.assertEqual(
            run_launcher.options_from_form({"mode": ["3d"], "map_mode": [""]})["map_mode"],
            "continuous",
        )
        self.assertEqual(
            run_launcher.options_from_form({"mode": ["3d"], "map_mode": ["voxel"]})["map_mode"],
            "voxel",
        )

    def test_form_options_continuous_defaults(self) -> None:
        options = run_launcher.options_from_form({"mode": ["3d"]})
        self.assertEqual(options["tick_seconds"], "1")
        self.assertEqual(options["max_speed_m_s"], "2")
        self.assertEqual(options["dynamics_max_speed_m_s"], "2")
        self.assertEqual(options["dynamics_max_acceleration_m_s2"], "4")
        self.assertEqual(options["planner_sample_count"], "384")
        self.assertEqual(options["planner_seed"], "0")
        self.assertEqual(options["planning_horizon"], "")
        command = run_launcher.build_command(options)
        self.assertEqual(self._value(command, "--map-mode"), "continuous")
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon",
                     "--dynamics-max-speed", "--dynamics-max-acceleration"):
            self.assertNotIn(flag, command)

    def test_form_options_merge_continuous_fields(self) -> None:
        options = run_launcher.options_from_form({
            "mode": ["3d"],
            "map_mode": ["continuous"],
            "tick_seconds": ["0.5"],
            "max_speed_m_s": ["3.5"],
            "dynamics_max_speed_m_s": ["2.5"],
            "dynamics_max_acceleration_m_s2": ["5.5"],
            "planner_sample_count": ["128"],
            "planner_seed": ["7"],
            "planning_horizon": ["20"],
        })
        self.assertEqual(options["tick_seconds"], "0.5")
        self.assertEqual(options["max_speed_m_s"], "3.5")
        self.assertEqual(options["dynamics_max_speed_m_s"], "2.5")
        self.assertEqual(options["dynamics_max_acceleration_m_s2"], "5.5")
        self.assertEqual(options["planner_sample_count"], "128")
        self.assertEqual(options["planner_seed"], "7")
        self.assertEqual(options["planning_horizon"], "20")
        command = run_launcher.build_command(options)
        self.assertEqual(self._value(command, "--tick-seconds"), "0.5")
        self.assertEqual(self._value(command, "--max-speed"), "3.5")
        self.assertEqual(self._value(command, "--dynamics-max-speed"), "2.5")
        self.assertEqual(self._value(command, "--dynamics-max-acceleration"), "5.5")
        self.assertEqual(self._value(command, "--planner-sample-count"), "128")
        self.assertEqual(self._value(command, "--planner-seed"), "7")
        self.assertEqual(self._value(command, "--planning-horizon"), "20")

    def test_form_options_missing_continuous_controls_still_build(self) -> None:
        options = run_launcher.options_from_form({"mode": ["3d"], "map_mode": ["continuous"]})
        options["tick_seconds"] = ""
        options["max_speed_m_s"] = ""
        options["dynamics_max_speed_m_s"] = ""
        options["dynamics_max_acceleration_m_s2"] = ""
        options["planner_sample_count"] = ""
        options["planner_seed"] = ""
        options["planning_horizon"] = ""
        command = run_launcher.build_command(options)
        self.assertEqual(self._value(command, "--map-mode"), "continuous")
        for flag in ("--tick-seconds", "--max-speed", "--planner-sample-count",
                     "--planner-seed", "--planning-horizon",
                     "--dynamics-max-speed", "--dynamics-max-acceleration"):
            self.assertNotIn(flag, command)

    def test_plugin_modules_are_forwarded_to_session_server(self) -> None:
        original = list(run_launcher.PLUGIN_MODULES)
        try:
            run_launcher.PLUGIN_MODULES[:] = ["plugin_a", "plugin_b"]
            command = run_launcher.build_command({})
            forwarded = [
                command[index + 1]
                for index, value in enumerate(command)
                if value == "--plugin-module"
            ]
            self.assertEqual(forwarded, ["plugin_a", "plugin_b"])
        finally:
            run_launcher.PLUGIN_MODULES[:] = original

    def test_form_options_default_trajectory_and_dynamics(self) -> None:
        options = run_launcher.options_from_form({
            "mode": ["3d"], "trajectory": [""], "dynamics": [""], "modules": [],
        })
        self.assertEqual(options["trajectory"], "linear")
        self.assertEqual(options["dynamics"], "none")
        self.assertEqual(options["modules"], [])

    def test_form_options_collision_and_resource_defaults(self) -> None:
        options = run_launcher.options_from_form({"mode": ["3d"]})
        self.assertEqual(options["collision_model"], "voxel")
        self.assertEqual(options["resource_model"], "none")
        self.assertEqual(options["resource_payload_capacity_kg"], "5")
        self.assertEqual(options["resource_battery_capacity_wh"], "500")
        self.assertEqual(options["resource_energy_per_meter_wh"], "1")
        self.assertEqual(options["resource_payload_energy_factor"], "0.1")
        self.assertEqual(options["resource_battery_reserve_fraction"], "0.1")
        self.assertEqual(options["resource_idle_recharge_wh_per_tick"], "2")

    def test_form_options_pricing_defaults(self) -> None:
        options = run_launcher.options_from_form({"mode": ["3d"]})
        self.assertEqual(options["pricing_model"], "manual")
        self.assertEqual(options["pricing_base_fare"], "5")
        self.assertEqual(options["pricing_per_meter"], "0.2")
        self.assertEqual(options["pricing_weight_fee_per_kg"], "2")
        self.assertEqual(options["pricing_priority_surcharge"], "0.2")

    def test_form_options_operations_and_settlement_defaults(self) -> None:
        options = run_launcher.options_from_form({"mode": ["3d"]})
        self.assertEqual(options["facility_model"], "none")
        self.assertEqual(options["pad_capacity"], "1")
        self.assertEqual(options["emergency_model"], "none")
        self.assertEqual(options["settlement_model"], "none")
        self.assertEqual(options["drone_profiles_file"], "")
        for key, _flag, _label, default, _minimum, _maximum in (
            run_launcher.SETTLEMENT_NUMERIC_FIELDS
        ):
            self.assertEqual(
                options[key], run_launcher._format_number(default), key
            )
        command = run_launcher.build_command(options)
        for flag in (
            "--facility-model", "--pad-capacity", "--emergency-model",
            "--settlement-model", "--drone-profiles-file",
        ):
            self.assertNotIn(flag, command, flag)
        for _key, flag, *_rest in run_launcher.SETTLEMENT_NUMERIC_FIELDS:
            self.assertNotIn(flag, command, flag)

    def test_form_options_merge_operations_and_settlement_fields(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profiles.json"
            path.write_text(
                json.dumps([{"label": f"drone-{index}"} for index in range(5)]),
                encoding="utf-8",
            )
            form = {
                "mode": ["3d"],
                "map_mode": ["continuous"],
                "facility_model": ["basic"],
                "pad_capacity": ["2"],
                "emergency_model": ["basic"],
                "resource_model": ["basic"],
                "settlement_model": ["basic"],
                "settlement_energy_per_meter": ["0.011"],
                "settlement_battery_depreciation_per_meter": ["0.012"],
                "settlement_charging_fee_per_order": ["0.013"],
                "settlement_maintenance_fee_per_order": ["0.014"],
                "settlement_pad_fee_per_order": ["0.015"],
                "settlement_insurance_fee_per_order": ["0.016"],
                "settlement_labor_fee_per_order": ["0.017"],
                "settlement_commission_rate": ["0.18"],
                "drone_profiles_file": [str(path)],
            }
            options = run_launcher.options_from_form(form)
            self.assertEqual(options["facility_model"], "basic")
            self.assertEqual(options["pad_capacity"], "2")
            self.assertEqual(options["emergency_model"], "basic")
            self.assertEqual(options["settlement_model"], "basic")
            self.assertEqual(options["drone_profiles_file"], str(path))
            self.assertEqual(options["settlement_commission_rate"], "0.18")
            command = run_launcher.build_command(options)
            self.assertEqual(self._value(command, "--facility-model"), "basic")
            self.assertEqual(self._value(command, "--pad-capacity"), "2")
            self.assertEqual(self._value(command, "--emergency-model"), "basic")
            self.assertEqual(self._value(command, "--settlement-model"), "basic")
            for key, flag, _label, _default, _minimum, _maximum in (
                run_launcher.SETTLEMENT_NUMERIC_FIELDS
            ):
                self.assertEqual(self._value(command, flag), options[key], key)
            self.assertEqual(
                Path(self._value(command, "--drone-profiles-file")).resolve(),
                path.resolve(),
            )

    def test_form_options_merge_pricing_fields(self) -> None:
        options = run_launcher.options_from_form({
            "mode": ["3d"],
            "pricing_model": ["ride_hailing"],
            "pricing_base_fare": ["3"],
            "pricing_per_meter": ["0.5"],
            "pricing_weight_fee_per_kg": ["1.5"],
            "pricing_priority_surcharge": ["0.4"],
        })
        self.assertEqual(options["pricing_model"], "ride_hailing")
        self.assertEqual(options["pricing_base_fare"], "3")
        self.assertEqual(options["pricing_per_meter"], "0.5")
        self.assertEqual(options["pricing_weight_fee_per_kg"], "1.5")
        self.assertEqual(options["pricing_priority_surcharge"], "0.4")
        command = run_launcher.build_command(options)
        self.assertEqual(self._value(command, "--pricing-model"), "ride_hailing")
        self.assertEqual(self._value(command, "--pricing-base-fare"), "3")
        self.assertEqual(self._value(command, "--pricing-per-meter"), "0.5")
        self.assertEqual(self._value(command, "--pricing-weight-fee-per-kg"), "1.5")
        self.assertEqual(self._value(command, "--pricing-priority-surcharge"), "0.4")

    def test_form_options_merge_collision_and_resource_fields(self) -> None:
        options = run_launcher.options_from_form({
            "mode": ["3d"],
            "collision_model": ["continuous"],
            "resource_model": ["basic"],
            "resource_payload_capacity_kg": ["7"],
            "resource_battery_capacity_wh": ["800"],
            "resource_energy_per_meter_wh": ["1.5"],
            "resource_payload_energy_factor": ["0.2"],
            "resource_battery_reserve_fraction": ["0.3"],
            "resource_idle_recharge_wh_per_tick": ["3"],
        })
        self.assertEqual(options["collision_model"], "continuous")
        self.assertEqual(options["resource_model"], "basic")
        command = run_launcher.build_command(options)
        self.assertEqual(self._value(command, "--collision-model"), "continuous")
        self.assertEqual(self._value(command, "--resource-model"), "basic")
        self.assertEqual(self._value(command, "--resource-payload-capacity-kg"), "7")
        self.assertEqual(self._value(command, "--resource-battery-capacity-wh"), "800")
        self.assertEqual(self._value(command, "--resource-energy-per-meter-wh"), "1.5")
        self.assertEqual(self._value(command, "--resource-payload-energy-factor"), "0.2")
        self.assertEqual(self._value(command, "--resource-battery-reserve-fraction"), "0.3")
        self.assertEqual(self._value(command, "--resource-idle-recharge-wh-per-tick"), "3")

    def test_parser_accepts_repeatable_plugin_modules(self) -> None:
        args = run_launcher.build_parser().parse_args(
            ["--plugin-module", "plugin_a", "--plugin-module", "plugin_b"]
        )
        self.assertEqual(args.plugin_module, ["plugin_a", "plugin_b"])
        self.assertEqual(run_launcher.build_parser().parse_args([]).plugin_module, [])


class LauncherHttpTests(unittest.TestCase):
    def setUp(self) -> None:
        self.server = run_launcher.make_server("127.0.0.1", 0, ready_timeout=2.0, quiet=True)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def test_index_renders_controls_and_registered_strategies(self) -> None:
        with urllib.request.urlopen(self.base + "/", timeout=5) as response:
            self.assertEqual(response.status, 200)
            self.assertIn("text/html", response.headers.get("Content-Type", ""))
            page = response.read().decode("utf-8")
        for expected in (
            'name="mode"', 'value="3d"', 'value="2d"',
            'name="scene"', 'name="scene_custom"', "scenarios/urban_demo.json",
            "scenarios/delft.json", "scenarios/source_city.json",
            'name="solver"', "python", "greedy", "auction", "contract_net",
            'name="fleet_planner"', "space_time_astar",
            'name="admission_policy"', "hysteresis",
            'name="trajectory"', 'value="linear"', "catmull_rom",
            'name="dynamics"', 'value="none"', "limits",
            'name="collision_model"', 'value="voxel"', 'value="continuous"',
            'name="resource_model"', 'value="basic"',
            'name="resource_payload_capacity_kg"',
            'name="resource_battery_capacity_wh"',
            'name="resource_energy_per_meter_wh"',
            'name="resource_payload_energy_factor"',
            'name="resource_battery_reserve_fraction"',
            'name="resource_idle_recharge_wh_per_tick"',
            'name="pricing_model"', 'value="manual"', 'value="ride_hailing"',
            'name="pricing_base_fare"', 'name="pricing_per_meter"',
            'name="pricing_weight_fee_per_kg"', 'name="pricing_priority_surcharge"',
            "运营与结算（连续地图）",
            'name="facility_model"', "none（不启用设施/充电）",
            "basic（启用设施/充电）", 'name="pad_capacity"',
            'name="emergency_model"', "basic（低电量应急返航/备降）",
            'name="settlement_model"', "basic（按单成本结算）",
            'name="settlement_energy_per_meter"',
            'name="settlement_battery_depreciation_per_meter"',
            'name="settlement_charging_fee_per_order"',
            'name="settlement_maintenance_fee_per_order"',
            'name="settlement_pad_fee_per_order"',
            'name="settlement_insurance_fee_per_order"',
            'name="settlement_labor_fee_per_order"',
            'name="settlement_commission_rate"',
            'name="drone_profiles_file"',
            'name="port"', 'value="8080"', 'name="drones"', 'name="hz"',
            'name="voxel_size"', 'name="max_altitude"', 'name="queue_limit"', 'name="max_wait"',
            'name="dynamics_max_speed_m_s"', 'name="dynamics_max_acceleration_m_s2"',
            "扩展模块", "未实现",
        ):
            self.assertIn(expected, page, expected)
        self.assertNotIn('name="smooth_trajectory"', page)
        self.assertNotIn("连续地图模式不支持轨迹平滑器", page)
        self.assertNotIn("连续地图模式不支持动力学模型", page)
        self.assertIn("linear（不启用）", page)
        self.assertIn("none（不启用）", page)
        self.assertNotIn("scenarios/default.json", page)

    def test_launch_posts_options_and_redirects_to_session(self) -> None:
        handle = run_launcher.SessionHandle(
            port=9123, url="http://127.0.0.1:9123/", log_path="outputs/launcher_session_9123.log"
        )
        calls = []

        def fake_start(options, *, timeout=run_launcher.READY_TIMEOUT_S):
            calls.append((options, timeout))
            return handle

        form = {
            "mode": "3d", "scene": "scenarios/urban_demo.json", "scene_custom": "",
            "solver": "auction", "fleet_planner": "space_time_astar",
            "admission_policy": "hysteresis", "port": "9123", "drones": "6",
            "hz": "3", "voxel_size": "2", "max_altitude": "30",
            "queue_limit": "10", "max_wait": "45",
        }
        request = urllib.request.Request(
            self.base + "/launch",
            data=urllib.parse.urlencode(form).encode("utf-8"),
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            method="POST",
        )
        opener = urllib.request.build_opener(_NoRedirect)
        with mock.patch.object(run_launcher, "start_session", side_effect=fake_start):
            with self.assertRaises(urllib.error.HTTPError) as caught:
                opener.open(request, timeout=5)
        error = caught.exception
        try:
            self.assertEqual(error.code, 303)
            self.assertEqual(error.headers.get("Location"), handle.url)
        finally:
            error.close()
        self.assertEqual(len(calls), 1)
        options, timeout = calls[0]
        self.assertEqual(timeout, 2.0)
        self.assertEqual(options["mode"], "3d")
        self.assertEqual(options["scene"], "scenarios/urban_demo.json")
        self.assertEqual(options["solver"], "auction")
        self.assertEqual(options["port"], "9123")
        self.assertEqual(options["drones"], "6")
        self.assertEqual(options["modules"], [])
        self.assertEqual(options["trajectory"], "linear")
        self.assertEqual(options["dynamics"], "none")
        # The options collected from the form must produce a valid argv.
        command = run_launcher.build_command(options)
        self.assertEqual(command[command.index("--solver") + 1], "auction")

    def test_launch_failure_shows_error_page_with_log_and_tail(self) -> None:
        def failing_start(options, *, timeout=run_launcher.READY_TIMEOUT_S):
            raise run_launcher.LaunchError(
                "会话服务器启动失败：测试失败",
                log_path="outputs/launcher_session.log",
                stderr_tail="Traceback: simulated failure",
            )

        request = urllib.request.Request(
            self.base + "/launch",
            data=urllib.parse.urlencode({"mode": "3d", "port": "8080"}).encode("utf-8"),
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            method="POST",
        )
        opener = urllib.request.build_opener(_NoRedirect)
        with mock.patch.object(run_launcher, "start_session", side_effect=failing_start):
            with self.assertRaises(urllib.error.HTTPError) as caught:
                opener.open(request, timeout=5)
        error = caught.exception
        try:
            self.assertEqual(error.code, 500)
            body = error.read().decode("utf-8")
        finally:
            error.close()
        self.assertIn("outputs/launcher_session.log", body)
        self.assertIn("Traceback: simulated failure", body)
        self.assertIn("返回启动器", body)

    def test_launch_validation_error_is_reported_without_spawning(self) -> None:
        request = urllib.request.Request(
            self.base + "/launch",
            data=urllib.parse.urlencode({"mode": "3d", "port": "not-a-port"}).encode("utf-8"),
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            method="POST",
        )
        opener = urllib.request.build_opener(_NoRedirect)
        with mock.patch.object(run_launcher, "start_session") as start:
            with self.assertRaises(urllib.error.HTTPError) as caught:
                opener.open(request, timeout=5)
            error = caught.exception
            try:
                self.assertEqual(error.code, 400)
                body = error.read().decode("utf-8")
            finally:
                error.close()
        start.assert_not_called()
        self.assertIn("参数无效", body)
        self.assertIn("返回启动器", body)

    def test_launch_rejects_invalid_operations_option_without_spawning(self) -> None:
        request = urllib.request.Request(
            self.base + "/launch",
            data=urllib.parse.urlencode({
                "mode": "3d",
                "port": "8080",
                "settlement_model": "basic",
                "settlement_commission_rate": "1.5",
            }).encode("utf-8"),
            headers={"Content-Type": "application/x-www-form-urlencoded"},
            method="POST",
        )
        opener = urllib.request.build_opener(_NoRedirect)
        with mock.patch.object(run_launcher, "start_session") as start:
            with self.assertRaises(urllib.error.HTTPError) as caught:
                opener.open(request, timeout=5)
            error = caught.exception
            try:
                self.assertEqual(error.code, 400)
                body = error.read().decode("utf-8")
            finally:
                error.close()
        start.assert_not_called()
        self.assertIn("参数无效", body)
        self.assertIn("佣金", body)

    def test_unknown_path_returns_404(self) -> None:
        opener = urllib.request.build_opener(_NoRedirect)
        with self.assertRaises(urllib.error.HTTPError) as caught:
            opener.open(self.base + "/nope", timeout=5)
        error = caught.exception
        try:
            self.assertEqual(error.code, 404)
        finally:
            error.close()


if __name__ == "__main__":
    unittest.main()
