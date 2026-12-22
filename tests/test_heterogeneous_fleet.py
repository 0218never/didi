"""Heterogeneous per-drone resource profiles for the continuous 3D engine."""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import run_session_server
from run_session_server import load_drone_profiles
from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


START = (0.37, 0.41, 1.13)
SECOND_START = (0.37, 2.41, 1.13)
DESTINATION = (4.37, 0.41, 1.13)
SETTING_NAMES = (
    "payload_capacity_kg",
    "battery_capacity_wh",
    "energy_per_meter_wh",
    "payload_energy_factor",
    "battery_reserve_fraction",
    "idle_recharge_wh_per_tick",
)


class HeterogeneousFleetHelper(unittest.TestCase):
    def engine(self, *, starts=None, count=None, scene=None, **options):
        if starts is None:
            starts = [START] if count in (None, 1) else [START, SECOND_START]
        if count is None:
            count = len(starts)
        config = SimulationConfig(
            drone_count=count, arrival_rate=0,
            queue_limit=options.pop("queue_limit", 8),
            max_wait=options.pop("max_wait", None),
            solver=options.pop("solver", "python"))
        defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                        max_speed_m_s=2.0, planner_sample_count=32)
        defaults.update(options)
        return ContinuousUrbanSimulationEngine(
            scene if scene is not None else UrbanScene(12, 8), config,
            starts=list(starts), **defaults)


class HeterogeneousProfileTests(HeterogeneousFleetHelper):
    def test_profiles_inherit_global_defaults_and_apply_per_drone(self):
        engine = self.engine(
            starts=[START, SECOND_START], resource_model="basic",
            resource_payload_capacity_kg=6.0,
            resource_battery_capacity_wh=300.0,
            resource_energy_per_meter_wh=1.2,
            resource_payload_energy_factor=0.2,
            resource_battery_reserve_fraction=0.15,
            resource_idle_recharge_wh_per_tick=4.0,
            drone_profiles=[
                {"payload_capacity_kg": 2.0, "label": "light"},
                {"battery_capacity_wh": 120.0,
                 "energy_per_meter_wh": 2.5}])
        expected = [
            {"payload_capacity_kg": 2.0, "battery_capacity_wh": 300.0,
             "energy_per_meter_wh": 1.2, "payload_energy_factor": 0.2,
             "battery_reserve_fraction": 0.15,
             "idle_recharge_wh_per_tick": 4.0, "label": "light"},
            {"payload_capacity_kg": 6.0, "battery_capacity_wh": 120.0,
             "energy_per_meter_wh": 2.5, "payload_energy_factor": 0.2,
             "battery_reserve_fraction": 0.15,
             "idle_recharge_wh_per_tick": 4.0},
        ]
        self.assertEqual(engine.drone_profiles, expected)
        for name, value in expected[0].items():
            if name in SETTING_NAMES:
                self.assertEqual(getattr(engine._drone_resource_models[0],
                                         name), value)
        self.assertEqual(engine._battery_wh, {0: 300.0, 1: 120.0})
        snapshot = engine.snapshot()
        self.assertEqual(snapshot["drone_profiles"], expected)
        self.assertEqual(snapshot["planner"]["drone_profiles"], expected)
        self.assertEqual(
            [drone["battery_capacity_wh"] for drone in snapshot["drones"]],
            [300.0, 120.0])
        self.assertEqual(
            [drone["payload_capacity_kg"] for drone in snapshot["drones"]],
            [2.0, 6.0])
        self.assertEqual(
            [drone["battery_wh"] for drone in snapshot["drones"]],
            [300.0, 120.0])
        self.assertEqual(
            [drone.get("profile_label") for drone in snapshot["drones"]],
            ["light", None])
        # Engine-level settings remain the recorded defaults/fallbacks.
        self.assertEqual(snapshot["planner"]["resource_battery_capacity_wh"],
                         300.0)
        self.assertEqual(snapshot["planner"]["resource_payload_capacity_kg"],
                         6.0)
        self.assertEqual(engine.session_log["options"]["drone_profiles"],
                         expected)

    def test_profile_attribute_objects_are_accepted(self):
        engine = self.engine(
            resource_model="basic", resource_battery_capacity_wh=250.0,
            drone_profiles=[SimpleNamespace(payload_capacity_kg=1.5,
                                             label="object-profile")])
        profile = engine.drone_profiles[0]
        self.assertEqual(profile["payload_capacity_kg"], 1.5)
        self.assertEqual(profile["battery_capacity_wh"], 250.0)
        self.assertEqual(profile["label"], "object-profile")
        self.assertEqual(engine._battery_wh, {0: 250.0})

    def test_heavy_order_feasible_only_for_high_capacity_drone(self):
        engine = self.engine(
            starts=[START, SECOND_START], resource_model="basic",
            resource_battery_capacity_wh=1000.0,
            resource_battery_reserve_fraction=0.0,
            drone_profiles=[
                {"payload_capacity_kg": 2.0, "label": "light"},
                {"payload_capacity_kg": 4.0, "label": "heavy"}])
        # Place the order at the high-capacity drone's idle start so the
        # low-capacity drone cannot block its pickup pad.
        task_id = engine.add_order(
            SECOND_START, (4.37, 2.41, 1.13), priority=5, weight_kg=3.0)
        for _ in range(12):
            engine.step(return_snapshot=False)
            if engine._tasks[task_id].status == "completed":
                break
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "completed")
        self.assertEqual(task.drone_id, 1)
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)

        only_light = self.engine(
            resource_model="basic", resource_battery_capacity_wh=1000.0,
            resource_battery_reserve_fraction=0.0,
            drone_profiles=[{"payload_capacity_kg": 2.0}])
        refused = only_light.add_order(
            START, DESTINATION, priority=5, weight_kg=3.0)
        for _ in range(8):
            only_light.step(return_snapshot=False)
        self.assertEqual(only_light._tasks[refused].status, "waiting")
        self.assertIsNone(only_light._tasks[refused].drone_id)
        self.assertGreater(
            only_light.result()["resource_infeasible_pairs"], 0)

    def test_battery_profile_changes_dispatch_feasibility(self):
        engine = self.engine(
            starts=[START, SECOND_START], resource_model="basic",
            resource_energy_per_meter_wh=1.0,
            resource_payload_energy_factor=0.0,
            resource_battery_reserve_fraction=0.0,
            resource_idle_recharge_wh_per_tick=0.0,
            drone_profiles=[
                {"battery_capacity_wh": 3.0, "label": "short-range"},
                {"battery_capacity_wh": 100.0, "label": "long-range"}])
        # The short-range drone cannot cover the pickup plus ~4 m delivery
        # leg (3 Wh capacity) while the long-range drone at the order origin
        # can deliver it.
        task_id = engine.add_order(
            SECOND_START, (4.37, 2.41, 1.13), priority=5)
        for _ in range(12):
            engine.step(return_snapshot=False)
            if engine._tasks[task_id].status == "completed":
                break
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "completed")
        self.assertEqual(task.drone_id, 1)
        self.assertGreater(engine.result()["resource_infeasible_pairs"], 0)
        self.assertEqual(engine._battery_wh[0], 3.0)

    def test_profile_energy_consumption_and_recharge_are_per_drone(self):
        engine = self.engine(
            resource_model="basic",
            resource_payload_capacity_kg=5.0,
            resource_battery_capacity_wh=500.0,
            resource_energy_per_meter_wh=1.0,
            resource_payload_energy_factor=0.1,
            resource_battery_reserve_fraction=0.1,
            resource_idle_recharge_wh_per_tick=2.0,
            drone_profiles=[{
                "battery_capacity_wh": 50.0,
                "energy_per_meter_wh": 2.0,
                "payload_energy_factor": 0.5,
                "battery_reserve_fraction": 0.0,
                "idle_recharge_wh_per_tick": 3.0,
                "payload_capacity_kg": 5.0}])
        engine.add_order(START, DESTINATION, weight_kg=2.0)
        engine.step(return_snapshot=False)
        # First step: 2 m loaded at factor 1 + 0.5 * 2 = 2, 2 Wh/m.
        self.assertAlmostEqual(engine._battery_wh[0],
                               50.0 - 2.0 * 2.0 * 2.0, places=9)
        engine.step(return_snapshot=False)
        self.assertEqual(engine.result()["completed_tasks"], 1)
        self.assertAlmostEqual(engine._battery_wh[0], 34.0, places=9)
        engine.step(return_snapshot=False)
        # Idle recharge uses the profile rate (3 Wh/tick), not the global 2.
        self.assertAlmostEqual(engine._battery_wh[0], 37.0, places=9)
        for _ in range(100):
            engine.step(return_snapshot=False)
        # Recharge is capped by the profile capacity (50), not the global 500.
        self.assertEqual(engine._battery_wh[0], 50.0)
        drone = engine.snapshot()["drones"][0]
        self.assertEqual(drone["battery_capacity_wh"], 50.0)

    def test_snapshot_log_replay_and_fingerprint_include_profiles(self):
        profiles = [
            {"payload_capacity_kg": 2.0, "battery_capacity_wh": 200.0,
             "energy_per_meter_wh": 1.5, "label": "light"},
            {"payload_capacity_kg": 4.0, "battery_capacity_wh": 400.0,
             "energy_per_meter_wh": 1.0, "payload_energy_factor": 0.2,
             "label": "heavy"}]
        engine = self.engine(
            starts=[START, SECOND_START], resource_model="basic",
            drone_profiles=profiles)
        engine.add_order(START, DESTINATION, weight_kg=2.0)
        for _ in range(5):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["drone_profiles"],
                         engine.drone_profiles)
        clone = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.drone_profiles, engine.drone_profiles)
        self.assertEqual(clone._battery_wh, engine._battery_wh)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.result(), engine.result())
        self.assertEqual(clone.config_fingerprint, engine.config_fingerprint)

        base = self.engine(starts=[START, SECOND_START],
                           resource_model="basic")
        same = self.engine(starts=[START, SECOND_START],
                           resource_model="basic", drone_profiles=profiles)
        self.assertEqual(engine.config_fingerprint, same.config_fingerprint)
        self.assertNotEqual(engine.config_fingerprint,
                            base.config_fingerprint)
        changed = [dict(profiles[0], label="renamed"), profiles[1]]
        renamed = self.engine(starts=[START, SECOND_START],
                              resource_model="basic",
                              drone_profiles=changed)
        self.assertNotEqual(engine.config_fingerprint,
                            renamed.config_fingerprint)

    def test_old_logs_without_profiles_replay(self):
        unprofiled = self.engine(resource_model="basic")
        unprofiled.add_order(START, DESTINATION, weight_kg=2.0)
        unprofiled.step(return_snapshot=False)
        old = json.loads(json.dumps(unprofiled.session_log))
        self.assertNotIn("drone_profiles", old["options"])
        clone = ContinuousUrbanSimulationEngine.from_session_log(old)
        self.assertIsNone(clone.drone_profiles)
        self.assertEqual(clone.snapshot(), unprofiled.snapshot())
        self.assertEqual(clone.event_log, unprofiled.event_log)

        profiled = self.engine(
            starts=[START, SECOND_START], resource_model="basic",
            drone_profiles=[{"payload_capacity_kg": 1.0},
                            {"payload_capacity_kg": 8.0}])
        profiled.add_order(START, DESTINATION, weight_kg=2.0)
        profiled.step(return_snapshot=False)
        old_profiled = json.loads(json.dumps(profiled.session_log))
        del old_profiled["options"]["drone_profiles"]
        replay = ContinuousUrbanSimulationEngine.from_session_log(old_profiled)
        self.assertIsNone(replay.drone_profiles)
        self.assertEqual(
            [drone["battery_capacity_wh"] for drone in replay.snapshot()["drones"]],
            [500.0, 500.0])
        self.assertNotIn("profile_label", replay.snapshot()["drones"][0])

    def test_no_profiles_is_previous_behavior(self):
        plain = self.engine(starts=[START, SECOND_START],
                            resource_model="basic")
        explicit_none = self.engine(starts=[START, SECOND_START],
                                    resource_model="basic",
                                    drone_profiles=None)
        self.assertIsNone(plain.drone_profiles)
        self.assertIsNone(explicit_none.drone_profiles)
        self.assertEqual(plain.snapshot(), explicit_none.snapshot())
        self.assertEqual(plain.config_fingerprint,
                         explicit_none.config_fingerprint)
        options = plain.session_log["options"]
        self.assertNotIn("drone_profiles", options)
        snapshot = plain.snapshot()
        self.assertNotIn("drone_profiles", snapshot)
        self.assertNotIn("drone_profiles", snapshot["planner"])
        for drone in snapshot["drones"]:
            self.assertNotIn("profile_label", drone)
            self.assertEqual(drone["battery_capacity_wh"], 500.0)
            self.assertEqual(drone["payload_capacity_kg"], 5.0)
        self.assertEqual(plain._battery_wh, {0: 500.0, 1: 500.0})

    def test_invalid_profiles_are_rejected(self):
        cases = (
            [{"payload_capacity_kg": 2.0}],
            [{}, {}, {}],
            [],
            {"0": {"payload_capacity_kg": 2.0}},
            "profiles",
            [None],
            [{"payload_capacity_kg": 2.0, "colour": "red"}],
            [{"label": 7}],
        )
        for profiles in cases:
            with self.subTest(profiles=profiles):
                with self.assertRaises(ValueError):
                    self.engine(count=2, resource_model="basic",
                                drone_profiles=profiles)
        invalid_values = (
            {"payload_capacity_kg": -1.0},
            {"payload_capacity_kg": float("nan")},
            {"payload_capacity_kg": True},
            {"battery_capacity_wh": -1.0},
            {"battery_capacity_wh": float("inf")},
            {"energy_per_meter_wh": -0.1},
            {"energy_per_meter_wh": False},
            {"payload_energy_factor": -0.1},
            {"payload_energy_factor": float("nan")},
            {"battery_reserve_fraction": -0.1},
            {"battery_reserve_fraction": 1.1},
            {"battery_reserve_fraction": True},
            {"idle_recharge_wh_per_tick": -1.0},
            {"idle_recharge_wh_per_tick": float("inf")},
        )
        for fields in invalid_values:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    self.engine(resource_model="basic",
                                drone_profiles=[fields])
        with self.assertRaises(ValueError) as error:
            self.engine(resource_model="none",
                        drone_profiles=[{"payload_capacity_kg": 1.0}])
        self.assertIn("drone_profiles", str(error.exception))


class HeterogeneousServiceTests(HeterogeneousFleetHelper):
    def make_server(self, **options):
        defaults = dict(
            mode="3d", map_mode="continuous",
            urban_scene=UrbanScene(12, 8),
            starts=[START, SECOND_START], max_altitude_m=4,
            planner_sample_count=8, resource_model="basic")
        defaults.update(options)
        return create_server(
            SimulationConfig(drone_count=2, queue_limit=8), **defaults)

    def test_create_server_accepts_and_exposes_profiles(self):
        profiles = [{"payload_capacity_kg": 2.0, "label": "light"},
                    {"battery_capacity_wh": 150.0, "label": "heavy"}]
        server = self.make_server(drone_profiles=profiles)
        try:
            state = server.engine.snapshot()
            self.assertEqual(state["drone_profiles"],
                             server.engine.drone_profiles)
            self.assertEqual(
                [drone["payload_capacity_kg"] for drone in state["drones"]],
                [2.0, 5.0])
            self.assertEqual(
                [drone["battery_capacity_wh"] for drone in state["drones"]],
                [500.0, 150.0])
            self.assertEqual(
                [drone["profile_label"] for drone in state["drones"]],
                ["light", "heavy"])
        finally:
            server.server_close()

    def test_create_server_rejects_profiles_in_legacy_modes(self):
        for mode, map_mode in (("3d", "voxel"), ("2d", "voxel")):
            with self.subTest(mode=mode, map_mode=map_mode):
                with self.assertRaises(ValueError) as error:
                    create_server(
                        SimulationConfig(drone_count=1),
                        grid=Grid(5, 5), mode=mode, map_mode=map_mode,
                        drone_profiles=[{"payload_capacity_kg": 2.0}])
                self.assertIn("drone_profiles", str(error.exception))
        # 2D continuous is already rejected as an unsupported mode combination.
        with self.assertRaises(ValueError):
            create_server(
                SimulationConfig(drone_count=1), grid=Grid(5, 5),
                mode="2d", map_mode="continuous",
                drone_profiles=[{"payload_capacity_kg": 2.0}])

    def test_create_server_rejects_profiles_without_enabled_model(self):
        with self.assertRaises(ValueError) as error:
            self.make_server(resource_model="none",
                             drone_profiles=[{}, {}])
        self.assertIn("drone_profiles", str(error.exception))


class HeterogeneousCliTests(unittest.TestCase):
    def write(self, directory, name, text):
        path = Path(directory) / name
        path.write_text(text, encoding="utf-8")
        return str(path)

    def run_main(self, argv):
        stderr = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", *argv]):
            with contextlib.redirect_stderr(stderr):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        return error.exception.code, stderr.getvalue()

    def test_load_drone_profiles_and_invalid_file_errors(self):
        with tempfile.TemporaryDirectory() as directory:
            valid = self.write(directory, "profiles.json",
                               json.dumps([{"payload_capacity_kg": 2.0},
                                           {"battery_capacity_wh": 100.0}]))
            self.assertEqual(load_drone_profiles(valid),
                             [{"payload_capacity_kg": 2.0},
                              {"battery_capacity_wh": 100.0}])
            not_list = self.write(directory, "not_list.json", '{"a": 1}')
            with self.assertRaises(ValueError) as error:
                load_drone_profiles(not_list)
            self.assertIn("JSON list", str(error.exception))
            bad_json = self.write(directory, "bad.json", "[not json")
            with self.assertRaises(ValueError) as error:
                load_drone_profiles(bad_json)
            self.assertIn("not valid JSON", str(error.exception))
            not_object = self.write(directory, "not_object.json",
                                    '[{"payload_capacity_kg": 2.0}, 3]')
            with self.assertRaises(ValueError) as error:
                load_drone_profiles(not_object)
            self.assertIn("entry 1", str(error.exception))
            with self.assertRaises(ValueError) as error:
                load_drone_profiles(Path(directory) / "missing.json")
            self.assertIn("could not read", str(error.exception))

    def test_cli_passes_loaded_profiles_to_create_server(self):
        captured = {}

        class FakeServer:
            server_port = 1

            def serve_forever(self):
                raise KeyboardInterrupt

            def server_close(self):
                pass

        def fake_create(config, **options):
            captured.update(options)
            return FakeServer()

        with tempfile.TemporaryDirectory() as directory:
            path = self.write(
                directory, "profiles.json",
                json.dumps([{"payload_capacity_kg": 2.0, "label": "light"},
                            {"battery_capacity_wh": 100.0}]))
            stdout = io.StringIO()
            with patch.object(run_session_server, "create_server",
                              fake_create):
                with patch.object(sys, "argv", [
                        "run_session_server.py", "--scene", "",
                        "--drone-profiles-file", path,
                        "--resource-model", "basic"]):
                    with contextlib.redirect_stdout(stdout):
                        run_session_server.main()
        self.assertEqual(captured["drone_profiles"],
                         [{"payload_capacity_kg": 2.0, "label": "light"},
                          {"battery_capacity_wh": 100.0}])
        self.assertEqual(captured["map_mode"], "continuous")
        self.assertEqual(captured["resource_model"], "basic")

    def test_cli_rejects_profiles_with_legacy_mode_or_disabled_resources(self):
        with tempfile.TemporaryDirectory() as directory:
            path = self.write(directory, "profiles.json", "[{}]")
            code, stderr = self.run_main(
                ["--drone-profiles-file", path, "--map-mode", "voxel"])
            self.assertEqual(code, 2)
            self.assertIn("--map-mode continuous", stderr)
            code, stderr = self.run_main(
                ["--drone-profiles-file", path, "--map-mode", "continuous",
                 "--resource-model", "none"])
            self.assertEqual(code, 2)
            self.assertIn("resource-model", stderr)
            bad = self.write(directory, "bad.json", "[not json")
            code, stderr = self.run_main(
                ["--drone-profiles-file", bad, "--map-mode", "continuous",
                 "--resource-model", "basic"])
            self.assertEqual(code, 2)
            self.assertIn("not valid JSON", stderr)

    def test_cli_help_lists_drone_profiles_option(self):
        stdout = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", "--help"]):
            with contextlib.redirect_stdout(stdout):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        self.assertEqual(error.exception.code, 0)
        self.assertIn("--drone-profiles-file", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()
