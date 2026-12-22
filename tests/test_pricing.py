"""Fast checks for the optional modular order pricing layer."""
import json
import threading
import unittest
from contextlib import contextmanager
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim import pricing
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.pricing import (
    ManualPricingModel,
    RideHailingPricingModel,
)
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def make_engine(**options):
    config = SimulationConfig(drone_count=1, arrival_rate=0,
                              planning_horizon=24, queue_limit=4, max_wait=40)
    return UrbanSimulationEngine(UrbanScene(8, 6), config, starts=[(0, 0, 0)],
                                 max_altitude_m=3, **options)


def expected_ride_hailing(distance_m, weight_kg, priority, *,
                          base_fare=5.0, per_meter=0.2,
                          weight_fee_per_kg=2.0, priority_surcharge=0.2):
    return max(0.0, (base_fare + per_meter * distance_m
                     + weight_fee_per_kg * weight_kg)
               * (1.0 + priority_surcharge * priority))


class PricingRegistryTests(unittest.TestCase):
    def test_registry_names_and_unknown_names(self):
        names = pricing.pricing_model_names()
        self.assertIn("manual", names)
        self.assertIn("ride_hailing", names)
        self.assertIsInstance(pricing.get_pricing_model("manual"),
                              ManualPricingModel)
        self.assertIsInstance(pricing.get_pricing_model("ride_hailing"),
                              RideHailingPricingModel)
        with self.assertRaisesRegex(ValueError, "Unknown pricing model"):
            pricing.get_pricing_model("does_not_exist")
        for bad in ("", None, 3):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    pricing.register_pricing_model(bad, object())
        with self.assertRaises(TypeError):
            pricing.register_pricing_model("broken", object())

        class Dummy:
            def quote(self, distance_m, weight_kg, priority,
                      supplied_reward=0.0):
                return 1.25

        keep = Dummy()
        pricing.register_pricing_model("dummy_pricing_test", keep)
        try:
            self.assertIs(pricing.get_pricing_model("dummy_pricing_test"), keep)
            self.assertIn("dummy_pricing_test", pricing.pricing_model_names())
        finally:
            pricing.unregister_pricing_model("dummy_pricing_test")
        self.assertNotIn("dummy_pricing_test", pricing.pricing_model_names())
        with self.assertRaisesRegex(ValueError, "Unknown pricing model"):
            pricing.unregister_pricing_model("dummy_pricing_test")
        with self.assertRaises(ValueError):
            pricing.unregister_pricing_model(None)


class PricingModelTests(unittest.TestCase):
    def test_manual_model_returns_supplied_reward(self):
        model = ManualPricingModel()
        self.assertEqual(model.quote(100.0, 5.0, 3, supplied_reward=7.5), 7.5)
        self.assertEqual(model.quote(100.0, 5.0, 3), 0.0)
        self.assertEqual(model.quote(0.0, 0.0, 0, supplied_reward=0), 0.0)
        for reward in (-1, "high", True, float("nan"), float("inf"), None):
            with self.subTest(reward=reward):
                with self.assertRaises(ValueError):
                    model.quote(0.0, 0.0, 0, supplied_reward=reward)

    def test_ride_hailing_formula_distance_weight_priority(self):
        model = RideHailingPricingModel()
        cases = (
            # distance, weight, priority
            (0.0, 0.0, 0),
            (10.0, 2.0, 3),
            (1.5, 0.3, 1),
            (3.0, 2.0, 1),
            (0.0, 4.0, 2),
            (7.25, 0.0, 0),
        )
        for distance, weight, priority in cases:
            with self.subTest(distance=distance, weight=weight,
                              priority=priority):
                self.assertEqual(
                    model.quote(distance, weight, priority, supplied_reward=999),
                    expected_ride_hailing(distance, weight, priority))
        # The model does not round its quote.
        value = model.quote(1.0 / 3.0, 0.1, 2)
        self.assertEqual(value, expected_ride_hailing(1.0 / 3.0, 0.1, 2))
        self.assertNotEqual(value, round(value, 2))

    def test_ride_hailing_custom_settings_and_zero_settings(self):
        model = RideHailingPricingModel(
            base_fare=2.5, per_meter=0.5, weight_fee_per_kg=1.25,
            priority_surcharge=0.1)
        self.assertEqual(
            model.quote(4.0, 2.0, 5),
            expected_ride_hailing(4.0, 2.0, 5, base_fare=2.5, per_meter=0.5,
                                  weight_fee_per_kg=1.25,
                                  priority_surcharge=0.1))
        zero = RideHailingPricingModel(base_fare=0.0, per_meter=0.0,
                                       weight_fee_per_kg=0.0,
                                       priority_surcharge=0.0)
        self.assertEqual(zero.quote(100.0, 9.0, 4), 0.0)
        replacement = model.configured(base_fare=1.0)
        self.assertEqual(replacement.base_fare, 1.0)
        self.assertEqual(replacement.per_meter, 0.5)

    def test_negative_and_nonfinite_settings_are_rejected(self):
        invalid = (
            {"base_fare": -1.0},
            {"base_fare": float("nan")},
            {"base_fare": True},
            {"per_meter": -0.1},
            {"per_meter": float("inf")},
            {"per_meter": "0.2"},
            {"weight_fee_per_kg": -1.0},
            {"weight_fee_per_kg": False},
            {"weight_fee_per_kg": float("-inf")},
            {"priority_surcharge": -0.1},
            {"priority_surcharge": float("nan")},
            {"priority_surcharge": True},
        )
        for fields in invalid:
            with self.subTest(fields=fields):
                with self.assertRaises(ValueError):
                    RideHailingPricingModel(**fields)
                with self.assertRaises(ValueError):
                    ManualPricingModel(**fields)
                with self.assertRaises(ValueError):
                    make_engine(**{f"pricing_{key}": value
                                   for key, value in fields.items()})

    def test_quote_validates_inputs(self):
        model = RideHailingPricingModel()
        for distance, weight, priority in (
                (-1.0, 0.0, 0), (float("nan"), 0.0, 0),
                (0.0, -1.0, 0), (0.0, float("inf"), 0),
                (0.0, 0.0, -1), (0.0, 0.0, 1.5), (0.0, 0.0, True),
                (True, 0.0, 0), (0.0, True, 0)):
            with self.subTest(distance=distance, weight=weight,
                              priority=priority):
                with self.assertRaises(ValueError):
                    model.quote(distance, weight, priority)


class PricingEngineTests(unittest.TestCase):
    def test_default_manual_behavior_is_unchanged(self):
        engine = make_engine()
        self.assertEqual(engine.pricing_model_name, "manual")
        self.assertEqual(engine.pricing_base_fare, 5.0)
        self.assertEqual(engine.pricing_per_meter, 0.2)
        self.assertEqual(engine.pricing_weight_fee_per_kg, 2.0)
        self.assertEqual(engine.pricing_priority_surcharge, 0.2)
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), reward=3.5,
                                   priority=1, weight_kg=2.0)
        pending = engine.snapshot()["pending_orders"][0]
        self.assertEqual(pending["reward"], 3.5)
        engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[task_id].reward, 3.5)
        self.assertEqual(engine._inputs[0]["reward"], 3.5)
        self.assertEqual(engine.snapshot()["orders"][0]["reward"], 3.5)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["pricing_model"], "manual")
        self.assertEqual(planner["pricing_base_fare"], 5.0)
        self.assertEqual(planner["pricing_per_meter"], 0.2)
        self.assertEqual(planner["pricing_weight_fee_per_kg"], 2.0)
        self.assertEqual(planner["pricing_priority_surcharge"], 0.2)
        options = engine.session_log["options"]
        self.assertEqual(options["pricing_model"], "manual")
        self.assertEqual(options["pricing_base_fare"], 5.0)

    def test_auto_pricing_computes_reward_and_overrides_supplied_reward(self):
        engine = make_engine(pricing_model="ride_hailing")
        distance, weight, priority = 3.0, 2.0, 1
        expected = expected_ride_hailing(distance, weight, priority)
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), reward=999.0,
                                   priority=priority, weight_kg=weight)
        pending = engine.snapshot()["pending_orders"][0]
        self.assertAlmostEqual(pending["reward"], expected, places=9)
        self.assertAlmostEqual(engine._inputs[0]["reward"], expected, places=9)
        engine.step(return_snapshot=False)
        task = engine._tasks[task_id]
        self.assertAlmostEqual(task.reward, expected, places=9)
        self.assertAlmostEqual(engine.snapshot()["orders"][0]["reward"],
                               expected, places=9)
        self.assertAlmostEqual(engine._inputs[0]["reward"], expected, places=9)
        # The caller-supplied reward was overridden, not merely validated.
        self.assertNotEqual(task.reward, 999.0)

    def test_auto_pricing_uses_configured_settings(self):
        engine = make_engine(
            pricing_model="ride_hailing", pricing_base_fare=2.0,
            pricing_per_meter=0.5, pricing_weight_fee_per_kg=1.0,
            pricing_priority_surcharge=0.1)
        expected = expected_ride_hailing(
            4.0, 2.0, 3, base_fare=2.0, per_meter=0.5,
            weight_fee_per_kg=1.0, priority_surcharge=0.1)
        task_id = engine.add_order((0, 0, 0), (4, 0, 0), priority=3,
                                   weight_kg=2.0)
        engine.step(return_snapshot=False)
        self.assertAlmostEqual(engine._tasks[task_id].reward, expected,
                               places=9)
        planner = engine.snapshot()["planner"]
        self.assertEqual(planner["pricing_base_fare"], 2.0)
        self.assertEqual(planner["pricing_per_meter"], 0.5)
        self.assertEqual(planner["pricing_weight_fee_per_kg"], 1.0)
        self.assertEqual(planner["pricing_priority_surcharge"], 0.1)

    def test_auto_pricing_rejects_negative_priority_but_manual_allows_it(self):
        auto = make_engine(pricing_model="ride_hailing")
        with self.assertRaises(ValueError):
            auto.add_order((0, 0, 0), (1, 0, 0), priority=-1)
        self.assertEqual(auto.session_log["inputs"], [])
        manual = make_engine()
        task_id = manual.add_order((0, 0, 0), (1, 0, 0), reward=1.0,
                                   priority=-1)
        manual.step(return_snapshot=False)
        self.assertEqual(manual._tasks[task_id].reward, 1.0)

    def test_invalid_pricing_model_names_raise(self):
        for model in ("does_not_exist", "", None, 3):
            with self.subTest(model=model):
                with self.assertRaises(ValueError):
                    make_engine(pricing_model=model)

    def test_session_log_replay_preserves_pricing_and_reward(self):
        engine = make_engine(
            pricing_model="ride_hailing", pricing_base_fare=4.0,
            pricing_per_meter=0.25, pricing_weight_fee_per_kg=1.5,
            pricing_priority_surcharge=0.3)
        expected = expected_ride_hailing(
            3.0, 2.0, 1, base_fare=4.0, per_meter=0.25,
            weight_fee_per_kg=1.5, priority_surcharge=0.3)
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), priority=1,
                                   weight_kg=2.0)
        for _ in range(6):
            engine.step(return_snapshot=False)
        log = json.loads(json.dumps(engine.session_log))
        self.assertEqual(log["options"]["pricing_model"], "ride_hailing")
        self.assertEqual(log["options"]["pricing_base_fare"], 4.0)
        self.assertEqual(log["options"]["pricing_per_meter"], 0.25)
        self.assertEqual(log["options"]["pricing_weight_fee_per_kg"], 1.5)
        self.assertEqual(log["options"]["pricing_priority_surcharge"], 0.3)
        self.assertAlmostEqual(log["inputs"][0]["reward"], expected, places=9)
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(clone.pricing_model_name, "ride_hailing")
        self.assertEqual(clone.pricing_base_fare, 4.0)
        self.assertEqual(clone.pricing_per_meter, 0.25)
        self.assertEqual(clone.pricing_weight_fee_per_kg, 1.5)
        self.assertEqual(clone.pricing_priority_surcharge, 0.3)
        self.assertAlmostEqual(clone._tasks[task_id].reward, expected,
                               places=9)
        self.assertEqual(engine.snapshot(), clone.snapshot())
        self.assertEqual(engine.event_log, clone.event_log)
        self.assertEqual(engine.result(), clone.result())

    def test_old_logs_default_to_manual(self):
        engine = make_engine()
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), reward=10.0)
        engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        for key in tuple(old["options"]):
            if key.startswith("pricing_"):
                del old["options"][key]
        clone = UrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.pricing_model_name, "manual")
        self.assertEqual(clone.pricing_base_fare, 5.0)
        self.assertEqual(clone._tasks[task_id].reward, 10.0)
        self.assertEqual(clone.snapshot(), engine.snapshot())
        self.assertEqual(clone.event_log, engine.event_log)

    def test_auto_log_without_pricing_options_falls_back_to_manual_reward(self):
        engine = make_engine(pricing_model="ride_hailing")
        expected = expected_ride_hailing(3.0, 2.0, 1)
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), priority=1,
                                   weight_kg=2.0)
        engine.step(return_snapshot=False)
        old = json.loads(json.dumps(engine.session_log))
        for key in tuple(old["options"]):
            if key.startswith("pricing_"):
                del old["options"][key]
        clone = UrbanSimulationEngine.from_session_log(old)
        self.assertEqual(clone.pricing_model_name, "manual")
        # The recorded input reward is the computed one, so replay stays stable.
        self.assertAlmostEqual(clone._inputs[0]["reward"], expected, places=9)
        self.assertAlmostEqual(clone._tasks[task_id].reward, expected, places=9)
        self.assertEqual(clone.result()["revenue"], engine.result()["revenue"])


class PricingServiceTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(
            SimulationConfig(drone_count=1, queue_limit=8), mode="3d",
            urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)], clock_hz=30,
            max_altitude_m=5, pricing_model="ride_hailing",
            pricing_base_fare=5.0, pricing_per_meter=0.2,
            pricing_weight_fee_per_kg=2.0, pricing_priority_surcharge=0.2)
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)

    def request(self, path, body=None):
        request = Request(self.base + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def test_orders_echo_computed_reward_and_plumb_settings(self):
        expected = expected_ride_hailing(3.0, 2.0, 1)
        queued = self.request("/api/orders", {
            "origin": [0, 0, 0], "destination": [3, 0, 0], "reward": 999.0,
            "priority": 1, "weight_kg": 2.0})
        self.assertEqual(queued["status"], "queued")
        self.assertEqual(queued["pricing_model"], "ride_hailing")
        self.assertAlmostEqual(queued["reward"], expected, places=9)
        self.request("/api/control", {"action": "step"})
        state = self.request("/api/state")
        self.assertAlmostEqual(state["orders"][0]["reward"], expected,
                               places=9)
        planner = state["planner"]
        self.assertEqual(planner["pricing_model"], "ride_hailing")
        self.assertEqual(planner["pricing_base_fare"], 5.0)
        self.assertEqual(planner["pricing_per_meter"], 0.2)
        self.assertEqual(planner["pricing_weight_fee_per_kg"], 2.0)
        self.assertEqual(planner["pricing_priority_surcharge"], 0.2)
        session = self.request("/api/session")
        self.assertEqual(session["options"]["pricing_model"], "ride_hailing")
        self.assertAlmostEqual(session["inputs"][0]["reward"], expected,
                               places=9)

    def test_negative_priority_is_rejected_by_auto_pricing_endpoint(self):
        with self.assertRaises(HTTPError) as error:
            self.request("/api/orders", {
                "origin": [0, 0, 0], "destination": [1, 0, 0],
                "priority": -1})
        self.assertEqual(error.exception.code, 400)

    def test_2d_mode_rejects_non_manual_pricing(self):
        with self.assertRaisesRegex(ValueError, "3d"):
            create_server(SimulationConfig(drone_count=1), mode="2d",
                          pricing_model="ride_hailing")
        with self.assertRaisesRegex(ValueError, "3d"):
            create_server(SimulationConfig(drone_count=1), mode="2d",
                          pricing_model="does_not_exist")


class QuoteEngineTests(unittest.TestCase):
    def test_quote_matches_auto_priced_order_reward_without_side_effects(self):
        engine = make_engine(pricing_model="ride_hailing")
        before = engine.snapshot()
        quote = engine.quote_order((0, 0, 0), (3, 0, 0), weight_kg=2.0,
                                   priority=1)
        self.assertEqual(quote, {
            "pricing_model": "ride_hailing",
            "reward": expected_ride_hailing(3.0, 2.0, 1),
            "delivery_distance_m": 3.0,
            "weight_kg": 2.0,
            "priority": 1,
            "manual": False,
        })
        self.assertEqual(engine.snapshot(), before)
        self.assertEqual(engine.session_log["inputs"], [])

        # The eventual order receives exactly the quoted reward.
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), reward=999.0,
                                   priority=1, weight_kg=2.0)
        self.assertAlmostEqual(engine._inputs[0]["reward"], quote["reward"],
                               places=9)
        engine.step(return_snapshot=False)
        self.assertAlmostEqual(engine._tasks[task_id].reward, quote["reward"],
                               places=9)

    def test_quote_uses_configured_settings_and_voxel_size(self):
        engine = make_engine(
            pricing_model="ride_hailing", pricing_base_fare=2.0,
            pricing_per_meter=0.5, pricing_weight_fee_per_kg=1.0,
            pricing_priority_surcharge=0.1, voxel_size_m=0.5)
        quote = engine.quote_order((0, 0, 0), (4, 0, 0), weight_kg=2.0,
                                   priority=3)
        self.assertEqual(quote["delivery_distance_m"], 2.0)
        self.assertAlmostEqual(
            quote["reward"],
            expected_ride_hailing(2.0, 2.0, 3, base_fare=2.0, per_meter=0.5,
                                  weight_fee_per_kg=1.0,
                                  priority_surcharge=0.1),
            places=9)

    def test_quote_validates_like_order_creation(self):
        engine = make_engine(pricing_model="ride_hailing")
        for origin, destination, weight, priority in (
                ((8, 0, 0), (0, 0, 0), 0.0, 0),
                ((0, 0, 0), (-1, 0, 0), 0.0, 0),
                ((0, 0, 0), (1, 0, 0), -1.0, 0),
                ((0, 0, 0), (1, 0, 0), True, 0),
                ((0, 0, 0), (1, 0, 0), float("nan"), 0),
                ((0, 0, 0), (1, 0, 0), float("inf"), 0),
                ((0, 0, 0), (1, 0, 0), 0.0, -1),
                ((0, 0, 0), (1, 0, 0), 0.0, 1.5),
                ((0, 0, 0), (1, 0, 0), 0.0, True),
                ((0, 0, 0), (1, 0, 0), 0.0, "1")):
            with self.subTest(origin=origin, destination=destination,
                              weight=weight, priority=priority):
                with self.assertRaises(ValueError):
                    engine.quote_order(origin, destination, weight_kg=weight,
                                       priority=priority)
        self.assertEqual(engine.session_log["inputs"], [])

    def test_manual_pricing_has_no_automatic_quote_and_keeps_order_behavior(self):
        engine = make_engine()
        quote = engine.quote_order((0, 0, 0), (3, 0, 0), weight_kg=2.0,
                                   priority=1)
        self.assertEqual(quote, {
            "pricing_model": "manual",
            "reward": None,
            "delivery_distance_m": 3.0,
            "weight_kg": 2.0,
            "priority": 1,
            "manual": True,
        })
        self.assertEqual(engine.session_log["inputs"], [])
        task_id = engine.add_order((0, 0, 0), (3, 0, 0), reward=3.5,
                                   priority=1, weight_kg=2.0)
        self.assertEqual(engine._inputs[0]["reward"], 3.5)
        engine.step(return_snapshot=False)
        self.assertEqual(engine._tasks[task_id].reward, 3.5)


@contextmanager
def running_server(**options):
    mode = options.pop("mode", "3d")
    server = create_server(
        SimulationConfig(drone_count=1, queue_limit=8), mode=mode,
        urban_scene=UrbanScene(7, 6) if mode == "3d" else None,
        starts=[(0, 0, 0)] if mode == "3d" else None, clock_hz=30,
        max_altitude_m=5, **options)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        server.server_close()
        thread.join(2)


def post(base, path, body):
    request = Request(base + path, data=json.dumps(body).encode(),
                      headers={"Content-Type": "application/json"})
    try:
        with urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())
    except HTTPError as error:
        return error.code, json.loads(error.read())


class QuoteServiceTests(unittest.TestCase):
    def test_quote_endpoint_matches_order_reward(self):
        with running_server(pricing_model="ride_hailing") as base:
            body = {"origin": [0, 0, 0], "destination": [3, 0, 0],
                    "weight_kg": 2.0, "priority": 1}
            status, quote = post(base, "/api/quote", body)
            self.assertEqual(status, 200)
            expected = expected_ride_hailing(3.0, 2.0, 1)
            self.assertEqual(quote, {
                "pricing_model": "ride_hailing",
                "reward": expected,
                "delivery_distance_m": 3.0,
                "weight_kg": 2.0,
                "priority": 1,
                "manual": False,
            })
            # Quoting must not queue orders or advance the session.
            with urlopen(base + "/api/state", timeout=5) as response:
                state = json.loads(response.read())
            self.assertEqual(state["orders"], [])
            self.assertEqual(state["pending_orders"], [])
            self.assertEqual(state["tick"], 0)
            status, queued = post(base, "/api/orders", {**body, "reward": 999.0})
            self.assertEqual(status, 202)
            self.assertEqual(queued["pricing_model"], "ride_hailing")
            self.assertAlmostEqual(queued["reward"], quote["reward"], places=9)
            status, state = post(base, "/api/control", {"action": "step"})
            self.assertEqual(status, 200)
            self.assertAlmostEqual(state["state"]["orders"][0]["reward"],
                                   quote["reward"], places=9)

    def test_quote_endpoint_reports_manual_pricing(self):
        with running_server() as base:
            body = {"origin": [0, 0, 0], "destination": [3, 0, 0],
                    "weight_kg": 2.0, "priority": 1}
            status, value = post(base, "/api/quote", body)
            self.assertEqual(status, 409)
            self.assertEqual(value["code"], "pricing_manual")
            self.assertEqual(value["pricing_model"], "manual")
            self.assertTrue(value["manual"])
            self.assertIsNone(value["reward"])
            self.assertEqual(value["delivery_distance_m"], 3.0)
            self.assertIn("手动定价", value["error"])
            with urlopen(base + "/api/state", timeout=5) as response:
                state = json.loads(response.read())
            self.assertEqual(state["orders"], [])
            # Manual order submission is unchanged and still accepts a reward.
            status, queued = post(base, "/api/orders", {**body, "reward": 4.25})
            self.assertEqual(status, 202)
            self.assertEqual(queued["status"], "queued")
            self.assertNotIn("pricing_model", queued)

    def test_quote_endpoint_validation_errors(self):
        with running_server(pricing_model="ride_hailing") as base:
            for body in (
                    {"origin": [8, 0, 0], "destination": [0, 0, 0]},
                    {"origin": [0, 0, 0], "destination": [1, 0, 0],
                     "weight_kg": -1},
                    {"origin": [0, 0, 0], "destination": [1, 0, 0],
                     "weight_kg": True},
                    {"origin": [0, 0, 0], "destination": [1, 0, 0],
                     "priority": -1},
                    {"origin": [0, 0, 0], "destination": [1, 0, 0],
                     "priority": 1.5},
                    {"origin": [0, 0, 0], "destination": [1, 0, 0],
                     "priority": "1"},
                    {"origin": [0, 0], "destination": [1, 0, 0]},
                    {"destination": [1, 0, 0]}):
                with self.subTest(body=body):
                    status, value = post(base, "/api/quote", body)
                    self.assertEqual(status, 400)
                    self.assertIn("error", value)
                    self.assertEqual(value["code"], "invalid_input")

    def test_quote_endpoint_rejects_2d_mode(self):
        with running_server(mode="2d") as base:
            status, value = post(base, "/api/quote", {
                "origin": [0, 0, 0], "destination": [1, 0, 0]})
            self.assertEqual(status, 400)
            self.assertIn("3d", value["error"])
            self.assertEqual(value["code"], "invalid_input")


class PricingCliTests(unittest.TestCase):
    def run_main(self, argv):
        import sys
        from unittest.mock import patch
        import run_session_server

        captured = {}

        class FakeServer:
            server_port = 12345

            def serve_forever(self):
                pass

            def server_close(self):
                pass

        def fake_create_server(config, **kwargs):
            captured.update(kwargs)
            return FakeServer()

        with patch.object(run_session_server, "create_server",
                          side_effect=fake_create_server), \
                patch.object(sys, "argv", argv):
            run_session_server.main()
        return captured

    def test_cli_passes_pricing_flags_to_create_server(self):
        captured = self.run_main([
            "run_session_server.py", "--scene", "",
            "--pricing-model", "ride_hailing",
            "--pricing-base-fare", "3",
            "--pricing-per-meter", "0.5",
            "--pricing-weight-fee-per-kg", "1.5",
            "--pricing-priority-surcharge", "0.4",
        ])
        self.assertEqual(captured["pricing_model"], "ride_hailing")
        self.assertEqual(captured["pricing_base_fare"], 3.0)
        self.assertEqual(captured["pricing_per_meter"], 0.5)
        self.assertEqual(captured["pricing_weight_fee_per_kg"], 1.5)
        self.assertEqual(captured["pricing_priority_surcharge"], 0.4)

    def test_cli_3d_defaults_to_continuous_map_mode(self):
        captured = self.run_main(["run_session_server.py", "--scene", ""])
        self.assertEqual(captured["mode"], "3d")
        self.assertEqual(captured["map_mode"], "continuous")
        # Voxel-only defaults are omitted so the continuous service accepts them.
        self.assertNotIn("voxel_size_m", captured)

        captured = self.run_main([
            "run_session_server.py", "--scene", "",
            "--map-mode", "continuous", "--voxel-size", "5",
        ])
        self.assertEqual(captured["map_mode"], "continuous")
        self.assertNotIn("voxel_size_m", captured)

    def test_cli_explicit_voxel_map_mode_keeps_legacy_2d_default(self):
        captured = self.run_main([
            "run_session_server.py", "--scene", "",
            "--map-mode", "voxel", "--voxel-size", "5",
        ])
        self.assertEqual(captured["map_mode"], "voxel")
        self.assertEqual(captured["voxel_size_m"], 5.0)

        captured = self.run_main([
            "run_session_server.py", "--scene", "", "--mode", "2d",
        ])
        self.assertEqual(captured["mode"], "2d")
        self.assertEqual(captured["map_mode"], "voxel")

    def test_cli_2d_rejects_explicit_continuous_map_mode(self):
        import io
        from contextlib import redirect_stderr

        with redirect_stderr(io.StringIO()) as stderr:
            with self.assertRaises(SystemExit) as error:
                self.run_main([
                    "run_session_server.py", "--scene", "", "--mode", "2d",
                    "--map-mode", "continuous",
                ])
        self.assertEqual(error.exception.code, 2)
        self.assertIn("--map-mode continuous requires --mode 3d",
                      stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
