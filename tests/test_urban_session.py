import json
import unittest
from unittest.mock import patch

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine, segment_separation


class UrbanSessionTests(unittest.TestCase):
    def engine(self, count=2, **options):
        config = SimulationConfig(drone_count=count, arrival_rate=0, planning_horizon=24,
                                  queue_limit=options.pop('queue_limit', 4), max_wait=options.pop('max_wait', 40))
        return UrbanSimulationEngine(UrbanScene(8,6),config,starts=[(0,i*2,0) for i in range(count)],max_altitude_m=3,**options)

    def test_burst_during_service_and_replay(self):
        e = self.engine()
        e.add_order((0,0,0),(7,0,0))
        e.step()
        self.assertEqual(e.snapshot()['orders'][0]['status'],'delivering')
        for i in range(4):
            e.add_order((1,i,0),(6,i,0))
        for _ in range(30):
            e.step()
        self.assertGreaterEqual(e.result()['completed_tasks'],4)
        clone = UrbanSimulationEngine.from_session_log(json.loads(json.dumps(e.session_log)))
        self.assertEqual(e.snapshot(),clone.snapshot())
        self.assertEqual(e.event_log,clone.event_log)
        for tick in range(len(e.drones[0].trail)-1):
            a,b=e.drones
            self.assertGreaterEqual(segment_separation(a.trail[tick],a.trail[tick+1],b.trail[tick],b.trail[tick+1]),.3-1e-9)

    def test_obstacle_removal_delivery_resume(self):
        e = self.engine(1)
        e.add_order((0,0,0),(5,0,0))
        e.update_obstacles(add=[(5,0,0)])
        e.step()
        self.assertEqual(e.drones[0].position,(0,0,0))
        self.assertEqual(e.snapshot()['orders'][0]['status'],'delivering')
        e.update_obstacles(remove=[(5,0,0)])
        for _ in range(8):
            e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertEqual(e.snapshot(),UrbanSimulationEngine.from_session_log(e.session_log).snapshot())
        with self.assertRaises(ValueError):
            e.update_obstacles(add=[e.drones[0].position])

    def test_cancel_races_and_terminal_immutability(self):
        e = self.engine(1)
        tid=e.add_order((0,0,0),(0,0,0))
        e.cancel_order(tid)
        e.step()
        self.assertEqual(e.result()['cancelled_tasks'],1)
        tid=e.add_order((0,0,0),(1,0,0))
        e.step()
        with self.assertRaises(ValueError):
            e.cancel_order(tid)
        e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertEqual(e.result()['cancelled_tasks'],1)
        self.assertNotIn('cancel_ignored',[row['type'] for row in e.event_log])

    def test_pending_capacity_and_endpoint_validation(self):
        e=self.engine(1,pending_limit=1)
        e.add_order((0,0,0),(2,0,0))
        with self.assertRaises(OverflowError):
            e.add_order((0,0,0),(3,0,0))
        with self.assertRaises(ValueError):
            e.add_order((-1,0,0),(3,0,0))
        self.assertEqual(len(e.session_log['inputs']),1)

    def test_admission_hysteresis(self):
        e=self.engine(1,queue_limit=2)
        for i in range(4):
            e.add_order((1,i,0),(7,i,0))
        e.step()
        self.assertEqual(e.result()['rejected_tasks'],2)
        self.assertLessEqual(e.result()['waiting_tasks'],2)

    def test_stalled_pickup_expires(self):
        e=self.engine(1,max_wait=6,commitment_ticks=2,cooldown_ticks=1)
        e.add_order((3,0,0),(6,0,0))
        e.step()
        e.update_obstacles(add=[(3,0,0)])
        for _ in range(10):
            e.step()
        self.assertEqual(e.result()['expired_tasks'],1)
        self.assertGreater(e.result()['reassigned_tasks'],0)

    def test_idle_goal_yield(self):
        e=self.engine()
        e.add_order((0,0,0),(0,2,0))
        for _ in range(6):
            e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertGreater(e.result()['idle_yield_moves'],0)

    def test_whole_fleet_guard(self):
        e=self.engine()
        unsafe=[[(0,0,0),(0,1,0)],[(0,2,0),(0,1,0)]]
        with patch('drone_swarm_sim.urban_session.plan_fleet_3d',return_value=unsafe):
            e.step()
        self.assertEqual([d.position for d in e.drones],[(0,0,0),(0,2,0)])
        self.assertEqual(e.result()['safety_holds'],1)
        self.assertEqual(e.result()['collisions'],0)

    def test_delivery_cancellation_and_unknown_rejected(self):
        e = self.engine(1)
        tid = e.add_order((0,0,0),(7,0,0))
        e.step()
        for unknown in (tid,999):
            with self.assertRaises(ValueError):
                e.cancel_order(unknown)
        self.assertEqual(len(e.session_log['inputs']),1)
        self.assertEqual(e.snapshot()['orders'][0]['status'],'delivering')

    def test_metrics_and_reuse(self):
        e = self.engine(1)
        e.add_order((0,0,0),(7,0,0))
        for _ in range(8):
            e.step()
        metrics=e.result()
        self.assertEqual(metrics['admissions'],1)
        self.assertEqual(metrics['completion_rate'],1)
        self.assertEqual(metrics['admission_rate'],1)
        self.assertEqual(metrics['response_time_avg'],0)
        self.assertEqual(metrics['response_time_p95'],0)
        self.assertEqual(metrics['path_efficiency'],1)
        self.assertEqual(metrics['loaded_distance_m'],7)
        self.assertGreater(metrics['route_reuses'],0)
        self.assertGreater(metrics['astar_searches'],0)
        self.assertLess(metrics['planning_calls'],e.tick)
        self.assertNotIn('trail',e.snapshot()['drones'][0])
        self.assertIn('trail',e.snapshot(include_trails=True)['drones'][0])
        self.assertIn('previous_world_position',e.snapshot()['drones'][0])
        self.assertGreaterEqual(e.snapshot()['planner']['duration_seconds'],1)
        clone=UrbanSimulationEngine.from_session_log(json.loads(json.dumps(e.session_log)))
        self.assertEqual(e.snapshot(include_trails=True),clone.snapshot(include_trails=True))
        self.assertEqual(e.event_log,clone.event_log)

    def test_path_efficiency_after_handover_and_replay(self):
        config = SimulationConfig(drone_count=2, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=40)
        e = UrbanSimulationEngine(UrbanScene(12,3), config,
                                  starts=[(0,0,0),(10,0,0)], max_altitude_m=1,
                                  commitment_ticks=2)
        e.add_order((10,0,0),(9,0,0),priority=1)
        ordinary = e.add_order((8,0,0),(7,0,0))
        for _ in range(12):
            e.step()
        self.assertEqual(e.result()['completed_tasks'],2)
        self.assertEqual(e.result()['reassigned_tasks'],1)
        self.assertGreaterEqual(e.result()['path_efficiency'],0)
        self.assertLessEqual(e.result()['path_efficiency'],1)
        task = e._tasks[ordinary]
        self.assertLessEqual(task.pickup_shortest_length,task.pickup_path_length)
        clone = UrbanSimulationEngine.from_session_log(json.loads(json.dumps(e.session_log)))
        self.assertEqual(e.snapshot(include_trails=True),clone.snapshot(include_trails=True))
        self.assertEqual(e.event_log,clone.event_log)

    def test_path_efficiency_dynamic_detour(self):
        e = self.engine(1)
        tid = e.add_order((2,0,0),(4,0,0))
        e.update_obstacles(add=[(1,0,0)])
        for _ in range(12):
            e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertEqual(e._tasks[tid].pickup_shortest_length,2)
        self.assertGreater(e._tasks[tid].pickup_path_length,2)
        self.assertGreater(e.result()['path_efficiency'],0)
        self.assertLess(e.result()['path_efficiency'],1)

    def test_path_efficiency_zero_distance(self):
        e = self.engine(1)
        self.assertIsNone(e.result()['path_efficiency'])
        tid = e.add_order((0,0,0),(0,0,0))
        e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertEqual(e.result()['path_efficiency'],1)
        self.assertEqual(e._tasks[tid].pickup_shortest_length,0)
        self.assertEqual(e._tasks[tid].pickup_path_length,0)

    def test_beneficial_handover_after_commitment(self):
        e=self.engine(2,commitment_ticks=2,cooldown_ticks=1)
        first=e.add_order((0,0,0),(0,1,0),priority=1)
        second=e.add_order((1,0,0),(7,0,0))
        # Keep the second owner stationary until a closer drone becomes idle.
        holds=[[(0,0,0),(0,0,0)],[(0,2,0),(0,2,0)]]
        with patch('drone_swarm_sim.urban_session.plan_fleet_3d',return_value=holds):
            e.step()
        owner=e._tasks[second].drone_id
        e._tasks[first].completion_time=e.tick
        d=e.drones[e._tasks[first].drone_id]
        d.task_id,d.picked_up,d.path=None,False,[]
        # Original owner is farther from pickup than the available alternative.
        e.drones[owner].position=(7,5,0)
        e.drones[owner].trail[-1]=(7,5,0)
        e.tick=2
        e._dispatch()
        self.assertNotEqual(e._tasks[second].drone_id,owner)
        events=[r for r in e.event_log if r['type']=='order_reassigned']
        self.assertEqual(events[-1]['old_drone_id'],owner)
        self.assertEqual(events[-1]['new_drone_id'],d.drone_id)

    def test_obstacle_invalidates_route_and_preserves_delivery(self):
        e=self.engine(1)
        tid=e.add_order((0,0,0),(7,0,0))
        e.step()
        owner=e._tasks[tid].drone_id
        e.update_obstacles(add=[(3,0,0)])
        e.step()
        self.assertEqual(e._tasks[tid].drone_id,owner)
        self.assertTrue(any(r['type']=='route_invalidated' for r in e.event_log))
        clone=UrbanSimulationEngine.from_session_log(e.session_log)
        self.assertEqual(e.snapshot(),clone.snapshot())


if __name__ == '__main__':
    unittest.main()


class UrbanCorrectnessRegressionTests(unittest.TestCase):
    def engine(self, width, height, starts, **options):
        return UrbanSimulationEngine(UrbanScene(width,height),SimulationConfig(
            drone_count=len(starts),arrival_rate=0,planning_horizon=options.pop('horizon',2),
            queue_limit=8,max_wait=None),starts=starts,max_altitude_m=1,**options)

    def test_large_radius_routes_complete_without_guard_holds(self):
        e=self.engine(3,3,[(0,0,0),(1,0,0)],radius_m=.4)
        e.add_order((0,0,0),(1,0,0))
        e.add_order((1,0,0),(1,1,0))
        for _ in range(20): e.step()
        self.assertEqual(e.result()['completed_tasks'],2)
        self.assertEqual(e.result()['safety_holds'],0)
        self.assertGreaterEqual(e.result()['minimum_separation_m'],.8-1e-10)

    def test_short_configured_horizon_adapts(self):
        e=self.engine(6,1,[(0,0,0)])
        e.add_order((0,0,0),(5,0,0))
        for _ in range(8): e.step()
        self.assertEqual(e.result()['completed_tasks'],1)

    def test_unreachable_first_waiting_order_does_not_block_later(self):
        e=self.engine(4,2,[(0,0,0)])
        e.update_obstacles(add=[(1,0,0),(1,1,0)])
        first=e.add_order((3,0,0),(3,1,0))
        second=e.add_order((0,0,0),(0,1,0))
        for _ in range(5): e.step()
        orders={t['task_id']:t for t in e.snapshot()['orders']}
        self.assertEqual(orders[first]['status'],'waiting')
        self.assertEqual(orders[second]['status'],'completed')

    def test_failed_commands_leave_replay_stats_unchanged(self):
        e=self.engine(5,2,[(0,0,0)],pending_limit=1)
        e.add_order((0,0,0),(4,0,0))
        before=e.result()
        with self.assertRaises(OverflowError): e.add_order((0,0,0),(3,0,0))
        with self.assertRaises(ValueError): e.add_order((0,0,0),(4,0,0),task_id=0)
        with self.assertRaises(ValueError): e.add_order((-1,0,0),(4,0,0))
        self.assertEqual(before,e.result())
        e.step()
        self.assertEqual(e.snapshot(),UrbanSimulationEngine.from_session_log(e.session_log).snapshot())
        self.assertEqual(e.events_since(0,2),e.event_log[:2])

    def test_blocked_delivery_status_recovers(self):
        e=self.engine(5,1,[(0,0,0)])
        e.add_order((0,0,0),(4,0,0))
        e.update_obstacles(add=[(4,0,0)])
        e.step(); e.step()
        self.assertEqual(e.snapshot()['drones'][0]['blocked_reason'],'goal_occupied')
        self.assertEqual(e.snapshot()['drones'][0]['blocked_ticks'],2)
        e.update_obstacles(remove=[(4,0,0)])
        for _ in range(6): e.step()
        self.assertEqual(e.result()['completed_tasks'],1)
        self.assertIsNone(e.snapshot()['drones'][0]['blocked_reason'])


class UrbanDispatchScalingTests(unittest.TestCase):
    def test_priority_outweighs_distance_and_age_eventually_wins(self):
        e=UrbanSimulationEngine(UrbanScene(10,3),SimulationConfig(drone_count=1,
            arrival_rate=0,queue_limit=8,max_wait=None),starts=[(0,0,0)],max_altitude_m=1)
        low=e.add_order((1,0,0),(1,1,0),priority=0)
        high=e.add_order((9,0,0),(9,1,0),priority=1)
        e._apply(); e._dispatch()
        self.assertEqual(e.drones[0].task_id,high)
        e.drones[0].task_id=None
        e._tasks[high].completion_time=0
        e.tick=2*e.commitment_ticks
        fresh=e.add_order((0,0,0),(0,1,0),priority=1)
        e._apply(); e._dispatch()
        self.assertEqual(e.drones[0].task_id,low)
        self.assertEqual(e._tasks[fresh].status,'waiting')

    def test_dispatch_builds_goal_columns_once_beyond_cache_capacity(self):
        e=UrbanSimulationEngine(UrbanScene(12,4),SimulationConfig(drone_count=4,
            arrival_rate=0,queue_limit=20,max_wait=None),
            starts=[(0,i,0) for i in range(4)],max_altitude_m=1)
        e._distance_cache_limit=2
        for i in range(10): e.add_order((i+1,0,0),(i+1,1,0))
        e._apply()
        with patch.object(e,'_assign'):
            e._dispatch()
        self.assertEqual(e.result()['distance_maps_built'],10)
        self.assertLessEqual(len(e._distance_cache),2)

    def test_shared_hubs_finite_burst_recovers(self):
        e=UrbanSimulationEngine(UrbanScene(9,7),SimulationConfig(drone_count=5,
            arrival_rate=0,queue_limit=12,max_wait=None),
            starts=[(0,i,0) for i in range(5)],max_altitude_m=2)
        for i in range(8): e.add_order((3,3,0),(7,3,0))
        for _ in range(200):
            e.step()
            if e.result()['completed_tasks']==8: break
        self.assertEqual(e.result()['completed_tasks'],8)
        self.assertEqual(e.result()['safety_holds'],0)
        self.assertEqual(e.snapshot(),UrbanSimulationEngine.from_session_log(e.session_log).snapshot())
