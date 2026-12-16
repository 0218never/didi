"""HTTP integration checks for the authoritative 3D session."""
import concurrent.futures
import json
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.urban import UrbanScene


class Service3DTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(SimulationConfig(drone_count=1, queue_limit=4),
            mode='3d', urban_scene=UrbanScene(7, 6), starts=[(0, 0, 0)], clock_hz=30,
            max_altitude_m=5)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)
        self.assertFalse(self.server.clock_thread.is_alive())

    def request(self, path, body=None, headers=None):
        request = Request(self.base + path, data=None if body is None else json.dumps(body).encode(),
                          headers=headers or {'Content-Type': 'application/json'})
        with urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def test_clock_pause_step_and_reset(self):
        time.sleep(.08)
        self.assertEqual(self.request('/api/state')['tick'], 0)
        self.request('/api/control', {'action': 'step', 'ticks': 2})
        self.assertEqual(self.request('/api/state')['tick'], 2)
        self.request('/api/control', {'action': 'resume'})
        deadline = time.monotonic() + 2
        while self.request('/api/state')['tick'] <= 2 and time.monotonic() < deadline:
            time.sleep(.02)
        self.request('/api/control', {'action': 'pause'})
        tick = self.request('/api/state')['tick']
        self.assertGreater(tick, 2)
        time.sleep(.08)
        self.assertEqual(self.request('/api/state')['tick'], tick)
        reset = self.request('/api/control', {'action': 'reset'})
        self.assertTrue(reset['paused'])
        state = self.request('/api/state')
        self.assertEqual(state['tick'], 0)
        self.assertEqual(state['urban_scene']['width'], 7)
        self.assertEqual(state['drones'][0]['position'], [0, 0, 0])

    def test_playback_speed_is_separate_from_simulation(self):
        nominal = self.request('/api/state')['planner']['duration_seconds']
        result = self.request('/api/control', {'action': 'speed', 'hz': 6})
        self.assertEqual(result['clock_hz'], 6)
        self.assertTrue(result['paused'])
        snapshot = self.request('/api/state')
        self.assertEqual(snapshot['tick'], 0)
        self.assertEqual(snapshot['clock_hz'], 6)
        self.assertEqual(snapshot['planner']['duration_seconds'], nominal)
        for hz in (0, True, 121, 'fast'):
            with self.assertRaises(HTTPError) as error:
                self.request('/api/control', {'action': 'speed', 'hz': hz})
            self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.request('/api/state')['clock_hz'], 6)

    def test_obstacles_export_events_and_sse_epoch(self):
        self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [3, 0, 0]})
        self.request('/api/obstacles', {'add': [[6, 5, 1]]})
        self.request('/api/control', {'action': 'step'})
        state = self.request('/api/state')
        self.assertIn([6, 5, 1], state['obstacles'])
        self.assertEqual(self.request('/api/session')['mode'], '3d')
        events = self.request('/api/events?after=0')
        self.assertTrue(events['events'])
        with urlopen(self.base + '/api/stream') as response:
            self.assertEqual(response.headers.get_content_type(), 'text/event-stream')
            self.assertIn(b'id: 1:', response.read())
        self.request('/api/control', {'action': 'reset'})
        request = Request(self.base + '/api/stream', headers={'Last-Event-ID': '1:999'})
        with urlopen(request) as response:
            self.assertIn(b'event: reset', response.read())
        self.assertTrue(self.request('/api/events?epoch=1&after=999')['reset'])

    def test_order_reward_validation_and_plumbing(self):
        for reward in (-1, 'high', True):
            with self.assertRaises(HTTPError) as error:
                self.request('/api/orders', {'origin': [0, 0, 0],
                                             'destination': [3, 0, 0], 'reward': reward})
            self.assertEqual(error.exception.code, 400)
        self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [3, 0, 0],
                                     'reward': 1.5})
        self.request('/api/orders', {'origin': [1, 0, 0], 'destination': [3, 0, 0]})
        self.request('/api/control', {'action': 'step'})
        self.assertEqual([order['reward'] for order in self.request('/api/state')['orders']],
                         [1.5, 0.0])
        self.assertEqual([row['reward'] for row in self.request('/api/session')['inputs']],
                         [1.5, 0.0])

    def test_validation_and_static_whitelist(self):
        for body in ({'start': [0, 0, 0], 'goal': [1, 0, 0], 'voxel_size_m': float('inf')},
                     {'start': [0, 0, 0], 'goal': [1, 0, 0], 'blocked': [0]}):
            with self.assertRaises(HTTPError) as error:
                self.request('/api/urban/plan', body)
            self.assertEqual(error.exception.code, 400)
        for path in ('/static/three.module.js', '/static/THREE-LICENSE.txt', '/'):
            with urlopen(self.base + path) as response:
                self.assertEqual(response.status, 200)
                self.assertTrue(response.read())
        with self.assertRaises(HTTPError) as error:
            urlopen(self.base + '/static/../service.py')
        self.assertEqual(error.exception.code, 404)

    def test_motion_frames_complete_bounded_and_reset(self):
        queued = self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [3, 0, 0]})
        self.assertEqual(queued['status'], 'queued')
        self.assertEqual(queued['tick_received'], queued['effective_tick'])
        initial = self.request('/api/state')
        self.assertAlmostEqual(initial['clock_motion_seconds'], 1 / 30)
        self.assertEqual(initial['motion_frames'], [])
        state = self.request('/api/control', {'action': 'step', 'ticks': 5})['state']
        frames = state['motion_frames']
        self.assertEqual([f['tick'] for f in frames], list(range(1, 6)))
        self.assertEqual(frames[0]['drones'][0]['from'], initial['drones'][0]['world_position'])
        for a, b in zip(frames, frames[1:]):
            self.assertEqual(a['drones'][0]['to'], b['drones'][0]['from'])
        self.assertEqual(frames[-1]['drones'][0]['to'], state['drones'][0]['world_position'])
        for ticks in (100, 100, 60):
            state = self.request('/api/control', {'action': 'step', 'ticks': ticks})['state']
        self.assertEqual(len(state['motion_frames']), 256)
        self.assertEqual(state['motion_frames'][0]['tick'], 10)
        self.assertEqual(self.request('/api/state')['tick'], 265)
        reset = self.request('/api/control', {'action': 'reset'})
        self.assertEqual(reset['state']['motion_frames'], [])
        self.assertEqual(reset['state']['epoch'], 2)

    def test_sse_reconnect_header_overrides_stale_query_beyond_batch(self):
        for ticks in (100, 100, 100, 100, 100, 30):
            self.request('/api/control', {'action': 'step', 'ticks': ticks})
        first = self.request('/api/events?after=0')
        self.assertEqual(len(first['events']), 512)
        request = Request(self.base + '/api/stream?after=0&epoch=1',
                          headers={'Last-Event-ID': '1:512'})
        with urlopen(request) as response:
            stream = response.read().decode()
        batches = [json.loads(line[6:]) for line in stream.splitlines()
                   if line.startswith('data: ') and '"next_after"' in line]
        self.assertEqual(len(batches), 1)
        value = batches[0]
        self.assertGreater(value['events'][0]['seq'], 512)
        self.assertEqual(value['state']['tick'], 530)
        self.assertIn('motion_frames', value['state'])

    def test_incremental_motion_and_epoch_fallback(self):
        self.request('/api/control', {'action': 'step', 'ticks': 5})
        delta = self.request('/api/state?after_tick=3&epoch=1&history_limit=100')
        self.assertEqual([f['tick'] for f in delta['motion_frames']], [4, 5])
        self.assertEqual(self.request('/api/state?after_tick=5&epoch=1')['motion_frames'], [])
        self.assertEqual(len(self.request('/api/state?after_tick=5&epoch=0')['motion_frames']), 5)
        self.assertEqual(len(self.request('/api/state')['motion_frames']), 5)
        for query in ('history_limit=1001', 'history_limit=-1', 'after_tick=no', 'epoch=-1'):
            with self.assertRaises(HTTPError) as error:
                self.request('/api/state?' + query)
            self.assertEqual(error.exception.code, 400)

    def test_history_window_retains_active_and_global_summary(self):
        for task_id in range(200):
            self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [1, 0, 0], 'task_id': task_id})
            if task_id % 20 == 19:
                self.request('/api/control', {'action': 'step'})
        self.request('/api/control', {'action': 'step'})
        full = self.request('/api/state')
        limited = self.request('/api/state?history_limit=100')
        terminal = {'completed', 'rejected', 'expired', 'cancelled'}
        active = [o for o in full['orders'] if o['status'] not in terminal]
        history = [o for o in full['orders'] if o['status'] in terminal]
        self.assertEqual(limited['summary'], full['summary'])
        self.assertEqual(limited['order_window'], dict(total=200, active=len(active), history_shown=100,
                                                      history_limit=100, truncated=True))
        self.assertEqual(limited['orders'], [o for o in full['orders'] if o in active + history[-100:]])
        no_history = self.request('/api/state?history_limit=0')
        self.assertEqual(no_history['orders'], active)
        self.assertEqual(len(full['orders']), 200)

    def test_optional_scene_omission(self):
        self.assertIn('urban_scene', self.request('/api/state'))
        self.assertNotIn('urban_scene', self.request('/api/state?include_scene=0'))
        self.assertIn('urban_scene', self.request('/api/state?include_scene=1'))
        with urlopen(self.base + '/api/stream?include_scene=0') as response:
            stream = response.read().decode()
        value = [json.loads(line[6:]) for line in stream.splitlines()
                 if line.startswith('data: ') and '"state"' in line][0]
        self.assertNotIn('urban_scene', value['state'])
        self.assertNotIn('urban_scene', self.server.engine.snapshot(include_scene=False))
        with self.assertRaises(HTTPError):
            self.request('/api/state?include_scene=no')

    def test_pending_capacity_and_real_bounded_trail(self):
        self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [3, 0, 0]})
        initial = self.request('/api/state?trail_limit=0')
        self.assertEqual(initial['drones'][0]['trail'], [])
        self.assertEqual(initial['capacity'], dict(waiting=0, queue_limit=4, resume_at=2,
            admission_paused=False, pending_commands=1, pending_limit=32, pending_orders=1))
        self.assertEqual(initial['pending_orders'][0]['status'], 'pending')
        self.request('/api/control', {'action': 'step', 'ticks': 5})
        state = self.request('/api/state?trail_limit=3')
        self.assertEqual(state['drones'][0]['trail'], [list(p) for p in self.server.engine.drones[0].trail[-3:]])
        self.assertEqual(state['capacity']['pending_orders'], 0)
        for limit in (-1, 513, 'wrong'):
            with self.assertRaises(HTTPError) as error:
                self.request('/api/state?trail_limit=' + str(limit))
            self.assertEqual(error.exception.code, 400)

    def test_filtered_history_is_never_serialized(self):
        from unittest.mock import patch
        from dataclasses import asdict
        from drone_swarm_sim.models import Task
        engine = self.server.engine
        for task_id in range(50):
            task = Task(task_id, 0, (0, 0, 0), (1, 0, 0))
            task.rejected_time = 0
            engine._tasks[task_id] = task
            engine._priority[task_id] = 0
        serialized = []
        def tracked(value):
            serialized.append(value.task_id)
            return asdict(value)
        with patch('drone_swarm_sim.urban_session.asdict', side_effect=tracked):
            value = engine.snapshot(history_limit=2)
        self.assertEqual(serialized, [48, 49])
        self.assertEqual(value['summary']['generated_tasks'], 50)
        self.assertEqual(value['order_window']['total'], 50)
        self.assertIsNone(engine.step(return_snapshot=False))
        for options in ({'history_limit': -1}, {'history_limit': 1001}, {'trail_limit': 513}, {'trail_limit': True}):
            with self.assertRaises(ValueError):
                engine.snapshot(**options)

    def test_speed_change_and_reset_wake_slow_clock(self):
        self.request('/api/control', {'action': 'speed', 'hz': .01})
        time.sleep(.05)
        self.request('/api/control', {'action': 'reset'})
        self.request('/api/control', {'action': 'speed', 'hz': 30})
        self.request('/api/control', {'action': 'resume'})
        deadline = time.monotonic() + 2
        while self.request('/api/state')['tick'] == 0 and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertGreater(self.request('/api/state')['tick'], 0)

    def test_nonfinite_json_and_oversized_body_are_client_errors(self):
        for payload in (b'{"action":"pause","ignored":1e999}', b'{"action":NaN}', b'{'):
            request = Request(self.base + '/api/control', data=payload)
            with self.assertRaises(HTTPError) as error:
                urlopen(request, timeout=5)
            self.assertEqual(error.exception.code, 400)
        request = Request(self.base + '/api/control', data=b'{}',
                          headers={'Content-Length': '1000001'})
        with self.assertRaises(HTTPError) as error:
            urlopen(request, timeout=5)
        self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.request('/api/state')['tick'], 0)

    def test_sequential_paused_burst_has_no_busy_rejections(self):
        self.request('/api/control', {'action': 'speed', 'hz': 120})
        for task_id in range(32):
            result = self.request('/api/orders', {'origin': [0, 0, 0],
                'destination': [1, 0, 0], 'task_id': task_id})
            self.assertEqual(result['task_id'], task_id)
        before = self.request('/api/session')
        with self.assertRaises(HTTPError) as error:
            self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [1, 0, 0], 'task_id': 100})
        self.assertEqual(error.exception.code, 429)
        self.assertEqual(error.exception.headers['Retry-After'], '1')
        self.assertEqual(json.loads(error.exception.read())['code'], 'capacity')
        self.assertEqual(self.request('/api/session'), before)

    def test_busy_mutation_rejected_without_mutation(self):
        from unittest.mock import patch
        entered, release = threading.Event(), threading.Event()
        original = self.server.engine.step
        def slow_step(*args, **kwargs):
            entered.set()
            self.assertTrue(release.wait(3))
            return original(*args, **kwargs)
        with patch.object(self.server.engine, 'step', side_effect=slow_step):
            with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
                future = pool.submit(self.request, '/api/control', {'action': 'step'})
                try:
                    self.assertTrue(entered.wait(2))
                    with self.assertRaises(HTTPError) as error:
                        self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [1, 0, 0]})
                    self.assertEqual(error.exception.code, 429)
                    self.assertEqual(error.exception.headers['Retry-After'], '1')
                    self.assertEqual(json.loads(error.exception.read())['code'], 'busy')
                finally:
                    release.set()
                future.result(timeout=3)
        state = self.request('/api/state')
        self.assertEqual(state['capacity']['pending_orders'], 0)
        self.assertEqual(state['summary']['generated_tasks'], 0)

    def test_response_write_does_not_hold_mutation_gate(self):
        from unittest.mock import patch
        entered, release = threading.Event(), threading.Event()
        handler = self.server.RequestHandlerClass
        original = handler._send
        def slow_send(instance, status, value, *args):
            if status == 202 and value.get('task_id') == 100:
                entered.set()
                self.assertTrue(release.wait(3))
            return original(instance, status, value, *args)
        with patch.object(handler, '_send', slow_send):
            with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
                future = pool.submit(self.request, '/api/orders', {'origin': [0, 0, 0],
                    'destination': [1, 0, 0], 'task_id': 100})
                try:
                    self.assertTrue(entered.wait(2))
                    self.assertEqual(self.request('/api/orders', {'origin': [0, 0, 0],
                        'destination': [1, 0, 0], 'task_id': 101})['task_id'], 101)
                finally:
                    release.set()
                future.result(timeout=3)

    def test_control_waits_for_busy_clock(self):
        from unittest.mock import patch
        entered, release = threading.Event(), threading.Event()
        original = self.server.engine.step
        def slow_step(*args, **kwargs):
            entered.set()
            release.wait(3)
            return original(*args, **kwargs)
        with patch.object(self.server.engine, 'step', side_effect=slow_step):
            self.request('/api/control', {'action': 'resume'})
            self.assertTrue(entered.wait(2))
            timer = threading.Timer(.05, release.set)
            timer.start()
            try:
                self.assertTrue(self.request('/api/control', {'action': 'pause'})['paused'])
            finally:
                release.set()
                timer.join()

    def test_burst_requests_have_structured_responses(self):
        def submit(i):
            try:
                self.request('/api/orders', {'origin': [0, 0, 0], 'destination': [1, 0, 0], 'task_id': i})
                return 202
            except HTTPError as exc:
                self.assertIn('error', json.loads(exc.read()))
                return exc.code
        with concurrent.futures.ThreadPoolExecutor(max_workers=10) as pool:
            statuses = list(pool.map(submit, range(45)))
        self.assertTrue(all(s in (202, 429) for s in statuses))
        self.assertIn(429, statuses)


if __name__ == '__main__':
    unittest.main()
