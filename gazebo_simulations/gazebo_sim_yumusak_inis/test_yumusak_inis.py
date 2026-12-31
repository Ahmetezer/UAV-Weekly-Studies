"""Testler fizik simulasyonu degildir; kontrol ve raporlama mantigini sinar."""
import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from kontrol import descent_speed, evaluate, slew
from ortam import prepare, wind_subscriber_present
import yumusak_inis as mission


class Clock:
    def __init__(self):
        self.now = 100.
        self.drone = None

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt
        if self.drone is not None:
            self.drone.step(dt)


class FakeDrone:
    """Istenen hizi ideal olarak izler. Gazebo ve aerodinamik model YOKTUR."""
    def __init__(self, clock, drop_after=None):
        self.clock, self.drop_after = clock, drop_after
        clock.drone = self
        self.position = (0., 0., 0.)
        self.origin = (0., 0., 0.)
        self.velocity = (0., 0., 0.)
        self.request = (0., 0., 0.)
        self.roll = self.pitch = 0.
        self.armed = self.offboard = False
        self.landed = 1
        self.commands = []

    def poll(self):
        pass

    def fresh(self):
        return self.drop_after is None or self.clock.now < self.drop_after

    def relative(self):
        return tuple(p-o for p, o in zip(self.position, self.origin))

    def command(self, cmd, *params):
        self.commands.append((cmd, params, self.position[2], self.landed))
        if cmd == 176:
            self.offboard = True
        if cmd == 400:
            self.armed = bool(params[0])

    def stream(self, x, y, z):
        self.request = (x, y, z)

    def step(self, dt):
        if not self.armed:
            return
        p = tuple(v+u*dt for v, u in zip(self.position, self.request))
        self.position = (p[0], p[1], max(0, p[2]))
        self.velocity = (self.request[0], self.request[1],
                         self.request[2] if p[2] > 0 else 0)
        self.landed = 2 if p[2] > 0.001 else 1


class DummyThread:
    def start(self):
        pass

    def is_alive(self):
        return False


class FakeWind:
    def __init__(self, clock):
        self.clock = clock
        self.stop = threading.Event()
        self.error = None
        self.vector = (3.5, 1., 0.)
        self.thread = DummyThread()

    @property
    def published_at(self):
        return self.clock.now

    def check_subscriber(self):
        pass


class LandingTests(unittest.TestCase):
    def test_descent_is_continuous_and_slows_near_ground(self):
        for boundary in (.25, 1, 4):
            self.assertAlmostEqual(descent_speed(boundary-1e-6),
                                   descent_speed(boundary+1e-6), places=5)
        values = [descent_speed(h/100) for h in range(-50, 1001)]
        self.assertEqual(values, sorted(values))
        self.assertGreaterEqual(min(values), .12)
        self.assertLessEqual(max(values), .8)

    def test_invalid_height_rejected(self):
        for value in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                descent_speed(value)

    def test_acceleration_bound_even_after_long_pause(self):
        self.assertLessEqual(abs(slew(.8, .12, .05)-.8), .35*.05+1e-9)
        self.assertLessEqual(abs(slew(.8, .12, 5)-.8), .35*.2+1e-9)

    def test_disarm_alone_does_not_mean_success(self):
        result = evaluate(False, True, [], .1, False)
        self.assertFalse(result['flight_completed'])
        self.assertFalse(result['soft_landing_criteria_met'])

    def test_hard_approach_fails_soft_criteria(self):
        samples = [(i*.05, .2, .65, 0, 0) for i in range(10)]
        result = evaluate(True, True, samples, .1, True)
        self.assertTrue(result['flight_completed'])
        self.assertFalse(result['soft_landing_criteria_met'])

    def test_empty_subscriber_section_rejected(self):
        self.assertFalse(wind_subscriber_present('Publishers:\n tcp://x, gz.msgs.Wind\nSubscribers:\n'))
        self.assertTrue(wind_subscriber_present('Publishers:\nSubscribers [Address, Message Type]:\n tcp://x, gz.msgs.Wind\n'))

    def run_machine(self, drop_after=None):
        clock = Clock()
        fake = FakeDrone(clock, drop_after)
        with tempfile.TemporaryDirectory() as td:
            with patch.object(mission, 'ROOT', Path(td)), patch.object(mission, 'time', clock), \
                 patch.object(mission, 'Drone', return_value=fake), \
                 patch.object(mission, 'Wind', return_value=FakeWind(clock)), \
                 contextlib.redirect_stdout(io.StringIO()):
                code = mission.run(height=4, hover_seconds=2, wait_seconds=2)
            report = json.loads(next(Path(td).glob('kayitlar/*/sonuc.json')).read_text(encoding='utf-8'))
        return code, report, fake

    def test_complete_state_machine_and_safe_disarm(self):
        code, report, fake = self.run_machine()
        self.assertEqual(code, 0)
        self.assertTrue(report['soft_landing_criteria_met'])
        disarms = [entry for entry in fake.commands if entry[0] == 400 and entry[1][0] == 0]
        self.assertTrue(disarms)
        self.assertTrue(all(entry[3] == 1 and entry[2] < .3 for entry in disarms))
        self.assertTrue(all(entry[1] == (0,) for entry in disarms))

    def test_telemetry_loss_never_reported_as_success(self):
        code, report, _ = self.run_machine(drop_after=115)
        self.assertEqual(code, 1)
        self.assertEqual(report['status'], 'BASARISIZ')
        self.assertFalse(report['flight_completed'])

    def test_world_generation_does_not_modify_px4_sources(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            source = root/'PX4/Tools/simulation/gz'
            (source/'models/x500_base').mkdir(parents=True)
            (source/'worlds').mkdir()
            model = source/'models/x500_base/model.sdf'
            world = source/'worlds/default.sdf'
            model.write_text('<sdf><model name="x500_base"><link name="base_link"/></model></sdf>')
            world.write_text('<sdf><world name="default"/></sdf>')
            original = (model.read_bytes(), world.read_bytes())
            output = root/'runtime bosluklu test'
            target = prepare(root/'PX4', output)
            tree = ET.parse(target)
            self.assertEqual(tree.find('world').get('name'), 'yumusak_inis')
            self.assertIsNotNone(tree.find('.//model[@name="inis_alani_4m"]'))
            self.assertIsNone(tree.find('.//model[@name="kup_engel_5m"]'))
            self.assertEqual(ET.parse(output/'models/x500_base/model.sdf').findtext('.//enable_wind'), 'true')
            self.assertEqual(original, (model.read_bytes(), world.read_bytes()))


if __name__ == '__main__':
    unittest.main()
