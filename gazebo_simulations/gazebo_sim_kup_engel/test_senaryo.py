"""Ucus degil: rota gecerliligi ve kaynaklara dokunmadan SDF uretimi."""
import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from senaryo import prepare, validate_route


class ScenarioTests(unittest.TestCase):
    def test_route_passes_above_cube_with_body_margin(self):
        self.assertGreaterEqual(validate_route(), 2.0)

    def test_straight_low_flight_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_route([(0, 0, 3), (50, 0, 3)])

    def test_diagonal_corner_cut_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_route([(15, 0, 3), (25, 0, 6)])

    def test_generation_preserves_source_and_enables_wind(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            source = root/'PX4/Tools/simulation/gz'
            (source/'models/x500_base').mkdir(parents=True)
            (source/'worlds').mkdir()
            model = source/'models/x500_base/model.sdf'
            world = source/'worlds/default.sdf'
            model.write_text('<sdf version="1.9"><model name="x500_base">'
                             '<link name="base_link"><inertial><mass>2</mass>'
                             '</inertial></link></model></sdf>')
            world.write_text('<sdf version="1.9"><world name="default">'
                             '<plugin filename="gz-sim-physics-system" '
                             'name="gz::sim::systems::Physics"/>'
                             '</world></sdf>')
            original = (model.read_bytes(), world.read_bytes())
            output = root/'out'
            prepare(root/'PX4', output)
            generated = ET.parse(output/'kup_engel.sdf')
            self.assertEqual(generated.find('world').get('name'), 'kup_engel')
            cube = generated.find('.//model[@name="kup_engel_5m"]')
            self.assertEqual(cube.findtext('pose'), '25 0 2.5 0 0 0')
            self.assertEqual(cube.findtext('link/collision/geometry/box/size'), '5 5 5')
            names = [p.get('name') for p in generated.findall('world/plugin')]
            self.assertEqual(names.count('gz::sim::systems::Physics'), 1)
            self.assertIn('gz::sim::systems::UserCommands', names)
            self.assertIn('gz::sim::systems::WindEffects', names)
            copied = ET.parse(output/'models/x500_base/model.sdf')
            self.assertEqual(copied.findtext('.//link/enable_wind'), 'true')
            self.assertEqual(original, (model.read_bytes(), world.read_bytes()))


if __name__ == '__main__':
    unittest.main()
