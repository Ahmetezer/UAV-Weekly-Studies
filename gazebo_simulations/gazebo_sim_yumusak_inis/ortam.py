"""Gazebo dunya/model kopyasi ve fizik motoruna degisken ruzgar yayini.

PX4 kaynaklari degismez. WindEffects basit uniform ruzgar kuvveti uygular;
kalibre edilmis aerodinamik, CFD veya meteorolojik tahmin modeli degildir.
"""
import csv
import math
from pathlib import Path
import random
import re
import shutil
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

WORLD = 'yumusak_inis'


def set_text(parent, tag, value):
    item = parent.find(tag)
    if item is None:
        item = ET.SubElement(parent, tag)
    item.text = str(value)
    return item


def prepare(px4, output):
    source = Path(px4)/'Tools/simulation/gz'
    model_source = source/'models/x500_base'
    default_world = source/'worlds/default.sdf'
    if not model_source.is_dir() or not default_world.is_file():
        raise FileNotFoundError(f'PX4 Gazebo kaynaklari bulunamadi: {source}')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    overlay = output/'models/x500_base'
    shutil.copytree(model_source, overlay, dirs_exist_ok=True)
    model = ET.parse(overlay/'model.sdf')
    links = model.findall('.//link')
    if not links:
        raise ValueError('x500_base kopyasinda fizik linki bulunamadi')
    for link in links:
        set_text(link, 'enable_wind', 'true')
    model.write(overlay/'model.sdf', encoding='utf-8', xml_declaration=True)

    tree = ET.parse(default_world)
    world = tree.find('world')
    if world is None:
        raise ValueError('Varsayilan dunya SDF dosyasinda world yok')
    world.set('name', WORLD)
    present = {p.get('name', '') for p in world.findall('plugin')}
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                           ('imu', 'Imu'), ('magnetometer', 'Magnetometer'),
                           ('air-pressure', 'AirPressure'), ('navsat', 'NavSat')]:
        qualified = 'gz::sim::systems::'+name
        if qualified not in present:
            plugin = ET.SubElement(world, 'plugin', name=qualified,
                                   filename='gz-sim-'+filename+'-system')
            if name == 'Sensors':
                set_text(plugin, 'render_engine', 'ogre2')
    for p in list(world.findall('plugin')):
        if 'WindEffects' in p.get('name', ''):
            world.remove(p)
    wind = world.find('wind')
    if wind is None:
        wind = ET.SubElement(world, 'wind')
    set_text(wind, 'linear_velocity', '0 0 0')
    plugin = ET.SubElement(world, 'plugin', name='gz::sim::systems::WindEffects',
                           filename='gz-sim-wind-effects-system')
    horizontal = ET.SubElement(plugin, 'horizontal')
    set_text(ET.SubElement(horizontal, 'magnitude'), 'time_for_rise', '0.8')
    set_text(ET.SubElement(horizontal, 'direction'), 'time_for_rise', '0.8')
    set_text(ET.SubElement(plugin, 'vertical'), 'time_for_rise', '0.8')
    set_text(plugin, 'force_approximation_scaling_factor', '0.1')
    pad = ET.SubElement(world, 'model', name='inis_alani_4m')
    set_text(pad, 'static', 'true')
    set_text(pad, 'pose', '0 0 0.005 0 0 0')
    link = ET.SubElement(pad, 'link', name='isaret')
    # Yalnizca boyali isaret: zemin yuksekligini degistiren carpisma eklenmez.
    for name, size, color, z in [
        ('pad', '4 4 0.005', '0.05 0.25 0.75 1', 0),
        ('h_sol', '0.15 1.5 0.006', '1 1 1 1', 0.005),
        ('h_sag', '0.15 1.5 0.006', '1 1 1 1', 0.005),
        ('h_orta', '0.9 0.15 0.006', '1 1 1 1', 0.005)]:
        visual = ET.SubElement(link, 'visual', name=name)
        x = -0.45 if name == 'h_sol' else 0.45 if name == 'h_sag' else 0
        set_text(visual, 'pose', f'{x} 0 {z} 0 0 0')
        set_text(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size', size)
        material = ET.SubElement(visual, 'material')
        set_text(material, 'ambient', color)
        set_text(material, 'diffuse', color)
    target = output/(WORLD+'.sdf')
    tree.write(target, encoding='utf-8', xml_declaration=True)
    return target


def wind_subscriber_present(text):
    """Yalnizca topic'in varligini degil Wind tipinde aboneyi denetler."""
    section = re.search(r'Subscribers[^\n]*\n(.*)', text, re.I | re.S)
    return bool(section and 'gz.msgs.Wind' in section.group(1))


class Wind:
    def __init__(self, log_dir, seed=42):
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.vector = (0, 0, 0)
        self.seed = seed
        self.log_dir = Path(log_dir)
        self.published_at = 0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def check_subscriber(self):
        result = subprocess.run(['gz', 'topic', '-i', '-t', f'/world/{WORLD}/wind'],
                                 capture_output=True, text=True, timeout=6)
        text = result.stdout+result.stderr
        (self.log_dir/'ruzgar_topic.txt').write_text(text, encoding='utf-8')
        if result.returncode or not wind_subscriber_present(text):
            raise RuntimeError('WindEffects abonesi dogrulanamadi; ucus baslatilmadi')

    def publish(self, vector):
        payload = 'linear_velocity: {x: %.4f, y: %.4f, z: %.4f}, enable_wind: true' % tuple(vector)
        result = subprocess.run(['gz', 'topic', '-t', f'/world/{WORLD}/wind',
                                 '-m', 'gz.msgs.Wind', '-p', payload],
                                 capture_output=True, text=True, timeout=3)
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or 'Ruzgar yayini basarisiz')
        self.published_at = time.monotonic()

    def run(self):
        rng = random.Random(self.seed)
        value = [3.5, 1.0, 0.0]
        t0 = last = time.monotonic()
        try:
            with (self.log_dir/'ruzgar.csv').open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['t_s', 'enu_x_mps', 'enu_y_mps', 'enu_z_mps'])
                while not self.stop.is_set():
                    now = time.monotonic()
                    decay = math.exp(-min(2, max(.01, now-last))/3)
                    last = now
                    for i, (mean, sigma) in enumerate([(3.5, 1.0), (1, .8), (0, .15)]):
                        value[i] = mean+(value[i]-mean)*decay+rng.gauss(0, sigma*math.sqrt(1-decay**2))
                    speed = math.hypot(*value[:2])
                    if speed > 6:
                        value[0] *= 6/speed
                        value[1] *= 6/speed
                    value[2] = max(-.35, min(.35, value[2]))
                    self.publish(value)
                    self.vector = tuple(value)
                    self.ready.set()
                    writer.writerow([now-t0, *value])
                    f.flush()
                    self.stop.wait(.5)
        except Exception as exc:
            self.error = str(exc)
            self.ready.set()
        finally:
            try:
                self.publish((0, 0, 0))
            except Exception:
                pass
