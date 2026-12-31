#!/usr/bin/env python3
"""PX4 SITL + Gazebo Harmonic: bilinen kupun ustunden, ruzgar altinda gecis.

Sadece simulasyon icindir. Engel algilama / LiDAR kullanmaz.
Koordinatlar ENU: x Dogu, y Kuzey, z Yukari; MAVLink'e NED donusturulur.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
ROUTE = [(0, 0, 3), (15, 0, 3), (15, 0, 8), (25, 0, 8),
         (35, 0, 8), (35, 0, 3), (50, 0, 3)]
LABELS = ['KALKIS', 'YAKLASMA', 'YUKSELME', 'KUP_USTU',
          'ENGELDEN_UZAKLASMA', 'ALCALMA', 'HEDEFE_SEYIR']
CUBE_MIN, CUBE_MAX = (22.5, -2.5, 0), (27.5, 2.5, 5)
BODY_RADIUS = 0.5  # Mesafe raporu icin ihtiyatli kuresel arac zarfi; mesh olcumu degil.


def clearance(p):
    """Arac merkezi-kutu mesafesinden 0.5 m arac zarfi yaricapini cikarir."""
    return math.sqrt(sum(max(lo-v, 0, v-hi)**2
                         for v, lo, hi in zip(p, CUBE_MIN, CUBE_MAX))) - BODY_RADIUS


def validate_route(route=ROUTE):
    """Segmentleri 5 cm aralikla tara; planlanan minimum yuzey acikligi >=2 m."""
    minimum = float('inf')
    for a, b in zip(route, route[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / 0.05))
        for i in range(steps+1):
            p = tuple(x+(y-x)*i/steps for x, y in zip(a, b))
            minimum = min(minimum, clearance(p))
    if minimum < 2:
        raise ValueError(f'Rota kupun guvenlik hacmine giriyor: {minimum:.2f} m')
    return minimum


def set_text(parent, tag, value):
    node = parent.find(tag)
    if node is None:
        node = ET.SubElement(parent, tag)
    node.text = str(value)
    return node


def prepare(px4, output):
    """Kurulu PX4 kaynaklarini degistirmeden dunya ve model kopyasi uretir."""
    validate_route()
    source = px4 / 'Tools/simulation/gz'
    base = source / 'models/x500_base'
    default = source / 'worlds/default.sdf'
    if not base.is_dir() or not default.is_file():
        raise FileNotFoundError(f'PX4 Gazebo dosyalari bulunamadi: {source}')
    output.mkdir(parents=True, exist_ok=True)
    models = output / 'models'
    models.mkdir(exist_ok=True)
    # Kopya ayni model://x500_base adiyla ilk arama dizininden cozulur.
    shutil.copytree(base, models / 'x500_base', dirs_exist_ok=True)
    model_file = models / 'x500_base/model.sdf'
    tree = ET.parse(model_file)
    links = tree.findall('.//link')
    if not links:
        raise ValueError('Model kopyasinda fizik linki yok')
    for link in links:
        set_text(link, 'enable_wind', 'true')
    tree.write(model_file, encoding='utf-8', xml_declaration=True)

    tree = ET.parse(default)
    world = tree.find('world')
    if world is None:
        raise ValueError('Varsayilan SDF icinde world yok')
    world.set('name', 'kup_engel')
    # Dunya pluginleri varsa korunur. Yoksa PX4 server.config'in temel
    # sistemlerini dunya icinde acikca tanimla; WindEffects tek basina yetmez.
    required = [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                ('imu', 'Imu'), ('magnetometer', 'Magnetometer'),
                ('air-pressure', 'AirPressure'), ('navsat', 'NavSat')]
    present = {n.get('name', '') for n in world.findall('plugin')}
    for filename, name in required:
        qualified = 'gz::sim::systems::'+name
        if qualified not in present:
            plugin = ET.SubElement(world, 'plugin',
                filename='gz-sim-'+filename+'-system', name=qualified)
            if name == 'Sensors':
                set_text(plugin, 'render_engine', 'ogre2')
    for node in list(world.findall('plugin')):
        if 'WindEffects' in node.get('name', ''):
            world.remove(node)
    set_text(set_text(world, 'wind', ''), 'linear_velocity', '0 0 0')
    plugin = ET.SubElement(world, 'plugin', filename='gz-sim-wind-effects-system',
                           name='gz::sim::systems::WindEffects')
    horizontal = ET.SubElement(plugin, 'horizontal')
    set_text(ET.SubElement(horizontal, 'magnitude'), 'time_for_rise', '0.8')
    set_text(ET.SubElement(horizontal, 'direction'), 'time_for_rise', '0.8')
    set_text(ET.SubElement(plugin, 'vertical'), 'time_for_rise', '0.8')
    set_text(plugin, 'force_approximation_scaling_factor', '0.1')
    cube = ET.SubElement(world, 'model', name='kup_engel_5m')
    set_text(cube, 'static', 'true')
    set_text(cube, 'pose', '25 0 2.5 0 0 0')
    link = ET.SubElement(cube, 'link', name='kup_link')
    for kind in ('collision', 'visual'):
        item = ET.SubElement(link, kind, name='kup_'+kind)
        box = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
        set_text(box, 'size', '5 5 5')
        if kind == 'visual':
            material = ET.SubElement(item, 'material')
            set_text(material, 'ambient', '0.95 0.25 0.05 1')
            set_text(material, 'diffuse', '0.95 0.25 0.05 1')
    # Dogrusal olcekli yer isaretleri: kalkis ve inis bolgeleri.
    for name, x, color in [('A_kalkis', 0, '0.1 0.8 0.2 1'),
                           ('B_inis', 50, '0.1 0.4 0.95 1')]:
        marker = ET.SubElement(world, 'model', name=name)
        set_text(marker, 'static', 'true')
        set_text(marker, 'pose', f'{x} 0 0.015 0 0 0')
        visual = ET.SubElement(ET.SubElement(marker, 'link', name='isaret'),
                               'visual', name='renk')
        set_text(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size', '3 3 0.03')
        set_text(ET.SubElement(visual, 'material'), 'diffuse', color)
    tree.write(output/'kup_engel.sdf', encoding='utf-8', xml_declaration=True)
    print(f'[HAZIR] {output}; planlanan min. aciklik={validate_route():.2f} m')


class Wind:
    """Sabit tohumlu, sinirli OU ruzgari; yayin Offboard akisindan ayri isler."""
    def __init__(self, log_dir, seed=42):
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.vector = (0, 0, 0)
        self.seed = seed
        self.log_dir = log_dir
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        rng = random.Random(self.seed)
        value = [3.5, 1.0, 0.0]
        t0 = time.monotonic()
        try:
            with (self.log_dir/'ruzgar_komutlari.csv').open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['t_s', 'enu_x_mps', 'enu_y_mps', 'enu_z_mps'])
                while not self.stop.is_set():
                    decay = math.exp(-0.5/3)
                    for i, (mean, sigma) in enumerate([(3.5, 1.0), (1.0, 0.8), (0, 0.15)]):
                        value[i] = mean+(value[i]-mean)*decay + rng.gauss(0, sigma*math.sqrt(1-decay**2))
                    speed = math.hypot(value[0], value[1])
                    if speed > 6:
                        value[0] *= 6/speed
                        value[1] *= 6/speed
                    value[2] = max(-0.35, min(0.35, value[2]))
                    self.vector = tuple(value)
                    payload = ('linear_velocity: {x: %.4f, y: %.4f, z: %.4f}, enable_wind: true'
                               % tuple(value))
                    result = subprocess.run(['gz', 'topic', '-t', '/world/kup_engel/wind',
                        '-m', 'gz.msgs.Wind', '-p', payload],
                        capture_output=True, text=True, timeout=4)
                    if result.returncode:
                        raise RuntimeError(result.stderr.strip() or 'gz topic yayin hatasi')
                    writer.writerow([time.monotonic()-t0, *value])
                    f.flush()
                    self.ready.set()
                    self.stop.wait(0.5)
        except Exception as exc:
            self.error = str(exc)
            self.ready.set()


class Drone:
    def __init__(self):
        from pymavlink import mavutil
        self.util = mavutil
        self.m = mavutil.mavlink_connection('udpin:127.0.0.1:14540', source_system=255)
        hb = self.m.wait_heartbeat(timeout=90)
        if hb is None:
            raise TimeoutError('PX4 heartbeat alinamadi')
        self.sys, self.comp = hb.get_srcSystem(), hb.get_srcComponent()
        self.position, self.velocity = None, (0, 0, 0)
        self.updated, self.hb_updated, self.last_tx = 0, 0, 0
        self.armed, self.offboard = False, False
        self.origin = None
        # Yerel konum mesaji icin 20 Hz talep et.
        self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 32, 50000)

    def command(self, cmd, *args):
        self.m.mav.command_long_send(self.sys, self.comp, cmd, 0,
                                     *(list(args)+[0]*7)[:7])

    def poll(self):
        now = time.monotonic()
        if now-self.last_tx > 0.5:
            self.m.mav.heartbeat_send(6, 8, 0, 0, 0)
            self.last_tx = now
        for _ in range(500):
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != self.sys:
                continue
            if msg.get_type() == 'LOCAL_POSITION_NED':
                self.position = (msg.y, msg.x, -msg.z)
                self.velocity = (msg.vy, msg.vx, -msg.vz)
                self.updated = now
            elif msg.get_type() == 'HEARTBEAT' and msg.get_srcComponent() == self.comp:
                self.armed = bool(msg.base_mode & 128)
                self.offboard = ((msg.custom_mode >> 16) & 255) == 6
                self.hb_updated = now
            elif msg.get_type() == 'STATUSTEXT':
                print('[PX4]', msg.text, flush=True)

    def send_velocity(self, vx, vy, vz):
        self.m.mav.set_position_target_local_ned_send(
            0, self.sys, self.comp, 1, 0b0000100111000111,
            0, 0, 0, vy, vx, -vz, 0, 0, 0, math.pi/2, 0)

    def relative_position(self):
        return tuple(p-o for p, o in zip(self.position, self.origin))

    def land(self):
        self.command(self.util.mavlink.MAV_CMD_NAV_LAND)


def fly():
    validate_route()
    logs = ROOT/'kayitlar'/time.strftime('%Y%m%d_%H%M%S')
    logs.mkdir(parents=True, exist_ok=False)
    report = {'status': 'BASLATILDI', 'scope': 'PX4_SITL',
              'distance_basis': 'EKF_LOCAL_POSITION_NED_and_known_cube',
              'sensor_obstacle_detection': False, 'planned_clearance_m': validate_route(),
              'body_envelope_radius_m': BODY_RADIUS, 'completed_stages': []}
    drone = None
    wind = Wind(logs)
    minimum = float('inf')
    try:
        drone = Drone()
        deadline = time.monotonic()+60
        while drone.position is None or time.monotonic()-drone.updated > 0.5:
            drone.poll()
            if time.monotonic() > deadline:
                raise TimeoutError('Taze yerel konum verisi yok')
            time.sleep(0.05)
        drone.origin = drone.position
        # WindEffects'in komut topic'ine gercek abone oldugunu kontrol et.
        info = subprocess.run(['gz', 'topic', '-i', '-t', '/world/kup_engel/wind'],
                              capture_output=True, text=True, timeout=6)
        text = info.stdout+info.stderr
        (logs/'ruzgar_topic_bilgisi.txt').write_text(text, encoding='utf-8')
        if info.returncode or 'gz.msgs.Wind' not in text or 'subscriber' not in text.lower():
            raise RuntimeError('Gazebo wind topic abonesi dogrulanamadi; ucus baslatilmadi')
        # Setpoint on-akisi; ARM icin emniyet kontrolleri devre disi birakilmaz.
        start = time.monotonic()
        while time.monotonic()-start < 2:
            drone.poll()
            drone.send_velocity(0, 0, 0)
            time.sleep(0.05)
        start, last_arm = time.monotonic(), 0
        while not (drone.armed and drone.offboard):
            drone.poll()
            drone.send_velocity(0, 0, 0)
            if time.monotonic()-last_arm > 1:
                drone.command(176, 1, 6)
                drone.command(400, 1)
                last_arm = time.monotonic()
            if time.monotonic()-start > 35:
                raise TimeoutError('OFFBOARD/ARM dogrulanamadi')
            time.sleep(0.05)
        wind.thread.start()
        # Kontrol dongusu, ruzgar islemi baslarken de setpoint gondermeye devam eder.
        with (logs/'ucus.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t_s', 'asama', 'x_dogu_m', 'y_kuzey_m', 'z_yukari_m',
                             'hedef_x', 'hedef_y', 'hedef_z', 'konum_hatasi_m',
                             'yuzey_acikligi_tahmini_m', 'ruzgar_x', 'ruzgar_y', 'ruzgar_z'])
            epoch = time.monotonic()
            integral = [0., 0., 0.]
            for label, target in zip(LABELS, ROUTE):
                print(f'[ASAMA] {label}: ENU={target}', flush=True)
                start, last, stable, last_print = time.monotonic(), time.monotonic(), None, 0
                while True:
                    now = time.monotonic()
                    dt, last = min(0.15, max(0.01, now-last)), now
                    drone.poll()
                    if wind.error:
                        raise RuntimeError('Ruzgar yayini basarisiz: '+wind.error)
                    if now-drone.updated > 1 or now-drone.hb_updated > 3:
                        raise RuntimeError('Telemetri zaman asimi')
                    if not drone.armed or not drone.offboard:
                        raise RuntimeError('OFFBOARD veya ARM kaybedildi')
                    if now-start > 75:
                        raise TimeoutError(label+' asamasi zaman asimi')
                    p = drone.relative_position()
                    gap = clearance(p)
                    minimum = min(minimum, gap)
                    if gap < 1.5:
                        raise RuntimeError(f'Engel acikligi ihlali: {gap:.2f} m')
                    error = [t-v for t, v in zip(target, p)]
                    for i in range(3):
                        integral[i] = max(-0.5, min(0.5, integral[i]+0.12*error[i]*dt))
                    velocity = [0.85*e+it for e, it in zip(error, integral)]
                    vxy = math.hypot(*velocity[:2])
                    if vxy > 2:
                        velocity[0] *= 2/vxy
                        velocity[1] *= 2/vxy
                    velocity[2] = max(-1, min(1, velocity[2]))
                    drone.send_velocity(*velocity)
                    err = math.sqrt(sum(e*e for e in error))
                    writer.writerow([now-epoch, label, *p, *target, err, gap, *wind.vector])
                    if now-last_print > 1:
                        print(f'  konum={tuple(round(v, 2) for v in p)} hata={err:.2f}m '
                              f'aciklik~{gap:.2f}m ruzgar={math.hypot(*wind.vector[:2]):.1f}m/s', flush=True)
                        f.flush()
                        last_print = now
                    at_target = err < 0.45 and math.sqrt(sum(v*v for v in drone.velocity)) < 0.35
                    stable = (stable or now) if at_target else None
                    if stable is not None and now-stable >= 1.5:
                        report['completed_stages'].append(label)
                        break
                    time.sleep(0.05)
            drone.land()
            deadline = time.monotonic()+60
            while True:
                drone.poll()
                if time.monotonic()-drone.hb_updated > 3:
                    raise RuntimeError('Iniste heartbeat kaybi')
                if not drone.armed:
                    break
                if time.monotonic() > deadline:
                    raise TimeoutError('Inis/disarm dogrulanamadi')
                if wind.error:
                    raise RuntimeError('Iniste ruzgar yayini kaybedildi: '+wind.error)
                time.sleep(0.1)
        report.update(status='TAMAMLANDI', landed_disarmed=True,
                      min_estimated_surface_clearance_m=minimum,
                      final_position_enu_m=drone.relative_position())
        print('[TAMAMLANDI] Kup ustunden gecis, hedefe varis ve disarm dogrulandi.', flush=True)
    except BaseException as exc:
        report.update(status='BASARISIZ', error=str(exc))
        if drone is not None and drone.armed:
            # Rota kupun ustundeyken LAND guvenli degildir. AUTO.LOITER iste;
            # kabul edilmezse PX4'un yapilandirilmis failsafe'i gecerlidir.
            try:
                drone.command(176, 1, 4, 3)  # AUTO.LOITER; engel ustune bilerek inme.
            except Exception:
                pass
        raise
    finally:
        wind.stop.set()
        if wind.thread.is_alive():
            wind.thread.join(timeout=5)
        (logs/'sonuc.json').write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
        print('[KAYIT]', logs, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hazirla', action='store_true')
    parser.add_argument('--kontrol', action='store_true')
    parser.add_argument('--px4', type=Path, default=Path.home()/'PX4-Autopilot')
    parser.add_argument('--cikti', type=Path, default=ROOT/'uretilen')
    args = parser.parse_args()
    if args.hazirla:
        prepare(args.px4, args.cikti)
    elif args.kontrol:
        print(f'Rota kontrolu OK: planlanan minimum aciklik {validate_route():.2f} m')
    else:
        fly()
