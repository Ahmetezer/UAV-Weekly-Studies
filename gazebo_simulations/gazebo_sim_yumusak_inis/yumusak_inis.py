#!/usr/bin/env python3
"""Tek x500: kalkis -> ruzgarda hover -> yavaslayan alcalma -> temas -> disarm.

Yalnizca PX4 SITL/Gazebo icin. Baglanti localhost UDP 14540 ile sinirlidir.
Zemine yakin hiz azaltilir; motor kapatma yalnizca PX4 ON_GROUND dogrulamasi
sonrasi normal DISARM komutuyla istenir. Force-disarm veya kontrol atlatma yok.
"""
import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import time

from kontrol import clamp, descent_speed, evaluate, landing_stage, slew
from ortam import Wind, prepare

ROOT = Path(__file__).resolve().parent


class Drone:
    """Telemetri ve Offboard akisinin tek sahibi; tum ucus dongusu 20 Hz."""
    def __init__(self):
        from pymavlink import mavutil
        self.util = mavutil
        self.m = mavutil.mavlink_connection('udpin:127.0.0.1:14540', source_system=255)
        self.sys = self.comp = None
        deadline = time.monotonic()+90
        while time.monotonic() < deadline:
            parent = os.environ.get('IHA_PX4_PID')
            if parent:
                try:
                    os.kill(int(parent), 0)
                except ProcessLookupError:
                    raise RuntimeError('PX4 kapandi: kayitlar/px4_son.log dosyasini inceleyin')
            msg = self.m.recv_match(type='HEARTBEAT', blocking=True, timeout=.5)
            if msg is not None and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                self.sys, self.comp = msg.get_srcSystem(), msg.get_srcComponent()
                break
        if self.sys is None:
            raise TimeoutError('PX4 heartbeat alinamadi; dron baslatilamadi')
        self.position = None
        self.velocity = (0, 0, 0)
        self.roll = self.pitch = 0.
        self.armed = self.offboard = False
        self.landed = None
        self.updated = self.hb_updated = self.att_updated = self.land_updated = 0.
        self.last_tx = 0.
        self.origin = None
        for message_id, hz in [(32, 20), (30, 20), (245, 10)]:
            self.command(511, message_id, 1e6/hz)
        print(f'[MAVLINK] PX4 baglandi: sys={self.sys} comp={self.comp}', flush=True)

    def command(self, command, *params):
        self.m.mav.command_long_send(self.sys, self.comp, command, 0,
                                     *(list(params)+[0]*7)[:7])

    def poll(self):
        now = time.monotonic()
        if now-self.last_tx > .5:
            self.m.mav.heartbeat_send(6, 8, 0, 0, 0)
            self.last_tx = now
        for _ in range(500):
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != self.sys or msg.get_srcComponent() != self.comp:
                continue
            kind = msg.get_type()
            if kind == 'LOCAL_POSITION_NED':
                # EKF NED -> ENU: (x_E, y_N, z_U).
                self.position = (msg.y, msg.x, -msg.z)
                self.velocity = (msg.vy, msg.vx, -msg.vz)
                self.updated = now
            elif kind == 'ATTITUDE':
                self.roll, self.pitch = math.degrees(msg.roll), math.degrees(msg.pitch)
                self.att_updated = now
            elif kind == 'EXTENDED_SYS_STATE':
                self.landed = msg.landed_state
                self.land_updated = now
            elif kind == 'HEARTBEAT':
                self.armed = bool(msg.base_mode & 128)
                self.offboard = ((msg.custom_mode >> 16) & 255) == 6
                self.hb_updated = now
            elif kind == 'STATUSTEXT':
                print('[PX4]', msg.text, flush=True)

    def stream(self, east, north, up):
        self.m.mav.set_position_target_local_ned_send(
            0, self.sys, self.comp, 1, 0b0000100111000111,
            0, 0, 0, north, east, -up, 0, 0, 0, 0, 0)

    def relative(self):
        return tuple(p-o for p, o in zip(self.position, self.origin))

    def fresh(self):
        now = time.monotonic()
        return (self.position is not None and now-self.updated < 1
                and now-self.hb_updated < 3 and now-self.att_updated < 1
                and now-self.land_updated < 1)


def run(height=8, hover_seconds=8, wait_seconds=8, seed=42):
    log_dir = ROOT/'kayitlar'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    log_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'BASLATILDI', 'simulator': 'PX4_SITL_Gazebo_Harmonic',
              'flight_completed': False, 'soft_landing_criteria_met': False,
              'settings': {'height_m': height, 'hover_s': hover_seconds, 'wind_seed': seed},
              'measurement': 'PX4_EKF_telemetry_not_physical_impact_measurement'}
    drone = None
    wind = Wind(log_dir, seed)
    samples = []
    airborne_seen = ground_confirmed = False
    try:
        drone = Drone()
        deadline = time.monotonic()+60
        origins = []
        while len(origins) < 20:
            drone.poll()
            if drone.fresh():
                origins.append(drone.position)
            else:
                origins.clear()
            if time.monotonic() > deadline:
                raise TimeoutError('Yerel konum, tutum ve inis telemetrisi hazir olmadi')
            time.sleep(.05)
        if drone.armed:
            raise RuntimeError('Baglanilan dron zaten ARM; yeni temiz SITL oturumu gerekli')
        drone.origin = tuple(sum(p[i] for p in origins)/len(origins) for i in range(3))
        wind.check_subscriber()
        print(f'[HAZIR] Dron gorunur durumda. Ucus {wait_seconds:.0f} sn sonra baslayacak.', flush=True)
        start = time.monotonic()
        while time.monotonic()-start < max(2, wait_seconds):
            drone.poll()
            drone.stream(0, 0, 0)
            time.sleep(.05)
        start, last_cmd = time.monotonic(), 0
        while not (drone.armed and drone.offboard):
            drone.poll()
            drone.stream(0, 0, 0)
            if time.monotonic()-last_cmd > 1:
                drone.command(176, 1, 6)
                drone.command(400, 1)
                last_cmd = time.monotonic()
            if time.monotonic()-start > 35:
                raise TimeoutError('OFFBOARD + ARM dogrulanamadi')
            time.sleep(.05)
        wind.thread.start()
        state = 'KALKIS'
        last_state = None
        epoch = last = phase_start = time.monotonic()
        last_print = 0
        stable_since = None
        ground_since = None
        last_disarm = 0
        integral = [0., 0.]
        vertical_command = 0.
        with (log_dir/'ucus.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t_s', 'asama', 'dogu_m', 'kuzey_m', 'zemine_gore_h_m',
                             'v_dogu_mps', 'v_kuzey_mps', 'v_yukari_mps',
                             'dusus_hiz_setpoint_mps', 'roll_deg', 'pitch_deg',
                             'landed_state', 'armed', 'wind_dogu_cmd_mps',
                             'wind_kuzey_cmd_mps', 'wind_yukari_cmd_mps'])
            while True:
                now = time.monotonic()
                dt, last = clamp(now-last, .01, .2), now
                drone.poll()
                if not drone.fresh():
                    raise RuntimeError('Telemetri zaman asimi; eski veriyle ucus surdurulmedi')
                if not all(math.isfinite(v) for v in (*drone.position, *drone.velocity,
                                                     drone.roll, drone.pitch)):
                    raise RuntimeError('Gecersiz sayisal telemetri')
                if wind.error:
                    raise RuntimeError('Ruzgar yayini kesildi: '+wind.error)
                if now-epoch > 6 and now-wind.published_at > 5:
                    raise RuntimeError('Taze ruzgar yayini yok')
                x, y, h = drone.relative()
                xy_error = math.hypot(x, y)
                if xy_error > 8 or h > height+4 or h < -.5:
                    raise RuntimeError('Senaryo konum siniri asildi')
                if now-epoch > 240:
                    raise TimeoutError('Ucus toplam zaman asimi')
                if h >= 2 and drone.landed in (2, 3, 4):
                    airborne_seen = True
                if state not in ('TEMAS_DOGRULAMA', 'DISARM'):
                    if not drone.armed or not drone.offboard:
                        raise RuntimeError('Beklenmedik ARM veya OFFBOARD kaybi')
                # Yatay PI + hiz sonumleme: inis merkezi kalkis noktasi.
                for i, error in enumerate((-x, -y)):
                    integral[i] = clamp(integral[i]+.12*error*dt, -.5, .5)
                vx = -.9*x + integral[0] - .25*drone.velocity[0]
                vy = -.9*y + integral[1] - .25*drone.velocity[1]
                speed = math.hypot(vx, vy)
                if speed > 1.5:
                    vx, vy = 1.5*vx/speed, 1.5*vy/speed
                if state == 'KALKIS':
                    requested_up = clamp(.9*(height-h), -.5, 1)
                    settled = abs(height-h) < .25 and abs(drone.velocity[2]) < .2 and xy_error < .5
                    stable_since = (stable_since or now) if settled else None
                    if stable_since is not None and now-stable_since >= 2:
                        state, phase_start = 'RUZGARDA_HOVER', now
                    if now-phase_start > 75:
                        raise TimeoutError('Kalkis/hedef irtifa zaman asimi')
                elif state == 'RUZGARDA_HOVER':
                    requested_up = clamp(.9*(height-h), -.5, .5)
                    if now-phase_start >= hover_seconds:
                        state = 'KONTROLLU_ALCALMA'
                else:
                    requested_up = -descent_speed(h)
                    # Temas yalnizca taze mesajlarla, once havalanmis arac icin.
                    on_ground = airborne_seen and drone.landed == 1 and h < .3 and abs(drone.velocity[2]) < .2
                    if on_ground:
                        ground_since = ground_since or now
                        state = 'TEMAS_DOGRULAMA'
                        requested_up = -.08
                        if now-ground_since >= .5:
                            ground_confirmed = True
                            state = 'DISARM'
                            if drone.armed and now-last_disarm > 1:
                                drone.command(400, 0)  # Normal disarm; force parametresi yok.
                                last_disarm = now
                    else:
                        ground_since = None
                        ground_confirmed = False
                        state = landing_stage(h)
                    if .05 <= h <= .4:
                        samples.append((now-epoch, h, -drone.velocity[2], drone.roll, drone.pitch))
                    if ground_confirmed and not drone.armed:
                        writer.writerow([now-epoch, 'DISARM_TAMAM', x, y, h,
                                         *drone.velocity, 0, drone.roll, drone.pitch,
                                         drone.landed, drone.armed, *wind.vector])
                        break
                vertical_command = slew(vertical_command, requested_up, dt)
                drone.stream(vx, vy, vertical_command)
                writer.writerow([now-epoch, state, x, y, h, *drone.velocity,
                                 -vertical_command, drone.roll, drone.pitch,
                                 drone.landed, drone.armed, *wind.vector])
                if state != last_state:
                    print(f'\n[ASAMA] {state}', flush=True)
                    last_state = state
                if now-last_print >= 1:
                    print(f'  h={h:.2f}m | dusus={-drone.velocity[2]:.2f}m/s '
                          f'| yatay_hata={xy_error:.2f}m '
                          f'| ruzgar={math.hypot(*wind.vector[:2]):.2f}m/s', flush=True)
                    f.flush()
                    last_print = now
                time.sleep(.05)
        result = evaluate(ground_confirmed, not drone.armed, samples, xy_error, airborne_seen)
        report.update(result, status='TAMAMLANDI', flight_time_s=time.monotonic()-epoch,
                      landed_state=drone.landed, disarmed=not drone.armed,
                      final_height_relative_to_start_m=h)
        print('\n[SONUC] Ucus ve inis tamamlandi.', flush=True)
        print('[SONUC] Yumusak inis olcutleri: '+('SAGLANDI' if result['soft_landing_criteria_met']
                                                else 'SAGLANMADI / YETERSIZ VERI'), flush=True)
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
        return 0 if result['soft_landing_criteria_met'] else 2
    except (Exception, KeyboardInterrupt) as exc:
        report.update(status='BASARISIZ', error=str(exc) or type(exc).__name__)
        if drone is not None and drone.armed:
            try:
                drone.command(21)  # Duz, engelsiz sahada normal NAV_LAND geri donusu.
            except Exception:
                pass
        print('[HATA]', report['error'], flush=True)
        return 1
    finally:
        wind.stop.set()
        if wind.thread.is_alive():
            wind.thread.join(timeout=4)
        (log_dir/'sonuc.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        print('[KAYIT]', log_dir, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hazirla', action='store_true', help='Yalnizca dunya/model kopyasi uret')
    parser.add_argument('--px4', type=Path, default=Path.home()/'PX4-Autopilot')
    parser.add_argument('--cikti', type=Path, default=ROOT/'uretilen')
    parser.add_argument('--irtifa', type=float, default=8)
    parser.add_argument('--hover', type=float, default=8)
    parser.add_argument('--bekleme', type=float, default=8, help='Goruntuyu izlemek icin ucus oncesi bekleme')
    parser.add_argument('--tohum', type=int, default=42)
    args = parser.parse_args()
    if not 4 <= args.irtifa <= 20 or not 2 <= args.hover <= 60 or not 0 <= args.bekleme <= 60:
        parser.error('Irtifa 4..20 m, hover 2..60 sn, bekleme 0..60 sn araliginda olmali')
    if args.hazirla:
        print('[DUNYA]', prepare(args.px4, args.cikti))
    else:
        sys.exit(run(args.irtifa, args.hover, args.bekleme, args.tohum))
