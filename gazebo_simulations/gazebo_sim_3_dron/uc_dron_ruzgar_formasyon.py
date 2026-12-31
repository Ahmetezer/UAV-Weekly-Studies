#!/usr/bin/env python3
"""
PX4 SITL + Gazebo Harmonic: Ruzgarli Havada 3 Dronlu Telemetri Paylasimli
Formasyon Gecisli (Ucgen -> Dikey Ust Uste -> Yatay Yan Yana) GPS A->B Gorevi
================================================================================

Kullanilan Algoritmalar:
------------------------
1. Paylasimli 3B Telemetri Veri Yolu (Shared Telemetry Pool):
   - 3 adet PX4 quadcopter (MAVLink UDP 14540, 14541, 14542; sysid=1,2,3)
     anlik GLOBAL_POSITION_INT (lat, lon, relative_alt, vx, vy, vz) verilerini
     ortak bir havuzda 20 Hz ile paylasir.
   - Her dron diger iki dronun konum ve hizina eriserek carpismasiz hareket eder.

2. Ruzgar Modeli: Weibull + Ornstein-Uhlenbeck (Dryden Tarzi Stokastik Turbulan)
   - Ortalama ruzgar hizi Weibull dagilimi (k=2.0 Rayleigh, olcek lambda=5.5 m/s)
     temel alinarak secilir; anlik ruzgar vektoru ise Ornstein-Uhlenbeck
     (Gauss-Markov) stokastik sureci ile zamanda surekli ve fiziksel olarak
     korelasyonlu bicimde evrilir:
       dw = -((w - w_mean) / tau) * dt + sigma * sqrt(2 / tau) * dW
   - Uretilen 3B ruzgar vektoru gz topic (/world/default/wind) uzerinden
     Gazebo Harmonic fizik motoruna canli yayinlanir (x500 GenericMotorModel
     bu ruzgara dogrudan aerodinamik tepki verir).

3. Sanal Lider + PI-Feedforward Formasyon Kontrolcusu (Ruzgar Telafili):
   - Referans nokta A'dan B'ye sabit/trapezoidal seyir hiziyla ilerler.
   - Her dron i icin:
       v_i = v_ref + Kp * e_konum_i + Ki * integral(e_konum_i) + v_APF_i
     * v_ref: Sanal liderin ileri besleme (feedforward) hizi.
     * Ki * integral(e): Ruzgar suruklemesini sifirlayan anti-windup integral terimi.
     * v_APF_i: 3B Yapay Potansiyel Alan (3D Repulsive APF); herhangi iki dron
       arasi 3B mesafe d_ij < d_min (3.5 m) oldugunda itici hiz vektoru uygular.
   - Ayrica herhangi bir dron hedefinden cok geride kalirsa sanal lider hizini
     kisarak (telemetri senkronizasyonu) formasyonun dagilmasini onler.

4. Carpisma Onleyici Cok Fazli Formasyon Gecisleri (Hareket Halindeyken):
   - Faz 1 (UCGEN): Yatay ucgen formasyonda A->B yonunde seyir.
   - Faz 2a -> 2b (DIKEY UST USTE): Once irtifa katmanlarina ayrilma (17m, 11.5m, 6m),
     ardindan hareket devam ederken yatayda ust uste hizalanma.
   - Faz 3a -> 3b (YATAY YAN YANA): Once kerterize dik eksende yatay acilma (-6m, 0m, +6m),
     ardindan ayni irtifaya (10m) gelerek yan yana B noktasina varis ve paralel inis.
"""

import argparse
import math
import random
import subprocess
import time
from pymavlink import mavutil

EARTH_RADIUS_M = 6371000.0


def haversine_distance_bearing(lat1_deg, lon1_deg, lat2_deg, lon2_deg):
    """WGS84 iki GPS noktasi arasi mesafe (m) ve ileri kerteriz (rad, Kuzey=0) hesaplar."""
    lat1, lon1 = math.radians(lat1_deg), math.radians(lon1_deg)
    lat2, lon2 = math.radians(lat2_deg), math.radians(lon2_deg)
    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    dist = EARTH_RADIUS_M * c

    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return dist, math.atan2(y, x)


def gps_delta_ned(lat1_deg, lon1_deg, alt1_m, lat2_deg, lon2_deg, alt2_m):
    """1. noktadan 2. noktaya lokal NED fark vektorunu (dN, dE, dD) metre cinsinden dondurur."""
    d_n = math.radians(lat2_deg - lat1_deg) * EARTH_RADIUS_M
    mean_lat = math.radians(0.5 * (lat1_deg + lat2_deg))
    d_e = math.radians(lon2_deg - lon1_deg) * EARTH_RADIUS_M * math.cos(mean_lat)
    d_d = -(alt2_m - alt1_m)  # NED: yukari negatif
    return d_n, d_e, d_d


def offset_gps(lat_deg, lon_deg, north_m, east_m):
    """Baslangic GPS konumundan Kuzey/Dogu metre ofseti ile hedef GPS (lat, lon) uretir."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))
    return lat_deg + math.degrees(dlat), lon_deg + math.degrees(dlon)


def clip_vec3(vx, vy, vz, vmax_xy, vmax_z):
    """Yatay ve dikey hiz bilesenlerini guvenli sinirlara kirpar."""
    mag_xy = math.hypot(vx, vy)
    if mag_xy > vmax_xy and mag_xy > 1e-6:
        s = vmax_xy / mag_xy
        vx *= s
        vy *= s
    vz = max(-vmax_z, min(vmax_z, vz))
    return vx, vy, vz


class StochasticWindGenerator:
    """
    Weibull + Ornstein-Uhlenbeck (Dryden Tarzi) Stokastik Ruzgar Ureteci.
    Gazebo'nun /world/default/wind topic'ine canli gz.msgs.Wind yayinlar.
    """

    def __init__(self, scale_mps=5.5, shape_k=2.0, wind_dir_deg=115.0, sigma_turb=1.6, tau=3.0, enabled=True):
        self.enabled = enabled
        self.tau = tau
        self.sigma_turb = sigma_turb
        # Weibull dagilimindan ortalama baz ruzgar hizi ornekle (sinirli aralikta)
        raw_w = random.weibullvariate(scale_mps, shape_k)
        base_speed = max(3.5, min(7.5, raw_w))
        rad = math.radians(wind_dir_deg)
        # Gazebo ENU eksenleri (x=Dogu, y=Kuzey, z=Yukari)
        self.mean_x = base_speed * math.sin(rad)
        self.mean_y = base_speed * math.cos(rad)
        self.mean_z = 0.0
        self.wx, self.wy, self.wz = self.mean_x, self.mean_y, self.mean_z
        self._last_pub = 0.0
        self._last_step = time.monotonic()
        print(
            f"[RUZGAR] Weibull+OU modeli: baz_hiz={base_speed:.2f} m/s, yon={wind_dir_deg:.0f} deg, "
            f"turbulans_sigma={sigma_turb:.2f} m/s",
            flush=True,
        )

    def step_and_publish(self):
        """OU sureci adimi atar ve her 0.5 sn'de bir Gazebo wind topic'ini gunceller."""
        if not self.enabled:
            return
        now = time.monotonic()
        dt = max(0.01, min(1.0, now - self._last_step))
        self._last_step = now

        # Ornstein-Uhlenbeck guncellemesi: ortalama etrafinda fiziksel turbulans
        decay = math.exp(-dt / self.tau)
        diff_std = self.sigma_turb * math.sqrt(max(0.0, 1.0 - decay * decay))
        self.wx = self.mean_x + (self.wx - self.mean_x) * decay + random.gauss(0.0, diff_std)
        self.wy = self.mean_y + (self.wy - self.mean_y) * decay + random.gauss(0.0, diff_std)
        self.wz = self.mean_z + (self.wz - self.mean_z) * decay + random.gauss(0.0, diff_std * 0.25)

        if now - self._last_pub >= 0.5:
            payload = f"linear_velocity: {{x: {self.wx:.2f}, y: {self.wy:.2f}, z: {self.wz:.2f}}}"
            subprocess.Popen(
                ["gz", "topic", "-t", "/world/default/wind", "-m", "gz.msgs.Wind", "-p", payload],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self._last_pub = now

    def speed(self):
        return math.hypot(self.wx, self.wy)


class DroneTelemetry:
    """Dronlar arasi paylasimli 3B GPS ve hiz telemetri durumu."""

    def __init__(self, name):
        self.name = name
        self.lat = None
        self.lon = None
        self.rel_alt = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.armed = False

    def ready(self):
        return self.lat is not None and abs(self.lat) > 0.1


class Px4DroneNode:
    """Tek bir PX4 dronuna baglanan, telemetri paylasan ve ruzgar-telafili PI+APF kontrol uygulayan dugum."""

    def __init__(self, name, conn_str, expected_sysid):
        self.name = name
        self.expected_sysid = expected_sysid
        self.telemetry = DroneTelemetry(name)
        print(f"[{name}] MAVLink baglantisi bekleniyor: {conn_str}", flush=True)
        self.m = mavutil.mavlink_connection(
            conn_str,
            source_system=255,
            source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER,
        )
        self.m.wait_heartbeat(timeout=90)
        self.target_system = expected_sysid or self.m.target_system
        self.target_component = 1
        print(f"[{name}] Baglandi (sysid={self.target_system})", flush=True)
        self._last_hb = 0.0
        # Ruzgara karsi integral terimi (anti-windup ile)
        self.int_n = 0.0
        self.int_e = 0.0
        self.int_d = 0.0

    def send_gcs_heartbeat(self):
        now = time.monotonic()
        if now - self._last_hb >= 0.5:
            self.m.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0,
            )
            self._last_hb = now

    def poll(self):
        self.send_gcs_heartbeat()
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT" and msg.lat != 0:
                self.telemetry.lat = msg.lat / 1e7
                self.telemetry.lon = msg.lon / 1e7
                self.telemetry.rel_alt = msg.relative_alt / 1000.0
                self.telemetry.vx = msg.vx / 100.0
                self.telemetry.vy = msg.vy / 100.0
                self.telemetry.vz = msg.vz / 100.0
            elif t == "HEARTBEAT" and msg.get_srcSystem() == self.target_system:
                self.telemetry.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )

    def send_vel_ned(self, vn, ve, vd, yaw_rad):
        type_mask = 0b0000100111000111
        self.m.mav.set_position_target_local_ned_send(
            0,
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0, 0, 0,
            vn, ve, vd,
            0, 0, 0,
            yaw_rad, 0,
        )

    def set_offboard_mode(self):
        self.m.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            6, 0, 0, 0, 0, 0,
        )

    def send_arm(self):
        self.m.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0,
        )

    def land(self):
        print(f"[{self.name}] Inis komutu (NAV_LAND) gonderiliyor...", flush=True)
        self.m.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    def compute_control(
        self,
        target_lat,
        target_lon,
        target_alt,
        ff_vn,
        ff_ve,
        all_drones,
        d_min,
        dt,
        vmax_xy=6.5,
        vmax_z=2.5,
    ):
        """
        Ruzgar Telafili PI + Feedforward + 3B Yapay Potansiyel Alan (APF) Kontrolcusu.
        Tum dronlar paylasimli telemetri havuzundan birbirinin konumunu okur.
        """
        e_n, e_e, e_d = gps_delta_ned(
            self.telemetry.lat, self.telemetry.lon, self.telemetry.rel_alt,
            target_lat, target_lon, target_alt,
        )
        form_err = math.sqrt(e_n * e_n + e_e * e_e + e_d * e_d)

        # Anti-windup integral (ruzgarin kalici itme etkisini telafi eder)
        ki_xy, ki_z = 0.18, 0.15
        self.int_n = max(-2.5, min(2.5, self.int_n + ki_xy * e_n * dt))
        self.int_e = max(-2.5, min(2.5, self.int_e + ki_xy * e_e * dt))
        self.int_d = max(-1.2, min(1.2, self.int_d + ki_z * e_d * dt))

        kp_xy, kp_z = 1.15, 1.35
        vn = ff_vn + kp_xy * e_n + self.int_n
        ve = ff_ve + kp_xy * e_e + self.int_e
        vd = kp_z * e_d + self.int_d

        # 3B Yapay Potansiyel Alan (Repulsive APF): diger dronlarla min 3B mesafeyi korur
        min_pair_dist = 999.0
        for other in all_drones:
            if other is self:
                continue
            dn, de, dd = gps_delta_ned(
                other.telemetry.lat, other.telemetry.lon, other.telemetry.rel_alt,
                self.telemetry.lat, self.telemetry.lon, self.telemetry.rel_alt,
            )
            dist3 = math.sqrt(dn * dn + de * de + dd * dd)
            min_pair_dist = min(min_pair_dist, dist3)
            if dist3 < d_min and dist3 > 0.1:
                rep_gain = 12.0
                rep_mag = min(3.5, rep_gain * ((1.0 / dist3) - (1.0 / d_min)))
                vn += rep_mag * (dn / dist3)
                ve += rep_mag * (de / dist3)
                vd += rep_mag * (dd / dist3)

        vn, ve, vd = clip_vec3(vn, ve, vd, vmax_xy, vmax_z)
        return vn, ve, vd, form_err, min_pair_dist


def wait_all_gps(drones, timeout=90.0):
    """3 dronun da EKF2 + GPS kilidinin hazir olmasini bekler."""
    print("[GPS] 3 dronun GPS kilidi bekleniyor...", flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        for d in drones:
            d.poll()
        if all(d.telemetry.ready() for d in drones):
            for d in drones:
                print(
                    f"[GPS] {d.name}: lat={d.telemetry.lat:.6f}, lon={d.telemetry.lon:.6f}, alt={d.telemetry.rel_alt:.2f}m",
                    flush=True,
                )
            return
        time.sleep(0.1)
    raise TimeoutError("Dronlardan birinin GPS verisi zamaninda alinamadi.")


def arm_all_offboard(drones, yaw_rad, timeout=35.0):
    """3 drona 20 Hz setpoint akisi baslatip es zamanli OFFBOARD + ARM uygular."""
    print("[OFFBOARD] 3 dron icin setpoint on-akisi baslatiliyor...", flush=True)
    t_pre = time.monotonic()
    while time.monotonic() - t_pre < 1.5:
        for d in drones:
            d.poll()
            d.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        time.sleep(0.05)

    print("[CMD] 3 dron OFFBOARD modunda ARM ediliyor...", flush=True)
    t0 = time.monotonic()
    last_cmd = 0.0
    while time.monotonic() - t0 < timeout:
        for d in drones:
            d.poll()
        if all(d.telemetry.armed for d in drones):
            print("[CMD] 3 dronun tamami ARM edildi!", flush=True)
            return
        if time.monotonic() - last_cmd > 1.0:
            for d in drones:
                if not d.telemetry.armed:
                    d.set_offboard_mode()
                    d.send_arm()
            last_cmd = time.monotonic()
        for d in drones:
            d.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        time.sleep(0.05)
    raise TimeoutError("3 dron ayni anda ARM edilemedi.")


def formation_offsets_in_path_frame(bearing, forward_m, right_m):
    """
    Ucus kerterizi (bearing) ekseninde verilen (ileri, sag) formasyon ofsetlerini
    (Kuzey, Dogu) metre bilesenlerine dondurur.
    """
    u_fn, u_fe = math.cos(bearing), math.sin(bearing)     # Ileri birim vektor
    u_rn, u_re = -math.sin(bearing), math.cos(bearing)    # Sag (dik) birim vektor
    return forward_m * u_fn + right_m * u_rn, forward_m * u_fe + right_m * u_re


def run_three_drone_mission(north_m, east_m, d_min, cruise_speed, wind_scale, wind_dir):
    d1 = Px4DroneNode("Dron-1", "udpin:0.0.0.0:14540", expected_sysid=1)
    d2 = Px4DroneNode("Dron-2", "udpin:0.0.0.0:14541", expected_sysid=2)
    d3 = Px4DroneNode("Dron-3", "udpin:0.0.0.0:14542", expected_sysid=3)
    drones = [d1, d2, d3]

    wait_all_gps(drones)
    wind = StochasticWindGenerator(scale_mps=wind_scale, wind_dir_deg=wind_dir)

    lat_a, lon_a = d1.telemetry.lat, d1.telemetry.lon
    lat_b, lon_b = offset_gps(lat_a, lon_a, north_m, east_m)
    total_dist, brg = haversine_distance_bearing(lat_a, lon_a, lat_b, lon_b)

    print(
        f"[GOREV] A ({lat_a:.6f}, {lon_a:.6f}) -> B ({lat_b:.6f}, {lon_b:.6f}) | "
        f"Mesafe={total_dist:.1f} m | Kerteriz={math.degrees(brg):.1f} deg | d_min={d_min:.1f} m",
        flush=True,
    )

    arm_all_offboard(drones, brg)

    # ASAMA 0: Kalkis (baslangic noktalarinda 10 m irtifaya yukselme)
    print("[ASAMA 0] 3 dron guvenli kalkis yapiyor...", flush=True)
    init_pos = [(d.telemetry.lat, d.telemetry.lon) for d in drones]
    t_log = 0.0
    while True:
        wind.step_and_publish()
        for d in drones:
            d.poll()
        done_takeoff = True
        min_d = 999.0
        for idx, d in enumerate(drones):
            vn, ve, vd, _, pd = d.compute_control(
                init_pos[idx][0], init_pos[idx][1], 11.0, 0.0, 0.0, drones, d_min, 0.05
            )
            min_d = min(min_d, pd)
            d.send_vel_ned(vn, ve, vd, brg)
            if abs(11.0 - d.telemetry.rel_alt) > 0.7:
                done_takeoff = False
        if done_takeoff:
            break
        if time.monotonic() - t_log > 1.5:
            alts = ", ".join(f"{d.telemetry.rel_alt:.1f}m" for d in drones)
            print(f"  -> Irtifalar=[{alts}] | MinMesafe={min_d:.2f}m | Ruzgar={wind.speed():.1f}m/s", flush=True)
            t_log = time.monotonic()
        time.sleep(0.05)

    # Sanal Lider hareketli formasyon fazlari:
    # (faz_adi, sure_sn, v_ileri, [(ileri_m, sag_m, alt_m) x 3])
    # - Faz 1: UCGEN formasyonu (z=12m, kenarlar ~7.8-10m)
    # - Faz 2a: Hareket ederken DIKEY KATMANLARA AYRILMA (z=17m, 11.5m, 6m -> 5.5m dikey aralik)
    # - Faz 2b: Hareket ederken DIKEY UST USTE formasyon (ayni yatay konum, z=17m / 11.5m / 6m)
    # - Faz 3a: Hareket ederken YATAY ACILMA (once yan yana acil, dikey aralik hala korunuyor)
    # - Faz 3b: Hareket ederken YATAY YAN YANA formasyon (ayni z=10m, aralarinda 6m yatay aralik)
    phases = [
        ("FAZ 1: UCGEN FORMASYON (A->B)",               10.0, cruise_speed, [(0.0, 0.0, 12.0), (-6.0, -5.0, 12.0), (-6.0, 5.0, 12.0)]),
        ("FAZ 2a: DIKEY KATMAN AYRIMI (HAREKETLI)",      6.0, cruise_speed * 0.75, [(0.0, 0.0, 17.0), (-6.0, -5.0, 11.5), (-6.0, 5.0, 6.0)]),
        ("FAZ 2b: DIKEY UST USTE FORMASYON (HAREKETLI)", 9.0, cruise_speed * 0.85, [(0.0, 0.0, 17.0), (0.0, 0.0, 11.5), (0.0, 0.0, 6.0)]),
        ("FAZ 3a: YATAY ACILMA (HAREKETLI)",             6.0, cruise_speed * 0.75, [(0.0, 0.0, 17.0), (0.0, -6.0, 11.5), (0.0, 6.0, 6.0)]),
        ("FAZ 3b: YATAY YAN YANA FORMASYON (B'YE VARIS)", 9.0, cruise_speed * 0.85, [(0.0, 0.0, 10.0), (0.0, -6.0, 10.0), (0.0, 6.0, 10.0)]),
    ]

    ref_lat, ref_lon = lat_a, lon_a
    last_t = time.monotonic()

    for phase_name, duration, v_nom, slots in phases:
        print(f"\n[{phase_name}] Sure={duration:.0f}s | Ruzgar altinda gecis...", flush=True)
        t_phase = time.monotonic()
        t_log = 0.0

        while time.monotonic() - t_phase < duration:
            now = time.monotonic()
            dt = max(0.01, min(0.2, now - last_t))
            last_t = now

            wind.step_and_publish()
            for d in drones:
                d.poll()

            # Sanal lider B noktasina kalan mesafe
            rem_b, brg_b = haversine_distance_bearing(ref_lat, ref_lon, lat_b, lon_b)

            # Telemetri senkronizasyonu: her dronun mevcut formasyon hatasina bak,
            # biri ruzgarda cok geride kalirsa sanal lider hizini yavaslat
            max_err = 0.0
            cmds = []
            # Sanal lider hizi (B'ye yakinsa dur)
            v_ref = 0.0 if rem_b < 1.0 else min(v_nom, 1.2 * rem_b)
            ff_vn = v_ref * math.cos(brg_b)
            ff_ve = v_ref * math.sin(brg_b)

            for idx, d in enumerate(drones):
                fwd_m, rgt_m, tgt_alt = slots[idx]
                off_n, off_e = formation_offsets_in_path_frame(brg, fwd_m, rgt_m)
                t_lat, t_lon = offset_gps(ref_lat, ref_lon, off_n, off_e)
                vn, ve, vd, f_err, p_dist = d.compute_control(
                    t_lat, t_lon, tgt_alt, ff_vn, ff_ve, drones, d_min, dt
                )
                max_err = max(max_err, f_err)
                cmds.append((vn, ve, vd, p_dist))

            # Eger bir dron ruzgarda formasyondan >4.5m saptiysa sanal lider ilerlemesini kis
            speed_scale = 1.0 if max_err < 4.5 else max(0.25, 1.0 - 0.2 * (max_err - 4.5))
            step_m = v_ref * speed_scale * dt
            if rem_b >= 1.0 and step_m > 0.0:
                ref_lat, ref_lon = offset_gps(
                    ref_lat, ref_lon, step_m * math.cos(brg_b), step_m * math.sin(brg_b)
                )

            min_sep = min(c[3] for c in cmds)
            for idx, d in enumerate(drones):
                d.send_vel_ned(cmds[idx][0], cmds[idx][1], cmds[idx][2], brg)

            if now - t_log > 1.8:
                alts = "/".join(f"{d.telemetry.rel_alt:.1f}" for d in drones)
                print(
                    f"  -> Kalan_B={rem_b:.1f}m | Alt={alts}m | MinMesafe_3B={min_sep:.2f}m | "
                    f"MaxFormHata={max_err:.2f}m | Ruzgar={wind.speed():.1f}m/s",
                    flush=True,
                )
                t_log = now
            time.sleep(0.05)

    # ASAMA 4: B noktasinda yan yana stabilize hover (2.5 sn) ve paralel inis
    print("\n[ASAMA 4] B noktasinda yatay yan yana stabilize hover ve inis...", flush=True)
    t_hover = time.monotonic()
    last_t = t_hover
    final_slots = phases[-1][3]
    while time.monotonic() - t_hover < 2.5:
        now = time.monotonic()
        dt = max(0.01, min(0.2, now - last_t))
        last_t = now
        wind.step_and_publish()
        for d in drones:
            d.poll()
        for idx, d in enumerate(drones):
            fwd_m, rgt_m, tgt_alt = final_slots[idx]
            off_n, off_e = formation_offsets_in_path_frame(brg, fwd_m, rgt_m)
            t_lat, t_lon = offset_gps(ref_lat, ref_lon, off_n, off_e)
            vn, ve, vd, _, _ = d.compute_control(t_lat, t_lon, tgt_alt, 0.0, 0.0, drones, d_min, dt)
            d.send_vel_ned(vn, ve, vd, brg)
        time.sleep(0.05)

    for d in drones:
        d.land()

    t_land = time.monotonic()
    while time.monotonic() - t_land < 50.0:
        wind.step_and_publish()
        for d in drones:
            d.poll()
        if all(not d.telemetry.armed for d in drones):
            print("[TAMAMLANDI] 3 dron da ruzgarli havada tum formasyonlari tamamlayip B noktasina indi!", flush=True)
            return
        time.sleep(0.2)
    print("[UYARI] Inis tamamlandi ancak disarm zaman asimina ugradi.", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Ruzgarli Havada 3 Dronlu Formasyon Gecisli GPS Ucus")
    p.add_argument("--north", type=float, default=95.0, help="B noktasinin Kuzey ofseti (m)")
    p.add_argument("--east", type=float, default=55.0, help="B noktasinin Dogu ofseti (m)")
    p.add_argument("--dmin", type=float, default=3.5, help="Minimum 3B guvenli mesafe (m)")
    p.add_argument("--speed", type=float, default=3.2, help="Sanal lider seyir hizi (m/s)")
    p.add_argument("--wind-scale", type=float, default=5.5, help="Weibull ruzgar olcegi (m/s)")
    p.add_argument("--wind-dir", type=float, default=115.0, help="Ruzgar yonu (derece)")
    args = p.parse_args()

    run_three_drone_mission(
        north_m=args.north,
        east_m=args.east,
        d_min=args.dmin,
        cruise_speed=args.speed,
        wind_scale=args.wind_scale,
        wind_dir=args.wind_dir,
    )
