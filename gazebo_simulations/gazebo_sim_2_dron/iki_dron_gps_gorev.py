#!/usr/bin/env python3
"""
PX4 SITL + Gazebo Harmonic: Iki Dronlu Telemetri Paylasimli GPS (A -> B) Otonom Formasyon Ucusu
==================================================================================================

Kullanilan Algoritmalar:
------------------------
1. Paylasimli Telemetri Veri Yolu (Shared Telemetry Bus):
   - Dron 1 (Lider, MAVLink UDP 14540) ve Dron 2 (Takipci, MAVLink UDP 14541)
     anlik GLOBAL_POSITION_INT (lat, lon, relative_alt, vx, vy, vz) ve HEARTBEAT
     verilerini ortak bir telemetri havuzunda paylasir.
   - Her iki dron birbirinin konum ve hiz telemetrisine dogrudan erisir.

2. Haversine Mesafe & Kuresel Kerteriz (Bearing) + WGS84 <-> NED Donusumu:
   - Dunya yaricapi R = 6.371.000 m kuresel modeli uzerinde A/mevcut GPS noktasindan
     B GPS noktasina kalan mesafe (d) ve yon acisi (bearing) 20 Hz ile hesaplanir.

3. Lider Kontrolcusu: Trapezoidal / Karekoklu Frenleme + Telemetri Hiz Modülasyonu:
   - Dron 1, B noktasina v_cmd = min(v_max, v_rampa(t), sqrt(2 * a_fren * d), 1.4 * d)
     profiliyle savrulmadan ilerler.
   - Telemetri Geri Beslemesi: Eger iki dron arasi mesafe d_12, izin verilen ust sinira
     (d_max) yaklasirsa Lider hizini oransal olarak dusurerek takipciden kopmayi onler.

4. Takipci Kontrolcusu: Lider-Takipci Sanal Ofset + Ileri Beslemeli (Feedforward)
   Yay-Sonumleyici + Yapay Potansiyel Alan (APF) Carpisma Onleme:
   - Hedef Konum: Liderin anlik GPS konumuna sabit formasyon ofseti (d_ref = 6.0 m)
     eklenerek Dron 2'nin dinamik GPS hedefi uretilir.
   - Feedforward + P Kontrol:
       v_takip = v_lider + k_p * e_formasyon
     Liderin anlik hiz vektoru (vx_1, vy_1) ileri besleme olarak eklendigi icin
     Dron 2 gecikmesiz bicimde liderle es zamanli hizlanir ve yavaslar.
   - Yapay Potansiyel Alan (Repulsive APF):
     Iki dron arasi mesafe d_12 < d_min (4.0 m) altina duserse liderden uzaklastirici
     itici hiz vektoru uygulanarak carpismalar engellenir ve mesafe [d_min, d_max]
     araliginda tutulur.

5. Durum Makinesi (State Machine):
   WAIT_BOTH_GPS -> PRE_STREAM -> OFFBOARD & ARM (2 Dron) ->
   PARALLEL_TAKEOFF -> FORMATION_CRUISE (A -> B) -> HOVER -> PARALLEL_LAND -> DISARM
"""

import argparse
import math
import time
from pymavlink import mavutil

EARTH_RADIUS_M = 6371000.0  # Ortalama Dunya yaricapi (metre)


def haversine_distance_bearing(lat1_deg, lon1_deg, lat2_deg, lon2_deg):
    """
    Haversine formulu ve ileri kerteriz (forward azimuth) hesabi.
    Donus: (mesafe_metre, kerteriz_radyan [Kuzey=0, saat yonu pozitif])
    """
    lat1, lon1 = math.radians(lat1_deg), math.radians(lon1_deg)
    lat2, lon2 = math.radians(lat2_deg), math.radians(lon2_deg)
    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    dist = EARTH_RADIUS_M * c

    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    bearing = math.atan2(y, x)
    return dist, bearing


def offset_gps(lat_deg, lon_deg, north_m, east_m):
    """Baslangic GPS koordinatindan Kuzey/Dogu metre ofseti ile hedef GPS (lat, lon) uretir."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))
    return lat_deg + math.degrees(dlat), lon_deg + math.degrees(dlon)


def clip_vec(vn, ve, max_speed):
    """2B yatay hiz vektorunu maksimum hiz sinirina olcekler."""
    mag = math.hypot(vn, ve)
    if mag > max_speed and mag > 1e-6:
        s = max_speed / mag
        return vn * s, ve * s
    return vn, ve


class DroneTelemetry:
    """Iki dron arasinda paylasilan anlik telemetri veri yapisi."""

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
    """Tek bir PX4 dronuna MAVLink baglantisi saglayan ve telemetrisini paylasan dugum."""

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
        # Ilk heartbeat'in gelmesini bekle
        self.m.wait_heartbeat(timeout=90)
        self.target_system = expected_sysid or self.m.target_system
        self.target_component = 1
        print(f"[{name}] Baglandi (sysid={self.target_system})", flush=True)
        self._last_hb = 0.0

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
        """MAVLink mesajlarini okur ve paylasimli telemetri nesnesini gunceller."""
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
        """LOCAL_NED hiz + yaw hedefi gonderir."""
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


def wait_both_gps(d1, d2, timeout=90.0):
    """Her iki dronun EKF2 + GPS kilidinin hazir olmasini bekler."""
    print("[GPS] Her iki dronun GPS kilidi bekleniyor...", flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        d1.poll()
        d2.poll()
        if d1.telemetry.ready() and d2.telemetry.ready():
            dist12, brg12 = haversine_distance_bearing(
                d1.telemetry.lat, d1.telemetry.lon,
                d2.telemetry.lat, d2.telemetry.lon,
            )
            print(
                f"[GPS] Dron-1 A=({d1.telemetry.lat:.6f}, {d1.telemetry.lon:.6f}) | "
                f"Dron-2=({d2.telemetry.lat:.6f}, {d2.telemetry.lon:.6f}) | "
                f"Baslangic Mesafesi={dist12:.2f} m",
                flush=True,
            )
            return dist12, brg12
        time.sleep(0.1)
    raise TimeoutError("Dronlardan birinin GPS verisi zamaninda alinamadi.")


def arm_both_offboard(d1, d2, yaw_rad, timeout=30.0):
    """Iki drona da setpoint akisi baslatip es zamanli OFFBOARD + ARM uygular."""
    print("[OFFBOARD] Setpoint on-akisi baslatiliyor (20 Hz)...", flush=True)
    t_pre = time.monotonic()
    while time.monotonic() - t_pre < 1.5:
        d1.poll()
        d2.poll()
        d1.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        d2.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        time.sleep(0.05)

    print("[CMD] Her iki dron OFFBOARD modunda ARM ediliyor...", flush=True)
    t0 = time.monotonic()
    last_cmd = 0.0
    while time.monotonic() - t0 < timeout:
        d1.poll()
        d2.poll()
        if d1.telemetry.armed and d2.telemetry.armed:
            print("[CMD] Iki dron da ARM edildi!", flush=True)
            return
        if time.monotonic() - last_cmd > 1.0:
            if not d1.telemetry.armed:
                d1.set_offboard_mode()
                d1.send_arm()
            if not d2.telemetry.armed:
                d2.set_offboard_mode()
                d2.send_arm()
            last_cmd = time.monotonic()
        d1.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        d2.send_vel_ned(0.0, 0.0, 0.0, yaw_rad)
        time.sleep(0.05)
    raise TimeoutError("Iki dron ayni anda ARM edilemedi.")


def compute_follower_velocity(t_leader, t_follower, form_n, form_e, d_min, target_alt, vmax_follower):
    """
    Telemetri Paylasimli Takipci Algoritmasi:
    1) Liderin anlik GPS'ine formasyon ofseti (form_n, form_e) eklenerek hedef GPS hesaplanir.
    2) Feedforward (lider hizi) + Oransal (P) konum hatasi ile formasyon hizi uretilir.
    3) Yapay Potansiyel Alan (APF): d_12 < d_min ise carpisma onleyici itici hiz eklenir.
    """
    # Sanal formasyon hedef noktasi
    lat_sp, lon_sp = offset_gps(t_leader.lat, t_leader.lon, form_n, form_e)
    err_dist, err_brg = haversine_distance_bearing(
        t_follower.lat, t_follower.lon, lat_sp, lon_sp
    )

    # 1) Feedforward (liderin anlik hiz telemetrisi) + P formasyon kontrolu
    kp_form = 1.15
    v_form_mag = min(vmax_follower, kp_form * err_dist)
    vn_cmd = t_leader.vx + v_form_mag * math.cos(err_brg)
    ve_cmd = t_leader.vy + v_form_mag * math.sin(err_brg)

    # 2) Yapay Potansiyel Alan (Repulsive APF) - d_12 < d_min altinda itici guc
    d12, brg_1_to_2 = haversine_distance_bearing(
        t_leader.lat, t_leader.lon, t_follower.lat, t_follower.lon
    )
    if d12 < d_min:
        rep_gain = 14.0
        v_rep = min(3.5, rep_gain * ((1.0 / max(d12, 0.5)) - (1.0 / d_min)))
        vn_cmd += v_rep * math.cos(brg_1_to_2)
        ve_cmd += v_rep * math.sin(brg_1_to_2)

    vn_cmd, ve_cmd = clip_vec(vn_cmd, ve_cmd, vmax_follower)
    vd_cmd = -max(-1.8, min(1.8, 1.2 * (target_alt - t_follower.rel_alt)))
    return vn_cmd, ve_cmd, vd_cmd, d12, err_dist


def run_dual_mission(north_m, east_m, target_alt, d_ref, d_min, d_max, vmax_leader, decel, target_lat=None, target_lon=None):
    # Iki dronun MAVLink portlarina baglan (instance 0 -> 14540, instance 1 -> 14541)
    d1 = Px4DroneNode("Dron-1(Lider)", "udpin:0.0.0.0:14540", expected_sysid=1)
    d2 = Px4DroneNode("Dron-2(Takipci)", "udpin:0.0.0.0:14541", expected_sysid=2)

    _, init_brg_12 = wait_both_gps(d1, d2)

    # Baslangic spawn acisi boyunca d_ref mesafesini formasyon vektoru olarak kullan
    form_n = d_ref * math.cos(init_brg_12)
    form_e = d_ref * math.sin(init_brg_12)

    lat_a, lon_a = d1.telemetry.lat, d1.telemetry.lon
    if target_lat is not None and target_lon is not None:
        lat_b, lon_b = target_lat, target_lon
    else:
        lat_b, lon_b = offset_gps(lat_a, lon_a, north_m, east_m)

    total_dist, init_bearing = haversine_distance_bearing(lat_a, lon_a, lat_b, lon_b)
    print(
        f"[GOREV] A ({lat_a:.6f}, {lon_a:.6f}) -> B ({lat_b:.6f}, {lon_b:.6f}) | "
        f"Mesafe={total_dist:.1f} m | Formasyon Araligi=[{d_min:.1f}, {d_max:.1f}] m (hedef={d_ref:.1f} m)",
        flush=True,
    )

    arm_both_offboard(d1, d2, init_bearing)

    # ASAMA 1: Iki dronun ayni anda guvenli aralikla dikey kalkisi
    print(f"[ASAMA 1] Her iki dron {target_alt:.1f} m irtifaya kalkiyor...", flush=True)
    t_log = 0.0
    while True:
        d1.poll()
        d2.poll()
        err_z1 = target_alt - d1.telemetry.rel_alt
        err_z2 = target_alt - d2.telemetry.rel_alt
        vd1 = -max(-2.2, min(2.2, 1.2 * err_z1))

        # Kalkis sirasinda da Dron 2 lider telemetrisine bakarak mesafe araligini korur
        vn2, ve2, vd2, d12, _ = compute_follower_velocity(
            d1.telemetry, d2.telemetry, form_n, form_e, d_min, target_alt, vmax_leader * 0.6
        )
        d1.send_vel_ned(0.0, 0.0, vd1, init_bearing)
        d2.send_vel_ned(vn2 * 0.5, ve2 * 0.5, vd2, init_bearing)

        if abs(err_z1) < 0.6 and abs(err_z2) < 0.6:
            break
        if time.monotonic() - t_log > 1.5:
            print(
                f"  -> Alt1={d1.telemetry.rel_alt:.1f}m, Alt2={d2.telemetry.rel_alt:.1f}m | Mesafe d12={d12:.2f}m",
                flush=True,
            )
            t_log = time.monotonic()
        time.sleep(0.05)

    # ASAMA 2: Telemetri paylasimli A -> B formasyon seyri
    print("[ASAMA 2] Telemetri paylasimli A -> B GPS seyri basladi...", flush=True)
    t_log = 0.0
    t_cruise = time.monotonic()
    vmax_follower = vmax_leader + 2.0  # Takipci geri kalirsa yetisebilmesi icin +2 m/s pay

    while True:
        d1.poll()
        d2.poll()

        # Lider -> B noktasi mesafe ve kerteriz
        dist_b, brg_b = haversine_distance_bearing(
            d1.telemetry.lat, d1.telemetry.lon, lat_b, lon_b
        )
        spd1 = math.hypot(d1.telemetry.vx, d1.telemetry.vy)

        # Takipci kontrolu (Lider telemetrisi uzerinden)
        vn2, ve2, vd2, d12, err_form = compute_follower_velocity(
            d1.telemetry, d2.telemetry, form_n, form_e, d_min, target_alt, vmax_follower
        )

        # Lider varis ve formasyon kontrolu
        if dist_b < 1.3 and spd1 < 0.5 and err_form < 2.0:
            print(
                f"[ASAMA 2] B noktasina ulasildi! Lider hatasi={dist_b:.2f}m, Dron arasi mesafe={d12:.2f}m",
                flush=True,
            )
            break

        # Lider trapezoidal + karekoklu frenleme profili
        ramp_v = min(vmax_leader, 1.6 * (time.monotonic() - t_cruise + 0.3))
        brake_v = math.sqrt(2.0 * decel * max(0.0, dist_b))
        v1_cmd = min(ramp_v, brake_v, 1.4 * dist_b)
        if dist_b > 2.0:
            v1_cmd = max(v1_cmd, 0.8)

        # Karsilikli telemetri korumasi: Dron-2 geride kalirsa (d12 > d_max - 0.5) Lider yavaslar
        if d12 > (d_max - 0.5):
            scale = max(0.25, 1.0 - 0.45 * (d12 - (d_max - 0.5)))
            v1_cmd *= scale

        vn1 = v1_cmd * math.cos(brg_b)
        ve1 = v1_cmd * math.sin(brg_b)
        vd1 = -max(-1.5, min(1.5, 1.2 * (target_alt - d1.telemetry.rel_alt)))

        d1.send_vel_ned(vn1, ve1, vd1, brg_b)
        d2.send_vel_ned(vn2, ve2, vd2, brg_b)

        if time.monotonic() - t_log > 1.5:
            print(
                f"  -> Kalan_B={dist_b:.1f}m | Hiz1={spd1:.2f}m/s | "
                f"d12={d12:.2f}m (aralik [{d_min:.1f},{d_max:.1f}]) | FormHata={err_form:.2f}m",
                flush=True,
            )
            t_log = time.monotonic()
        time.sleep(0.05)

    # ASAMA 3: B noktasinda 2.5 sn stabilize formasyon hover
    print("[ASAMA 3] B noktasinda 2.5 sn formasyon hover...", flush=True)
    t_hover = time.monotonic()
    while time.monotonic() - t_hover < 2.5:
        d1.poll()
        d2.poll()
        dist_b, brg_b = haversine_distance_bearing(
            d1.telemetry.lat, d1.telemetry.lon, lat_b, lon_b
        )
        v1_hold = min(1.5, 0.8 * dist_b)
        d1.send_vel_ned(
            v1_hold * math.cos(brg_b),
            v1_hold * math.sin(brg_b),
            -max(-1.0, min(1.0, 1.2 * (target_alt - d1.telemetry.rel_alt))),
            init_bearing,
        )
        vn2, ve2, vd2, _, _ = compute_follower_velocity(
            d1.telemetry, d2.telemetry, form_n, form_e, d_min, target_alt, vmax_follower
        )
        d2.send_vel_ned(vn2, ve2, vd2, init_bearing)
        time.sleep(0.05)

    # ASAMA 4: Iki dronun guvenli ayrik pozisyonda paralel inisi
    d1.land()
    d2.land()
    t_land = time.monotonic()
    while time.monotonic() - t_land < 45.0:
        d1.poll()
        d2.poll()
        if not d1.telemetry.armed and not d2.telemetry.armed:
            final_d12, _ = haversine_distance_bearing(
                d1.telemetry.lat, d1.telemetry.lon,
                d2.telemetry.lat, d2.telemetry.lon,
            )
            print(
                f"[TAMAMLANDI] Iki dron da B noktasina basariyla indi! "
                f"Son aralarindaki mesafe d12={final_d12:.2f} m",
                flush=True,
            )
            return
        time.sleep(0.2)
    print("[UYARI] Inis tamamlandi ancak disarm zaman asimina ugradi.", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Iki Dronlu Telemetri Paylasimli GPS A->B Formasyon Ucusu")
    p.add_argument("--north", type=float, default=55.0, help="B noktasinin Kuzey ofseti (m)")
    p.add_argument("--east", type=float, default=40.0, help="B noktasinin Dogu ofseti (m)")
    p.add_argument("--alt", type=float, default=10.0, help="Ucus irtifasi (m)")
    p.add_argument("--dref", type=float, default=6.0, help="Hedef formasyon mesafesi (m)")
    p.add_argument("--dmin", type=float, default=4.0, help="Minimum guvenli mesafe (m)")
    p.add_argument("--dmax", type=float, default=8.0, help="Maksimum formasyon mesafesi (m)")
    p.add_argument("--vmax", type=float, default=5.0, help="Lider azami seyir hizi (m/s)")
    p.add_argument("--decel", type=float, default=1.4, help="Frenleme ivmesi (m/s^2)")
    p.add_argument("--lat", type=float, default=None, help="Opsiyonel B enlemi (deg)")
    p.add_argument("--lon", type=float, default=None, help="Opsiyonel B boylami (deg)")
    args = p.parse_args()

    run_dual_mission(
        north_m=args.north,
        east_m=args.east,
        target_alt=args.alt,
        d_ref=args.dref,
        d_min=args.dmin,
        d_max=args.dmax,
        vmax_leader=args.vmax,
        decel=args.decel,
        target_lat=args.lat,
        target_lon=args.lon,
    )
