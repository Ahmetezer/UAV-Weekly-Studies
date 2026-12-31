#!/usr/bin/env python3
"""
PX4 SITL + Gazebo Harmonic: GPS (WGS84) Tabanli A -> B Otonom Quadcopter Gorevi
=================================================================================

Kullanilan Algoritmalar:
------------------------
1. Haversine Mesafe & Kuresel Kerteriz (Bearing) Algoritmasi:
   - Dunya yaricapi R = 6.371.000 m kuresel modeli uzerinde iki GPS noktasi
     (enlem, boylam) arasindaki gercek yuzey mesafesi (d) ve kuzey referansli
     yon acisi (psi / bearing) hesaplanir.

2. WGS84 -> Lokal NED (North-East-Down) Ofset Donusumu:
   - A noktasindan metre cinsinden Kuzey/Dogu ofseti verilmek istendiginde
     enlem farki dlat = north / R, boylam farki dlon = east / (R * cos(lat))
     projeksiyonu ile hedef B noktasinin GPS koordinati uretilir.

3. Kapali Dongu GPS Takip + Trapezoidal / Karekoklu Frenleme Hiz Profili:
   - Her kontrol dongusunde (20 Hz) PX4 EKF2'den gelen GLOBAL_POSITION_INT
     (lat, lon, relative_alt) verisi okunarak kalan GPS mesafesi yeniden hesaplanir.
   - Yatay hedef hiz buyuklugu:
       v_cmd = min(v_max, v_ramp(t), sqrt(2 * a_decel * d), k_p * d)
     * v_ramp(t): Kalkis sonrasi yumusak ivmelenme rampasi (ani jerk/egimi onler).
     * sqrt(2 * a_decel * d): Sabit ivmeli fiziksel frenleme egrisi; hedefe
       yaklastikca hizi dusurerek savrulmayi (overshoot) engeller.
     * k_p * d: Yakin mesafe oransal (P) sonumleme.
   - Hiz vektoru NED eksenlerine ayrilir:
       v_N = v_cmd * cos(bearing), v_E = v_cmd * sin(bearing)
   - Dikey eksende P-irtifa kontrolcusu (v_D = -clip(k_pz * (z_hedef - z_anlik)))
     ve burun yonelimi (yaw = bearing) es zamanli gonderilir.

4. MAVLink Offboard Durum Makinesi (State Machine):
   WAIT_GPS -> PRE_STREAM (1.5s) -> OFFBOARD & ARM -> TAKEOFF ->
   CRUISE_TO_B (GPS) -> HOVER_AT_B (2s) -> LAND -> DISARM
"""

import argparse
import math
import time
from pymavlink import mavutil

EARTH_RADIUS_M = 6371000.0  # Ortalama Dunya yaricapi (metre)


def haversine_distance_bearing(lat1_deg, lon1_deg, lat2_deg, lon2_deg):
    """
    Haversine & Forward Azimuth (Kerteriz) Algoritmasi.

    Girdi:
        lat1_deg, lon1_deg: Mevcut (A) GPS konumu [derece]
        lat2_deg, lon2_deg: Hedef (B) GPS konumu [derece]
    Cikti:
        dist (float): Kuresel yuzey mesafesi [metre]
        bearing (float): Kuzey=0 saat yonu pozitif hedef acisi [radyan]
    """
    lat1, lon1 = math.radians(lat1_deg), math.radians(lon1_deg)
    lat2, lon2 = math.radians(lat2_deg), math.radians(lon2_deg)
    dlat = lat2 - lat1
    dlon = lon2 - lon1

    # Haversine formulu: kucuk acilarda sayisal kararli mesafe hesabi
    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    dist = EARTH_RADIUS_M * c

    # Ileri kerteriz (forward azimuth / bearing) hesabi
    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    bearing = math.atan2(y, x)
    return dist, bearing


def offset_gps(lat_deg, lon_deg, north_m, east_m):
    """
    Yerel teget duzlem (Equirectangular) yaklasimi ile metre cinsinden
    Kuzey/Dogu yer degistirmesini hedef GPS (lat, lon) koordinatina cevirir.
    """
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))
    return lat_deg + math.degrees(dlat), lon_deg + math.degrees(dlon)


class Px4GpsController:
    """MAVLink uzerinden PX4 ile haberlesen ve GPS telemetrisini yoneten sinif."""

    def __init__(self, conn_str="udpin:0.0.0.0:14540"):
        print(f"[MAVLink] Baglaniliyor: {conn_str}", flush=True)
        self.m = mavutil.mavlink_connection(
            conn_str,
            source_system=255,
            source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER,
        )
        self.m.wait_heartbeat(timeout=60)
        print(
            f"[MAVLink] Baglanti kuruldu (sys={self.m.target_system}, comp={self.m.target_component})",
            flush=True,
        )

        self.lat = None
        self.lon = None
        self.rel_alt = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.armed = False
        self.custom_mode = None
        self._last_hb = 0.0

    def send_gcs_heartbeat(self):
        """PX4'un GCS baglanti kaybi (failsafe) tetiklememesi icin 2 Hz heartbeat gonderir."""
        now = time.monotonic()
        if now - self._last_hb >= 0.5:
            self.m.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0,
            )
            self._last_hb = now

    def poll(self):
        """Gelen MAVLink paketlerini okuyarak GPS konum/hiz ve arm durumunu gunceller."""
        self.send_gcs_heartbeat()
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            # EKF2 tarafindan filtrelenmis global GPS konumu ve yer hizlari
            if t == "GLOBAL_POSITION_INT" and msg.lat != 0:
                self.lat = msg.lat / 1e7          # 1e-7 derece -> derece
                self.lon = msg.lon / 1e7          # 1e-7 derece -> derece
                self.rel_alt = msg.relative_alt / 1000.0  # mm -> metre
                self.vx = msg.vx / 100.0          # cm/s -> m/s (Kuzey)
                self.vy = msg.vy / 100.0          # cm/s -> m/s (Dogu)
                self.vz = msg.vz / 100.0          # cm/s -> m/s (Asagi)
            elif t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode

    def wait_gps_ready(self, timeout=60.0):
        """EKF2 estimator ve GPS kilidi hazir olana kadar bekler."""
        print("[GPS] EKF2 ve GPS kilidi bekleniyor...", flush=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.poll()
            if self.lat is not None and abs(self.lat) > 0.1:
                print(
                    f"[GPS] Hazir -> A Noktasi: lat={self.lat:.6f}, lon={self.lon:.6f}, rel_alt={self.rel_alt:.2f}m",
                    flush=True,
                )
                return
            time.sleep(0.1)
        raise TimeoutError("GPS verisi zamaninda alinamadi.")

    def send_vel_ned(self, vn, ve, vd, yaw_rad):
        """
        LOCAL_NED cercevesinde hiz + yaw komutu gonderir.
        type_mask bitleri: konum (0..2), ivme (6..8) ve yaw_rate (11) maskelenir;
        yalnizca hiz (vx, vy, vz) ve yaw aktif birakilir.
        """
        type_mask = 0b0000100111000111
        self.m.mav.set_position_target_local_ned_send(
            0,
            self.m.target_system,
            self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0, 0, 0,
            vn, ve, vd,
            0, 0, 0,
            yaw_rad, 0,
        )

    def set_offboard_mode(self):
        """PX4 ucusu dis kontrol (OFFBOARD, main_mode=6) moduna alir."""
        self.m.mav.command_long_send(
            self.m.target_system,
            self.m.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            6, 0, 0, 0, 0, 0,
        )

    def arm(self, retry_timeout=25.0):
        """Offboard setpoint akisini kesmeden araci ARM eder."""
        print("[CMD] Arming (motorlar baslatiliyor)...", flush=True)
        t0 = time.monotonic()
        last_cmd = 0.0
        while time.monotonic() - t0 < retry_timeout:
            self.poll()
            if self.armed:
                print("[CMD] Armed!", flush=True)
                return
            if time.monotonic() - last_cmd > 1.0:
                self.set_offboard_mode()
                self.m.mav.command_long_send(
                    self.m.target_system,
                    self.m.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0, 1, 0, 0, 0, 0, 0, 0,
                )
                last_cmd = time.monotonic()
            self.send_vel_ned(0.0, 0.0, 0.0, 0.0)
            time.sleep(0.05)
        raise TimeoutError("Arm basarisiz oldu.")

    def land(self):
        """PX4 dahili otonom inis modunu (NAV_LAND) tetikler."""
        print("[CMD] B noktasina inis komutu (LAND) gonderiliyor...", flush=True)
        self.m.mav.command_long_send(
            self.m.target_system,
            self.m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0,
        )


def run_mission(north_m, east_m, target_alt_m, vmax_xy, accel_decel, target_lat=None, target_lon=None):
    """A noktasindan B noktasina GPS tabanli tam otonom gorevi yuruten durum makinesi."""
    ctrl = Px4GpsController()
    ctrl.wait_gps_ready()

    # A noktasi: kalkis yapilan anlik GPS koordinati
    lat_a, lon_a = ctrl.lat, ctrl.lon
    if target_lat is not None and target_lon is not None:
        lat_b, lon_b = target_lat, target_lon
    else:
        lat_b, lon_b = offset_gps(lat_a, lon_a, north_m, east_m)

    total_dist, init_bearing = haversine_distance_bearing(lat_a, lon_a, lat_b, lon_b)
    print(f"[GOREV] A ({lat_a:.6f}, {lon_a:.6f}) -> B ({lat_b:.6f}, {lon_b:.6f})", flush=True)
    print(
        f"[GOREV] Toplam mesafe: {total_dist:.1f} m | Kerteriz: {math.degrees(init_bearing):.1f} deg | Irtifa: {target_alt_m:.1f} m",
        flush=True,
    )

    # PX4 kurali: OFFBOARD gecisi oncesi setpoint akisi (>= 2 Hz, burada 20 Hz) baslamalidir
    print("[OFFBOARD] Setpoint akisi baslatiliyor...", flush=True)
    t_pre = time.monotonic()
    while time.monotonic() - t_pre < 1.5:
        ctrl.poll()
        ctrl.send_vel_ned(0.0, 0.0, 0.0, init_bearing)
        time.sleep(0.05)

    ctrl.set_offboard_mode()
    ctrl.arm()

    # ASAMA 1: P-kontrolcusu ile hedef irtifaya dikey kalkis
    print(f"[ASAMA 1] {target_alt_m:.1f} m irtifaya otonom kalkis...", flush=True)
    t_log = 0.0
    while True:
        ctrl.poll()
        err_z = target_alt_m - ctrl.rel_alt
        vd = -max(-2.5, min(2.5, 1.2 * err_z))  # NED koordinatinda yukari negatif eksendir
        ctrl.send_vel_ned(0.0, 0.0, vd, init_bearing)
        if abs(err_z) < 0.6:
            break
        if time.monotonic() - t_log > 1.5:
            print(f"  -> Irtifa: {ctrl.rel_alt:.2f} m / {target_alt_m:.1f} m", flush=True)
            t_log = time.monotonic()
        time.sleep(0.05)

    # ASAMA 2: Kapali dongu GPS takibi + Trapezoidal / Karekoklu Frenleme Hiz Profili
    print("[ASAMA 2] GPS verisiyle A -> B otonom seyir (Trapezoidal Hiz Profili)...", flush=True)
    t_log = 0.0
    t_cruise_start = time.monotonic()
    while True:
        ctrl.poll()
        # Anlik GPS konumundan hedef B'ye kalan mesafe ve yeni kerterizi guncelle
        dist, bearing = haversine_distance_bearing(ctrl.lat, ctrl.lon, lat_b, lon_b)
        speed_xy = math.hypot(ctrl.vx, ctrl.vy)

        # Varis kriteri: yatay GPS hatasi < 1.2 m ve hiz < 0.5 m/s
        if dist < 1.2 and speed_xy < 0.5:
            print(f"[ASAMA 2] B noktasina ulasildi! Kalan GPS hatasi: {dist:.2f} m", flush=True)
            break

        # 1) Kalkis ivmelenme rampasi  2) v = sqrt(2*a*d) fiziksel frenleme egrisi  3) Yakin P-sonumleme
        ramp_v = min(vmax_xy, 1.8 * (time.monotonic() - t_cruise_start + 0.3))
        brake_v = math.sqrt(2.0 * accel_decel * max(0.0, dist))
        v_cmd = min(ramp_v, brake_v, 1.4 * dist)
        if dist > 2.0:
            v_cmd = max(v_cmd, 0.8)

        # Skaler hizi Kuzey-Dogu (NED) bilesenlerine ayir ve aracin burnunu hedefe cevir
        vn = v_cmd * math.cos(bearing)
        ve = v_cmd * math.sin(bearing)
        vd = -max(-1.5, min(1.5, 1.2 * (target_alt_m - ctrl.rel_alt)))
        ctrl.send_vel_ned(vn, ve, vd, bearing)

        if time.monotonic() - t_log > 1.5:
            print(
                f"  -> GPS=({ctrl.lat:.6f}, {ctrl.lon:.6f}) | "
                f"Kalan={dist:.1f} m | Hiz={speed_xy:.2f} m/s | Alt={ctrl.rel_alt:.1f} m",
                flush=True,
            )
            t_log = time.monotonic()
        time.sleep(0.05)

    # ASAMA 3: B noktasi uzerinde 2 saniye stabilize hover (inis oncesi yatay hizi sifirlama)
    print("[ASAMA 3] B noktasinda 2 sn stabilize hover...", flush=True)
    t_hover = time.monotonic()
    while time.monotonic() - t_hover < 2.0:
        ctrl.poll()
        dist, bearing = haversine_distance_bearing(ctrl.lat, ctrl.lon, lat_b, lon_b)
        v_hold = min(1.5, 0.8 * dist)
        ctrl.send_vel_ned(
            v_hold * math.cos(bearing),
            v_hold * math.sin(bearing),
            -max(-1.0, min(1.0, 1.2 * (target_alt_m - ctrl.rel_alt))),
            init_bearing,
        )
        time.sleep(0.05)

    # ASAMA 4: B noktasinda otonom inis ve disarm bekleme
    ctrl.land()
    t_land_start = time.monotonic()
    while time.monotonic() - t_land_start < 45.0:
        ctrl.poll()
        if not ctrl.armed:
            print(
                f"[TAMAMLANDI] B noktasina otonom inis ve disarm basarili! Son GPS=({ctrl.lat:.6f}, {ctrl.lon:.6f})",
                flush=True,
            )
            return
        time.sleep(0.2)
    print("[UYARI] Inis tamamlandi ancak disarm zaman asimina ugradi.", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="PX4 GPS A->B Otonom Ucus")
    p.add_argument("--north", type=float, default=50.0, help="B noktasinin Kuzey ofseti (m)")
    p.add_argument("--east", type=float, default=35.0, help="B noktasinin Dogu ofseti (m)")
    p.add_argument("--alt", type=float, default=10.0, help="Ucus irtifasi (m)")
    p.add_argument("--vmax", type=float, default=6.0, help="Azami seyir hizi (m/s)")
    p.add_argument("--decel", type=float, default=1.5, help="Frenleme ivmesi (m/s^2)")
    p.add_argument("--lat", type=float, default=None, help="Opsiyonel B enlemi (deg)")
    p.add_argument("--lon", type=float, default=None, help="Opsiyonel B boylami (deg)")
    args = p.parse_args()

    run_mission(
        north_m=args.north,
        east_m=args.east,
        target_alt_m=args.alt,
        vmax_xy=args.vmax,
        accel_decel=args.decel,
        target_lat=args.lat,
        target_lon=args.lon,
    )
