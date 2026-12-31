"""Sadece matematik: yumusak inis profili, hiz sinirlayici ve sonuc olcutleri.

Bu modul PX4/Gazebo gerektirmeden test edilebilir. Yukseklik kalkis zeminine
gore metre; dusus hizi pozitif ve m/s cinsindendir.
"""
import math


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


def descent_speed(height):
    """4 m ustunde 0.8; 1 m'de 0.3; 0.25 m altinda 0.12 m/s.

    Parcalar dogrusal ve sureklidir. Zemine temas icin sifir yerine cok
    dusuk pozitif hiz korunur; motor kesme karari yukseklikle verilmez.
    """
    if not math.isfinite(height):
        raise ValueError('Gecersiz yukseklik')
    if height >= 4:
        return 0.8
    if height >= 1:
        return 0.3 + (height-1) * (0.8-0.3)/3
    if height >= 0.25:
        return 0.12 + (height-0.25) * (0.3-0.12)/0.75
    return 0.12


def slew(previous, requested, dt, acceleration=0.35):
    """Dikey hiz setpoint'inin degisimini ivme siniriyla yumusatir."""
    if dt <= 0 or acceleration <= 0:
        raise ValueError('dt ve ivme pozitif olmali')
    delta = acceleration * min(dt, 0.2)
    return previous + clamp(requested-previous, -delta, delta)


def landing_stage(height):
    if height > 4:
        return 'KONTROLLU_ALCALMA'
    if height > 1:
        return 'YAVASLAYAN_ALCALMA'
    if height > 0.25:
        return 'YERE_YAKLASMA'
    return 'SON_YAKLASMA'


def evaluate(landed, disarmed, samples, final_xy_error, airborne_seen):
    """Basariyi komuttan degil taze telemetri ve olculen yaklasmadan uretir.

    samples: inis sirasinda 0.05 <= h <= 0.40 m araliginda alinan
    (t, yukseklik, asagi_hiz, roll_deg, pitch_deg) ornekleri.
    Bu hizlar carpma aninin gercek hizi/ivmesi degildir.
    """
    peak_down = max((max(0, row[2]) for row in samples), default=None)
    peak_tilt = max((max(abs(row[3]), abs(row[4])) for row in samples), default=None)
    span = samples[-1][0]-samples[0][0] if len(samples) > 1 else 0
    measured = len(samples) >= 5 and span >= 0.2
    completed = bool(landed and disarmed and airborne_seen)
    soft = bool(completed and measured and peak_down <= 0.35
                and peak_tilt <= 15 and final_xy_error <= 1)
    return dict(flight_completed=completed, soft_landing_criteria_met=soft,
                near_ground_data_sufficient=measured,
                near_ground_max_descent_mps=peak_down,
                near_ground_max_roll_or_pitch_deg=peak_tilt,
                final_xy_error_m=final_xy_error,
                limits={'near_ground_descent_mps': 0.35,
                        'roll_or_pitch_deg': 15, 'final_xy_error_m': 1.0})
