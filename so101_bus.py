# so101_bus.py
# Low-level Schnittstelle zum SO-101 Follower-Arm.
# Enthält die Motordefinitionen sowie Hilfsfunktionen zum Verbinden,
# Lesen der Gelenkpositionen und Anfahren einer Zielpose.

import json
import threading
import time
from pathlib import Path

from lerobot.motors import Motor, MotorNormMode, MotorCalibration
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode


class JointLimitError(Exception):
    """Wird geworfen wenn ein Zielwinkel außerhalb der physikalischen Gelenkgrenzen liegt."""
    pass


# Gelenkgrenzen aus dem URDF (so101_new_calib.urdf), umgerechnet in Grad bzw. %.
# Diese Limits sind hardware-seitig durch den Mechanismus gegeben.
JOINT_LIMITS: dict[str, tuple[float, float]] = {
    "shoulder_pan":  (-110.0, 110.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex":    (-96.8,   96.8),
    "wrist_flex":    (-95.0,   95.0),
    "wrist_roll":    (-157.2, 162.8),
    "gripper":       (0.0,    100.0),
}


def check_joint_limits(target: dict[str, float]) -> None:
    """
    Prüft ob alle Zielwinkel innerhalb der physikalischen Gelenkgrenzen liegen.
    Wirft JointLimitError mit einer Liste aller Überschreitungen.
    """
    violations = []
    for name, value in target.items():
        if name not in JOINT_LIMITS:
            continue
        lo, hi = JOINT_LIMITS[name]
        if not (lo - 0.01 <= value <= hi + 0.01):
            unit = "%" if name == "gripper" else "°"
            violations.append(
                f"  {name}: {value:.1f}{unit} (erlaubt: {lo:.1f} bis {hi:.1f}{unit})"
            )
    if violations:
        raise JointLimitError(
            "Gelenkgrenzen überschritten:\n" + "\n".join(violations)
        )


# Alle 6 Gelenke des SO-101 mit ihrer Bus-ID, Motormodell und Normierungsmodus.
# DEGREES: Ausgabe/Eingabe in Grad. RANGE_0_100: Gripper in Prozent (0=zu, 100=offen).
MOTORS = {
    "shoulder_pan":  Motor(1, "sts3215", MotorNormMode.DEGREES),
    "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
    "elbow_flex":    Motor(3, "sts3215", MotorNormMode.DEGREES),
    "wrist_flex":    Motor(4, "sts3215", MotorNormMode.DEGREES),
    "wrist_roll":    Motor(5, "sts3215", MotorNormMode.DEGREES),
    "gripper":       Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
}


def load_calibration(path: str | Path) -> dict[str, MotorCalibration]:
    # Liest die vom lerobot-calibrate CLI erzeugte JSON und wandelt sie
    # in MotorCalibration-Objekte um, die der Bus zur Normierung braucht.
    with open(path) as f:
        raw = json.load(f)
    return {name: MotorCalibration(**data) for name, data in raw.items()}


def make_bus(port: str, calibration_path: str | Path) -> FeetechMotorsBus:
    # Erstellt das Bus-Objekt (noch keine Verbindung). Port z.B. "/dev/tty.usbserial-XYZ".
    calibration = load_calibration(calibration_path)
    return FeetechMotorsBus(port=port, motors=MOTORS, calibration=calibration)


def connect(bus: FeetechMotorsBus) -> None:
    # Öffnet die serielle Verbindung, initialisiert die Motorparameter
    # und schaltet alle Gelenke in den Positionsregelungsmodus.
    bus.connect()
    bus.configure_motors()
    bus.sync_write("Operating_Mode", {name: OperatingMode.POSITION.value for name in MOTORS})


def read_joint_states(bus: FeetechMotorsBus) -> dict[str, float]:
    # Liest die aktuellen Positionen aller Gelenke aus (normiert: Grad bzw. 0–100).
    return bus.sync_read("Present_Position")


def trapezoid_profile(tau: float, alpha: float) -> float:
    """
    Bildet normierte Zeit tau ∈ [0,1] auf normierte Position s ∈ [0,1] ab,
    gemäß einem symmetrischen Trapez-Geschwindigkeitsprofil.

    alpha = Anteil der Gesamtdauer für Beschleunigung (und Verzögerung).
    Beispiel: alpha=0.2 → 20% beschleunigen, 60% konstant, 20% bremsen.

    v_max wird so gewählt dass die Gesamtfläche unter dem Geschwindigkeitsprofil
    genau 1 ergibt (= vollständige Positionsänderung von 0 nach 1).
    """
    v_max = 1.0 / (1.0 - alpha)
    if tau < alpha:
        # Beschleunigungsphase: Geschwindigkeit steigt linear → Position quadratisch
        return (v_max / (2.0 * alpha)) * tau ** 2
    elif tau < 1.0 - alpha:
        # Konstantphase: Geschwindigkeit = v_max → Position linear
        return v_max * (tau - alpha / 2.0)
    else:
        # Verzögerungsphase: Geschwindigkeit fällt linear → Position quadratisch (gespiegelt)
        return 1.0 - (v_max / (2.0 * alpha)) * (1.0 - tau) ** 2

def s_curved_profile(tau: float, beta: float) -> float:
    """
    Bildet normierte Zeit tau ∈ [0,1] auf normierte Position s ∈ [0,1] ab,
    gemäß einem S-Kurven-Profil mit 7 gleich langen Phasen (Jerk-limitiert).

    beta = Dauer jeder Phase (= 1/7 bei gleichen Phasen).
    a_max = 49/8 folgt aus der Normierungsbedingung (Fläche unter v = 1).

    Phasenstruktur:
      1: Jerk +  → Beschleunigung steigt, Geschwindigkeit quadratisch (kubische Position)
      2: Jerk 0  → Beschleunigung konstant a_max, Geschwindigkeit linear
      3: Jerk −  → Beschleunigung sinkt auf 0, Geschwindigkeit erreicht v_max (S-Kurve)
      4: Jerk 0  → Konstantfahrt bei v_max
      5: Jerk −  → Verzögerung beginnt, Beschleunigung sinkt auf -a_max (Spiegel Ph. 3)
      6: Jerk 0  → Beschleunigung konstant -a_max (Spiegel Ph. 2)
      7: Jerk +  → Beschleunigung steigt zurück auf 0, Geschwindigkeit → 0 (Spiegel Ph. 1)
    """
    a_max = 49.0 / 8.0

    if tau < beta:
        # Phase 1 — Jerk +: v steigt von 0, s kubisch
        return (a_max / (6.0 * beta)) * tau ** 3

    elif tau < 2 * beta:
        # Phase 2 — Beschleunigung konstant a_max: v linear, s quadratisch
        u = tau - beta
        return (a_max * beta**2 / 6) + (a_max * beta / 2) * u + (a_max / 2) * u**2

    elif tau < 3 * beta:
        # Phase 3 — Jerk −: Beschleunigung sinkt auf 0, v erreicht v_max, s kubisch abfallend
        u = tau - 2 * beta
        return (7 * a_max * beta**2 / 6) + (3 * a_max * beta / 2) * u + (a_max / 2) * u**2 - (a_max / (6 * beta)) * u**3

    elif tau < 4 * beta:
        # Phase 4 — Konstantfahrt: v = v_max, s linear
        u = tau - 3 * beta
        return 3 * a_max * beta**2 + 2 * a_max * beta * u

    elif tau < 5 * beta:
        # Phase 5 — Jerk −: Verzögerung beginnt, Beschleunigung sinkt auf -a_max (Spiegel Ph. 1)
        u = tau - 4 * beta
        return 5 * a_max * beta**2 + 2 * a_max * beta * u - (a_max / (6 * beta)) * u**3

    elif tau < 6 * beta:
        # Phase 6 — Beschleunigung konstant -a_max: v linear fallend (Spiegel Ph. 2)
        u = tau - 5 * beta
        return (41 * a_max * beta**2 / 6) + (3 * a_max * beta / 2) * u - (a_max / 2) * u**2

    else:
        # Phase 7 — Jerk +: Beschleunigung steigt zurück auf 0, v → 0 (Spiegel Ph. 1)
        u = tau - 6 * beta
        return (47 * a_max * beta**2 / 6) + (a_max * beta / 2) * u - (a_max / 2) * u**2 + (a_max / (6 * beta)) * u**3


def move_to_pose(
    bus: FeetechMotorsBus,
    target: dict[str, float],
    duration: float,
    profile: str = "linear",
    accel_frac: float = 0.2,
    beta_frac: float = 1/7,
    record: bool = False,
) -> dict | None:
    """
    PTP-Controller: fährt alle Gelenke gleichzeitig von ihrer aktuellen
    Position zur Zielpose (kein kartesisches LIN — TCP macht eine Kurve).

    Args:
        profile:    "linear"    → konstante Geschwindigkeit (Standard)
                    "trapezoid" → Beschleunigen, Konstantfahrt, Bremsen
        accel_frac: Anteil der Dauer für Beschleunigung/Verzögerung (nur trapezoid).
                    0.2 = 20% beschleunigen, 60% konstant, 20% bremsen.
        record:     Wenn True, werden alle kommandierten Positionen mit Zeitstempel
                    gesammelt und als dict zurückgegeben (für plot_movement()).

    Returns:
        dict mit "time" und "positions" wenn record=True, sonst None.
    """
    # Sicherheitscheck: Zielwinkel gegen URDF-Limits prüfen bevor ein Befehl gesendet wird
    check_joint_limits(target)

    # Aktuelle Gelenkpositionen als Startpunkt der Interpolation auslesen
    current = read_joint_states(bus)

    # Gesamtanzahl der Schritte: 100 Hz × Sekunden (mind. 1 Schritt)
    steps = max(1, int(duration * 100))

    if record:
        # Phasengrenzen als tau-Werte (0–1) für den Plot speichern
        if profile == "trapezoid":
            phase_boundaries = [accel_frac, 1.0 - accel_frac]
        elif profile == "s-curve":
            phase_boundaries = [beta_frac * k for k in range(1, 7)]
        else:
            phase_boundaries = []
        log = {"time": [], "positions": {name: [] for name in target},
               "phase_boundaries": phase_boundaries}
    else:
        log = None
    t0 = time.time()

    for i in range(1, steps + 1):
        # Normierte Zeit tau: läuft von 1/steps bis 1.0
        tau = i / steps

        # Normierte Position s: linear oder trapezoid
        if profile == "trapezoid":
            s = trapezoid_profile(tau, accel_frac)
        elif profile == "s-curve":
            s = s_curved_profile(tau, beta_frac)
        else:
            s = tau

        # Für jedes Gelenk: Interpolation zwischen Start und Ziel anhand von s
        # → alle Gelenke kommen gleichzeitig am Ziel an (synchrones PTP)
        interpolated = {
            name: current[name] + s * (target[name] - current[name])
            for name in target
        }

        # Zwischenzielposition sofort an alle Motoren schicken (normalize=True:
        # Eingabe in Grad/Prozent, Bus rechnet intern in Encoder-Ticks um)
        bus.sync_write("Goal_Position", interpolated, normalize=True)

        # Tatsächliche Zeit und kommandierte Positionen aufzeichnen (nur wenn record=True)
        if log is not None:
            log["time"].append(time.time() - t0)
            for name, val in interpolated.items():
                log["positions"][name].append(val)

        # 10 ms warten → 100 Hz Loop
        time.sleep(0.01)

    return log
