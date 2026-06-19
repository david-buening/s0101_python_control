# main.py
# Einstiegspunkt für die SO-101 Steuerung.
# Zwei Modi wählbar per CLI:
#   python main.py joints  → vordefinierte Gelenkwinkel-Posen
#   python main.py tcp     → TCP-Waypoints via Inverse Kinematics (hier unten definieren)

import argparse
import time
from so101_bus import make_bus, connect, read_joint_states, move_to_pose, JointLimitError
from kinematics import Kinematics, WorkspaceError
from plot_profile import plot_movement

def mode_joints(bus):
    ...
    move_to_pose(bus, POSE_HOME, duration=2.0)
    log = move_to_pose(bus, POSE_EXTENDED, duration=3.0, profile="trapezoid", record=True)
    move_to_pose(bus, POSE_HOME, duration=2.0)
    plot_movement(log, title="HOME → EXTENDED")   # ← opens after the arm finishes
    input("\nEnter drücken zum Trennen...")


PORT        = "/dev/tty.usbmodem5B140321911"   # <-- anpassen nach SETUP.md Schritt 2
CALIBRATION = "calibration_files/follower-1.json"

# --- Gelenkwinkel-Posen (für "joints"-Modus) ---

POSE_HOME = {
    "shoulder_pan":  -10.0,
    "shoulder_lift": -100.0,
    "elbow_flex":    96.0,
    "wrist_flex":    -95.0,
    "wrist_roll":    0.5,
    "gripper":       1.5,
}

POSE_EXTENDED = {
    "shoulder_pan":   30.0,
    "shoulder_lift": -40.0,
    "elbow_flex":     60.0,
    "wrist_flex":     20.0,
    "wrist_roll":      0.0,
    "gripper":        80.0,
}

# --- TCP-Waypoints (für "tcp"-Modus) ---
# Format pro Eintrag: (x, y, z, gripper%)
# x/y/z in Metern relativ zur Roboterbasis. Beliebig viele Punkte möglich.

TCP_WAYPOINTS = [
    (0.20, 0.0,  0.25, 1.5),
    (0.45, 0.0, 0.25, 1.5)
]


def mode_joints(bus):
    """Fährt vordefinierte Gelenkwinkel-Posen an (PTP, Joint Space)."""
    print("Modus: Gelenkwinkel")
    print("Aktuelle Position:", read_joint_states(bus))

    try:
        print("\nFahre zu POSE_HOME...")
        move_to_pose(bus, POSE_HOME, duration=2.0)

        print("Fahre zu POSE_EXTENDED...")
        log = move_to_pose(bus, POSE_EXTENDED, duration=3.0, profile="s-curve", record=True)

        print("Zurück zu POSE_HOME...")
        move_to_pose(bus, POSE_HOME, duration=2.0)

        plot_movement(log, title="HOME → EXTENDED")   # ← opens after the arm finishes
        input("\nPosition wird gehalten. Enter drücken zum Trennen...")
    except JointLimitError as e:
        print(f"\nFEHLER: {e}")
        print("Bewegung abgebrochen — Arm bleibt in aktueller Position.")


def mode_tcp(bus):
    """Fährt alle TCP_WAYPOINTS sequenziell an (IK → PTP, Task Space)."""
    print(f"Modus: TCP  →  {len(TCP_WAYPOINTS)} Waypoint(s)")

    kin = Kinematics()

    print("\nFahre zu POSE_HOME...")
    move_to_pose(bus, POSE_HOME, duration=2.0)
    time.sleep(1)

    for i, (x, y, z, gripper) in enumerate(TCP_WAYPOINTS):
        print(f"\nWaypoint {i + 1}/{len(TCP_WAYPOINTS)}: x={x}  y={y}  z={z}  gripper={gripper}%")

        # Aktuelle Gelenkwinkel als Startschätzung → wählt nächste Konfiguration
        current = read_joint_states(bus)

        try:
            joints = kin.solve_ik(x, y, z, current_joints=current, gripper=gripper)
        except WorkspaceError as e:
            print(f"  FEHLER: {e}")
            print("  Waypoint übersprungen.")
            continue

        print("  IK:", {k: f"{v:.1f}°" for k, v in joints.items()})
        log = move_to_pose(bus, joints, duration=2.0, profile="s-curve", record = True)
        time.sleep(1)

    print("\nAlle Waypoints abgefahren. Zurück zu POSE_HOME...")
    move_to_pose(bus, POSE_HOME, duration=2.0)
    plot_movement(log, title="HOME → EXTENDED", smooth_window=20)   # ← opens after the arm finishes
    input("\nPosition wird gehalten. Enter drücken zum Trennen...")


def main():
    parser = argparse.ArgumentParser(description="SO-101 Follower Arm Steuerung")
    subparsers = parser.add_subparsers(dest="mode", required=True)

    subparsers.add_parser("joints", help="Vordefinierte Gelenkwinkel-Posen anfahren")
    subparsers.add_parser("tcp",    help="TCP-Waypoints aus TCP_WAYPOINTS anfahren")

    args = parser.parse_args()

    bus = make_bus(PORT, CALIBRATION)
    try:
        connect(bus)

        if args.mode == "joints":
            mode_joints(bus)
        elif args.mode == "tcp":
            mode_tcp(bus)

        print("\nFertig.")
    finally:
        bus.disconnect()


if __name__ == "__main__":
    main()