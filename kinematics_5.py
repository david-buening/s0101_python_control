# kinematics.py
# Inverse Kinematics für den SO-101 Follower-Arm via placo.
#
# Architektur: vollständig unabhängig vom Bus-Layer.
# Kinematics.solve_ik() gibt ein dict mit Gelenkwinkeln zurück, das direkt an
# move_to_pose() aus so101_bus.py übergeben werden kann.
#
# Warum direkt placo statt lerobot.model.kinematics:
# RobotKinematics ruft solve() nur einmal auf — für Echtzeit-Loops ok,
# für One-Shot-IK reichen die Ergebnisse nicht. Wir rufen solve()
# mehrfach auf bis der Solver konvergiert (0mm Fehler).

import numpy as np
import placo
from pathlib import Path

# Die 5 Arm-Joints die den TCP positionieren (Gripper ist kein Positionier-DOF)
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]

# TCP-Frame wie im URDF definiert
TCP_FRAME = "gripper_frame_link"


class WorkspaceError(Exception):
    """
    Wird geworfen wenn eine IK-Zielposition außerhalb des erreichbaren Arbeitsraums liegt.

    Funktionsweise: placo wirft selbst keinen Fehler — er konvergiert zur
    "nächstmöglichen" Lösung und gibt immer gültige Gelenkwinkel zurück.
    Wir erkennen Unerreichbarkeit durch einen FK-Gegenkontroll-Vergleich:
    Nach dem Lösen wird die tatsächliche TCP-Position per Vorwärtskinematik
    berechnet und mit dem Ziel verglichen. Überschreitet der Fehler die
    Toleranz, wird diese Exception geworfen.
    """
    pass


class Kinematics:
    """
    Wrapper um den placo IK-Solver für den SO-101.
    Einmalig erstellen, dann solve_ik() beliebig oft aufrufen.
    """

    def __init__(self, urdf_path: str | Path = "so101_kin.urdf", iterations: int = 200):
        # iterations: wie oft solve() pro IK-Berechnung aufgerufen wird.
        # 200 reicht für ~0mm Fehler bei erreichbaren Positionen.
        self.robot = placo.RobotWrapper(str(urdf_path))
        self.solver = placo.KinematicsSolver(self.robot)
        self.solver.mask_fbase(True)  # Basis fixieren
        self.iterations = iterations

        # Frame-Task: TCP soll Zieltransformation erreichen (nur Position, keine Orientierung)
        self._tip = self.solver.add_frame_task(TCP_FRAME, np.eye(6))
        self._tip.configure(TCP_FRAME, "soft", 1.0, 0.0)  # orientation_weight=0 → frei

    def solve_ik(
        self,
        x: float,
        y: float,
        z: float,
        rx: float = 0.0,
        ry: float = 0.0,
        current_joints: dict[str, float] | None = None,
        gripper: float = 50.0,
        tolerance: float = 0.005,
    ) -> dict[str, float]:
        """
        Berechnet Gelenkwinkel für eine gewünschte TCP-Position.

        Args:
            x, y, z:        Zielposition des TCP in Metern (Roboter-Basiskoordinaten).
            current_joints: Aktuelle Gelenkwinkel als dict (von read_joint_states()).
                            Als Startschätzung → wählt die "nächste" Konfiguration
                            und verhindert Sprünge beim Aneinanderreihen von Posen.
            gripper:        Gripper-Position in % (0=zu, 100=offen), nicht von IK berechnet.
            tolerance:      Max. erlaubter Positions-Fehler in Metern (default: 5 mm).
                            Bei Überschreitung wird WorkspaceError geworfen.

        Returns:
            dict[str, float] mit allen 6 Joints in Grad/% — direkt übergebar an move_to_pose().

        Raises:
            WorkspaceError: wenn die Zielposition nicht innerhalb der Toleranz erreichbar ist.
        """
        # Ziel-Transformationsmatrix: nur Position, Orientierung bleibt Einheitsmatrix (frei)
        target = np.eye(6)

        target[:5, 5] = [x, y, z, rx, ry]
        print(target)
        self._tip.T_world_frame = target

        # Startschätzung setzen: aktuelle Gelenkwinkel oder Nullstellung
        q0 = {name: 0.0 for name in ARM_JOINTS}
        if current_joints is not None:
            q0.update({k: v for k, v in current_joints.items() if k in ARM_JOINTS})

        for name, angle_deg in q0.items():
            self.robot.set_joint(name, np.radians(angle_deg))
        self.robot.update_kinematics()

        # Iterativ lösen bis Konvergenz
        for _ in range(self.iterations):
            self.solver.solve(True)
            self.robot.update_kinematics()

        # Workspace-Check: FK auf die Lösung, Positions-Fehler messen.
        # Placo wirft bei unerreichbaren Positionen keinen Fehler —
        # er liefert immer die "nächstmögliche" gültige Konfiguration.
        # Wir erkennen Unerreichbarkeit durch diesen Vergleich.
        T_actual = self.robot.get_T_world_frame(TCP_FRAME)
        pos_error = float(np.linalg.norm(T_actual[:5, 5] - np.array([x, y, z, rx, ry])))
        if pos_error > tolerance:
            raise WorkspaceError(
                f"Position nicht erreichbar — Fehler: {pos_error * 1000:.1f} mm "
                f"(Toleranz: {tolerance * 1000:.0f} mm, "
                f"Ziel: x={x:.3f} y={y:.3f} z={z:.3f} rx={rx:.3f} ry={ry:.3f})"
            )

        result = {name: float(np.degrees(self.robot.get_joint(name))) for name in ARM_JOINTS}
        result["gripper"] = gripper
        return result

    def forward_kinematics(self, joint_states: dict[str, float]) -> np.ndarray:
        """
        Berechnet TCP-Position aus Gelenkwinkeln (Vorwärtskinematik).
        Nützlich zum Verifizieren: FK(IK(target)) sollte ≈ target ergeben.

        Returns:
            4x4 Transformationsmatrix. TCP-Position: matrix[:3, 3]
        """
        for name in ARM_JOINTS:
            self.robot.set_joint(name, np.radians(joint_states.get(name, 0.0)))
        self.robot.update_kinematics()
        return self.robot.get_T_world_frame(TCP_FRAME)
