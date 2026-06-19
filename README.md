# SO-101 Follower Arm – Python Steuerung

Minimales Python-Projekt zur direkten Ansteuerung des **LeRobot SO-101 Follower-Arms** über USB.
Kein ROS, kein Docker. Nutzt `lerobot` als pip-Paket.

---

## Projektstruktur

```
Code/
├── .venv/                    # Python 3.11 venv
├── calibration_files/
│   └── follower-1.json       # Kalibrierung (einmalig via CLI erstellt)
├── so101.urdf                # Original-URDF des SO-101 (Referenz, mit Mesh-Referenzen)
├── so101_kin.urdf            # Mesh-freie URDF-Version für den IK-Solver
├── so101_bus.py              # Bus-Layer: Verbindung, Lesen, Bewegen
├── kinematics.py             # IK-Solver: TCP-Position → Gelenkwinkel
├── main.py                   # CLI-Einstiegspunkt
└── SETUP.md                  # Schritt-für-Schritt Inbetriebnahme-Anleitung
```

---

## Schnellstart

```bash
source .venv/bin/activate
python main.py joints                           # Gelenkwinkel-Modus
python main.py tcp --x 0.20 --y 0.0 --z 0.25  # TCP-Modus via IK
```

---

## Dateien im Detail

### `so101_bus.py` — Bus-Layer

Direkte Schnittstelle zu den Feetech-Motoren über den seriellen Bus.

| Funktion / Klasse | Beschreibung |
|---|---|
| `make_bus(port, calibration_path)` | Erstellt das Bus-Objekt (noch keine Verbindung) |
| `connect(bus)` | Öffnet USB-Verbindung, konfiguriert Motoren, setzt Positions-Modus |
| `read_joint_states(bus)` | Liest aktuelle Gelenkwinkel aller 6 Joints (Grad / %) |
| `move_to_pose(bus, target, duration)` | PTP-Bewegung zu einer Zielpose |
| `check_joint_limits(target)` | Prüft Zielwinkel gegen URDF-Limits, wirft `JointLimitError` |
| `JointLimitError` | Exception bei Überschreitung der physikalischen Gelenkgrenzen |

**Joint-Limit-Check:** `move_to_pose` prüft vor jeder Bewegung alle Zielwinkel gegen die URDF-Limits. Bei Überschreitung wird `JointLimitError` geworfen und **kein** Motorbefehl gesendet. Das gilt für beide Modi (joints und tcp).

| Joint | Min | Max |
|---|---|---|
| shoulder_pan | -110.0° | +110.0° |
| shoulder_lift | -100.0° | +100.0° |
| elbow_flex | -96.8° | +96.8° |
| wrist_flex | -95.0° | +95.0° |
| wrist_roll | -157.2° | +162.8° |
| gripper | 0% | 100% |

**`move_to_pose` Funktionsweise (PTP):**
Interpoliert linear im **Joint Space** mit 50 Hz. Alle Gelenke starten und enden gleichzeitig. Der TCP macht dabei eine Kurve im Raum (kein kartesisches LIN). Alle 20ms wird ein neuer `Goal_Position`-Befehl an die Motoren gesendet — diese kommen nie zum Stillstand zwischen den Schritten, daher ruckelfreie Bewegung.

**Motorenkonfiguration:**

| Joint | ID | Norm-Mode |
|---|---|---|
| shoulder_pan | 1 | DEGREES |
| shoulder_lift | 2 | DEGREES |
| elbow_flex | 3 | DEGREES |
| wrist_flex | 4 | DEGREES |
| wrist_roll | 5 | DEGREES |
| gripper | 6 | RANGE_0_100 |

---

### `kinematics.py` — Inverse Kinematics

Berechnet Gelenkwinkel für eine gewünschte TCP-Position im kartesischen Raum.
Nutzt den **placo**-Solver mit dem mesh-freien URDF (`so101_kin.urdf`).

| Klasse/Funktion | Beschreibung |
|---|---|
| `Kinematics(urdf_path, iterations)` | Lädt URDF, initialisiert Solver. Einmalig erstellen. |
| `kin.solve_ik(x, y, z, ...)` | TCP-Ziel → Gelenkwinkel-Dict |
| `kin.forward_kinematics(joint_states)` | Gelenkwinkel → TCP-Position (zum Verifizieren) |
| `WorkspaceError` | Exception wenn Ziel außerhalb des Arbeitsraums |

**IK-Funktionsweise:**
Der placo-Solver iteriert 200× und minimiert den Abstand zwischen gewünschter und tatsächlicher TCP-Position. Nach dem Lösen wird per Vorwärtskinematik (FK) geprüft ob das Ziel erreicht wurde. Überschreitet der Fehler die Toleranz (default: 5 mm), wird `WorkspaceError` geworfen.

**Warum FK-Check statt Joint-Limit-Check:**
Placo gibt immer gültige Gelenkwinkel zurück (innerhalb der Limits). Bei unerreichbaren Positionen konvergiert der Solver zur "nächstmöglichen" Konfiguration — ohne Fehler. Nur der Vergleich `FK(IK(Ziel))` vs. `Ziel` verrät ob die Position wirklich erreicht wurde.

**Ungefährer Arbeitsraum** (experimentell ermittelt):
- x: 0.10 – 0.35 m (nach vorne)
- y: –0.15 – 0.15 m (seitlich)
- z: 0.05 – 0.35 m (Höhe)
- Werte abhängig von der Kombination — Grenzbereiche können `WorkspaceError` auslösen

---

### `main.py` — CLI

Zwei Modi über Subcommands:

```bash
# Modus 1: Vordefinierte Gelenkwinkel-Posen (Joint Space)
python main.py joints

# Modus 2: Kartesisches TCP-Ziel (Task Space via IK)
python main.py tcp --x 0.20 --y 0.0 --z 0.25
python main.py tcp --x 0.20 --y 0.0 --z 0.25 --gripper 100

# Hilfe
python main.py --help
python main.py tcp --help
```

Bei nicht erreichbarer Position gibt der `tcp`-Modus eine klare Fehlermeldung und bewegt den Arm **nicht**.

---

## Architektur

```
main.py
  ├── so101_bus.py    ← Bus-Layer (Hardware-nah, unverändert bleiben)
  │     move_to_pose(bus, joint_angles_dict, duration)
  │
  └── kinematics.py  ← IK-Layer (Hardware-unabhängig)
        solve_ik(x, y, z) → joint_angles_dict
```

Die beiden Layer sind vollständig entkoppelt. `so101_bus.py` weiß nichts von IK. `kinematics.py` weiß nichts vom Bus. `main.py` verbindet beide.

---

## Einrichtung

Vollständige Schritt-für-Schritt-Anleitung (venv, Port finden, Kalibrierung): siehe [SETUP.md](SETUP.md).

**Kurzversion:**
```bash
# Python 3.11 venv erstellen (einmalig)
python3.11 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install 'lerobot[feetech]' 'lerobot[kinematics]'

# Kalibrierung (einmalig, Arm angeschlossen)
lerobot-calibrate --robot.type=so101_follower --robot.port=<PORT> --robot.id=follower-1
cp ~/.cache/huggingface/lerobot/calibration/follower-1.json calibration_files/

# Port in main.py anpassen, dann starten
python main.py tcp --x 0.20 --y 0.0 --z 0.25
```
