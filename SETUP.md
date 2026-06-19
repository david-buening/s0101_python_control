# SO-101 Follower – Setup & Inbetriebnahme

## Voraussetzungen (bereits erledigt)

- [x] Python 3.11 via Homebrew installiert
- [x] venv erstellt unter `.venv/`
- [x] `lerobot[feetech]` und `lerobot[kinematics]` installiert
- [x] `so101_bus.py`, `kinematics.py`, `main.py` geschrieben
- [x] `so101_kin.urdf` vorhanden

---

## Wenn der Roboter angeschlossen wird — Checkliste

### Schritt 1: venv aktivieren

```bash
cd "/Users/davidbuening/Desktop/Studium/Master/SoSe 26/Programming and Simulation of Robotic Systems/Code"
source .venv/bin/activate
```

Prompt beginnt danach mit `(.venv)`.

---

### Schritt 2: USB-Port finden

```bash
ls /dev/tty.usb* /dev/cu.usb* 2>/dev/null
```

Typische Ausgabe: `/dev/tty.usbserial-FT9A1B2C`

> Tipp: Befehl einmal **ohne** Arm ausführen, dann **mit** — der neue Eintrag ist der richtige Port.

---

### Schritt 3: Port in main.py eintragen

Zeile 11 in `main.py` anpassen:

```python
PORT = "/dev/tty.usbserial-XXXXXXXX"   # ← deinen Port eintragen
```

---

### Schritt 4: Kalibrierung (nur beim ersten Mal)

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/cu.usbmodem5B140321911 --robot.id=follower-1
```

Das CLI führt interaktiv durch die Kalibrierung (Arm per Hand in Positionen bringen).  
Danach JSON in den Projektordner kopieren:

```bash
cp ~/.cache/huggingface/lerobot/calibration/robots/so_follower/follower-1.json calibration_files/
```

> Bei abweichendem Speicherpfad: `find ~ -name "follower-1.json" 2>/dev/null`

Wenn `calibration_files/follower-1.json` bereits existiert → Schritt überspringen.

---

### Schritt 5: Arm steuern

**Modus A — Gelenkwinkel direkt (Joint Space):**

```bash
python main.py joints
```

Fährt `POSE_HOME` → `POSE_EXTENDED` → `POSE_HOME`.  
Eigene Posen: Winkelwerte in `main.py` unter `POSE_HOME` / `POSE_EXTENDED` anpassen.

---

**Modus B — TCP-Position via Inverse Kinematics (Task Space):**

```bash
python main.py tcp --x 0.20 --y 0.0 --z 0.25
```

Koordinaten in **Metern**, relativ zur Roboterbasis:
- `x` = nach vorne (0.10 – 0.35 m sinnvoll)
- `y` = seitlich (–0.15 – 0.15 m sinnvoll)
- `z` = Höhe (0.05 – 0.35 m sinnvoll)

Optional: Gripper-Öffnung angeben (0 = zu, 100 = offen, Standard: 50):

```bash
python main.py tcp --x 0.20 --y 0.0 --z 0.25 --gripper 100
```

Bei nicht erreichbarer Position erscheint eine Fehlermeldung — der Arm bewegt sich nicht.

---

**Hilfe anzeigen:**

```bash
python main.py --help
python main.py tcp --help
```

---

## Fehler & Lösungen

| Fehler | Ursache | Lösung |
|---|---|---|
| `Permission denied` | Port-Zugriffsrecht fehlt | `sudo chmod 666 /dev/tty.usbserial-<ID>` |
| Port nicht sichtbar | Ladekabel statt Datenkabel | USB-Kabel oder Port am Mac wechseln |
| `lerobot-calibrate` nicht gefunden | venv nicht aktiv | `source .venv/bin/activate` |
| `JointLimitError` | Winkel außerhalb URDF-Limits | Zielwinkel in `main.py` prüfen (siehe Tabelle unten) |
| `WorkspaceError` | TCP-Ziel nicht erreichbar | x/y/z-Werte anpassen, näher an den Arm |
| `FileNotFoundError` (JSON) | Kalibrierung fehlt | Schritt 4 durchführen |

---

## Motoren-Referenz

| Joint | ID | Norm-Mode | Min | Max |
|---|---|---|---|---|
| shoulder_pan | 1 | DEGREES | -110.0° | +110.0° |
| shoulder_lift | 2 | DEGREES | -100.0° | +100.0° |
| elbow_flex | 3 | DEGREES | -96.8° | +96.8° |
| wrist_flex | 4 | DEGREES | -95.0° | +95.0° |
| wrist_roll | 5 | DEGREES | -157.2° | +162.8° |
| gripper | 6 | RANGE_0_100 | 0% | 100% |
