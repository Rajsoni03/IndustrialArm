# Robotic Arm Flask Controller

## Features
- Industrial-style 4-DOF control model (`J1 base`, `J2 shoulder`, `J3 elbow`, `J4 gripper`)
- Live joint control for `base`, `shoulder`, `elbow`, and `gripper` over Socket.IO
- Motor-space telemetry and control architecture (`base`, `left`, `right`, `gripper`)
- Cartesian control with inverse kinematics (`x`, `y`, `z` in cm)
- Smooth minimum-jerk trajectory interpolation for pose moves
- Record / replay action sequences with repeat loops and speed scaling
- Copy and import action sequences as JSON
- Realtime 3D visualization in browser synced from live state stream
- Runs in mock mode without hardware
- Hardware mode using either:
  - `pyFirmata` + `StandardFirmata` sketch
  - custom serial sketch in `arduino/RoboticArmSerialBridge/RoboticArmSerialBridge.ino`

## Servo Mapping
- `base` (Bottom servo): pin `8`
- `left` motor actuator (Left servo): pin `9`
- `right` motor actuator (Right servo): pin `10`
- `gripper` (Grapper servo): pin `11`

Joint mapping:
- `shoulder (J2)` and `elbow (J3)` are solved from the left/right motor pair using a mixer matrix in backend logic.
- Default mixer is identity (`left->shoulder`, `right->elbow`), but can be calibrated for coupled linkages.

## Motion Limits
- `base`: `0` to `180`
- `shoulder`: `75` to `180`
- `elbow`: `0` to `135`
- `gripper`: `60` (open) to `100` (close)

## Run
```bash
source venv/bin/activate
pip install -r requirements.txt
python app.py
```

Open `http://127.0.0.1:8000`.

## Hardware Mode
### Option A: pyFirmata (recommended for current default app mode)
1. Open Arduino IDE
2. Upload `File -> Examples -> Firmata -> StandardFirmata`
3. Set port and run:
```bash
export ARDUINO_PORT=/dev/cu.usbserial-210
python app.py
```

### Option B: Custom serial firmware
1. Upload sketch: `arduino/RoboticArmSerialBridge/RoboticArmSerialBridge.ino`
2. Start Flask with serial backend:
```bash
export ARDUINO_BACKEND=serial
export ARDUINO_BAUD=115200
export ARDUINO_PORT=/dev/tty.usbmodemXXXX
python app.py
```

Optional geometry calibration:
```bash
export UPPER_ARM_CM=13.5
export FOREARM_CM=12.0
export SHOULDER_HEIGHT_CM=6.0
export TOOL_OFFSET_CM=2.5
```

Optional joint-motor mixer calibration (for coupled two-motor linkage):
```bash
export MIX_SHOULDER_FROM_LEFT=1.0
export MIX_SHOULDER_FROM_RIGHT=0.0
export MIX_ELBOW_FROM_LEFT=0.0
export MIX_ELBOW_FROM_RIGHT=1.0
export MIX_SHOULDER_BIAS=0.0
export MIX_ELBOW_BIAS=0.0
```

## Realtime Sockets
- Backend uses `Flask-SocketIO` and pushes live `state_update` events.
- Frontend uses sockets for commands and state sync, so no polling loop is needed.
- Socket client uses CDN script (`socket.io`), so first load requires internet.
- 3D panel is dependency-free (`canvas`) and does not require `three.js`.
