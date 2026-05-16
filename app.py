from __future__ import annotations

import atexit
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

from flask import Flask, jsonify, render_template, request
from flask_socketio import SocketIO, emit

try:
    import pyfirmata  # type: ignore
except ImportError:
    pyfirmata = None

try:
    import serial  # type: ignore
except ImportError:
    serial = None


@dataclass(frozen=True)
class ServoConfig:
    pin: int
    min_angle: float = 0.0
    max_angle: float = 180.0
    offset: float = 0.0
    invert: bool = False


@dataclass(frozen=True)
class ArmGeometry:
    upper_arm_cm: float = 13.5
    forearm_cm: float = 12.0
    shoulder_height_cm: float = 6.0
    tool_offset_cm: float = 2.5

    def to_dict(self) -> Dict[str, float]:
        return {
            "upper_arm_cm": self.upper_arm_cm,
            "forearm_cm": self.forearm_cm,
            "shoulder_height_cm": self.shoulder_height_cm,
            "tool_offset_cm": self.tool_offset_cm,
        }


class ServoBackend:
    def set_angle(self, motor: str, angle: float) -> None:
        raise NotImplementedError

    def close(self) -> None:
        return


class MockServoBackend(ServoBackend):
    def __init__(self) -> None:
        self.last_angles: Dict[str, float] = {}

    def set_angle(self, motor: str, angle: float) -> None:
        self.last_angles[motor] = angle


class PyFirmataBackend(ServoBackend):
    def __init__(self, port: str, servo_map: Dict[str, ServoConfig]) -> None:
        if pyfirmata is None:
            raise RuntimeError("pyfirmata is not installed")
        self.board = pyfirmata.Arduino(port)
        self.servo_writers: Dict[str, Any] = {}

        for motor, cfg in servo_map.items():
            self.board.digital[cfg.pin].mode = pyfirmata.SERVO
            self.servo_writers[motor] = self.board.digital[cfg.pin]

        time.sleep(1.0)

    def set_angle(self, motor: str, angle: float) -> None:
        self.servo_writers[motor].write(angle)

    def close(self) -> None:
        self.board.exit()


class SerialProtocolBackend(ServoBackend):
    """
    Custom serial backend for the Arduino sketch:
    S,<pin>,<angle>
    """

    def __init__(
        self,
        port: str,
        servo_map: Dict[str, ServoConfig],
        baudrate: int = 115200,
    ) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed")

        self.servo_map = servo_map
        self.port = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=0.2,
            write_timeout=0.5,
        )
        self.lock = threading.Lock()

        time.sleep(2.0)

    def set_angle(self, motor: str, angle: float) -> None:
        pin = self.servo_map[motor].pin
        payload = f"S,{pin},{int(round(angle))}\n".encode("ascii")
        with self.lock:
            self.port.write(payload)
            self.port.flush()

    def close(self) -> None:
        with self.lock:
            if self.port and self.port.is_open:
                self.port.close()


class JointMotorMixer:
    """
    Maps the shoulder-elbow joint pair to left-right motor pair.

    joint = A * motors + b
    where motors = [left, right], joint = [shoulder, elbow].
    """

    def __init__(
        self,
        a11: float,
        a12: float,
        a21: float,
        a22: float,
        b_shoulder: float,
        b_elbow: float,
    ) -> None:
        self.a11 = a11
        self.a12 = a12
        self.a21 = a21
        self.a22 = a22
        self.b_shoulder = b_shoulder
        self.b_elbow = b_elbow

        det = (a11 * a22) - (a12 * a21)
        if abs(det) < 1e-6:
            raise ValueError("Invalid mixer matrix: not invertible")
        self.det = det

    def motors_to_joints(self, left: float, right: float) -> Tuple[float, float]:
        shoulder = (self.a11 * left) + (self.a12 * right) + self.b_shoulder
        elbow = (self.a21 * left) + (self.a22 * right) + self.b_elbow
        return shoulder, elbow

    def joints_to_motors(self, shoulder: float, elbow: float) -> Tuple[float, float]:
        s = shoulder - self.b_shoulder
        e = elbow - self.b_elbow

        left = ((self.a22 * s) - (self.a12 * e)) / self.det
        right = ((-self.a21 * s) + (self.a11 * e)) / self.det
        return left, right


class IndustrialArmKinematics:
    """
    Industrial-style 4-axis model:
    - J1: base yaw (rotation about vertical Z axis)
    - J2: shoulder pitch
    - J3: elbow pitch
    - J4: tool yaw / gripper actuator

    The planar linkage behavior is modeled as a 2-link R-R arm in RZ.
    """

    def __init__(self, geometry: ArmGeometry) -> None:
        self.g = geometry

    @staticmethod
    def _clamp(value: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, value))

    def forward(self, base: float, shoulder: float, elbow: float) -> Dict[str, Any]:
        # Servo-space to joint-space conversion.
        q1 = math.radians(base - 90.0)
        q2 = math.radians(shoulder - 90.0)
        q3 = math.radians(elbow)

        l1 = self.g.upper_arm_cm
        l2 = self.g.forearm_cm
        h = self.g.shoulder_height_cm

        r_shoulder = l1 * math.cos(q2)
        z_shoulder = h + l1 * math.sin(q2)

        r_tcp = r_shoulder + l2 * math.cos(q2 + q3)
        z_tcp = z_shoulder + l2 * math.sin(q2 + q3)

        x_shoulder = r_shoulder * math.cos(q1)
        y_shoulder = r_shoulder * math.sin(q1)

        x_tcp = r_tcp * math.cos(q1)
        y_tcp = r_tcp * math.sin(q1)

        tool_pitch = math.degrees(q2 + q3)

        return {
            "x_cm": x_tcp,
            "y_cm": y_tcp,
            "z_cm": z_tcp,
            "tool_pitch_deg": tool_pitch,
            "points": {
                "base": {"x": 0.0, "y": 0.0, "z": h},
                "elbow": {"x": x_shoulder, "y": y_shoulder, "z": z_shoulder},
                "tcp": {"x": x_tcp, "y": y_tcp, "z": z_tcp},
            },
        }

    def inverse(self, x_cm: float, y_cm: float, z_cm: float) -> Dict[str, float]:
        r = math.hypot(x_cm, y_cm)
        z = z_cm - self.g.shoulder_height_cm

        l1 = self.g.upper_arm_cm
        l2 = self.g.forearm_cm
        reach_sq = (r * r) + (z * z)

        cos_q3 = (reach_sq - (l1 * l1 + l2 * l2)) / (2.0 * l1 * l2)
        if cos_q3 < -1.0 or cos_q3 > 1.0:
            raise ValueError(
                f"Target ({x_cm:.2f}, {y_cm:.2f}, {z_cm:.2f}) cm is out of reach"
            )

        q3 = math.acos(self._clamp(cos_q3, -1.0, 1.0))
        q2 = math.atan2(z, r) - math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))
        q1 = math.atan2(y_cm, x_cm)

        base = math.degrees(q1) + 90.0
        shoulder = math.degrees(q2) + 90.0
        elbow = math.degrees(q3)
        return {"base": base, "shoulder": shoulder, "elbow": elbow}


class ArmController:
    def __init__(
        self,
        backend: ServoBackend,
        servo_map: Dict[str, ServoConfig],
        kinematics: IndustrialArmKinematics,
        mixer: JointMotorMixer,
        geometry: ArmGeometry,
    ) -> None:
        self.backend = backend
        self.servo_map = servo_map
        self.kinematics = kinematics
        self.mixer = mixer
        self.geometry = geometry

        self.lock = threading.RLock()
        self.state_callback: Optional[Callable[[Dict[str, Any]], None]] = None

        # Motor-space state (physical actuators).
        self.motor_angles: Dict[str, float] = {
            "base": 90.0,
            "left": 105.0,
            "right": 40.0,
            "gripper": 90.0,
        }

        # Joint-space limits (logical robot model).
        self.joint_limits: Dict[str, Tuple[float, float]] = {
            "base": (0.0, 180.0),
            "shoulder": (75.0, 180.0),
            "elbow": (0.0, 135.0),
            "gripper": (60.0, 100.0),
        }

        self.recording = False
        self.record_start = 0.0
        self.recorded_actions: List[Dict[str, Any]] = []

        self.playback_thread: Optional[threading.Thread] = None
        self.stop_playback_event = threading.Event()
        self.busy = False

        self._apply_motors(self.motor_angles)

    def set_state_callback(self, callback: Callable[[Dict[str, Any]], None]) -> None:
        self.state_callback = callback

    def _publish_state(self) -> None:
        if self.state_callback is None:
            return
        self.state_callback(self.get_state())

    @staticmethod
    def _quintic_blend(u: float) -> float:
        return 10 * (u**3) - 15 * (u**4) + 6 * (u**5)

    def _clamp_motor(self, motor: str, angle: float) -> float:
        cfg = self.servo_map[motor]
        bounded = max(cfg.min_angle, min(cfg.max_angle, angle))
        return round(bounded, 2)

    def _clamp_joint(self, joint: str, angle: float) -> float:
        lo, hi = self.joint_limits[joint]
        return round(max(lo, min(hi, angle)), 2)

    def _to_hardware_angle(self, motor: str, logical_angle: float) -> float:
        cfg = self.servo_map[motor]
        raw = cfg.max_angle - logical_angle if cfg.invert else logical_angle
        raw += cfg.offset
        return self._clamp_motor(motor, raw)

    def _apply_motors(self, motor_targets: Dict[str, float]) -> None:
        for motor, logical_angle in motor_targets.items():
            clamped = self._clamp_motor(motor, logical_angle)
            hw = self._to_hardware_angle(motor, clamped)
            self.backend.set_angle(motor, hw)
            self.motor_angles[motor] = clamped

    def _current_joints(self) -> Dict[str, float]:
        shoulder, elbow = self.mixer.motors_to_joints(
            self.motor_angles["left"],
            self.motor_angles["right"],
        )
        return {
            "base": self._clamp_joint("base", self.motor_angles["base"]),
            "shoulder": self._clamp_joint("shoulder", shoulder),
            "elbow": self._clamp_joint("elbow", elbow),
            "gripper": self._clamp_joint("gripper", self.motor_angles["gripper"]),
        }

    def _motors_from_joint_target(self, target_joints: Dict[str, float]) -> Dict[str, float]:
        motors = dict(self.motor_angles)
        joints = self._current_joints()
        joints.update(target_joints)

        joints["base"] = self._clamp_joint("base", joints["base"])
        joints["shoulder"] = self._clamp_joint("shoulder", joints["shoulder"])
        joints["elbow"] = self._clamp_joint("elbow", joints["elbow"])
        joints["gripper"] = self._clamp_joint("gripper", joints["gripper"])

        left, right = self.mixer.joints_to_motors(joints["shoulder"], joints["elbow"])

        motors["base"] = joints["base"]
        motors["left"] = left
        motors["right"] = right
        motors["gripper"] = joints["gripper"]

        return {k: self._clamp_motor(k, v) for k, v in motors.items()}

    def _record(self, command: Dict[str, Any]) -> None:
        if not self.recording:
            return
        t = time.perf_counter() - self.record_start
        self.recorded_actions.append({"t": round(t, 3), "command": command})

    def move_joint_live(self, joint_or_motor: str, angle: float, record: bool = True) -> Dict[str, Any]:
        key = joint_or_motor.strip().lower()

        with self.lock:
            if key in {"base", "shoulder", "elbow", "gripper"}:
                target_motors = self._motors_from_joint_target({key: angle})
            elif key in {"left", "right", "shoulder_motor", "elbow_motor"}:
                motor = "left" if key in {"left", "shoulder_motor"} else "right"
                target_motors = dict(self.motor_angles)
                target_motors[motor] = angle
            else:
                raise ValueError(f"Unsupported joint or motor '{joint_or_motor}'")

            self._apply_motors(target_motors)
            if record:
                self._record({"type": "joint", "joint": key, "angle": angle})
            state = self.get_state()
        self._publish_state()
        return state

    def move_pose(
        self,
        target_joints: Dict[str, float],
        duration_s: float = 0.8,
        record_command: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        with self.lock:
            self.busy = True
            start = self._current_joints()

            target = dict(start)
            for k, v in target_joints.items():
                if k in target:
                    target[k] = self._clamp_joint(k, float(v))

            duration_s = max(0.15, min(8.0, duration_s))
            dt = 0.03
            steps = max(2, int(duration_s / dt))

            for i in range(steps + 1):
                u = i / steps
                blend = self._quintic_blend(u)
                frame_joints: Dict[str, float] = {}
                for joint, s in start.items():
                    e = target[joint]
                    frame_joints[joint] = s + ((e - s) * blend)

                frame_motors = self._motors_from_joint_target(frame_joints)
                self._apply_motors(frame_motors)
                self._publish_state()
                time.sleep(duration_s / steps)

            self.busy = False
            if record_command:
                self._record(record_command)
            state = self.get_state()
        self._publish_state()
        return state

    def move_cartesian(
        self,
        x_cm: float,
        y_cm: float,
        z_cm: float,
        gripper: Optional[float],
        duration_s: float,
        record: bool = True,
    ) -> Dict[str, Any]:
        ik = self.kinematics.inverse(x_cm, y_cm, z_cm)
        if gripper is not None:
            ik["gripper"] = gripper

        command = {
            "type": "cartesian",
            "x_cm": x_cm,
            "y_cm": y_cm,
            "z_cm": z_cm,
            "gripper": gripper,
            "duration_s": duration_s,
        }
        return self.move_pose(
            ik,
            duration_s=duration_s,
            record_command=command if record else None,
        )

    def start_recording(self) -> Dict[str, Any]:
        with self.lock:
            self.recorded_actions = []
            self.recording = True
            self.record_start = time.perf_counter()
            state = self.get_state()
        self._publish_state()
        return state

    def stop_recording(self) -> Dict[str, Any]:
        with self.lock:
            self.recording = False
            state = self.get_state()
        self._publish_state()
        return state

    def clear_recording(self) -> Dict[str, Any]:
        with self.lock:
            self.recorded_actions = []
            state = self.get_state()
        self._publish_state()
        return state

    def _execute_command(self, command: Dict[str, Any]) -> None:
        cmd_type = command.get("type")

        if cmd_type == "joint":
            self.move_joint_live(str(command["joint"]), float(command["angle"]), record=False)
            return

        if cmd_type == "pose":
            self.move_pose(
                target_joints={k: float(v) for k, v in command["angles"].items()},
                duration_s=float(command.get("duration_s", 0.8)),
                record_command=None,
            )
            return

        if cmd_type == "cartesian":
            self.move_cartesian(
                float(command["x_cm"]),
                float(command["y_cm"]),
                float(command["z_cm"]),
                None if command.get("gripper") is None else float(command["gripper"]),
                float(command.get("duration_s", 0.8)),
                record=False,
            )
            return

        if cmd_type == "home":
            self.go_home(record=False)
            return

        raise ValueError(f"Unsupported command type: {cmd_type}")

    def _playback_worker(self, actions: List[Dict[str, Any]], loops: int, speed: float) -> None:
        try:
            for _ in range(loops):
                if self.stop_playback_event.is_set():
                    break

                t0 = time.perf_counter()
                for action in actions:
                    target_t = float(action["t"]) / speed
                    while True:
                        if self.stop_playback_event.is_set():
                            return
                        elapsed = time.perf_counter() - t0
                        if elapsed >= target_t:
                            break
                        time.sleep(0.005)
                    self._execute_command(action["command"])
        finally:
            with self.lock:
                self.busy = False
            self._publish_state()

    def run_recorded_sequence(self, loops: int = 1, speed: float = 1.0) -> Dict[str, Any]:
        with self.lock:
            if not self.recorded_actions:
                raise ValueError("No recorded actions")
            if self.playback_thread and self.playback_thread.is_alive():
                raise ValueError("Playback is already running")

            loops = max(1, min(50, loops))
            speed = max(0.1, min(5.0, speed))

            self.stop_playback_event.clear()
            snapshot = [dict(item) for item in self.recorded_actions]
            self.busy = True
            self.playback_thread = threading.Thread(
                target=self._playback_worker,
                args=(snapshot, loops, speed),
                daemon=True,
            )
            self.playback_thread.start()
            state = self.get_state()
        self._publish_state()
        return state

    def stop_sequence(self) -> Dict[str, Any]:
        with self.lock:
            self.stop_playback_event.set()
            state = self.get_state()
        self._publish_state()
        return state

    def go_home(self, record: bool = True) -> Dict[str, Any]:
        # Slightly raised industrial home pose.
        home = {
            "base": 90.0,
            "shoulder": 105.0,
            "elbow": 35.0,
            "gripper": 90.0,
        }
        return self.move_pose(
            target_joints=home,
            duration_s=1.2,
            record_command={"type": "home"} if record else None,
        )

    def import_actions(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        actions = payload.get("actions")
        if not isinstance(actions, list) or not actions:
            raise ValueError("Invalid import data: expected non-empty 'actions' list")

        normalized: List[Dict[str, Any]] = []
        for item in actions:
            if not isinstance(item, dict) or "t" not in item or "command" not in item:
                raise ValueError("Invalid action format")
            normalized.append({"t": float(item["t"]), "command": dict(item["command"])})

        with self.lock:
            self.recorded_actions = normalized
            state = self.get_state()
        self._publish_state()
        return state

    def export_actions(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "version": 2,
                "arm_model": "industrial_4dof_parallel_linkage",
                "servo_map": {k: vars(v) for k, v in self.servo_map.items()},
                "actions": self.recorded_actions,
            }

    def get_state(self) -> Dict[str, Any]:
        with self.lock:
            joints = self._current_joints()
            fk = self.kinematics.forward(
                joints["base"],
                joints["shoulder"],
                joints["elbow"],
            )

            return {
                "arm_model": "industrial_4dof_parallel_linkage",
                "axis_definition": {
                    "base": "J1 yaw (about Z axis)",
                    "shoulder": "J2 pitch (rear arm)",
                    "elbow": "J3 pitch (forearm)",
                    "gripper": "J4 tool/gripper actuator",
                },
                "motors": dict(self.motor_angles),
                "joints": dict(joints),
                "angles": dict(joints),  # backward compatibility
                "fk": fk,
                "recording": self.recording,
                "actions": list(self.recorded_actions),
                "busy": self.busy,
                "playing": bool(self.playback_thread and self.playback_thread.is_alive()),
                "geometry": self.geometry.to_dict(),
                "joint_limits": {
                    joint: {"min": lo, "max": hi}
                    for joint, (lo, hi) in self.joint_limits.items()
                },
                "motor_limits": {
                    motor: {"min": cfg.min_angle, "max": cfg.max_angle}
                    for motor, cfg in self.servo_map.items()
                },
            }


SERVO_MAP: Dict[str, ServoConfig] = {
    "base": ServoConfig(pin=8, min_angle=0, max_angle=180),
    "left": ServoConfig(pin=9, min_angle=0, max_angle=180),
    "right": ServoConfig(pin=10, min_angle=0, max_angle=180),
    "gripper": ServoConfig(pin=11, min_angle=60, max_angle=100),
}

GEOMETRY = ArmGeometry(
    upper_arm_cm=float(os.getenv("UPPER_ARM_CM", "13.5")),
    forearm_cm=float(os.getenv("FOREARM_CM", "12.0")),
    shoulder_height_cm=float(os.getenv("SHOULDER_HEIGHT_CM", "6.0")),
    tool_offset_cm=float(os.getenv("TOOL_OFFSET_CM", "2.5")),
)

MIXER = JointMotorMixer(
    a11=float(os.getenv("MIX_SHOULDER_FROM_LEFT", "1.0")),
    a12=float(os.getenv("MIX_SHOULDER_FROM_RIGHT", "0.0")),
    a21=float(os.getenv("MIX_ELBOW_FROM_LEFT", "0.0")),
    a22=float(os.getenv("MIX_ELBOW_FROM_RIGHT", "1.0")),
    b_shoulder=float(os.getenv("MIX_SHOULDER_BIAS", "0.0")),
    b_elbow=float(os.getenv("MIX_ELBOW_BIAS", "0.0")),
)

APP_MODE = "mock"
ARDUINO_PORT = os.getenv("ARDUINO_PORT", "")
ARDUINO_BACKEND = os.getenv("ARDUINO_BACKEND", "pyfirmata").strip().lower()
ARDUINO_BAUD = int(os.getenv("ARDUINO_BAUD", "115200"))

if ARDUINO_PORT and ARDUINO_BACKEND == "serial" and serial is not None:
    backend: ServoBackend = SerialProtocolBackend(
        ARDUINO_PORT,
        SERVO_MAP,
        baudrate=ARDUINO_BAUD,
    )
    APP_MODE = "hardware-serial"
elif ARDUINO_PORT and pyfirmata is not None:
    backend = PyFirmataBackend(ARDUINO_PORT, SERVO_MAP)
    APP_MODE = "hardware-pyfirmata"
else:
    backend = MockServoBackend()

app = Flask(__name__)
socketio = SocketIO(
    app,
    cors_allowed_origins="*",
    async_mode="threading",
    allow_upgrades=False,
)
controller = ArmController(backend, SERVO_MAP, IndustrialArmKinematics(GEOMETRY), MIXER, GEOMETRY)


def broadcast_state(state: Dict[str, Any]) -> None:
    socketio.emit("state_update", state)


controller.set_state_callback(broadcast_state)
atexit.register(backend.close)


@app.route("/")
def index() -> str:
    state = controller.get_state()
    return render_template(
        "index.html",
        mode=APP_MODE,
        port=ARDUINO_PORT or "N/A",
        joint_limits=state["joint_limits"],
        motor_limits=state["motor_limits"],
    )


@app.get("/api/state")
def api_state() -> Any:
    return jsonify(controller.get_state())


@app.post("/api/live/joint")
def api_live_joint() -> Any:
    data = request.get_json(force=True)
    joint = str(data.get("joint", "")).strip().lower()

    try:
        angle = float(data["angle"])
    except (KeyError, TypeError, ValueError):
        return jsonify({"error": "Field 'angle' must be numeric"}), 400

    try:
        return jsonify(controller.move_joint_live(joint, angle, record=True))
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400


@app.post("/api/live/pose")
def api_live_pose() -> Any:
    data = request.get_json(force=True)
    angles = data.get("angles")
    if not isinstance(angles, dict):
        return jsonify({"error": "Field 'angles' must be an object"}), 400

    target: Dict[str, float] = {}
    for joint, value in angles.items():
        key = str(joint).strip().lower()
        if key not in {"base", "shoulder", "elbow", "gripper"}:
            return jsonify({"error": f"Invalid joint '{joint}'"}), 400
        try:
            target[key] = float(value)
        except (TypeError, ValueError):
            return jsonify({"error": f"Angle for '{joint}' must be numeric"}), 400

    duration_s = float(data.get("duration_s", 0.8))
    return jsonify(
        controller.move_pose(
            target,
            duration_s=duration_s,
            record_command={"type": "pose", "angles": target, "duration_s": duration_s},
        )
    )


@app.post("/api/live/cartesian")
def api_live_cartesian() -> Any:
    data = request.get_json(force=True)
    try:
        x_cm = float(data["x_cm"])
        y_cm = float(data["y_cm"])
        z_cm = float(data["z_cm"])
        duration_s = float(data.get("duration_s", 0.9))
        gripper = None if data.get("gripper") is None else float(data.get("gripper"))
    except (KeyError, TypeError, ValueError):
        return jsonify({"error": "x_cm, y_cm, z_cm must be numeric"}), 400

    try:
        return jsonify(controller.move_cartesian(x_cm, y_cm, z_cm, gripper, duration_s, record=True))
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400


@app.post("/api/home")
def api_home() -> Any:
    return jsonify(controller.go_home(record=True))


@app.post("/api/record/start")
def api_record_start() -> Any:
    return jsonify(controller.start_recording())


@app.post("/api/record/stop")
def api_record_stop() -> Any:
    return jsonify(controller.stop_recording())


@app.post("/api/record/clear")
def api_record_clear() -> Any:
    return jsonify(controller.clear_recording())


@app.post("/api/sequence/run")
def api_sequence_run() -> Any:
    data = request.get_json(silent=True) or {}
    loops = int(data.get("loops", 1))
    speed = float(data.get("speed", 1.0))
    try:
        return jsonify(controller.run_recorded_sequence(loops=loops, speed=speed))
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400


@app.post("/api/sequence/stop")
def api_sequence_stop() -> Any:
    return jsonify(controller.stop_sequence())


@app.get("/api/sequence/copy")
def api_sequence_copy() -> Any:
    return jsonify(controller.export_actions())


@app.post("/api/sequence/import")
def api_sequence_import() -> Any:
    data = request.get_json(force=True)
    try:
        return jsonify(controller.import_actions(data))
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400


def _emit_error(message: str) -> None:
    emit("command_error", {"error": message})


@socketio.on("connect")
def socket_connect() -> None:
    emit("server_info", {"mode": APP_MODE, "port": ARDUINO_PORT or "N/A"})
    emit("state_update", controller.get_state())


@socketio.on("request_state")
def socket_request_state() -> None:
    emit("state_update", controller.get_state())


@socketio.on("joint_command")
def socket_joint_command(data: Dict[str, Any]) -> None:
    try:
        joint = str(data.get("joint", "")).strip().lower()
        angle = float(data["angle"])
        controller.move_joint_live(joint, angle, record=True)
    except (KeyError, TypeError, ValueError) as exc:
        _emit_error(str(exc))


@socketio.on("pose_command")
def socket_pose_command(data: Dict[str, Any]) -> None:
    try:
        angles = data.get("angles")
        if not isinstance(angles, dict):
            raise ValueError("Field 'angles' must be an object")

        target: Dict[str, float] = {}
        for joint, value in angles.items():
            target[str(joint).strip().lower()] = float(value)

        duration_s = float(data.get("duration_s", 0.8))
        controller.move_pose(
            target,
            duration_s=duration_s,
            record_command={"type": "pose", "angles": target, "duration_s": duration_s},
        )
    except (TypeError, ValueError) as exc:
        _emit_error(str(exc))


@socketio.on("cartesian_command")
def socket_cartesian_command(data: Dict[str, Any]) -> None:
    try:
        x_cm = float(data["x_cm"])
        y_cm = float(data["y_cm"])
        z_cm = float(data["z_cm"])
        duration_s = float(data.get("duration_s", 0.9))
        gripper = None if data.get("gripper") is None else float(data["gripper"])
        controller.move_cartesian(x_cm, y_cm, z_cm, gripper, duration_s, record=True)
    except (KeyError, TypeError, ValueError) as exc:
        _emit_error(str(exc))


@socketio.on("home_command")
def socket_home_command() -> None:
    controller.go_home(record=True)


@socketio.on("record_start")
def socket_record_start() -> None:
    controller.start_recording()


@socketio.on("record_stop")
def socket_record_stop() -> None:
    controller.stop_recording()


@socketio.on("record_clear")
def socket_record_clear() -> None:
    controller.clear_recording()


@socketio.on("sequence_run")
def socket_sequence_run(data: Dict[str, Any]) -> None:
    try:
        loops = int(data.get("loops", 1))
        speed = float(data.get("speed", 1.0))
        controller.run_recorded_sequence(loops=loops, speed=speed)
    except (TypeError, ValueError) as exc:
        _emit_error(str(exc))


@socketio.on("sequence_stop")
def socket_sequence_stop() -> None:
    controller.stop_sequence()


@socketio.on("sequence_export")
def socket_sequence_export() -> None:
    emit("sequence_data", controller.export_actions())


@socketio.on("sequence_import")
def socket_sequence_import(data: Dict[str, Any]) -> None:
    try:
        controller.import_actions(data)
    except ValueError as exc:
        _emit_error(str(exc))


if __name__ == "__main__":
    debug_mode = os.getenv("DEBUG", "0").strip().lower() in {"1", "true", "yes", "on"}
    socketio.run(
        app,
        host="0.0.0.0",
        port=int(os.getenv("PORT", "8000")),
        debug=debug_mode,
        use_reloader=False,
        allow_unsafe_werkzeug=True,
    )
