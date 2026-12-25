"""Offline trajectory storage, identity checks and interpolation (no SDK imports)."""
import bisect
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
from datetime import datetime, timezone

FORMAT = "large-arm-teach-v1"
AXES = [f"J{i}" for i in range(6)]


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label}: expected finite number")
    return float(value)


def read_json(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected JSON object")
    return data


def load_settings(path):
    data = read_json(path)
    if data.get("schema_version") != 1:
        raise ValueError("unsupported teaching config schema_version")
    records = data.get("joints", {})
    if set(records) != {f"j{i}" for i in range(6)}:
        raise ValueError("teaching config must contain j0..j5")
    result = []
    for i in range(6):
        record = records[f"j{i}"]
        keys = ("kp", "kd", "omega", "max_vel", "tracking_error_rad")
        row = {k: number(record[k], f"j{i}.{k}") for k in keys}
        if any(v <= 0 for v in row.values()) or row["kp"] > 500 or row["kd"] > 5:
            raise ValueError(f"j{i}: positive teaching gains required; MIT Kp<=500, Kd<=5")
        result.append(row)
    return result


def load_limits(path):
    data = read_json(path)["joints"]
    limits = []
    for i in range(6):
        row = data[f"j{i}"]
        lo, hi = (number(row[k], f"j{i}.{k}") for k in ("min_rad", "max_rad"))
        if lo >= hi:
            raise ValueError(f"J{i}: invalid joint limits")
        limits.append((lo, hi))
    return limits


def check_pose(pose, limits, axes, label):
    if len(pose) != 6:
        raise ValueError(f"{label}: expected six encoder angles")
    values = [number(v, label) for v in pose]
    for i in axes:
        lo, hi = limits[i]
        if not lo <= values[i] <= hi:
            raise ValueError(f"{label}: J{i}={values[i]:.6f} outside [{lo}, {hi}] rad")
    return values


def identity(args, calibration, configs):
    return dict(robot="large_arm_pc", coordinate="raw_encoder_rad", axes=AXES,
                payload=args.payload,
                calibration={key: calibration[key] for key in
                             ("encoder_zero_rad", "position_sign", "angle_scale")},
                motors=[dict(joint=c.joint, model=c.model, can_id=c.can_id,
                             feedback_id=c.feedback_id, mapping_limits=list(c.mapping_limits)) for c in configs],
                model_sha256=hashlib.sha256(args.urdf.read_bytes()).hexdigest())


def smooth_samples(qs, window):
    """Centred mean; retain the exact first and last taught poses."""
    if window <= 1:
        return [q.copy() for q in qs]
    half = window // 2
    # Prefix sums make long recordings linear in length, independent of window.
    sums = [[0.0]*6]
    for q in qs:
        sums.append([a+b for a, b in zip(sums[-1], q)])
    out = []
    for i in range(len(qs)):
        lo, hi = max(0, i-half), min(len(qs), i+half+1)
        out.append([(sums[hi][j]-sums[lo][j])/(hi-lo) for j in range(6)])
    out[0], out[-1] = qs[0].copy(), qs[-1].copy()
    return out


def interpolate(times, qs, t):
    if t <= times[0]:
        return qs[0].copy()
    if t >= times[-1]:
        return qs[-1].copy()
    i = bisect.bisect_right(times, t)-1
    f = (t-times[i])/(times[i+1]-times[i])
    return [a+(b-a)*f for a, b in zip(qs[i], qs[i+1])]


class JointReference:
    """Same critical-damping, speed-limited reference as board joint_filter.c."""
    def __init__(self, position, config, limits):
        self.pos, self.vel = position, 0.0
        self.omega, self.max_vel = config["omega"], config["max_vel"]
        self.lo, self.hi = limits

    def update(self, target, dt, speed=None):
        target = max(self.lo, min(self.hi, target))
        error = target-self.pos
        if error == 0:
            self.vel = 0.0
            return self.pos
        acc = self.omega**2*error-2*self.omega*self.vel
        cap = self.max_vel if speed is None else min(speed, self.max_vel)
        self.vel = max(-cap, min(cap, self.vel+acc*dt))
        pos = self.pos+self.vel*dt
        if (error > 0 and pos >= target) or (error < 0 and pos <= target):
            self.pos, self.vel = target, 0.0
        else:
            self.pos = pos
        return self.pos


class TeachingSession:
    def __init__(self, args, calibration, configs, policy=None):
        self.args = args
        self.settings = load_settings(args.teaching_config)
        self.limits = load_limits(Path(__file__).resolve().parents[1]/"config/joint_limits.json")
        self.identity = identity(args, calibration, configs)
        self.recording_settings = dict(axis_scales=args.axis_scales,
                                       joint_tuning=policy["joint_tuning"] if policy else None,
                                       position_settings=self.settings)
        self.samples, self.last_sequence = [], None
        self.times, self.qs, self.duration = [], [], 0.0
        self.partial = False
        if args.record:
            if args.record.exists():
                raise ValueError(f"轨迹文件已存在，选择新文件名：{args.record}")
            args.record.parent.mkdir(parents=True, exist_ok=True)
        else:
            self.load(args.replay)

    def load(self, path):
        data = read_json(path)
        if data.get("format") != FORMAT or data.get("identity") != self.identity:
            raise ValueError("trajectory identity mismatch: require this arm's format, payload, calibration and motor mapping; 旧小臂轨迹不能直接回放")
        axes = data.get("controlled_axes")
        if (not isinstance(axes, list) or not axes or len(set(axes)) != len(axes) or
                any(type(i) is not int or not 0 <= i < 6 for i in axes)):
            raise ValueError("trajectory controlled_axes must be a nonempty subset of 0..5")
        if not set(self.args.axes) <= set(axes):
            raise ValueError("回放所选轴必须包含在录制所选轴中；请显式选择相同或更少关节")
        if type(data.get("complete")) is not bool:
            raise ValueError("trajectory complete flag required")
        self.partial = not data["complete"]
        if self.partial and self.args.enable:
            raise ValueError("轨迹为中断/故障时保存的片段，只允许离线查看；请重新完整录制")
        rows = data.get("samples")
        if not isinstance(rows, list) or len(rows) < 2:
            raise ValueError("trajectory needs at least two samples")
        for n, row in enumerate(rows):
            if not isinstance(row, list) or len(row) != 7:
                raise ValueError(f"sample {n}: expected time + six angles")
            t = number(row[0], f"sample {n} time")
            if t < 0 or (self.times and t <= self.times[-1]):
                raise ValueError("trajectory timestamps must be nonnegative and strictly increasing")
            q = check_pose(row[1:], self.limits, self.args.axes, f"sample {n}")
            self.times.append(t)
            self.qs.append(q)
        origin = self.times[0]
        self.times = [t-origin for t in self.times]
        self.duration = self.times[-1]/self.args.speed
        if not math.isfinite(self.duration) or self.duration <= 0:
            raise ValueError("invalid replay duration; check timestamps and --speed")
        self.qs = smooth_samples(self.qs, self.args.smooth)
        for a, b, t0, t1 in zip(self.qs, self.qs[1:], self.times, self.times[1:]):
            for i in self.args.axes:
                velocity = abs(b[i]-a[i])/(t1-t0)*self.args.speed
                if velocity > self.settings[i]["max_vel"]+1e-8:
                    raise ValueError(f"J{i}: replay speed {velocity:.3f} exceeds max_vel; lower --speed or change --smooth")

    def summary(self):
        print(f"TEACH REPLAY | {self.args.replay} | samples={len(self.times)} | "
              f"speed={self.args.speed:g} | duration={self.duration:.3f}s | "
              f"{'PARTIAL (offline only)' if self.partial else 'complete'}")
        print("起点 raw rad:", self.qs[0])
        print("终点 raw rad:", self.qs[-1])
        print("MIT位置Kp:", [r["kp"] for r in self.settings])
        print("MIT位置Kd:", [r["kd"] for r in self.settings])
        if not self.args.enable:
            print("离线检查完成，未加载硬件后端。加 --enable 和明确关节后才运动。")

    def observe(self, elapsed, sample):
        # Never stamp the same cached feedback as a new trajectory sample.
        seq = sample["sequence"]
        if self.last_sequence is not None and not all(a > b for a, b in zip(seq, self.last_sequence)):
            return
        pose = check_pose(sample["encoder_rad"], self.limits, self.args.axes, "record")
        if self.samples and elapsed <= self.samples[-1][0]:
            return
        if not self.samples:
            self.time_origin = elapsed
        self.samples.append([elapsed-self.time_origin, *pose])
        self.last_sequence = seq.copy()

    def save(self, *, complete, result):
        if len(self.samples) < 2:
            print("未保存轨迹：有效新反馈不足两帧。")
            return
        # Ctrl+C is the normal end of an unlimited recording. Faulted and
        # finite-duration interrupted recordings remain offline-only.
        complete = complete or (result == 130 and self.args.duration == 0)
        data = dict(format=FORMAT, created=datetime.now(timezone.utc).isoformat(),
                    identity=self.identity, controlled_axes=list(self.args.axes),
                    compensation_enabled=self.args.enable, complete=complete,
                    requested_hz=self.args.hz, recording_settings=self.recording_settings,
                    result=result, samples=self.samples)
        path = self.args.record
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                             prefix=path.name+".", suffix=".tmp", delete=False) as fh:
                temporary = Path(fh.name)
                json.dump(data, fh, ensure_ascii=False, allow_nan=False)
                fh.flush()
                os.fsync(fh.fileno())
            # Atomic publish without silently overwriting any existing recording.
            os.link(temporary, path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        print(f"轨迹已保存：{path.resolve()} | {len(self.samples)}帧 | "
              f"{self.samples[-1][0]:.3f}s | {'完整' if complete else '异常片段，仅离线查看'}")
