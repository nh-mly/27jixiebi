"""Console and CSV diagnostics."""
import csv
import math
from control.gravity_controller import torque_step

def print_rows(q, rows, enabled, feedback_torques=None):
    print("q_deg=" + ",".join(f"{math.degrees(v):+.2f}" for v in q) + " | " + " | ".join(
        f"J{r['axis']} model={r['model_nm']:+.8f} candidate={r['candidate_nm']:+.8f} "
        f"gravity={r['gravity_nm']:+.8f} {'damping_est' if r.get('native_pd') else 'damping'}={r['damping_nm']:+.8f} friction={r['friction_nm']:+.8f} " +
        (f"motor_kp={r['mit_kp']:.4f} " if r.get("native_pd") else "") +
        (f"integral={r.get('integral_nm',0.0):+.5f}N.m " if r.get("native_pd") else "") +
        (f"motor_kd={r['kd']:.4f} " if r.get("kd") else "") +
        (f"target={r['target_encoder_rad']:+.5f}rad error={r['error_rad']:+.5f}rad "
        f"{'position_est' if r.get('native_pd') else 'position'}={r['position_nm']:+.8f} " if r['target_encoder_rad'] != "" else "") +
        f"{'tau_ff' if r.get('native_pd') else 'send_arg' if enabled else 'would_send'}={r['command_nm']:+.8f}N.m" +
        (f" total_est={r['total_est_nm']:+.5f}N.m" if r.get("native_pd") else "") +
        (f" feedback_torque={feedback_torques[r['axis']]:+.5f}N.m"
         if feedback_torques is not None else "") +
        (" FF_LIMIT" if r["limited"] and r.get("native_pd") else " LIMIT" if r["limited"] else "") +
        (" FF_BELOW_HALF_STEP" if r["below_half_step"] and r.get("native_pd") else " BELOW_HALF_STEP" if r["below_half_step"] else "")
        for r in rows), flush=True)


def open_log(path, axes, *, show_torque=False):
    if not path:
        return None, None
    header = (["time_s", "phase", "mode", "scale", "ramp_factor"] + [f"enc{i}_rad" for i in range(6)] +
              [f"q{i}_rad" for i in range(6)] +
              [f"j{i}_{key}" for i in axes for key in
               ("model_nm", "candidate_nm", "command_arg_nm", "sent", "limited", "kd_arg",
                "gravity_nm", "damping_nm", "scale", "effective_gain", "damping_kd", "torque_limit_nm",
                "candidate_sign", "velocity_rad_s", "friction_nm", "friction_coulomb_nm",
                "friction_viscous", "friction_deadband_rad_s", "position_nm", "target_encoder_rad",
                "error_rad", "hold_kp", "hold_kd")])
    header.extend(f"j{i}_{key}" for i in axes for key in ("native_pd", "mit_pos_rad", "mit_kp", "mit_kd", "total_est_nm"))
    header.extend(f"j{i}_{key}" for i in axes for key in ("integral_nm", "hold_ki", "integral_frozen"))
    if show_torque:
        header.extend(f"j{i}_feedback_torque_nm" for i in axes)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.stat().st_size:
        with path.open(encoding="utf-8", newline="") as source:
            if next(csv.reader(source), None) != header:
                raise ValueError("CSV header differs; choose a new filename")
    handle = path.open("a", encoding="utf-8", newline="")
    writer = csv.writer(handle)
    if handle.tell() == 0:
        writer.writerow(header)
    return handle, writer


class PreviewStats:
    """Summarize small-arm preview without retaining a continuous sample log."""

    def __init__(self, axes, configs):
        self.steps = {i: torque_step(configs[i]) for i in axes}
        self.cycles = 0
        self.max_age = self.max_gap = self.last_time = 0.0
        self.enabled = set()
        self.peak_speeds = [0.0]*6
        self.stats = {i: dict(low=math.inf, high=-math.inf, damping=0., below=0, limited=0)
                      for i in axes}

    def observe(self, elapsed, sample, rows):
        self.cycles += 1
        self.max_gap = max(self.max_gap, elapsed - self.last_time)
        self.last_time = elapsed
        self.max_age = max(self.max_age, max(sample["ages_s"]))
        self.enabled.update(i for i, status in enumerate(sample["status"]) if status == 1)
        for row in rows:
            i, gravity = row["axis"], row["gravity_nm"]
            stats = self.stats[i]
            stats["low"] = min(stats["low"], gravity)
            stats["high"] = max(stats["high"], gravity)
            stats["damping"] = max(stats["damping"], abs(row["damping_nm"]))
            stats["below"] += abs(gravity) < self.steps[i] / 2
            stats["limited"] += row["limited"]

    def report(self):
        if not self.cycles:
            return
        enabled = ",".join(f"J{i}" for i in sorted(self.enabled)) or "none"
        print(f"PREVIEW SUMMARY cycles={self.cycles} max_age={self.max_age*1000:.1f}ms "
              f"max_gap={self.max_gap*1000:.1f}ms observed_enabled={enabled}")
        print("Peak speed (rad/s) " + " ".join(f"J{i}={v:.3f}" for i, v in enumerate(self.peak_speeds)))
        for i, s in self.stats.items():
            print(f"J{i} gravity=[{s['low']:+.5f},{s['high']:+.5f}]N.m "
                  f"peak_abs_damping={s['damping']:.5f}N.m step={self.steps[i]:.5f}N.m "
                  f"gravity_below_half_step={s['below']}/{self.cycles} limited={s['limited']}")
