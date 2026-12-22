"""Pure UWB/LD06 target-geometry fusion helpers for follow-me.

The handheld tag lives in the person's right pocket, 0.20 m to the right of
their centre.  ``survey_006`` confirmed that the person faces the same way as
K9 during the nominal follow posture, so the production bridge can remove the
right-pocket offset and publish a person-centre target in odom.

LD06 cluster selection is gated by the UWB prediction.  It is a tracker-style
association (follow the cluster already predicted, rather than re-recognising
a person every scan) and returns no observation inside the forward LD06
occlusion wedge or when no cluster matches.
"""
from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class Ld06TargetObservation:
    x_m: float
    y_m: float
    point_count: int
    nearest_range_m: float
    prediction_error_m: float


def normalise_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def tag_to_person_base(
    tag_x_m: float,
    tag_y_m: float,
    *,
    heading_delta_rad: float = 0.0,
    right_offset_m: float = 0.20,
) -> tuple[float, float]:
    """Convert right-pocket tag (x, y) in base_link to person centre.

    ``heading_delta_rad`` is person yaw minus K9 yaw.  For the aligned case it
    is zero and the person centre is 0.20 m left (+y) of the tag.
    """
    if not all(math.isfinite(v) for v in (
        tag_x_m, tag_y_m, heading_delta_rad, right_offset_m
    )):
        raise ValueError("tag geometry inputs must be finite")
    if right_offset_m < 0.0:
        raise ValueError("right_offset_m must be non-negative")
    s = math.sin(heading_delta_rad)
    c = math.cos(heading_delta_rad)
    return (
        tag_x_m - right_offset_m * s,
        tag_y_m + right_offset_m * c,
    )


def base_to_odom(
    base_x_m: float,
    base_y_m: float,
    robot_x_m: float,
    robot_y_m: float,
    robot_yaw_rad: float,
) -> tuple[float, float]:
    c = math.cos(robot_yaw_rad)
    s = math.sin(robot_yaw_rad)
    return (
        robot_x_m + c * base_x_m - s * base_y_m,
        robot_y_m + s * base_x_m + c * base_y_m,
    )


def odom_to_base(
    odom_x_m: float,
    odom_y_m: float,
    robot_x_m: float,
    robot_y_m: float,
    robot_yaw_rad: float,
) -> tuple[float, float]:
    dx = odom_x_m - robot_x_m
    dy = odom_y_m - robot_y_m
    c = math.cos(robot_yaw_rad)
    s = math.sin(robot_yaw_rad)
    return c * dx + s * dy, -s * dx + c * dy


def detect_ld06_target(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    predicted_person_base: tuple[float, float],
    *,
    laser_x_m: float = -0.112,
    laser_y_m: float = 0.0,
    person_radius_m: float = 0.25,
    gate_m: float = 0.60,
    max_gap_m: float = 0.12,
    min_points: int = 3,
    min_range_m: float = 0.15,
    max_range_m: float = 8.0,
    tangential_prior_weight: float = 0.0,
    min_angular_span_rad: float = 0.30,
) -> Ld06TargetObservation | None:
    """Return the person-centre observation nearest the UWB prediction.

    Scan points are associated in the ``base_laser`` frame after shifting the
    predicted base_link target by the laser mount translation.  Candidate
    points within ``gate_m`` of that prediction are grouped into Euclidean
    clusters.  A valid cluster needs at least ``min_points``; a fixed-radius
    circle fit estimates the torso centre from the visible arc (important
    when the self-return cutoff hides the near side).  Returns ``None`` in the
    LD06 forward occlusion wedge or when no cluster agrees with the
    prediction.
    """
    if not all(math.isfinite(v) for v in (
        angle_min, angle_increment, predicted_person_base[0],
        predicted_person_base[1], laser_x_m, laser_y_m,
        person_radius_m, gate_m, max_gap_m, min_range_m, max_range_m,
        min_angular_span_rad,
    )):
        raise ValueError("LD06 detection inputs must be finite")
    if angle_increment == 0.0:
        raise ValueError("angle_increment must be non-zero")
    if (
        person_radius_m < 0.0
        or gate_m <= 0.0
        or max_gap_m <= 0.0
        or max_range_m <= min_range_m
        or min_points < 1
        or min_angular_span_rad < 0.0
    ):
        raise ValueError("invalid LD06 detector thresholds")

    px = float(predicted_person_base[0]) - laser_x_m
    py = float(predicted_person_base[1]) - laser_y_m
    candidates = []
    for i, raw in enumerate(ranges):
        try:
            r = float(raw)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(r) or r < min_range_m or r > max_range_m:
            continue
        angle = angle_min + i * angle_increment
        x = r * math.cos(angle)
        y = r * math.sin(angle)
        if math.hypot(x - px, y - py) > gate_m:
            continue
        candidates.append((i, x, y, r))
    if len(candidates) < min_points:
        return None

    parent = list(range(len(candidates)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    for i in range(len(candidates)):
        _, xi, yi, _ = candidates[i]
        for j in range(i + 1, len(candidates)):
            _, xj, yj, _ = candidates[j]
            if math.hypot(xi - xj, yi - yj) <= max_gap_m:
                union(i, j)
    groups = defaultdict(list)
    for idx, point in enumerate(candidates):
        groups[find(idx)].append(point)

    best = None
    for group in groups.values():
        if len(group) < min_points:
            continue
        nearest_range = min(q[3] for q in group)
        center = _fit_cylinder_center(
            [(q[1], q[2]) for q in group],
            person_radius_m,
            initial=(px, py),
            tangential_prior_weight=tangential_prior_weight,
        )
        if center is None:
            continue
        cx, cy = center
        error = math.hypot(cx - px, cy - py)
        if error > gate_m + max_gap_m:
            continue
        if min_angular_span_rad > 0.0:
            angles = sorted(
                math.atan2(q[2] - cy, q[1] - cx) for q in group
            )
            gaps = [
                (angles[(i + 1) % len(angles)] - angles[i]) % (2.0 * math.pi)
                for i in range(len(angles))
            ]
            span = 2.0 * math.pi - max(gaps)
            if span < min_angular_span_rad:
                continue
        score = (error, -len(group))
        if best is None or score < best[0]:
            best = (
                score,
                Ld06TargetObservation(
                    x_m=cx + laser_x_m,
                    y_m=cy + laser_y_m,
                    point_count=len(group),
                    nearest_range_m=nearest_range,
                    prediction_error_m=error,
                ),
            )
    return None if best is None else best[1]


def _algebraic_circle_center(points):
    """Return a linear least-squares circle centre seed, or None."""
    n = len(points)
    if n < 3:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    mean_sq = sum(p[0] * p[0] + p[1] * p[1] for p in points) / n
    h00 = h01 = h11 = b0 = b1 = 0.0
    for x, y in points:
        ax = 2.0 * (x - mx)
        ay = 2.0 * (y - my)
        rhs = x * x + y * y - mean_sq
        h00 += ax * ax
        h01 += ax * ay
        h11 += ay * ay
        b0 += ax * rhs
        b1 += ay * rhs
    det = h00 * h11 - h01 * h01
    if det <= 1e-10:
        return None
    return (
        (h11 * b0 - h01 * b1) / det,
        (-h01 * b0 + h00 * b1) / det,
    )


def _fit_cylinder_center(
    points: Sequence[tuple[float, float]],
    radius_m: float,
    *,
    initial: tuple[float, float],
    iterations: int = 25,
    max_rms_m: float = 0.08,
    tangential_prior_weight: float = 0.0,
    radial_prior_weight: float = 0.0,
) -> tuple[float, float] | None:
    """Fit a fixed-radius circle centre to a partial torso scan arc.

    The LD06 self-return cutoff and forward occlusion wedge can leave only a
    short side arc visible.  Multi-start avoids local minima when a seed lies
    inside the torso; the data residual selects the fit and distance to the
    tracked prediction breaks ties between mirror solutions.  Optional
    anisotropic prior weights are available for diagnostics.
    """
    if not points or not math.isfinite(radius_m) or radius_m <= 0.0:
        return None
    for weight in (tangential_prior_weight, radial_prior_weight):
        if not math.isfinite(weight) or weight < 0.0:
            return None
    prior_x, prior_y = float(initial[0]), float(initial[1])
    prior_norm = math.hypot(prior_x, prior_y)
    if prior_norm > 1e-6:
        radial_x, radial_y = prior_x / prior_norm, prior_y / prior_norm
    else:
        radial_x, radial_y = 1.0, 0.0
    tang_x, tang_y = -radial_y, radial_x
    # Prior precision in laser-frame x,y: p00,p01,p11.
    p00 = (radial_prior_weight * radial_x * radial_x
           + tangential_prior_weight * tang_x * tang_x)
    p01 = (radial_prior_weight * radial_x * radial_y
           + tangential_prior_weight * tang_x * tang_y)
    p11 = (radial_prior_weight * radial_y * radial_y
           + tangential_prior_weight * tang_y * tang_y)

    seeds = []
    alg = _algebraic_circle_center(points)
    if alg is not None and math.hypot(alg[0] - prior_x, alg[1] - prior_y) <= 1.5:
        seeds.append(alg)
    seeds.append((prior_x, prior_y))
    n = len(points)
    mean_x = sum(p[0] for p in points) / n
    mean_y = sum(p[1] for p in points) / n
    norm = math.hypot(mean_x, mean_y)
    if norm > 1e-6:
        seeds.append((
            mean_x - radius_m * mean_x / norm,
            mean_y - radius_m * mean_y / norm,
        ))

    best = None
    for seed_x, seed_y in seeds:
        cx, cy = seed_x, seed_y
        for _ in range(iterations):
            h00 = h01 = h11 = 0.0
            g0 = g1 = 0.0
            for x, y in points:
                dx = x - cx
                dy = y - cy
                dist = math.hypot(dx, dy)
                if dist < 1e-6:
                    continue
                err = dist - radius_m
                ux = -dx / dist
                uy = -dy / dist
                h00 += ux * ux
                h01 += ux * uy
                h11 += uy * uy
                g0 += ux * err
                g1 += uy * err
            ex = cx - prior_x
            ey = cy - prior_y
            g0 += p00 * ex + p01 * ey
            g1 += p01 * ex + p11 * ey
            lam = 1e-4 + 1e-3 * (h00 + h11)
            a00 = h00 + p00 + lam
            a01 = h01 + p01
            a11 = h11 + p11 + lam
            det = a00 * a11 - a01 * a01
            if det <= 1e-12:
                break
            sx = -(a11 * g0 - a01 * g1) / det
            sy = -(-a01 * g0 + a00 * g1) / det
            step = math.hypot(sx, sy)
            if step > 0.12:
                sx *= 0.12 / step
                sy *= 0.12 / step
            cx += sx
            cy += sy
            if step < 1e-5:
                break
        residual_sq = 0.0
        for x, y in points:
            err = math.hypot(x - cx, y - cy) - radius_m
            residual_sq += err * err
        rms = math.sqrt(residual_sq / n)
        if rms > max_rms_m:
            continue
        ex, ey = cx - prior_x, cy - prior_y
        prior_cost = p00 * ex * ex + 2.0 * p01 * ex * ey + p11 * ey * ey
        data_cost = residual_sq + prior_cost
        # Residual dominates; distance to the tracked prediction is only a
        # tie-break between equally good mirror solutions.
        cost = (round(data_cost, 8), prior_cost)
        if best is None or cost < best[0]:
            best = (cost, cx, cy)
    if best is None:
        return None
    return best[1], best[2]


def fuse_uwb_ld06(
    uwb_person_xy: tuple[float, float],
    ld06_observation: Ld06TargetObservation | None,
    *,
    ld06_weight: float = 0.65,
    max_disagreement_m: float = 0.45,
) -> tuple[float, float, str]:
    """Fuse UWB person position with an optional gated LD06 observation."""
    if not (math.isfinite(ld06_weight) and 0.0 <= ld06_weight <= 1.0):
        raise ValueError("ld06_weight must be in [0, 1]")
    if not (math.isfinite(max_disagreement_m) and max_disagreement_m >= 0.0):
        raise ValueError("max_disagreement_m must be non-negative")
    ux, uy = float(uwb_person_xy[0]), float(uwb_person_xy[1])
    if ld06_observation is None:
        return ux, uy, "uwb_only"
    lx, ly = ld06_observation.x_m, ld06_observation.y_m
    if math.hypot(lx - ux, ly - uy) > max_disagreement_m:
        return ux, uy, "uwb_only"
    weight = float(ld06_weight)
    return (
        (1.0 - weight) * ux + weight * lx,
        (1.0 - weight) * uy + weight * ly,
        "uwb+ld06",
    )


@dataclass(frozen=True)
class TrackedTarget:
    x_m: float
    y_m: float
    vx_mps: float
    vy_mps: float
    yaw_rad: float
    age_s: float
    source: str


class TargetFusionTracker:
    """Constant-velocity alpha-beta target filter with innovation gating.

    UWB fixes arrive at 5 Hz with survey-calibrated biases, outliers and
    dropouts.  LD06 clusters arrive at 10 Hz only while the person is outside
    the forward blind wedge.  Fresh LD06 direct range observations are
    preferred over UWB while the torso is visible; UWB covers the blind wedge
    and dropouts.  Target heading follows a low-pass filtered velocity vector
    so straight-line motion has a stable heading while turns are tracked
    without overshoot.
    """

    def __init__(
        self,
        *,
        uwb_gate_m: float = 0.45,
        ld06_gate_m: float = 0.55,
        uwb_alpha: float = 0.30,
        uwb_beta: float = 0.08,
        ld06_alpha: float = 0.85,
        ld06_beta: float = 0.35,
        ld06_priority_s: float = 0.25,
        max_prediction_s: float = 0.25,
        max_speed_mps: float = 3.0,
        heading_min_speed_mps: float = 0.35,
        heading_velocity_tau_s: float = 0.10,
        heading_warmup_s: float = 0.80,
    ) -> None:
        for value in (
            uwb_gate_m, ld06_gate_m, uwb_alpha, uwb_beta,
            ld06_alpha, ld06_beta, ld06_priority_s, max_prediction_s,
            max_speed_mps, heading_min_speed_mps, heading_velocity_tau_s,
            heading_warmup_s,
        ):
            if not math.isfinite(value):
                raise ValueError("tracker parameters must be finite")
        if uwb_gate_m <= 0.0 or ld06_gate_m <= 0.0:
            raise ValueError("tracker gates must be positive")
        if not (0.0 < uwb_alpha <= 1.0 and 0.0 < ld06_alpha <= 1.0):
            raise ValueError("tracker alpha must be in (0, 1]")
        if uwb_beta < 0.0 or ld06_beta < 0.0:
            raise ValueError("tracker beta must be non-negative")
        if max_prediction_s <= 0.0 or max_speed_mps <= 0.0:
            raise ValueError("prediction/speed limits must be positive")
        if (
            heading_min_speed_mps <= 0.0 or heading_velocity_tau_s <= 0.0
            or heading_warmup_s < 0.0
        ):
            raise ValueError("invalid heading estimator thresholds")
        if ld06_priority_s < 0.0:
            raise ValueError("ld06 priority window must be non-negative")
        self.uwb_gate_m = uwb_gate_m
        self.ld06_gate_m = ld06_gate_m
        self.uwb_alpha = uwb_alpha
        self.uwb_beta = uwb_beta
        self.ld06_alpha = ld06_alpha
        self.ld06_beta = ld06_beta
        self.ld06_priority_s = ld06_priority_s
        self.max_prediction_s = max_prediction_s
        self.max_speed_mps = max_speed_mps
        self.heading_min_speed_mps = heading_min_speed_mps
        self.heading_velocity_tau_s = heading_velocity_tau_s
        self.heading_warmup_s = heading_warmup_s
        self._heading_init_s: float | None = None
        self._heading_warm_active = False
        self.initialized = False
        self.x_m = 0.0
        self.y_m = 0.0
        self.vx_mps = 0.0
        self.vy_mps = 0.0
        self.yaw_rad = 0.0
        self._heading_vx_mps = 0.0
        self._heading_vy_mps = 0.0
        self._last_heading_x_m: float | None = None
        self._last_heading_y_m: float | None = None
        self.last_update_s: float | None = None
        self.last_measurement_s: float | None = None
        self.last_source = ""
        self.last_uwb_s: float | None = None
        self.last_ld06_s: float | None = None
        self.last_ld06_or_init_s: float | None = None

    def predict(self, now_s: float) -> tuple[float, float]:
        if not self.initialized or self.last_update_s is None:
            return self.x_m, self.y_m
        dt = max(0.0, min(self.max_prediction_s, now_s - self.last_update_s))
        return self.x_m + self.vx_mps * dt, self.y_m + self.vy_mps * dt

    def update(
        self,
        now_s: float,
        x_m: float,
        y_m: float,
        *,
        kind: str,
        fallback_yaw_rad: float = 0.0,
    ) -> bool:
        if not math.isfinite(now_s) or not (
            math.isfinite(x_m) and math.isfinite(y_m)
        ):
            return False
        kind = str(kind).lower()
        if kind not in ("uwb", "ld06"):
            raise ValueError("measurement kind must be uwb or ld06")
        if (
            self.initialized
            and kind == "uwb"
            and self.last_ld06_s is not None
            and now_s - self.last_ld06_s <= self.ld06_priority_s
        ):
            # LD06 direct range is much more accurate than UWB near heel;
            # don't let UWB multipath bias pull the fused track while the
            # person is visible to the lidar.
            return False
        if not self.initialized:
            self.initialized = True
            self.x_m = float(x_m)
            self.y_m = float(y_m)
            self.vx_mps = 0.0
            self.vy_mps = 0.0
            self.yaw_rad = normalise_angle(float(fallback_yaw_rad))
            self._heading_init_s = now_s
            self._last_heading_x_m = self.x_m
            self._last_heading_y_m = self.y_m
            self.last_update_s = now_s
            self.last_measurement_s = now_s
            self.last_source = kind
            self.last_ld06_or_init_s = now_s
            if kind == "uwb":
                self.last_uwb_s = now_s
            else:
                self.last_ld06_s = now_s
            return True

        dt = 0.0 if self.last_update_s is None else max(
            0.0, min(0.50, now_s - self.last_update_s)
        )
        pred_x, pred_y = self.predict(now_s)
        # Use the full elapsed time since the previous measurement for the
        # innovation prediction, capped so a long gap cannot fling the track.
        if dt <= 0.50:
            pred_x = self.x_m + self.vx_mps * dt
            pred_y = self.y_m + self.vy_mps * dt
        else:
            pred_x, pred_y = self.x_m, self.y_m
        gate = self.uwb_gate_m if kind == "uwb" else self.ld06_gate_m
        if kind == "ld06" and self.last_ld06_or_init_s is not None:
            quiet_ld06 = max(0.0, now_s - self.last_ld06_or_init_s)
            if quiet_ld06 > 0.75:
                gate = min(
                    1.50,
                    gate + 0.80 * (quiet_ld06 - 0.75),
                )
        # Widen the gate only when measurements have been absent long enough
        # that the target may legitimately have moved beyond the base gate.
        # This prevents a brief run of outliers or a missed UWB block from
        # locking out every later valid fix.
        since_accept = max(0.0, now_s - self.last_measurement_s)
        gate = min(gate + 1.6 * max(0.0, since_accept - 0.30), gate + 0.85)
        ix = float(x_m) - pred_x
        iy = float(y_m) - pred_y
        if math.hypot(ix, iy) > gate:
            return False

        if kind == "uwb":
            alpha = self.uwb_alpha
            beta = self.uwb_beta
            self.last_uwb_s = now_s
        else:
            alpha = self.ld06_alpha
            beta = self.ld06_beta
            self.last_ld06_s = now_s
            self.last_ld06_or_init_s = now_s
        self.x_m = pred_x + alpha * ix
        self.y_m = pred_y + alpha * iy
        innovation = math.hypot(ix, iy)
        if dt > 0.02:
            # On a large correction (e.g. LD06 reacquiring against UWB
            # drift), do not charge the jump to the constant-velocity state.
            vel_ix = ix if innovation <= 0.18 else 0.0
            vel_iy = iy if innovation <= 0.18 else 0.0
            self.vx_mps += beta * vel_ix / dt
            self.vy_mps += beta * vel_iy / dt
        speed = math.hypot(self.vx_mps, self.vy_mps)
        if speed > self.max_speed_mps:
            scale = self.max_speed_mps / speed
            self.vx_mps *= scale
            self.vy_mps *= scale

        # Target heading follows the low-pass filtered constant-velocity
        # tracker state.  The speed gate keeps stationary range jitter from
        # spinning the heading; a real walking target is well above it.
        warm = (
            self._heading_init_s is None
            or now_s - self._heading_init_s >= self.heading_warmup_s
        )
        if warm and not self._heading_warm_active:
            # Discard convergence velocity accumulated while the first UWB/LD06
            # fixes were pulling the track onto the target; otherwise a static
            # target can acquire a spurious heading at warm-up end.
            self._heading_warm_active = True
            self.vx_mps = 0.0
            self.vy_mps = 0.0
            self._heading_vx_mps = 0.0
            self._heading_vy_mps = 0.0
        if warm and dt > 0.01:
            blend = 1.0 - math.exp(-dt / self.heading_velocity_tau_s)
            self._heading_vx_mps += blend * (
                self.vx_mps - self._heading_vx_mps
            )
            self._heading_vy_mps += blend * (
                self.vy_mps - self._heading_vy_mps
            )
        elif not warm:
            self._heading_vx_mps = 0.0
            self._heading_vy_mps = 0.0
        if (
            warm
            and math.hypot(self._heading_vx_mps, self._heading_vy_mps)
            >= self.heading_min_speed_mps
        ):
            self.yaw_rad = normalise_angle(
                math.atan2(self._heading_vy_mps, self._heading_vx_mps)
            )
        self.last_update_s = now_s
        self.last_measurement_s = now_s
        self.last_source = kind
        return True

    def state(self, now_s: float, *, timeout_s: float) -> TrackedTarget | None:
        if (
            not self.initialized
            or self.last_measurement_s is None
        ):
            return None
        age = now_s - self.last_measurement_s
        if age < -0.1 or age > timeout_s:
            return None
        px, py = self.predict(now_s)
        if self.last_ld06_s is not None and now_s - self.last_ld06_s <= 0.30:
            source = "uwb+ld06"
        elif self.last_uwb_s is not None and now_s - self.last_uwb_s <= 0.60:
            source = "uwb"
        else:
            source = self.last_source or "none"
        return TrackedTarget(
            x_m=px,
            y_m=py,
            vx_mps=self.vx_mps,
            vy_mps=self.vy_mps,
            yaw_rad=self.yaw_rad,
            age_s=age,
            source=source,
        )
