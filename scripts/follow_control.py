"""Pure risk-speed and ground-truth heel-follow control logic for K9.

This module contains no ROS imports so the speed governor and motion law can
be unit-tested independently of a running robot or simulator.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


class RiskMode:
    OPEN = "OPEN"
    RESTRICTED = "RESTRICTED"


@dataclass(frozen=True)
class RiskConfig:
    open_speed_mps: float = 1.30
    restricted_speed_mps: float = 0.20
    open_angular_speed_radps: float = 1.25
    restricted_angular_speed_radps: float = 0.40
    open_clearance_m: float = 2.20
    restricted_clearance_m: float = 1.60
    open_confirm_s: float = 0.50
    scan_timeout_s: float = 0.50
    self_min_range_m: float = 0.35
    max_angle_rad: float = 2.40
    target_mask_radius_m: float = 0.55


@dataclass(frozen=True)
class RiskStatus:
    mode: str
    clearance_m: float
    speed_limit_mps: float
    angular_limit_radps: float
    scan_ok: bool


class RiskSpeedGovernor:
    """Choose the follow speed envelope from nearby LD06 clearance.

    'RESTRICTED' is always the safe startup state. It switches to 'OPEN' only
    after seeing >= open_clearance_m continuously for open_confirm_s, and drops
    back immediately below restricted_clearance_m. This gives K9 a 0.20 m/s
    envelope near doorways and static clutter while permitting normal walking
    speed in open space.
    """

    def __init__(self, config: RiskConfig | None = None) -> None:
        self.config = config or RiskConfig()
        self.mode = RiskMode.RESTRICTED
        self._open_since = None
        self._last_clearance = 0.0
        self.last_nearest = None

    def status(
        self,
        clearance_m: float = 0.0,
        scan_ok: bool = True,
    ) -> RiskStatus:
        cfg = self.config
        if not scan_ok:
            return RiskStatus(
                mode=RiskMode.RESTRICTED,
                clearance_m=clearance_m,
                speed_limit_mps=0.0,
                angular_limit_radps=0.0,
                scan_ok=False,
            )
        if self.mode == RiskMode.OPEN:
            return RiskStatus(
                mode=self.mode,
                clearance_m=clearance_m,
                speed_limit_mps=cfg.open_speed_mps,
                angular_limit_radps=cfg.open_angular_speed_radps,
                scan_ok=True,
            )
        return RiskStatus(
            mode=self.mode,
            clearance_m=clearance_m,
            speed_limit_mps=cfg.restricted_speed_mps,
            angular_limit_radps=cfg.restricted_angular_speed_radps,
            scan_ok=True,
        )

    def update(
        self,
        ranges,
        angle_min: float,
        angle_increment: float,
        stamp_s: float,
        now_s: float,
        *,
        ignore_center: tuple[float, float] | None = None,
    ) -> RiskStatus:
        cfg = self.config
        if ranges is None:
            return self.status(0.0, False)
        age = now_s - stamp_s
        if (
            not math.isfinite(age)
            or age < -0.5
            or age > cfg.scan_timeout_s
        ):
            return self.status(0.0, False)

        ignore = None
        if ignore_center is not None and cfg.target_mask_radius_m > 0.0:
            try:
                ix = float(ignore_center[0])
                iy = float(ignore_center[1])
            except (TypeError, ValueError, IndexError):
                ix = iy = math.nan
            if math.isfinite(ix) and math.isfinite(iy):
                ignore = (ix, iy)

        clearance = math.inf
        nearest = None
        for i, raw in enumerate(ranges):
            try:
                r = float(raw)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(r) or r < cfg.self_min_range_m:
                continue
            angle = angle_min + i * angle_increment
            if abs(angle) > cfg.max_angle_rad:
                continue
            if ignore is not None:
                px = r * math.cos(angle)
                py = r * math.sin(angle)
                if (
                    math.hypot(px - ignore[0], py - ignore[1])
                    <= cfg.target_mask_radius_m
                ):
                    continue
            if r < clearance:
                clearance = r
                nearest = (
                    round(r, 3),
                    round(angle, 3),
                    round(r * math.cos(angle), 3),
                    round(r * math.sin(angle), 3),
                )
        self._last_clearance = clearance
        self.last_nearest = nearest

        if self.mode == RiskMode.OPEN:
            if clearance < cfg.restricted_clearance_m:
                self.mode = RiskMode.RESTRICTED
                self._open_since = None
        else:
            if clearance >= cfg.open_clearance_m:
                if self._open_since is None:
                    self._open_since = now_s
                if now_s - self._open_since >= cfg.open_confirm_s:
                    self.mode = RiskMode.OPEN
            else:
                self._open_since = None
        return self.status(clearance, True)


@dataclass(frozen=True)
class FollowMotionConfig:
    max_accel_mps2: float = 0.278912
    max_decel_mps2: float = 2.00
    max_angular_accel_radps2: float = 2.7
    goal_timeout_s: float = 0.55
    lookahead_s: float = 0.0
    position_gain_s_inv: float = 2.2
    heading_gain_s_inv: float = 3.2
    stationary_speed_mps: float = 0.05
    arrival_radius_m: float = 0.07
    yaw_tolerance_rad: float = 0.12
    rotate_in_place_threshold_rad: float = 0.35
    heading_scale_threshold_rad: float = 1.20
    goal_velocity_tau_s: float = 0.05
    goal_velocity_window_s: float = 0.12
    max_target_speed_mps: float = 2.0
    max_target_yaw_rate_radps: float = 3.0
    person_radius_m: float = 0.25
    footprint_half_length_m: float = 0.525
    footprint_half_width_m: float = 0.245
    person_safety_margin_m: float = 0.12
    turn_safety_margin_m: float = 0.0
    person_brake_clearance_m: float = 0.0
    moving_heading_limit_rad: float = 0.0
    person_avoid_gain_s_inv: float = 1.5
    person_avoid_max_speed_mps: float = 1.0
    # Around-target voice-turn arcs (TURN_LEFT/RIGHT while at heel).
    heel_right_offset_m: float = 0.55
    heel_forward_offset_m: float = 0.056
    turn_arc_speed_mps: float = 0.45
    turn_arc_progress_gain_s_inv: float = 4.0
    turn_arc_complete_angle_rad: float = 0.03
    turn_arc_radial_gain_s_inv: float = 2.0
    turn_arc_radial_max_error_m: float = 0.25


TURN_LEFT_ARC = "TURN_LEFT_ARC"
TURN_RIGHT_ARC = "TURN_RIGHT_ARC"
TURN_ARC_STATES = frozenset((TURN_LEFT_ARC, TURN_RIGHT_ARC))


def normalise_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def world_to_base(
    target_x: float,
    target_y: float,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
) -> tuple[float, float]:
    dx = target_x - robot_x
    dy = target_y - robot_y
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def person_footprint_clearance(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    person_x: float,
    person_y: float,
    person_radius_m: float = 0.25,
    half_length_m: float = 0.525,
    half_width_m: float = 0.245,
) -> float:
    """Signed distance from the person cylinder to the oriented footprint."""
    if (
        person_radius_m < 0.0
        or half_length_m <= 0.0
        or half_width_m <= 0.0
        or not all(math.isfinite(v) for v in (
            robot_x, robot_y, robot_yaw, person_x, person_y,
            person_radius_m, half_length_m, half_width_m,
        ))
    ):
        raise ValueError("invalid person or footprint geometry")
    px, py = world_to_base(
        person_x, person_y, robot_x, robot_y, robot_yaw
    )
    qx = max(-half_length_m, min(half_length_m, px))
    qy = max(-half_width_m, min(half_width_m, py))
    return math.hypot(px - qx, py - qy) - person_radius_m


class FollowVelocityController:
    """Pure pursuit-style controller for a moving right-hand heel pose.

    The controller estimates the heel's velocity from successive heel goals,
    adds a position correction, limits the result to the risk governor's
    envelope and applies smooth acceleration/braking limits.
    """

    ACTIVE_STATES = {"COME_TO_HEEL", "HEEL_HOLD", "FOLLOW"}

    def __init__(self, config: FollowMotionConfig | None = None) -> None:
        self.config = config or FollowMotionConfig()
        self.has_goal = False
        self.goal_x = self.goal_y = self.goal_yaw = 0.0
        self.goal_stamp_s = None
        self._goal_history = []
        self._last_goal_x = self._last_goal_y = self._last_goal_yaw = 0.0
        self._last_goal_stamp_s = None
        self.goal_vx_mps = 0.0
        self.goal_vy_mps = 0.0
        self.goal_wz_radps = 0.0
        self._v_cmd = 0.0
        self._w_cmd = 0.0
        self._last_step_s = None
        # Around-target turn-arc maneuver state. The arc is driven directly
        # from the live target pose; it does not consume heel_goal messages.
        self._arc_state = None
        self._arc_started = False
        self._arc_direction = 0
        self._arc_end_theta = 0.0
        self._arc_last_desired_heading = None
        self.arc_status = "IDLE"
        self.arc_error = ""

    def set_goal(
        self,
        x: float,
        y: float,
        yaw: float,
        stamp_s: float,
    ) -> None:
        if not all(math.isfinite(v) for v in (x, y, yaw, stamp_s)):
            return
        if self.has_goal and self.goal_stamp_s is not None:
            if stamp_s <= self.goal_stamp_s:
                return
        self._goal_history.append((stamp_s, x, y, yaw))
        cutoff = stamp_s - 0.5
        while self._goal_history and self._goal_history[0][0] < cutoff:
            self._goal_history.pop(0)
        reference = None
        window = max(0.0, float(self.config.goal_velocity_window_s))
        for entry in self._goal_history:
            if stamp_s - entry[0] >= window:
                reference = entry
                break
        if (
            self.has_goal
            and reference is not None
            and stamp_s - reference[0] <= 0.50
            and stamp_s > reference[0]
        ):
            ref_stamp, ref_x, ref_y, ref_yaw = reference
            dt = stamp_s - ref_stamp
            raw_vx = (x - ref_x) / dt
            raw_vy = (y - ref_y) / dt
            raw_wz = normalise_angle(yaw - ref_yaw) / dt
            cfg = self.config
            raw_vx = max(-cfg.max_target_speed_mps,
                         min(cfg.max_target_speed_mps, raw_vx))
            raw_vy = max(-cfg.max_target_speed_mps,
                         min(cfg.max_target_speed_mps, raw_vy))
            raw_wz = max(-cfg.max_target_yaw_rate_radps,
                         min(cfg.max_target_yaw_rate_radps, raw_wz))
            alpha = 1.0 - math.exp(-dt / cfg.goal_velocity_tau_s)
            self.goal_vx_mps += alpha * (raw_vx - self.goal_vx_mps)
            self.goal_vy_mps += alpha * (raw_vy - self.goal_vy_mps)
            self.goal_wz_radps += alpha * (raw_wz - self.goal_wz_radps)
        elif not self.has_goal or stamp_s - self._last_goal_stamp_s > 0.5:
            # First goal or recovery after a gap: do not create a fake kick.
            self.goal_vx_mps = 0.0
            self.goal_vy_mps = 0.0
            self.goal_wz_radps = 0.0

        self.goal_x, self.goal_y, self.goal_yaw = x, y, yaw
        self.goal_stamp_s = stamp_s
        self._last_goal_x, self._last_goal_y = x, y
        self._last_goal_yaw = yaw
        self._last_goal_stamp_s = stamp_s
        self.has_goal = True

    def _clamp(self, value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def _limit_linear(self, current: float, target: float, dt: float) -> float:
        """Rate-limit linear speed with symmetric accel and braking limits.

        Acceleration from rest (in either direction) uses max_accel_mps2;
        reducing speed magnitude uses max_decel_mps2. Reversing direction
        brakes to zero first so a forward command cannot jump to reverse.
        """
        if target == 0.0 and current == 0.0:
            return 0.0
        accel_step = self.config.max_accel_mps2 * dt
        decel_step = self.config.max_decel_mps2 * dt
        if current == 0.0:
            return math.copysign(min(abs(target), accel_step), target)
        same_direction = (current > 0.0) == (target > 0.0) and target != 0.0
        if same_direction:
            step = (
                accel_step
                if abs(target) >= abs(current)
                else decel_step
            )
            if target > current:
                return min(target, current + step)
            if target < current:
                return max(target, current - step)
            return target
        # Brake toward zero before changing direction.
        if abs(current) <= decel_step:
            return 0.0
        return current - math.copysign(decel_step, current)

    def step(
        self,
        now_s: float,
        robot_x: float,
        robot_y: float,
        robot_yaw: float,
        state: str,
        risk: RiskStatus,
        person_pose: tuple[float, float] | None = None,
        person_yaw: float | None = None,
        target_velocity: tuple[float, float] | None = None,
    ) -> tuple[float, float, dict]:
        cfg = self.config
        dt = 0.05
        if self._last_step_s is not None:
            candidate = now_s - self._last_step_s
            if 0.001 < candidate < 0.25:
                dt = candidate
        self._last_step_s = now_s

        goal_age_s = math.inf
        if self.has_goal and self.goal_stamp_s is not None:
            goal_age_s = max(0.0, now_s - self.goal_stamp_s)
        active = (
            state in self.ACTIVE_STATES
            and self.has_goal
            and goal_age_s <= cfg.goal_timeout_s
            and risk.scan_ok
        )

        is_arc = state in TURN_ARC_STATES
        if not is_arc and self._arc_state is not None:
            self._arc_state = None
            self._arc_started = False
            self._arc_last_desired_heading = None
            self.arc_status = "IDLE"
            self.arc_error = ""
        if is_arc and state != self._arc_state:
            self._arc_state = state
            self._arc_started = False
            self._arc_direction = 1 if state == TURN_LEFT_ARC else -1
            self._arc_end_theta = 0.0
            self._arc_last_desired_heading = None
            self.arc_status = "RUNNING"
            self.arc_error = ""

        target_v = 0.0
        target_w = 0.0
        heading_error = 0.0
        distance = math.inf
        mode_note = "inactive"
        person_clearance = None
        person_avoid_active = False
        arc_remaining = None

        if is_arc:
            person_xy_ok = False
            person_x = person_y = math.nan
            if person_pose is not None:
                try:
                    person_x = float(person_pose[0])
                    person_y = float(person_pose[1])
                except (TypeError, ValueError, IndexError):
                    person_x = person_y = math.nan
                person_xy_ok = (
                    math.isfinite(person_x) and math.isfinite(person_y)
                    and person_yaw is not None
                    and math.isfinite(float(person_yaw))
                )
            if not person_xy_ok:
                mode_note = "turn_arc_wait_target"
            elif self.arc_status == "DONE":
                mode_note = "turn_arc_done"
            elif not risk.scan_ok:
                mode_note = "turn_arc_wait_scan"
            else:
                person_clearance = person_footprint_clearance(
                    robot_x, robot_y, robot_yaw,
                    person_x, person_y,
                    cfg.person_radius_m,
                    cfg.footprint_half_length_m,
                    cfg.footprint_half_width_m,
                )
                radius_nominal = math.hypot(
                    cfg.heel_right_offset_m, cfg.heel_forward_offset_m
                )
                if not self._arc_started:
                    start_theta = math.atan2(
                        robot_y - person_y, robot_x - person_x
                    )
                    self._arc_end_theta = normalise_angle(
                        start_theta
                        + self._arc_direction * (math.pi / 2.0)
                    )
                    self._arc_started = True
                dx_t = robot_x - person_x
                dy_t = robot_y - person_y
                radius = math.hypot(dx_t, dy_t)
                theta = math.atan2(dy_t, dx_t)
                remaining = self._arc_direction * normalise_angle(
                    self._arc_end_theta - theta
                )
                arc_remaining = remaining
                if remaining <= cfg.turn_arc_complete_angle_rad:
                    self.arc_status = "DONE"
                    mode_note = "turn_arc_done"
                else:
                    omega_limit = min(
                        risk.angular_limit_radps,
                        cfg.turn_arc_speed_mps / radius_nominal,
                        risk.speed_limit_mps / radius_nominal,
                    )
                    omega_mag = min(
                        omega_limit,
                        cfg.turn_arc_progress_gain_s_inv * max(remaining, 0.0),
                    )
                    theta_dot = self._arc_direction * omega_mag
                    tangent_speed = radius_nominal * omega_mag
                    tx_t = -math.sin(theta)
                    ty_t = math.cos(theta)
                    vx_des = (
                        self._arc_direction * tangent_speed * tx_t
                    )
                    vy_des = (
                        self._arc_direction * tangent_speed * ty_t
                    )
                    # Correct radial drift back toward the heel orbit radius.
                    if radius > 1e-6:
                        radial_error = max(
                            -cfg.turn_arc_radial_max_error_m,
                            min(cfg.turn_arc_radial_max_error_m,
                                radius - radius_nominal),
                        )
                        radial_speed = (
                            -cfg.turn_arc_radial_gain_s_inv * radial_error
                        )
                        vx_des += radial_speed * (dx_t / radius)
                        vy_des += radial_speed * (dy_t / radius)
                    if (
                        person_clearance is not None
                        and person_clearance < cfg.person_safety_margin_m
                    ):
                        away_x = robot_x - person_x
                        away_y = robot_y - person_y
                        away_norm = math.hypot(away_x, away_y)
                        if away_norm < 1e-4:
                            away_x = math.cos(robot_yaw)
                            away_y = math.sin(robot_yaw)
                            away_norm = 1.0
                        push = min(
                            cfg.person_avoid_max_speed_mps,
                            cfg.person_avoid_gain_s_inv * (
                                cfg.person_safety_margin_m
                                - person_clearance
                            ),
                        )
                        vx_des += push * away_x / away_norm
                        vy_des += push * away_y / away_norm
                    # Follow a translating target: carry its translation while
                    # still orbiting relative to the live target position.
                    tvx = tvy = 0.0
                    if target_velocity is not None:
                        try:
                            tvx = float(target_velocity[0])
                            tvy = float(target_velocity[1])
                        except (TypeError, ValueError, IndexError):
                            tvx = tvy = 0.0
                        if not (math.isfinite(tvx) and math.isfinite(tvy)):
                            tvx = tvy = 0.0
                    # Reserve speed budget for the target's translation so the
                    # relative orbit is slowed instead of dropping behind.
                    target_speed = math.hypot(tvx, tvy)
                    relative_budget = max(
                        0.0, risk.speed_limit_mps - target_speed
                    )
                    relative_speed = math.hypot(vx_des, vy_des)
                    relative_mag = min(relative_speed, relative_budget)
                    if (
                        relative_speed > relative_budget
                        and relative_speed > 1e-9
                    ):
                        scale = relative_budget / relative_speed
                        vx_des *= scale
                        vy_des *= scale
                    vx_des += tvx
                    vy_des += tvy
                    desired_speed = math.hypot(vx_des, vy_des)
                    if (
                        desired_speed > risk.speed_limit_mps
                        and desired_speed > 1e-9
                    ):
                        scale = risk.speed_limit_mps / desired_speed
                        vx_des *= scale
                        vy_des *= scale
                        desired_speed = risk.speed_limit_mps
                    if desired_speed > 1e-6:
                        motion_heading = math.atan2(vy_des, vx_des)
                    else:
                        motion_heading = theta + math.pi / 2.0
                    if self._arc_direction > 0:
                        desired_heading = motion_heading
                    else:
                        # Right turn reverses around the target while keeping
                        # the robot facing the same way as the target.
                        desired_heading = normalise_angle(
                            motion_heading + math.pi
                        )
                    heading_feedforward = 0.0
                    if self._arc_last_desired_heading is not None:
                        heading_feedforward = normalise_angle(
                            desired_heading - self._arc_last_desired_heading
                        ) / dt
                        limit = risk.angular_limit_radps
                        heading_feedforward = self._clamp(
                            heading_feedforward, limit
                        )
                    self._arc_last_desired_heading = desired_heading
                    heading_error = normalise_angle(
                        desired_heading - robot_yaw
                    )
                    scale = max(0.0, math.cos(heading_error))
                    if (
                        abs(heading_error)
                        > cfg.heading_scale_threshold_rad
                    ):
                        scale = 0.0
                    target_v = (
                        self._arc_direction * desired_speed * scale
                    )
                    target_w = (
                        heading_feedforward
                        + cfg.heading_gain_s_inv * heading_error
                    )
                    mode_note = (
                        "turn_left_arc"
                        if self._arc_direction > 0
                        else "turn_right_arc"
                    )
        elif active:
            if person_pose is not None:
                try:
                    person_x = float(person_pose[0])
                    person_y = float(person_pose[1])
                except (TypeError, ValueError, IndexError):
                    person_x = person_y = math.nan
                if math.isfinite(person_x) and math.isfinite(person_y):
                    person_clearance = person_footprint_clearance(
                        robot_x, robot_y, robot_yaw,
                        person_x, person_y,
                        cfg.person_radius_m,
                        cfg.footprint_half_length_m,
                        cfg.footprint_half_width_m,
                    )
            hx = self.goal_x + self.goal_vx_mps * cfg.lookahead_s
            hy = self.goal_y + self.goal_vy_mps * cfg.lookahead_s
            dx = hx - robot_x
            dy = hy - robot_y
            dx0 = self.goal_x - robot_x
            dy0 = self.goal_y - robot_y
            distance = math.hypot(dx0, dy0)
            target_speed = math.hypot(
                self.goal_vx_mps, self.goal_vy_mps
            )
            speed_limit = risk.speed_limit_mps
            angular_limit = risk.angular_limit_radps
            x_vel_world = self.goal_vx_mps
            y_vel_world = self.goal_vy_mps

            if target_speed < cfg.stationary_speed_mps:
                # Stationary heel: approach to a point and finish aligned
                # with the person's heading.
                mode_note = "stationary"
                if distance <= cfg.arrival_radius_m:
                    yaw_error = normalise_angle(
                        self.goal_yaw - robot_yaw
                    )
                    heading_error = yaw_error
                    if abs(yaw_error) > cfg.yaw_tolerance_rad:
                        target_w = self._clamp(
                            cfg.heading_gain_s_inv * yaw_error,
                            angular_limit,
                        )
                    else:
                        target_v = target_w = 0.0
                        mode_note = "arrived"
                else:
                    angle_to_heel = math.atan2(dy0, dx0)
                    goal_yaw_error = normalise_angle(
                        self.goal_yaw - robot_yaw
                    )
                    gx_base, gy_base = world_to_base(
                        self.goal_x, self.goal_y,
                        robot_x, robot_y, robot_yaw,
                    )
                    # After an emergency stop or target stop K9 can overshoot
                    # slightly beyond the right-hand heel. Rotating in place
                    # beside the person sweeps the 1.05 m footprint toward
                    # them; reverse to the heel while keeping heading instead.
                    if (
                        gx_base < -0.05
                        and distance <= 1.20
                        and abs(goal_yaw_error) <= 0.60
                    ):
                        reverse_heading = normalise_angle(
                            angle_to_heel - math.pi
                        )
                        heading_error = normalise_angle(
                            reverse_heading - robot_yaw
                        )
                        target_w = self._clamp(
                            cfg.heading_gain_s_inv * heading_error,
                            angular_limit,
                        )
                        brake_speed = math.sqrt(max(
                            0.0,
                            2.0 * cfg.max_decel_mps2
                            * max(0.0, distance - cfg.arrival_radius_m),
                        ))
                        approach_speed = min(
                            speed_limit,
                            cfg.position_gain_s_inv * distance,
                            brake_speed,
                        )
                        target_v = -approach_speed * max(
                            0.0, math.cos(heading_error)
                        )
                        mode_note = "reverse_to_heel"
                    else:
                        heading_error = normalise_angle(
                            angle_to_heel - robot_yaw
                        )
                        target_w = self._clamp(
                            cfg.heading_gain_s_inv * heading_error,
                            angular_limit,
                        )
                        if (
                            abs(heading_error)
                            > cfg.rotate_in_place_threshold_rad
                        ):
                            target_v = 0.0
                            mode_note = "rotate_to_heel"
                        else:
                            brake_speed = math.sqrt(max(
                                0.0,
                                2.0 * cfg.max_decel_mps2
                                * max(0.0, distance - cfg.arrival_radius_m),
                            ))
                            approach_speed = min(
                                speed_limit,
                                cfg.position_gain_s_inv * distance,
                                brake_speed,
                            )
                            target_v = approach_speed * max(
                                0.0, math.cos(heading_error)
                            )
            else:
                # Moving heel: match target velocity with a position
                # correction and steer along the resulting velocity vector.
                mode_note = "moving"
                vx_des = self.goal_vx_mps + cfg.position_gain_s_inv * dx
                vy_des = self.goal_vy_mps + cfg.position_gain_s_inv * dy
                turn_activity = min(
                    1.0, abs(self.goal_wz_radps) / 0.50
                )
                safety_margin = (
                    cfg.person_safety_margin_m
                    + turn_activity * cfg.turn_safety_margin_m
                )
                if (
                    person_clearance is not None
                    and person_clearance < safety_margin
                ):
                    away_x = robot_x - person_x
                    away_y = robot_y - person_y
                    away_norm = math.hypot(away_x, away_y)
                    if away_norm < 1e-4:
                        if math.hypot(vx_des, vy_des) > 1e-6:
                            away_x, away_y = -vx_des, -vy_des
                        else:
                            away_x = -math.cos(self.goal_yaw)
                            away_y = -math.sin(self.goal_yaw)
                        away_norm = math.hypot(away_x, away_y)
                    if away_norm > 1e-9:
                        push = min(
                            cfg.person_avoid_max_speed_mps,
                            cfg.person_avoid_gain_s_inv
                            * (safety_margin - person_clearance),
                        )
                        vx_des += push * away_x / away_norm
                        vy_des += push * away_y / away_norm
                        person_avoid_active = True
                        mode_note = "moving_person_avoid"
                desired_speed = math.hypot(vx_des, vy_des)
                if desired_speed > 1e-6:
                    desired_heading = math.atan2(vy_des, vx_des)
                else:
                    desired_heading = self.goal_yaw
                if cfg.moving_heading_limit_rad > 0.0:
                    rel = normalise_angle(
                        desired_heading - self.goal_yaw
                    )
                    rel = self._clamp(rel, cfg.moving_heading_limit_rad)
                    desired_heading = normalise_angle(
                        self.goal_yaw + rel
                    )
                heading_error = normalise_angle(
                    desired_heading - robot_yaw
                )
                scale = max(0.0, math.cos(heading_error))
                if abs(heading_error) > cfg.heading_scale_threshold_rad:
                    scale = 0.0
                target_v = min(speed_limit, desired_speed) * scale
                if (
                    person_clearance is not None
                    and cfg.person_brake_clearance_m > 0.0
                ):
                    brake_scale = max(
                        0.0,
                        min(
                            1.0,
                            person_clearance / cfg.person_brake_clearance_m,
                        ),
                    )
                    target_v *= brake_scale
                target_w = self._clamp(
                    cfg.heading_gain_s_inv * heading_error
                    + self.goal_wz_radps,
                    angular_limit,
                )

        # Smooth the actuator request so the mux never sees a speed step.
        self._v_cmd = self._limit_linear(self._v_cmd, target_v, dt)
        if abs(self._v_cmd) < 0.005:
            self._v_cmd = 0.0

        angular_limit = max(
            1e-6, risk.angular_limit_radps
            if risk.scan_ok else 0.0
        )
        target_w = self._clamp(target_w, angular_limit)
        if target_w > self._w_cmd:
            self._w_cmd = min(
                target_w,
                self._w_cmd + cfg.max_angular_accel_radps2 * dt,
            )
        else:
            self._w_cmd = max(
                target_w,
                self._w_cmd - cfg.max_angular_accel_radps2 * dt,
            )
        self._w_cmd = self._clamp(self._w_cmd, angular_limit)
        if abs(self._w_cmd) < 0.002:
            self._w_cmd = 0.0

        debug = {
            "mode": mode_note,
            "distance_m": distance,
            "heading_error_rad": heading_error,
            "target_speed_mps": math.hypot(
                self.goal_vx_mps, self.goal_vy_mps
            ),
            "goal_age_s": goal_age_s,
            "person_clearance_m": person_clearance,
            "person_avoid_active": person_avoid_active,
            "turn_arc_remaining_rad": arc_remaining,
            "turn_arc_status": self.arc_status,
        }
        return self._v_cmd, self._w_cmd, debug


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)
