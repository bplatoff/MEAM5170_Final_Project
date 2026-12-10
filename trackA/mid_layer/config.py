"""Settings of the mid-layer tube MPC (task 2.4). See trackA/plans/mid_lvl_MPC_24.md."""
from dataclasses import dataclass

import numpy as np

from planning.robot_footprint import three_circle_parameters

POLYGON_SIDES = 16                             # the QP's polygons for its acceleration, slope friction and speed circles
INSCRIBED = float(np.cos(np.pi / POLYGON_SIDES))  # face distance of a polygon whose corners sit on its circle


@dataclass(frozen=True)
class MidLayerConfig:
    # Friction (decisions B2, B4). The tube is sized by mu_plan - mu_lo; delta is grip reserved for the LQR correction.
    mu_plan: float = 0.5
    mu_lo: float = 0.3
    delta: float = 0.05
    gravity: float = 9.81
    r0: float = 0.21                # Task 2.5 residual disturbance allowance in P-norm units

    # Timing [s]. Both periods must be whole multiples of the simulation step.
    dt_fb: float = 0.02             # LQR, yaw and command update; must match the error model's dt
    dt_qp: float = 0.10             # nominal QP period and prediction step
    horizon: int = 20               # QP stages (2 s)

    # Footprint. "three_circle" is the default; "single_circle" is one circle around the whole body, for comparison.
    footprint: str = "three_circle"
    robot_length: float = 0.7
    robot_width: float = 0.31
    r_safety_three: float = 0.05    # each of the three circles: 0.194 + 0.05 = 0.244 m
    r_safety_one: float = 0.10      # the one circle: 0.383 + 0.10 = 0.483 m
    eps_yaw: float = 0.10           # [rad] yaw-tracking allowance; placeholder until task 2.5 measures it

    # Limits
    v_max: float = 0.5              # [m/s] nominal speed
    v_cmd_max: float = 0.8          # [m/s] command sent to Quadruped-PyMPC
    v_cmd_max_lateral: float = 0.4  # [m/s] sideways command
    v_ramp: float = 0.18            # [m/s] reference speed on a course with a ramp: at cones of 0.3 the robot saturates
                                    # near 0.24 m/s on the 10 deg ramp (trackA/results/step_test/ramp_speed.json)
    v_cmd_max_ramp: float = 0.45    # [m/s] commanding more than this on the ramp gains almost no speed
    w_max: float = 0.6              # [rad/s] yaw-rate command
    yaw_ref_rate: float = 0.5       # [rad/s] leaves 0.1 rad/s for yaw correction
    plan_yaw: str = "path_tangent"  # "path_tangent": the plan turns the body along the path. "fixed": it keeps
                                    # facing +x and side-steps, so A* never turns in place (narrower openings)
    k_yaw: float = 1.5              # [1/s] yaw gain, same as PathFollower

    # Response of Quadruped-PyMPC to a velocity command, v_dot = (k v_cmd - v) / tau, in the body frame.
    # Linear velocity coefficients use the Task 2.5 refit (trackA/results/task25/summary.md).
    tau_forward: float = 0.2003193736981653
    k_forward: float = 0.8210025935122667
    k_forward_ramp: float = 0.5378087343674192
    tau_lateral: float = 0.3444636989155433
    k_lateral: float = 0.8679286431838051
    k_yaw_rate: float = 0.867
    conversion: str = "lag_inverse" # "lag_inverse" or "b3" (v_cmd = v_meas + dt * a_cmd)

    use_qp: bool = True             # False: the nominal is the planner reference and only LQR acts
    use_tube: bool = True           # False: no tube anywhere (plan inflation and QP tightening are zero); everything
                                    # else unchanged. The comparison controller for the tube (batch slot nominal_mpc)
    qp_start: str = "carried"       # Default for no-push tube MPC; "measured" restarts each solve at x_meas.

    # Measured-start QP penalties, l s + q s^2. l_body > l_tube + 2 q_tube r_tube makes it use the tube margin first.
    l_tube: float = 1e4
    q_tube: float = 1e2
    l_body: float = 1e5
    q_body: float = 1e3
    l_speed: float = 1e3
    q_speed: float = 1e2

    goal_tol: float = 0.10          # [m]

    # Optional global time optimization (zero preserves the calibrated planner).
    time_weight: float = 0.0       # weight on final time in the provisional NLP
    plan_nominal_speed: float = 0.0  # [m/s] average speed that sets the planner's initial duration guess (and so the
                                     # time-optimization bounds, 0.65x to 1.25x of it); 0 keeps planner_adapter's
                                     # NOMINAL_SPEED / NOMINAL_SPEED_RAMP. Speed sweeps set it from the cap.

    def __post_init__(self):
        if not np.isfinite(self.time_weight) or self.time_weight < 0.0:
            raise ValueError("time_weight must be finite and nonnegative")
        if not np.isfinite(self.plan_nominal_speed) or self.plan_nominal_speed < 0.0:
            raise ValueError("plan_nominal_speed must be finite and nonnegative")
        if self.conversion not in ("lag_inverse", "b3"):
            raise ValueError("conversion must be 'lag_inverse' or 'b3'")
        if self.footprint not in ("three_circle", "single_circle"):
            raise ValueError("footprint must be 'three_circle' or 'single_circle'")
        if self.plan_yaw not in ("path_tangent", "fixed"):
            raise ValueError("plan_yaw must be 'path_tangent' or 'fixed'")
        if self.qp_start not in ("measured", "carried"):
            raise ValueError("qp_start must be 'measured' or 'carried'")
        if self.eps_yaw < 0.0:
            raise ValueError("eps_yaw must be nonnegative")
        if not 0.0 <= self.mu_lo <= self.mu_plan:
            raise ValueError("need 0 <= mu_lo <= mu_plan")
        if self.delta < 0.0 or self.delta >= self.mu_plan:
            raise ValueError("need 0 <= delta < mu_plan")
        ratio = self.dt_qp / self.dt_fb
        if abs(ratio - round(ratio)) > 1e-9 or round(ratio) < 1:
            raise ValueError("dt_qp must be a whole multiple of dt_fb")

    @property
    def qp_substeps(self) -> int:
        return int(round(self.dt_qp / self.dt_fb))

    def tau_eff(self, tau: float) -> float:
        """Time constant that makes a command held for dt_fb land exactly on v + dt_fb * a at the end of the step."""
        return self.dt_fb / (1.0 - np.exp(-self.dt_fb / tau))

    @property
    def r_safety(self) -> float:
        return self.r_safety_three if self.footprint == "three_circle" else self.r_safety_one

    @property
    def circle_offsets(self) -> np.ndarray:
        """Circle centers along the body axis [m]."""
        if self.footprint == "single_circle":
            return np.zeros(1)
        return three_circle_parameters(self.robot_length, self.robot_width)[0]

    @property
    def robot_radius(self) -> float:
        """Radius of each footprint circle, including r_safety [m]."""
        if self.footprint == "single_circle":
            return float(np.hypot(self.robot_length / 2, self.robot_width / 2) + self.r_safety)
        return three_circle_parameters(self.robot_length, self.robot_width, self.r_safety)[1]

    @property
    def heading_margin(self) -> float:
        """Largest sideways shift of a circle center from a yaw error of eps_yaw [m]."""
        return float(np.max(np.abs(self.circle_offsets)) * self.eps_yaw)

    @property
    def accel_limit(self) -> float:
        """Radius of the overall acceleration circle; the QP's 16-sided polygon sits inside it (faces at INSCRIBED)."""
        return (self.mu_plan - self.delta) * self.gravity

    @property
    def turn_limit(self) -> float:
        """Sideways (turn) limit across the reference velocity. A slab, so it needs no inscribing."""
        return (self.mu_plan - self.delta) * self.gravity

    def slope_friction_radius(self, theta: float) -> float:
        """Nominal friction circle on a slope, using the planning friction coefficient.

        The QP uses an inscribed polygon and also enforces the overall acceleration reserve.
        """
        return self.mu_plan * self.gravity * float(np.cos(theta))

    def uphill_limit(self, theta: float) -> float:
        """Largest uphill acceleration from the nominal slope polygon's +x face."""
        return self.slope_friction_radius(theta) * INSCRIBED - self.gravity * float(np.sin(theta))
