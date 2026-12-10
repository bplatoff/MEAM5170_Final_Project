"""Temporary bridge from a course file to Track B's collocation planner, so full runs work before stage 2 integration.

The patches here replace work that Track B and Track C still own, without editing their code:
  * one tube-inflated pass with the three-circle footprint, instead of the two-pass planner
  * the three-circle settings passed explicitly, because the planner's default is still one circle
  * the yaw-error margin added to the planner's tube margin, because the planner has no heading term
  * a constant tube computed directly, instead of predict_contacts
  * acceleration limited through environment.friction_mu
  * one speed limit for the whole course, set by the ramp, because the planner has no per-section speed limit
  * T from the route length, optionally optimized then re-solved on the fixed knot grid
  * every plan checked on a 0.02 s grid, with the margin raised if it cuts a constraint between samples
  * yaw from the heading between knots, only with the one-circle comparison footprint
  * "no feasible plan" returned as a status
Courses are read through Track C's loader (trackC.course_spec, trackC.planner_env), so the planner sees exactly the
obstacles MuJoCo builds, including the mid-ramp barrier of a swept course such as mixed_v1.
"""
import math
import os
import sys
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass, field

import numpy as np

from planning.direct_collocation import objective_breakdown, optimize_duration, plan_trajectory
from planning.footprint_astar import astar_three_circle_path
from planning.planner_helpers import astar_initial_path, polygon_halfspaces
from planning.robust_control.friction_tube import compute_friction_tube_position_radii
from planning.robust_control.tube_error_model import design_tube_error_model
from trackA.mid_layer.reference import PlannerReference, waypoint_yaw_reference
from trackA.mid_layer.tube import TubeTracker
from trackC.course import Course
from trackC.course_spec import load_course_cfg
from trackC.planner_env import obstacle_polygons

KNOT_DT = 0.4           # [s] a multiple of the QP step, so the reference is exact on the QP grid
NOMINAL_SPEED = 0.30    # [m/s] average speed used to pick T on a flat course
NOMINAL_SPEED_RAMP = 0.15   # [m/s] same, on a course with a ramp, where the low level is much slower
RETRY_TIME = 4.0        # [s] added to T when a solve fails
MAX_ATTEMPTS = 4
CHECK_DT = 0.02         # [s]
ASTAR_RESOLUTION = 0.1  # [m] A* grid for the route length and the planner's warm start
SEED_NARROW_OPENINGS = True   # if A* finds no route, warm-start the planner with corridor_seed instead


class NoFeasiblePlan(RuntimeError):
    """The course has no route for this footprint and tube."""


@dataclass
class CourseGeometry:
    """What the planner needs from a course file. Has the attributes plan_trajectory reads from an environment."""
    name: str
    course: Course
    bounds: tuple
    obstacles: list
    goal: np.ndarray
    friction_mu: float = 0.5

    def slope_at(self, x: float) -> float:
        return self.course.theta if self.course.x1 <= x <= self.course.x2 else 0.0


@dataclass
class Plan:
    reference: PlannerReference
    geometry: CourseGeometry
    tube_radius: float
    circle_radius: float
    T: float
    min_clearance: float          # smallest slack to the inflated constraints on the 0.02 s grid [m]
    attempts: int
    info: dict = field(default_factory=dict)


def load_course(source, gap=None, variant=None) -> CourseGeometry:
    """source: course YAML path or dict. gap, variant: mid-ramp overrides, as in trackC.terrain_gen."""
    cfg = load_course_cfg(source, gap=gap, variant=variant)      # schema checked, mid-ramp barrier expanded
    c = cfg["course"]
    course = Course(c)
    obstacles = [np.asarray(o, dtype=float) for o in obstacle_polygons(cfg)]   # counter-clockwise boxes
    bounds = (course.x0, course.x3, course.y0, course.y1)     # inner wall faces, world frame (A1)
    return CourseGeometry(cfg["name"], course, bounds, obstacles, np.asarray(c["goal"], dtype=float))


def planner_friction(theta: float, cfg) -> float:
    """Nominal global acceleration coefficient, with reserve for feedback on every terrain."""
    return cfg.accel_limit / cfg.gravity


def constant_tube_radius(T: float, cfg, model=None) -> float:
    """Largest tube radius [m] over T for the constant friction gap. Total normal force is m g, so the mass cancels.
    0 when cfg.use_tube is False, so the plan is inflated by the footprint, margin and heading allowance only."""
    if not cfg.use_tube:
        return 0.0
    model = model if model is not None else design_tube_error_model(cfg.dt_fb)
    steps = max(1, int(round(T / cfg.dt_fb)))
    mass = 1.0
    radii = compute_friction_tube_position_radii(
        stance_mask=np.ones((steps, 4), dtype=int),
        normal_forces=np.full((steps, 4), mass * cfg.gravity / 4),
        mu_plan=cfg.mu_plan, mu_lo=cfg.mu_lo, mass=mass,
        B=model["B"], P=model["P"], rho=model["rho"], r0=cfg.r0,
    )
    return float(radii.max())


def planning_tube_radius(T: float, cfg, model=None) -> float:
    """Tube margin used by the planner, including the opt-in steady-state bound."""
    if not cfg.use_tube:
        return 0.0
    if cfg.time_weight > 0.0:
        return TubeTracker(cfg, model).steady_radius
    return constant_tube_radius(T, cfg, model)


def clearance(reference: PlannerReference, geometry: CourseGeometry, radius: float, dt: float = CHECK_DT,
              circle_offsets=(0.0,)) -> float:
    """Smallest slack of every footprint circle to the walls and obstacles inflated by radius, sampled every dt."""
    x_lo, x_hi, y_lo, y_hi = geometry.bounds
    faces = [polygon_halfspaces(o, radius) for o in geometry.obstacles]
    times = np.arange(0.0, reference.t_end + 1e-9, dt)
    p = np.array([reference.state(s)[:2] for s in times])
    yaw = np.array([reference.yaw(s) for s in times])
    along = np.column_stack((np.cos(yaw), np.sin(yaw)))
    best = np.inf
    for s in np.asarray(circle_offsets, dtype=float):
        c = p + s * along
        best = min(best, float(np.min([c[:, 0] - x_lo, x_hi - c[:, 0], c[:, 1] - y_lo, y_hi - c[:, 1]]) - radius))
        for normals, offsets in faces:
            best = min(best, float(np.min(np.max(c @ normals.T - offsets, axis=1))))
    return best


@contextmanager
def _quiet():
    """Silence IPOPT, which prints from C."""
    sys.stdout.flush()
    saved, null = os.dup(1), os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    try:
        yield
    finally:
        sys.stdout.flush()
        os.dup2(saved, 1)
        os.close(null)
        os.close(saved)


def route_length(start, goal, geometry: CourseGeometry, tube: float, cfg) -> float:
    """Length of the A* route for the configured footprint, with the tube and the yaw margin."""
    start_state, goal_state = np.r_[start, 0.0, 0.0], np.r_[goal, 0.0, 0.0]
    if cfg.footprint == "three_circle":
        path = astar_three_circle_path(
            start_state, goal_state, geometry.bounds, geometry.obstacles, cfg.robot_length, cfg.robot_width,
            safety_margin=cfg.r_safety + tube + cfg.heading_margin, resolution=ASTAR_RESOLUTION, extra_clearance=0.01,
            yaw_mode=cfg.plan_yaw, fixed_yaw=0.0,
        )
    else:
        inflation = cfg.robot_radius + tube
        x_lo, x_hi, y_lo, y_hi = geometry.bounds
        path = astar_initial_path(
            start_state=start_state, goal_state=goal_state,
            bounds=(x_lo + inflation, x_hi - inflation, y_lo + inflation, y_hi - inflation),
            obstacles=geometry.obstacles, inflation_radius=inflation, resolution=ASTAR_RESOLUTION, extra_clearance=0.01,
        )
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


def corridor_seed(start, goal, geometry: CourseGeometry, lead=0.6) -> np.ndarray:
    """Hand-made warm start for openings too narrow for the grid A*: straight through the middle of each obstacle row's
    widest free interval, `lead` m before and after the row. Only an initial guess: the collocation NLP still enforces
    every inflated constraint. Stopgap until Track B's A* seed fix (2.4 plan, Austin's TODO 2)."""
    rows = {}
    for o in geometry.obstacles:
        rows.setdefault(round(float(o[:, 0].mean()), 2), []).append(o)
    y_lo, y_hi = geometry.bounds[2], geometry.bounds[3]
    points = [np.asarray(start, dtype=float)]
    for _, members in sorted(rows.items()):
        x_a, x_b = min(o[:, 0].min() for o in members), max(o[:, 0].max() for o in members)
        free, edge = [], y_lo
        for a, b in sorted((o[:, 1].min(), o[:, 1].max()) for o in members):
            if a > edge:
                free.append((edge, a))
            edge = max(edge, b)
        if edge < y_hi:
            free.append((edge, y_hi))
        lo, hi = max(free, key=lambda f: f[1] - f[0])
        y = 0.5 * (lo + hi)
        points += [np.array([x_a - lead, y]), np.array([x_b + lead, y])]
    points.append(np.asarray(goal, dtype=float))
    path = [points[0]]
    for a, b in zip(points[:-1], points[1:]):            # densify, like an A* polyline (about 5 cm spacing)
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.05)))
        path += [a + (b - a) * (i / n) for i in range(1, n + 1)]
    return np.array(path)


@contextmanager
def _planner_seed(path):
    """Make plan_trajectory start from `path` instead of its own three-circle A* (see corridor_seed)."""
    import planning.direct_collocation as dc
    saved = dc.astar_three_circle_path
    dc.astar_three_circle_path = lambda *args, **kwargs: np.asarray(path, dtype=float)
    try:
        yield
    finally:
        dc.astar_three_circle_path = saved


def plan_for_course(course_path, start_xy, start_yaw, cfg, model=None, gap=None, variant=None) -> Plan:
    """Plan from the measured start to the course goal. Raises NoFeasiblePlan if no route is found."""
    geometry = load_course(course_path, gap=gap, variant=variant)
    geometry.friction_mu = planner_friction(geometry.course.theta, cfg)
    start, goal = np.asarray(start_xy, dtype=float), geometry.goal
    model = model if model is not None else design_tube_error_model(cfg.dt_fb)
    r_extra = 0.0

    # Opt-in only: protect the online tube even after the reference ends.
    variable_time = cfg.time_weight > 0.0
    steady_tube = planning_tube_radius(60.0, cfg, model) if variable_time else None
    route_tube = steady_tube if variable_time else constant_tube_radius(60.0, cfg, model)
    seed = None
    try:
        L = route_length(start, goal, geometry, route_tube, cfg)
    except (ValueError, RuntimeError) as err:
        if not (SEED_NARROW_OPENINGS and cfg.footprint == "three_circle"):
            raise NoFeasiblePlan(f"no route on {geometry.name}: {err}") from err
        seed = corridor_seed(start, goal, geometry)       # A* grid too coarse for the opening: hand-made warm start
        L = float(np.sum(np.linalg.norm(np.diff(seed, axis=0), axis=1)))
    has_ramp = geometry.course.theta > 0.0
    speed_limit = cfg.v_ramp if has_ramp else cfg.v_max
    nominal_speed = cfg.plan_nominal_speed or (NOMINAL_SPEED_RAMP if has_ramp else NOMINAL_SPEED)
    T = math.ceil(L / nominal_speed / KNOT_DT) * KNOT_DT

    def make_config(duration):
        tube = steady_tube if variable_time else constant_tube_radius(duration, cfg, model)
        planner_cfg = {
            "N": int(round(duration / KNOT_DT)), "T": duration, "max_speed": speed_limit, "smoothness_weight": 1.0,
            "robot_length": cfg.robot_length, "robot_width": cfg.robot_width, "r_safety": cfg.r_safety + r_extra,
            "astar_resolution": ASTAR_RESOLUTION, "astar_clearance": 0.01, "footprint_model": cfg.footprint,
            "tube_position_margin_m": tube + cfg.heading_margin,
        }
        if cfg.footprint == "three_circle":
            if cfg.plan_yaw == "fixed":         # body keeps facing +x (the course direction) and side-steps
                planner_cfg.update(footprint_yaw_mode="fixed", footprint_yaw=0.0)
            else:
                planner_cfg.update(footprint_yaw_mode="path_tangent", footprint_yaw=float(start_yaw),
                                   footprint_max_yaw_rate=cfg.yaw_ref_rate)
        return planner_cfg, tube

    time_info = {}
    upper_T = math.inf
    if variable_time:
        if not math.isclose(KNOT_DT / cfg.dt_qp, round(KNOT_DT / cfg.dt_qp), abs_tol=1e-9):
            raise ValueError("Global knot interval must be a multiple of the QP timestep")
        # The distance/speed lower bound is necessary, not a claim about the
        # shortest feasible obstacle-avoiding duration. Bound the search around
        # the existing A*-derived initial guess, keeping at least that guess.
        lower_T = max(0.65 * T, np.linalg.norm(goal - start) / speed_limit)
        upper_T = math.ceil(max(1.25 * T, lower_T + KNOT_DT) / KNOT_DT) * KNOT_DT
        initial_T = T
        cfg_time, _ = make_config(T)
        # Keep the same bounds, yaw schedule and number of intervals on every
        # attempt. Vary only the initial duration guess to escape local failures.
        guess = float(np.clip(initial_T, lower_T, upper_T))
        guesses = (guess, (guess + upper_T) / 2, (lower_T + upper_T) / 2)
        failures = []
        time_info = dict(time_weight=cfg.time_weight, initial_T=initial_T,
                         optimized_T=None, time_min=lower_T, time_max=upper_T,
                         duration_objective=None, provisional_objective=None)
        for attempt, guess in enumerate(guesses, 1):
            try:
                with _quiet(), (_planner_seed(seed) if seed is not None else nullcontext()):
                    timing = optimize_duration(
                        np.r_[start, 0.0, 0.0], np.r_[goal, 0.0, 0.0],
                        geometry, dict(cfg_time, T=guess), time_weight=cfg.time_weight,
                        T_min=lower_T, T_max=upper_T)
                if not timing["success"]:
                    raise RuntimeError(timing["return_status"])
                optimal_T = timing["optimized_T"]
                if not np.isfinite(optimal_T) or not lower_T - 1e-6 <= optimal_T <= upper_T + 1e-6:
                    raise RuntimeError("optimized duration outside allowed bounds")
            except (ValueError, RuntimeError) as err:
                failures.append(dict(attempt=attempt, initial_guess=guess, status=str(err)))
                print(f"Duration optimization attempt {attempt}/3 failed: {err}", flush=True)
                continue
            T = min(upper_T, math.ceil(optimal_T / KNOT_DT - 1e-9) * KNOT_DT)
            time_info.update(optimized_T=optimal_T, duration_objective=timing["objective"],
                             provisional_objective=timing["objective_breakdown"])
            break
        else:
            T = initial_T
            print(f"Duration optimization failed after 3 attempts; falling back to A*-derived T={T:.1f} s",
                  flush=True)
        time_info.update(duration_attempts=attempt, duration_failures=failures,
                         duration_fallback=time_info["optimized_T"] is None)

    last = "not attempted"
    for attempt in range(1, MAX_ATTEMPTS + 1):
        planner_cfg, tube = make_config(T)
        # Certify/repair only the final numeric grid; the existing adapter's
        # 50 Hz clearance check is also retained (actual runtime interpolation).
        if variable_time and cfg.footprint == "three_circle":
            planner_cfg["continuous_clearance"] = True
        try:
            with _quiet(), (_planner_seed(seed) if seed is not None else nullcontext()):
                result = plan_trajectory(np.r_[start, 0.0, 0.0], np.r_[goal, 0.0, 0.0], geometry, planner_cfg)
        except (ValueError, RuntimeError) as err:
            raise NoFeasiblePlan(f"planner rejected {geometry.name}: {err}") from err
        if not result["success"]:
            last = result["return_status"]
            if variable_time and T >= upper_T - 1e-9:
                break
            T = min(upper_T, T + RETRY_TIME)
            continue

        T = float(result["t"][-1])
        h = result["t"][1] - result["t"][0]
        if cfg.footprint == "three_circle":     # the yaw the planner used for its own collision checks
            yaw = np.unwrap(result["yaw_ref"])
        else:
            yaw = waypoint_yaw_reference(result["x"][:, :2], h, start_yaw, cfg.yaw_ref_rate)
        reference = PlannerReference(result["t"], result["x"], result["u"], yaw)
        circle = cfg.robot_radius
        slack = clearance(reference, geometry, circle + tube + cfg.heading_margin, circle_offsets=cfg.circle_offsets)
        if slack < 0.0:                         # cut a constraint between samples: replan with more margin
            r_extra += -slack + 0.01
            last = f"cut the inflated constraints by {100 * -slack:.2f} cm between samples"
            continue
        final_cost = objective_breakdown(result["t"], result["u"],
                                         planner_cfg["smoothness_weight"], cfg.time_weight)
        return Plan(reference, geometry, tube, circle, T, slack, attempt,
                    {"status": result["return_status"], "r_extra": r_extra, "friction_mu": geometry.friction_mu,
                     "seed": "corridor" if seed is not None else "astar",
                     "final_objective": final_cost,
                     "peak_reference_speed_mps": float(np.linalg.norm(result["x"][:, 2:], axis=1).max()),
                     "peak_reference_accel_mps2": float(np.linalg.norm(result["u"], axis=1).max()),
                     **time_info})
    fallback = "; duration optimization failed after 3 attempts (A* fallback)" if time_info.get("duration_fallback") else ""
    raise NoFeasiblePlan(f"no valid plan on {geometry.name} after {MAX_ATTEMPTS} attempts: {last}{fallback}")


def plan_from_trajectory(course, t, x, u, yaw_ref, cfg, tube_radius=None, gap=None, variant=None) -> Plan:
    """A Plan for the mid layer from a trajectory planned elsewhere, e.g. by trackC.batch with the team planner.

    t (K+1,), x (K+1, 4) [px, py, vx, vy], u (K, 2) piecewise-constant accelerations (K+1 rows also accepted; the
    last is dropped), yaw_ref (K+1,): the planner's result arrays (plan_trajectory's "t", "x", "u", "yaw_ref").
    tube_radius: the tube the plan was inflated by; default the constant tube for the plan's duration. The mid layer
    checks that its own tube never exceeds it. min_clearance is measured on the 0.02 s grid; a negative value means
    the plan cuts the inflated constraints between samples, which the caller should treat as a planner problem.
    The reference may ask for more acceleration than the QP's limits (A5 lets the planner use mu = 0.5); the QP then
    tracks it as closely as its limits allow."""
    geometry = load_course(course, gap=gap, variant=variant)
    t, x, u = np.asarray(t, dtype=float), np.asarray(x, dtype=float), np.asarray(u, dtype=float)
    if len(u) == len(t):                      # one acceleration per knot given: the last one is never used
        u = u[:-1]
    reference = PlannerReference(t, x, u, np.unwrap(np.asarray(yaw_ref, dtype=float)))
    T = float(t[-1] - t[0])
    tube = float(tube_radius) if tube_radius is not None else constant_tube_radius(T, cfg)
    slack = clearance(reference, geometry, cfg.robot_radius + tube + cfg.heading_margin,
                      circle_offsets=cfg.circle_offsets)
    return Plan(reference, geometry, tube, cfg.robot_radius, T, slack, 0, {"status": "external", "r_extra": 0.0})
