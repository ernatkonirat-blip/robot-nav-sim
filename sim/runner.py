"""
Симуляцияны жүргізу:
физика (200 Гц) -> энкодер, IMU -> локализация -> VL53L0X (20 Гц) -> жоспарлау -> моторлар.
Нәтиже: сайтта ойнатылатын кадрлар (20 Гц), көрсеткіштер, карталар.
"""
import math

import numpy as np

from .config import CTRL_DT, DT, FRAME_DT, MODES, ROBOT, SCENARIOS, SENSOR_SETS, TOF
from .localization import Localizer
from .mapping import GridMap, grid_b64, iou
from .planner import NavController, PathFollower, shape_points, wrap
from .robot import Robot
from .sensors import measure, sensor_pose
from .world import World

R3 = lambda v: round(float(v), 3)


def run_simulation(mode="path", scen="S1", seed=1, path="square", side=1.0, custom=None,
                   n_sensors=1, algo="dwa", frames=True):
    cfg = MODES[mode]
    sc = SCENARIOS[scen]
    rng = np.random.default_rng(seed)
    world = World(cfg)
    start = cfg.get("start", (0.0, 0.0, 0.0))
    robot = Robot(start, sc, rng)
    loc = Localizer(start)
    sensors = SENSOR_SETS.get(n_sensors, SENSOR_SETS[1])
    tof = cfg["tof"]

    if mode == "path":
        ctrl = PathFollower(shape_points(path, side, custom))
        T, goal = ctrl.T, None
    else:
        goals = cfg["waypoints"] if mode == "mapping" else [cfg["goal"]]
        ctrl = NavController(goals, cfg["size"], sensors, algo=algo, dynamic=(mode == "dynamic"),
                             scan_at_wp=(mode == "mapping"), T=cfg["T"])
        T, goal = cfg["T"], cfg.get("goal")

    maps = None
    if mode == "mapping":
        maps = {k: GridMap(cfg["size"]) for k in ("tru", "odo", "ins", "hyb")}
        gt = world.ground_truth_grid(maps["tru"].res)

    out_frames, map_snaps, mem_snaps, iou_series = [], [], [], []
    errs = {k: [0.0, 0.0, 0.0] for k in ("odo", "ins", "hyb")}
    n_err = 0
    v_c = w_c = 0.0
    traj_w = None
    meas = [(TOF["range"], False)] * len(sensors)
    plan_ms = []
    dmin, n_col, in_col = math.inf, 0, False
    t, n_step = 0.0, 0
    next_snap = 0.0
    t_reach = None
    risk_hist = []
    ins_hist = []
    steps_ctrl = int(round(CTRL_DT / DT))
    steps_frame = int(round(FRAME_DT / DT))

    while t < T + 1e-9:
        # ---------------- VL53L0X және басқару (20 Гц) ----------------
        if n_step % steps_ctrl == 0:
            bel = loc.belief()
            if tof:
                meas = measure(world, robot.x, robot.y, robot.th, sensors, rng)
                if maps is not None:
                    poses = {"tru": (robot.x, robot.y, robot.th)}
                    poses.update({k: tuple(loc.p[k]) for k in ("odo", "ins", "hyb")})
                    for k, pz in poses.items():
                        for s, (r, hit) in zip(sensors, meas):
                            ox, oy, a = sensor_pose(*pz, s)
                            maps[k].update_cone(ox, oy, a, r, hit, TOF["range"], TOF["fov"])
            if tof:
                # тірелуді анықтау: энкодер «жүріп жатыр» десе, ал IMU соққы сезсе (жылдамдық кенет түссе)
                # немесе бұрылу командасы бар, бірақ гироскоп айналуды сезбесе - робот кедергіге тірелген
                ins_hist.append(loc.ins_v)
                dv = ins_hist[-1] - ins_hist[-5] if len(ins_hist) >= 5 else 0.0
                lin = loc.enc_v > 0.08 and dv < -0.12
                rot = abs(w_c) > 0.4 and abs(robot.w_cmd_age) > 0.5 and abs(robot.gz) < 0.05
                ctrl.stall = bool(lin or rot)
            if not ctrl.done:
                v_c, w_c, traj = ctrl.update(t, bel, meas)
                if mode != "path":
                    traj_w = ctrl.path_world()
                    if mode == "dynamic":
                        risk_hist.append(ctrl.info.get("risk", 0))
                else:
                    traj_w = None
            if ctrl.done:
                v_c = w_c = 0.0
                traj_w = None
                if t_reach is None:
                    t_reach = t

        # ---------------- физика, сенсорлар, локализация (200 Гц) ----------------
        nl_, nr_ = robot.step(t, v_c, w_c, world if tof else None)
        loc.update(nl_, nr_, robot.dirL, robot.dirR, robot.gz, robot.af, robot.stop_time, robot.zupt_time)
        world.update(DT)
        if tof:
            cl = world.robot_clearance(robot.x, robot.y, robot.th)
            dmin = min(dmin, cl)
            col = cl <= 0.001                     # контур кедергіге тиді
            if col and not in_col:
                n_col += 1
            in_col = col

        # ---------------- локализация қателері ----------------
        for k, p in loc.p.items():
            e = math.hypot(p[0] - robot.x, p[1] - robot.y)
            et = float(wrap(p[2] - robot.th))
            q = errs[k]
            q[0] += e * e; q[1] += e; q[2] += et * et
        n_err += 1

        # ---------------- кадр (20 Гц) ----------------
        if frames and n_step % steps_frame == 0:
            f = dict(t=round(t, 2), tr=[R3(robot.x), R3(robot.y), R3(robot.th)],
                     odo=[R3(v) for v in loc.p["odo"]], ins=[R3(v) for v in loc.p["ins"]],
                     hyb=[R3(v) for v in loc.p["hyb"]],
                     al=R3(robot.angL), ar=R3(robot.angR), el=robot.encL, er=robot.encR,
                     gz=R3(robot.gz), w=R3(robot.w), af=R3(robot.af), v=R3(loc.ins_v),
                     ba=round(loc.ba_est, 4), cmd=[R3(v_c), R3(w_c)], st=ctrl.info.get("state", ""))
            if tof:
                f["tof"] = [[round(r, 3), int(h)] for r, h in meas]
                f["traj"] = traj_w
                f["cl"] = R3(world.robot_clearance(robot.x, robot.y, robot.th))
                f["pm"] = round(ctrl.plan_times[-1], 2) if ctrl.plan_times else 0.0
                f["gi"] = ctrl.gi
                if mode == "dynamic":
                    f["mv"] = [[R3(m["x"]), R3(m["y"])] for m in world.movers]
                    f["trk"] = [[R3(tr["x"]), R3(tr["y"]), R3(tr["vx"]), R3(tr["vy"])] for tr in ctrl.tracks]
                    f["risk"] = ctrl.info.get("risk", 0)
                    f["ttc"] = ctrl.info.get("ttc")
                    f["cpa"] = ctrl.info.get("cpa")
            out_frames.append(f)

        if tof and t >= next_snap:
            if maps is not None:
                known = np.abs(maps["tru"].L) > 0.5
                iou_series.append(dict(t=round(t, 1), **{k: round(iou(gt, maps[k], known), 1) for k in maps}))
                if frames:
                    map_snaps.append(dict(t=round(t, 1), **{k: maps[k].to_b64() for k in maps}))
                next_snap += 4.0
            else:
                if frames:
                    mem_snaps.append(dict(t=round(t, 1), g=ctrl.mem.to_b64()))
                next_snap += 1.0

        t += DT
        n_step += 1
        if ctrl.done and t_reach is not None and t > t_reach + 1.0:
            break

    # ---------------- қорытынды көрсеткіштер ----------------
    n = max(1, n_err)
    m = dict(L_true=R3(robot.L), T=round(t, 2))
    for k in ("odo", "ins", "hyb"):
        se2, se, st2 = errs[k]
        p = loc.p[k]
        eg = math.hypot(p[0] - robot.x, p[1] - robot.y)
        m[k] = dict(RMSE=R3(math.sqrt(se2 / n)), MAE=R3(se / n), eg=R3(eg),
                    eth=round(math.degrees(math.sqrt(st2 / n)), 2), L=R3(loc.L[k]),
                    drift=round(eg / max(1e-6, robot.L) * 100, 2))
    if mode == "path":
        P = np.array(ctrl.planned)
        e_end = math.hypot(robot.x - P[-1, 0], robot.y - P[-1, 1])
        m["e_end"] = R3(e_end)          # нақты соңғы нүкте мен жоспарланған соңғы нүкте арасы
    else:
        m["plan_ms"] = round(float(np.mean(ctrl.plan_times)), 3) if ctrl.plan_times else 0.0
        m["n_plans"] = len(ctrl.plan_times)
        m["bumps"] = ctrl.n_bumps
        m["dmin"] = R3(dmin)
        m["Nc"] = n_col
    if mode == "dynamic":
        rh = np.array(risk_hist) if risk_hist else np.zeros(1)
        m["risk_hi"] = round(100.0 * np.mean(rh == 2), 1)
        m["risk_mid"] = round(100.0 * np.mean(rh == 1), 1)
    if goal is not None:
        e_goal = math.hypot(robot.x - goal[0], robot.y - goal[1])
        reached = ctrl.done and not ctrl.failed and t_reach is not None and t_reach < T - 0.5
        m["e_goal"] = R3(e_goal)
        m["reached"] = bool(reached)
        m["success"] = bool(reached and e_goal < 0.3 and n_col == 0)
        m["T_m"] = round(t_reach, 2) if reached else None
        direct = math.hypot(goal[0] - start[0], goal[1] - start[1])
        m["eta"] = round(direct / max(1e-6, robot.L) * 100, 1)
    if maps is not None:
        known = np.abs(maps["tru"].L) > 0.5
        m["iou"] = {k: round(iou(gt, maps[k], known), 1) for k in maps}
        m["iou_tol"] = {k: round(iou(gt, maps[k], known, tol=True), 1) for k in maps}
        m["explored"] = round(100.0 * np.count_nonzero(known) / known.size, 1)
        m["wp_done"] = ctrl.gi - ctrl.skipped
        m["wp_skipped"] = ctrl.skipped
        m["wp_total"] = len(ctrl.goals)

    res = dict(mode=mode, scen=scen, seed=seed, title=cfg["title"], scen_title=sc["title"], metrics=m)
    if frames:
        res["frames"] = out_frames
        res["world"] = world.describe() if cfg.get("size") else None
        res["start"] = list(start)
        res["goal"] = list(goal) if goal is not None else None
        res["waypoints"] = cfg.get("waypoints")
        res["planned"] = ctrl.planned if mode == "path" else None
        res["movers_r"] = [mv["r"] for mv in world.movers]
        res["sensors"] = [[R3(a) for a in s] for s in sensors] if tof else None
        res["tof"] = dict(range=TOF["range"], fov=TOF["fov"]) if tof else None
        res["events"] = dict(slip=sc["slip"], dropout=sc["dropout"])
        g = maps["tru"] if maps is not None else (ctrl.mem if tof else None)
        if g is not None:
            res["grid"] = dict(nx=g.nx, ny=g.ny, res=g.res, org=g.org)
        if maps is not None:
            res["map"] = dict(snaps=map_snaps, gt=grid_b64(gt), iou=iou_series,
                              final={k: maps[k].to_b64() for k in maps})
        elif tof:
            res["mem"] = dict(snaps=mem_snaps, final=ctrl.mem.to_b64())
    return res


def run_batch(mode, runs, path="square", side=1.0, n_sensors=1, algo="dwa", progress=None):
    """Үш сценарий × runs жүріс."""
    out = {}
    total, done = 3 * runs, 0
    for scen in ("S1", "S2", "S3"):
        rows = []
        for s in range(1, runs + 1):
            r = run_simulation(mode, scen, s, path, side, None, n_sensors, algo, frames=False)
            rows.append(r["metrics"])
            done += 1
            if progress:
                progress(done, total, scen, s)
        out[scen] = rows
    return out
