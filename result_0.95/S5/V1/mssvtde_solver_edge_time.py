import json
import math
import time
import argparse
import os
from pathlib import Path
from threading import Event, Thread
from typing import Dict, Any, List, Optional

from docplex.mp.constants import EffortLevel, WriteLevel
from docplex.mp.model import Model
from docplex.mp.utils import DOcplexException


DEFAULT_TRUCK_SLOT_SECONDS = 3600.0


def calculate_distance(coord1, coord2):
    return math.sqrt((coord1[0] - coord2[0]) ** 2 + (coord1[1] - coord2[1]) ** 2)


def _mb(value):
    return round(float(value) / (1024.0 * 1024.0), 3)


def _get_memory_usage_mb() -> Dict[str, Any]:
    usage = {"rss_mb": None, "peak_rss_mb": None, "private_mb": None}
    try:
        import psutil

        proc = psutil.Process(os.getpid())
        mem = proc.memory_info()
        usage["rss_mb"] = _mb(mem.rss)
        if hasattr(mem, "peak_wset"):
            usage["peak_rss_mb"] = _mb(mem.peak_wset)
        if hasattr(mem, "private"):
            usage["private_mb"] = _mb(mem.private)
        elif hasattr(mem, "vms"):
            usage["private_mb"] = _mb(mem.vms)
        return usage
    except Exception:
        pass

    if os.name == "nt":
        try:
            import ctypes
            from ctypes import wintypes

            class PROCESS_MEMORY_COUNTERS_EX(ctypes.Structure):
                _fields_ = [
                    ("cb", wintypes.DWORD),
                    ("PageFaultCount", wintypes.DWORD),
                    ("PeakWorkingSetSize", ctypes.c_size_t),
                    ("WorkingSetSize", ctypes.c_size_t),
                    ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                    ("PagefileUsage", ctypes.c_size_t),
                    ("PeakPagefileUsage", ctypes.c_size_t),
                    ("PrivateUsage", ctypes.c_size_t),
                ]

            psapi = ctypes.WinDLL("psapi.dll")
            kernel32 = ctypes.WinDLL("kernel32.dll")
            kernel32.GetCurrentProcess.restype = wintypes.HANDLE
            psapi.GetProcessMemoryInfo.argtypes = [
                wintypes.HANDLE,
                ctypes.POINTER(PROCESS_MEMORY_COUNTERS_EX),
                wintypes.DWORD,
            ]
            psapi.GetProcessMemoryInfo.restype = wintypes.BOOL

            counters = PROCESS_MEMORY_COUNTERS_EX()
            counters.cb = ctypes.sizeof(counters)
            handle = kernel32.GetCurrentProcess()
            ok = psapi.GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb)
            if ok:
                usage["rss_mb"] = _mb(counters.WorkingSetSize)
                usage["peak_rss_mb"] = _mb(counters.PeakWorkingSetSize)
                usage["private_mb"] = _mb(counters.PrivateUsage)
        except Exception:
            pass
    else:
        try:
            import resource

            peak_kb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            usage["peak_rss_mb"] = round(float(peak_kb) / 1024.0, 3)
        except Exception:
            pass
    return usage


def load_data(config_path, instance_path):
    import re

    with open(config_path, "r", encoding="utf-8-sig") as f:
        config = json.load(f)

    with open(instance_path, "r", encoding="utf-8") as f:
        raw_lines = [ln.strip() for ln in f if ln.strip()]

    is_new = any(ln.lower().startswith("trucks_count") for ln in raw_lines)

    if is_new:
        def take_num(key):
            for ln in raw_lines:
                if ln.lower().startswith(key):
                    return float(ln.split()[-1])
            raise ValueError(f"Missing '{key}' in instance")

        num_technicians = int(take_num("trucks_count"))
        num_drones = int(take_num("drones_count"))
        num_customers = int(take_num("customers"))

        depot_line = next((ln for ln in raw_lines if ln.lower().startswith("depot")), None)
        if depot_line is None:
            raise ValueError("Missing 'depot' line")
        _, dep_x, dep_y = depot_line.split()
        depot_x, depot_y = float(dep_x), float(dep_y)

        hdr_idx = -1
        for idx, ln in enumerate(raw_lines):
            if ("drone_service" in ln.lower()) and ("truck_service" in ln.lower()):
                hdr_idx = idx
                break
        if hdr_idx < 0:
            raise ValueError("Cannot locate table header with 'Drone_service' and 'Truck_service'")

        data_lines = raw_lines[hdr_idx + 1:]

        customer_data = []
        for i, ln in enumerate(data_lines, start=1):
            if re.match(r"^[A-Za-z]", ln):
                continue
            parts = ln.split()
            if len(parts) < 7:
                break
            x = float(parts[0])
            y = float(parts[1])
            dronable = float(parts[2])
            demand = float(parts[3])
            drone_service = float(parts[4])
            truck_service = float(parts[5])
            lw = float(parts[6])

            customer_data.append(
                {
                    "id": i,
                    "x": x,
                    "y": y,
                    "w": demand,
                    "only_staff": (abs(dronable) < 1e-9),
                    "sigma_tech": truck_service,
                    "sigma_drone": drone_service,
                    "Wi_limit": lw,
                }
            )

        if len(customer_data) != num_customers:
            num_customers = len(customer_data)

        config.setdefault("_parsed_depot", (depot_x, depot_y))
        return config, num_technicians, num_drones, customer_data

    lines = raw_lines
    num_technicians = int(lines[0].split()[1])
    num_drones = int(lines[1].split()[1])
    num_customers = int(lines[3].split()[1])

    customer_data = []
    for i in range(5, 5 + num_customers):
        parts = lines[i].split()
        Wi_limit = float(parts[6]) if len(parts) >= 7 else None
        customer_data.append(
            {
                "id": i - 4,
                "x": float(parts[0]),
                "y": float(parts[1]),
                "w": float(parts[2]),
                "only_staff": int(parts[3]) == 1,
                "sigma_tech": float(parts[4]),
                "sigma_drone": float(parts[5]),
                "Wi_limit": Wi_limit,
            }
        )
    return config, num_technicians, num_drones, customer_data


def indicator_eq(mdl: Model, bvar, lhs, rhs, basename: str):
    mdl.add_indicator(bvar, lhs >= rhs, name=basename + "_ge")
    mdl.add_indicator(bvar, lhs <= rhs, name=basename + "_le")


def _load_drone_params(config: Dict[str, Any]):
    drone_cfg = config["drone"]
    if "capacity_kg" in drone_cfg or "energy_capacity_j" in drone_cfg or "speed" in drone_cfg:
        speed_cfg = drone_cfg.get("speed", {})
        power_cfg = drone_cfg.get("power_model", {})
        power_type = power_cfg.get("type", "linear_weight_dependent")
        if power_type != "linear_weight_dependent":
            raise ValueError(f"Unsupported drone power model type: {power_type}")
        return (
            float(drone_cfg["flight_height_m"]),
            float(speed_cfg["take_off_m_per_s"]),
            float(speed_cfg["fly_m_per_s"]),
            float(speed_cfg["landing_m_per_s"]),
            float(drone_cfg["capacity_kg"]),
            float(drone_cfg["energy_capacity_j"]),
            float(power_cfg["beta"]),
            float(power_cfg["gamma"]),
        )

    return (
        float(drone_cfg["cruiseAlt [m]"]),
        float(drone_cfg["takeoffSpeed [m/s]"]),
        float(drone_cfg["cruiseSpeed [m/s]"]),
        float(drone_cfg["landingSpeed [m/s]"]),
        float(drone_cfg["capacity [kg]"]),
        float(drone_cfg["batteryPower [Joule]"]),
        float(drone_cfg["beta(w/kg)"]),
        float(drone_cfg["gama(w)"]),
    )


def _load_technician_speed_files(instance_path: str, slot_seconds: float = DEFAULT_TRUCK_SLOT_SECONDS):
    if not math.isfinite(slot_seconds) or slot_seconds <= 0:
        raise ValueError("technician.slot_seconds must be finite and positive")
    base = Path(instance_path)
    vmax_path = base.with_name(base.stem + ".vmax_ij.txt")
    theta_path = base.with_name(base.stem + ".theta_ijl.txt")
    if not vmax_path.exists():
        raise FileNotFoundError(f"Missing technician vmax file: {vmax_path}")
    if not theta_path.exists():
        raise FileNotFoundError(f"Missing technician theta file: {theta_path}")

    vmax = {}
    with vmax_path.open("r", encoding="utf-8-sig") as f:
        for line in f:
            parts = line.split()
            if not parts or parts[0].startswith("#"):
                continue
            if len(parts) < 3:
                continue
            i, j = int(parts[0]), int(parts[1])
            vmax[i, j] = float(parts[2])

    theta = {}
    max_l = -1
    with theta_path.open("r", encoding="utf-8-sig") as f:
        for line in f:
            parts = line.split()
            if not parts or parts[0].startswith("#"):
                continue
            if len(parts) < 4:
                continue
            i, j, l = int(parts[0]), int(parts[1]), int(parts[2])
            theta.setdefault((i, j), {})[l] = float(parts[3])
            max_l = max(max_l, l)

    if max_l < 0:
        raise ValueError(f"No theta_ijl rows found in {theta_path}")
    time_intervals = [slot_seconds * l for l in range(max_l + 2)]
    return vmax, theta, time_intervals, max_l + 1


def tech_arrival_time_from_depart(dist_to_travel, depart_time, time_intervals_T, v_by_interval):
    if dist_to_travel <= 1e-12:
        return float(depart_time)

    t = float(depart_time)
    dist_left = float(dist_to_travel)
    L = len(v_by_interval)

    idx = None
    for l in range(len(time_intervals_T) - 1):
        if time_intervals_T[l] <= t < time_intervals_T[l + 1]:
            idx = l
            break
    if idx is None:
        idx = L - 1

    while dist_left > 1e-9:
        v = v_by_interval[idx]
        if v <= 1e-12:
            return float("inf")

        # The final speed applies indefinitely, including departures after
        # the last boundary.
        if idx == L - 1:
            return t + dist_left / v

        nextT = time_intervals_T[idx + 1]
        dt = max(0.0, nextT - t)
        can = v * dt

        if dist_left <= can + 1e-9:
            t += dist_left / v
            dist_left = 0.0
        else:
            t = nextT
            dist_left -= can
            idx += 1

    return t


def tech_depart_time_for_arrival(dist_to_travel, arrival_time_target, time_intervals_T, v_by_interval):
    if dist_to_travel <= 1e-12:
        return float(arrival_time_target)

    t = float(arrival_time_target)
    dist_left = float(dist_to_travel)
    L = len(v_by_interval)

    while dist_left > 1e-9:
        idx = None
        for p in range(1, len(time_intervals_T)):
            if abs(t - time_intervals_T[p]) <= 1e-9:
                idx = p - 1
                break

        if idx is None:
            for l in range(len(time_intervals_T) - 1):
                if time_intervals_T[l] < t <= time_intervals_T[l + 1]:
                    idx = l
                    break

        if idx is None:
            idx = L - 1

        v = v_by_interval[min(idx, L - 1)]
        if v <= 1e-12:
            return None

        startT = time_intervals_T[idx]
        dt = max(0.0, t - startT)
        can = v * dt

        if dist_left <= can + 1e-9:
            t -= dist_left / v
            dist_left = 0.0
        else:
            t = startT
            dist_left -= can
            if t <= 0:
                break

    if dist_left > 1e-6:
        return None

    return max(0.0, t)


def build_tech_breakpoints(dist_to_travel, time_intervals_T, v_by_interval, horizon_end):
    pts = [0.0, float(horizon_end)]
    for B in time_intervals_T:
        if 0.0 <= B <= horizon_end:
            pts.append(float(B))
        td = tech_depart_time_for_arrival(dist_to_travel, B, time_intervals_T, v_by_interval)
        if td is not None and 0.0 <= td <= horizon_end:
            pts.append(float(td))

    pts.sort()
    uniq = []
    for v in pts:
        if not uniq or abs(v - uniq[-1]) > 1e-6:
            uniq.append(v)

    at = [tech_arrival_time_from_depart(dist_to_travel, t, time_intervals_T, v_by_interval) for t in uniq]
    return uniq, at


def _add_route_mip_start(mdl, routes, truck_vars, drone_vars, num_customers):
    start = mdl.new_solution()
    customers = []
    for fleet, (arcs, visits, used) in zip(("truck", "drone"), (truck_vars, drone_vars)):
        for vehicle, trips in enumerate(routes[fleet]):
            for trip, nodes in enumerate(trips, 1):
                if len(nodes) < 3 or nodes[0] != 0 or nodes[-1] != 0 or 0 in nodes[1:-1]:
                    raise ValueError(f"Invalid start route for {fleet} {vehicle}, trip {trip}")
                customers.extend(nodes[1:-1])
                try:
                    start.add_var_value(used[vehicle, trip], 1)
                    for i, j in zip(nodes, nodes[1:]):
                        start.add_var_value(arcs[i, j, vehicle, trip], 1)
                        start.add_var_value(visits[j, vehicle, trip], 1)
                except KeyError as exc:
                    raise ValueError(f"Start contains an unavailable {fleet} trip or arc: {exc}") from exc
    if sorted(customers) != list(range(1, num_customers + 1)):
        raise ValueError("The MIP start must visit every customer exactly once")
    mdl.add_mip_start(
        start, write_level=WriteLevel.DiscreteVars,
        complete_vars=True, effort_level=EffortLevel.SolveMIP,
    )


def _solve_with_stop_request(mdl, verbose, stop_requested, solve_started):
    if stop_requested is None:
        return mdl.solve(log_output=verbose)

    from cplex import Aborter

    aborter = mdl.get_cplex().use_aborter(Aborter())
    finished = Event()

    def watch_stop_request():
        while not finished.wait(0.1):
            if stop_requested.is_set():
                aborter.abort()
                return

    watcher = Thread(target=watch_stop_request, daemon=True)
    watcher.start()
    try:
        if solve_started is not None:
            solve_started.set()
        if stop_requested.is_set():
            return None
        return mdl.solve(log_output=verbose)
    finally:
        finished.set()
        watcher.join()


def solve(
    config_path: str,
    instance_path: str,
    *,
    big_m: float = 1e7,
    epsilon: float = 1e-6,
    time_limit: int = 300,
    cplex_threads: int = 0,
    cplex_workmem_mb: float = 0.0,
    cplex_treememory_mb: float = 0.0,
    cplex_nodefile: int = -1,
    cplex_workdir: str = "",
    cplex_memory_emphasis: bool = False,
    verbose: bool = False,
    valid_inequalities: bool = False,
    mip_start_routes=None,
    truck_count: Optional[int] = None,
    drone_count: Optional[int] = None,
    stop_requested=None,
    solve_started=None,
    checkpoint=None,
) -> Dict[str, Any]:
    t0 = time.time()
    config, num_technicians, num_drones, customer_raw_data = load_data(config_path, instance_path)
    if truck_count is not None:
        num_technicians = truck_count
    if drone_count is not None:
        num_drones = drone_count
    if min(num_technicians, num_drones) < 0 or num_technicians + num_drones == 0:
        raise ValueError("Fleet sizes must be nonnegative with at least one vehicle")
    num_customers = len(customer_raw_data)

    N_nodes_idx = list(range(num_customers + 1))
    C_customers_idx = list(range(1, num_customers + 1))
    K_techs_idx = list(range(num_technicians))
    D_drones_idx = list(range(num_drones))

    C_T_idx = [c["id"] for c in customer_raw_data if c["only_staff"]]
    C_A_idx = [c["id"] for c in customer_raw_data if not c["only_staff"]]

    depot_xy = tuple(config.get("_parsed_depot", (0.0, 0.0)))
    coords = {0: depot_xy}
    for c in customer_raw_data:
        coords[c["id"]] = (c["x"], c["y"])

    weights = {c["id"]: c["w"] for c in customer_raw_data}
    tech_cfg = config.get("technician", {})
    Wmax_tech = float(tech_cfg.get("M_t (kg)", 70.0))
    sigma_tech = {c["id"]: c["sigma_tech"] for c in customer_raw_data}
    sigma_drone = {c["id"]: c["sigma_drone"] for c in customer_raw_data if c["id"] in C_A_idx}

    default_Wi = config.get("cold_chain", {}).get("Wi_max_default", 3600.0)
    Wi_limit = {c["id"]: (c["Wi_limit"] if c["Wi_limit"] is not None else default_Wi) for c in customer_raw_data}

    V_ij_base_map, theta_ij_l_map, time_intervals_T, L = _load_technician_speed_files(
        instance_path, float(tech_cfg.get("slot_seconds", DEFAULT_TRUCK_SLOT_SECONDS))
    )

    (
        h_drone,
        vt_drone,
        vc_drone,
        vl_drone,
        Wmax_drone,
        E_drone,
        beta_drone,
        gamma_drone,
    ) = _load_drone_params(config)
    Rmax = len(C_A_idx) if C_A_idx else 1
    R_trips_idx = list(range(1, Rmax + 1))

    RTmax = len(C_customers_idx) if C_customers_idx else 1
    RT_trips_idx = list(range(1, RTmax + 1))

    pre_t0 = time.time()
    d_matrix = {(i, j): calculate_distance(coords[i], coords[j]) for i in N_nodes_idx for j in N_nodes_idx}

    t_takeoff = h_drone / vt_drone if vt_drone > 0 else float("inf")
    t_landing = h_drone / vl_drone if vl_drone > 0 else float("inf")

    T_drone = {}
    for i in N_nodes_idx:
        for j in N_nodes_idx:
            if i == j:
                T_drone[i, j] = 0.0
                continue
            if i == 0 and j in C_A_idx:
                t_cruise = d_matrix[0, j] / vc_drone if vc_drone > 0 else float("inf")
                T_drone[0, j] = t_takeoff + t_cruise + t_landing
            elif i in C_A_idx and j not in C_T_idx and i != 0 and j != 0:
                t_cruise = d_matrix[i, j] / vc_drone if vc_drone > 0 else float("inf")
                T_drone[i, j] = t_takeoff + t_cruise + t_landing
            elif i in C_A_idx and j == 0:
                t_cruise = d_matrix[i, 0] / vc_drone if vc_drone > 0 else float("inf")
                T_drone[i, 0] = t_takeoff + t_cruise + t_landing

    required_drone_pairs = set()
    for i in C_A_idx:
        required_drone_pairs.add((i, 0))
    for j in C_A_idx:
        required_drone_pairs.add((0, j))
    for i in C_A_idx:
        for j in N_nodes_idx:
            if j not in C_T_idx and i != j:
                required_drone_pairs.add((i, j))

    missing_drone_times = False
    for (i, j) in required_drone_pairs:
        if (i, j) not in T_drone:
            if i in C_A_idx and j == 0:
                t_cruise = d_matrix[i, 0] / vc_drone if vc_drone > 0 else float("inf")
                T_drone[i, 0] = t_takeoff + t_cruise + t_landing
            elif i in C_A_idx and j in C_A_idx and i != j:
                t_cruise = d_matrix[i, j] / vc_drone if vc_drone > 0 else float("inf")
                T_drone[i, j] = t_takeoff + t_cruise + t_landing
            else:
                missing_drone_times = True
    if missing_drone_times:
        raise ValueError("Missing required drone travel times.")

    tech_edge_speeds = {}
    for i in N_nodes_idx:
        for j in N_nodes_idx:
            if i == j:
                continue
            if (i, j) not in V_ij_base_map:
                raise ValueError(f"Missing vmax_ij for edge {(i, j)} in {Path(instance_path).with_name(Path(instance_path).stem + '.vmax_ij.txt')}")
            theta_map_ij = theta_ij_l_map.get((i, j))
            if theta_map_ij is None:
                raise ValueError(f"Missing theta_ijl for edge {(i, j)} in {Path(instance_path).with_name(Path(instance_path).stem + '.theta_ijl.txt')}")
            missing_slots = [l for l in range(L) if l not in theta_map_ij]
            if missing_slots:
                raise ValueError(f"Missing theta_ijl slots for edge {(i, j)}: {missing_slots}")
            speeds = [theta_map_ij[l] * V_ij_base_map[i, j] for l in range(L)]
            if any(not math.isfinite(speed) or speed <= 0 for speed in speeds):
                raise ValueError(f"Truck speeds must be finite and positive for edge {(i, j)}")
            tech_edge_speeds[i, j] = speeds

    # A truck visits at most n customers over at most n trips, with no waiting.
    # Its route therefore has at most 2n legs and uses each service time at most once.
    max_leg_time = max(
        (d_matrix[edge] / min(speeds) for edge, speeds in tech_edge_speeds.items()),
        default=0.0,
    )
    tech_route_time_bound = 2 * num_customers * max_leg_time + sum(sigma_tech.values())
    tech_horizon_end = max(
        time_intervals_T[-1] + max(0.0, float(tech_cfg.get("horizon_extend_sec", 0.0))),
        tech_route_time_bound,
    )

    BP_T = {}
    BP_AT = {}
    for edge, speeds in tech_edge_speeds.items():
        BP_T[edge], BP_AT[edge] = build_tech_breakpoints(
            d_matrix[edge], time_intervals_T, speeds, tech_horizon_end
        )
    pre_time = time.time() - pre_t0

    mdl = Model(name="MSSVTDE")

    X_vars = mdl.binary_var_dict(
        (
            (i, j, k, r)
            for i in N_nodes_idx
            for j in N_nodes_idx
            if i != j
            for k in K_techs_idx
            for r in RT_trips_idx
        ),
        name="X",
    )

    N_minus_CT_idx = [idx for idx in N_nodes_idx if idx not in C_T_idx]
    Y_vars = mdl.binary_var_dict(
        (
            (i, j, d, r)
            for i in N_minus_CT_idx
            for j in N_minus_CT_idx
            if i != j
            for d in D_drones_idx
            for r in R_trips_idx
        ),
        name="Y",
    )

    S_tech_vars = mdl.continuous_var_dict(
        ((i, k, r) for i in N_nodes_idx for k in K_techs_idx for r in RT_trips_idx), lb=0, name="S_tech"
    )
    S_dep_tech_vars = mdl.continuous_var_dict(
        ((i, k, r) for i in N_nodes_idx for k in K_techs_idx for r in RT_trips_idx), lb=0, name="S_dep_tech"
    )
    A_ret_tech_vars = mdl.continuous_var_dict(((k, r) for k in K_techs_idx for r in RT_trips_idx), lb=0, name="A_ret_tech")

    Lambda_tech_vars = mdl.continuous_var_dict(
        ((i, j, k, r, p) for (i, j, k, r) in X_vars.keys() for p in range(len(BP_T[i, j]))),
        lb=0,
        ub=1,
        name="Lambda",
    )

    S_drone_vars = mdl.continuous_var_dict(
        ((i, d, r) for i in N_minus_CT_idx for d in D_drones_idx for r in R_trips_idx), lb=0, name="S_drone"
    )
    A_ret_drone_vars = mdl.continuous_var_dict(((d, r) for d in D_drones_idx for r in R_trips_idx), lb=0, name="A_ret_drone")

    L_drone_vars = mdl.continuous_var_dict(
        ((i, d, r) for i in N_minus_CT_idx for d in D_drones_idx for r in R_trips_idx), lb=0, name="L_drone"
    )
    E_drone_vars = mdl.continuous_var_dict(
        ((i, d, r) for i in N_minus_CT_idx for d in D_drones_idx for r in R_trips_idx), lb=0, name="E_drone"
    )
    E_ret_drone_vars = mdl.continuous_var_dict(((d, r) for d in D_drones_idx for r in R_trips_idx), lb=0, name="E_ret_drone")

    W_vars = mdl.continuous_var_dict(C_customers_idx, lb=0, name="W")
    Cmax_var = mdl.continuous_var(lb=0, name="Cmax")

    Vtech_in = mdl.binary_var_dict(((i, k, r) for i in N_nodes_idx for k in K_techs_idx for r in RT_trips_idx), name="Vtech_in")
    Vdrone_in = mdl.binary_var_dict(((i, d, r) for i in N_minus_CT_idx for d in D_drones_idx for r in R_trips_idx), name="Vdrone_in")

    Utech_trip = mdl.binary_var_dict(((k, r) for k in K_techs_idx for r in RT_trips_idx), name="Utech_trip")
    Udrone_trip = mdl.binary_var_dict(((d, r) for d in D_drones_idx for r in R_trips_idx), name="Udrone_trip")

    for i in N_nodes_idx:
        for k in K_techs_idx:
            for r in RT_trips_idx:
                incoming = [X_vars[j, i, k, r] for j in N_nodes_idx if j != i and (j, i, k, r) in X_vars]
                if not incoming:
                    continue
                for xji in incoming:
                    mdl.add_constraint(xji <= Vtech_in[i, k, r], ctname=f"link_Vtech_in_ge_{i}_{k}_{r}")
                mdl.add_constraint(Vtech_in[i, k, r] <= mdl.sum(incoming), ctname=f"link_Vtech_in_le_{i}_{k}_{r}")

    for i in N_minus_CT_idx:
        for d in D_drones_idx:
            for r in R_trips_idx:
                incoming = [Y_vars[j, i, d, r] for j in N_minus_CT_idx if j != i and (j, i, d, r) in Y_vars]
                if not incoming:
                    continue
                for yji in incoming:
                    mdl.add_constraint(yji <= Vdrone_in[i, d, r], ctname=f"link_Vdrone_in_ge_{i}_{d}_{r}")
                mdl.add_constraint(Vdrone_in[i, d, r] <= mdl.sum(incoming), ctname=f"link_Vdrone_in_le_{i}_{d}_{r}")

    mdl.minimize(Cmax_var)

    for i in C_A_idx:
        tech_arrival_sum = mdl.sum(
            X_vars[j, i, k, r]
            for j in N_nodes_idx
            if i != j
            for k in K_techs_idx
            for r in RT_trips_idx
            if (j, i, k, r) in X_vars
        )
        drone_arrival_sum = mdl.sum(
            Y_vars[j, i, d, r]
            for j in N_minus_CT_idx
            if i != j
            for d in D_drones_idx
            for r in R_trips_idx
            if (j, i, d, r) in Y_vars
        )
        mdl.add_constraint(tech_arrival_sum + drone_arrival_sum == 1, ctname=f"assign_CA_{i}")

    for i in C_T_idx:
        tech_arrival_sum = mdl.sum(
            X_vars[j, i, k, r]
            for j in N_nodes_idx
            if i != j
            for k in K_techs_idx
            for r in RT_trips_idx
            if (j, i, k, r) in X_vars
        )
        mdl.add_constraint(tech_arrival_sum == 1, ctname=f"assign_CT_{i}")

    for k in K_techs_idx:
        mdl.add_constraint(S_dep_tech_vars[0, k, 1] == 0, ctname=f"tech_depart_depot_trip1_{k}")
        mdl.add_constraint(S_tech_vars[0, k, 1] == 0, ctname=f"tech_start_depot_trip1_{k}")

        for r in RT_trips_idx:
            mdl.add_constraint(
                mdl.sum(X_vars[0, j, k, r] for j in C_customers_idx if (0, j, k, r) in X_vars) == Utech_trip[k, r],
                ctname=f"tech_depot_leave_used_{k}_{r}",
            )

            mdl.add_constraint(
                mdl.sum(X_vars[i, 0, k, r] for i in C_customers_idx if (i, 0, k, r) in X_vars)
                == mdl.sum(X_vars[0, j, k, r] for j in C_customers_idx if (0, j, k, r) in X_vars),
                ctname=f"tech_depot_flow_{k}_{r}",
            )

            for h in C_customers_idx:
                mdl.add_constraint(
                    mdl.sum(X_vars[j, h, k, r] for j in N_nodes_idx if j != h and (j, h, k, r) in X_vars)
                    == mdl.sum(X_vars[h, j, k, r] for j in N_nodes_idx if j != h and (h, j, k, r) in X_vars),
                    ctname=f"tech_customer_flow_{h}_{k}_{r}",
                )

        for r in RT_trips_idx[:-1]:
            mdl.add_constraint(Utech_trip[k, r + 1] <= Utech_trip[k, r], ctname=f"tech_trip_monotone_{k}_{r}")

        for r in RT_trips_idx:
            if r < RTmax:
                mdl.add_constraint(S_dep_tech_vars[0, k, r + 1] >= A_ret_tech_vars[k, r], ctname=f"tech_trip_sequence_ge_{k}_{r}")
                indicator_eq(
                    mdl,
                    Utech_trip[k, r + 1],
                    S_dep_tech_vars[0, k, r + 1],
                    A_ret_tech_vars[k, r],
                    basename=f"tech_trip_sequence_eq_{k}_{r}",
                )

    for d in D_drones_idx:
        if (0, d, 1) in S_drone_vars:
            mdl.add_constraint(S_drone_vars[0, d, 1] == 0, ctname=f"drone_trip1_start_{d}")

        for r in R_trips_idx:
            mdl.add_constraint(
                mdl.sum(Y_vars[0, j, d, r] for j in C_A_idx if (0, j, d, r) in Y_vars) == Udrone_trip[d, r],
                ctname=f"drone_depot_leave_used_{d}_{r}",
            )

            mdl.add_constraint(
                mdl.sum(Y_vars[i, 0, d, r] for i in C_A_idx if (i, 0, d, r) in Y_vars)
                == mdl.sum(Y_vars[0, j, d, r] for j in C_A_idx if (0, j, d, r) in Y_vars),
                ctname=f"drone_depot_flow_{d}_{r}",
            )

            for h in C_A_idx:
                mdl.add_constraint(
                    mdl.sum(Y_vars[j, h, d, r] for j in N_minus_CT_idx if j != h and (j, h, d, r) in Y_vars)
                    == mdl.sum(Y_vars[h, j, d, r] for j in N_minus_CT_idx if j != h and (h, j, d, r) in Y_vars),
                    ctname=f"drone_customer_flow_{h}_{d}_{r}",
                )

        for r in R_trips_idx[:-1]:
            mdl.add_constraint(Udrone_trip[d, r + 1] <= Udrone_trip[d, r], ctname=f"drone_trip_monotone_{d}_{r}")

        for r in R_trips_idx:
            if r < Rmax:
                mdl.add_constraint(S_drone_vars[0, d, r + 1] >= A_ret_drone_vars[d, r], ctname=f"drone_trip_sequence_ge_{d}_{r}")
                indicator_eq(
                    mdl,
                    Udrone_trip[d, r + 1],
                    S_drone_vars[0, d, r + 1],
                    A_ret_drone_vars[d, r],
                    basename=f"drone_trip_sequence_eq_{d}_{r}",
                )

    for k in K_techs_idx:
        for r in RT_trips_idx:
            for i in C_customers_idx:
                mdl.add_constraint(Vtech_in[i, k, r] <= Utech_trip[k, r], ctname=f"tech_no_visit_if_unused_{i}_{k}_{r}")
            mdl.add_constraint(
                mdl.sum(weights[i] * Vtech_in[i, k, r] for i in C_customers_idx) <= Wmax_tech,
                ctname=f"tech_capacity_{k}_{r}",
            )

    for d in D_drones_idx:
        for r in R_trips_idx:
            for i in C_A_idx:
                mdl.add_constraint(Vdrone_in[i, d, r] <= Udrone_trip[d, r], ctname=f"drone_no_visit_if_unused_{i}_{d}_{r}")

    for k in K_techs_idx:
        for r in RT_trips_idx:
            for i in C_customers_idx:
                indicator_eq(
                    mdl,
                    Vtech_in[i, k, r],
                    S_dep_tech_vars[i, k, r],
                    S_tech_vars[i, k, r] + sigma_tech[i],
                    basename=f"tech_service_eq_{i}_{k}_{r}",
                )

            for i in N_nodes_idx:
                for j in C_customers_idx:
                    if i == j:
                        continue
                    if (i, j, k, r) in X_vars:
                        bp_len = len(BP_T[i, j])
                        lam_list = [Lambda_tech_vars[i, j, k, r, p] for p in range(bp_len)]

                        mdl.add_constraint(mdl.sum(lam_list) == X_vars[i, j, k, r], ctname=f"tech_lambda_sum_{i}_{j}_{k}_{r}")

                        rhs_at = mdl.sum(Lambda_tech_vars[i, j, k, r, p] * BP_AT[i, j][p] for p in range(bp_len))
                        indicator_eq(mdl, X_vars[i, j, k, r], S_tech_vars[j, k, r], rhs_at, basename=f"tech_arrival_{i}_{j}_{k}_{r}")

                        rhs_T = mdl.sum(Lambda_tech_vars[i, j, k, r, p] * BP_T[i, j][p] for p in range(bp_len))
                        indicator_eq(mdl, X_vars[i, j, k, r], S_dep_tech_vars[i, k, r], rhs_T, basename=f"tech_depart_lambda_{i}_{j}_{k}_{r}")

                        try:
                            if bp_len >= 2:
                                mdl.add_sos2(lam_list, name=f"tech_sos2_{i}_{j}_{k}_{r}")
                        except DOcplexException:
                            pass

            for i in C_customers_idx:
                if (i, 0, k, r) in X_vars:
                    bp_len = len(BP_T[i, 0])
                    lam_list = [Lambda_tech_vars[i, 0, k, r, p] for p in range(bp_len)]

                    mdl.add_constraint(mdl.sum(lam_list) == X_vars[i, 0, k, r], ctname=f"tech_lambda_sum_ret_{i}_{k}_{r}")

                    rhs_ret = mdl.sum(Lambda_tech_vars[i, 0, k, r, p] * BP_AT[i, 0][p] for p in range(bp_len))
                    indicator_eq(mdl, X_vars[i, 0, k, r], A_ret_tech_vars[k, r], rhs_ret, basename=f"tech_return_{i}_{k}_{r}")

                    rhs_Tret = mdl.sum(Lambda_tech_vars[i, 0, k, r, p] * BP_T[i, 0][p] for p in range(bp_len))
                    indicator_eq(mdl, X_vars[i, 0, k, r], S_dep_tech_vars[i, k, r], rhs_Tret, basename=f"tech_depart_lambda_ret_{i}_{k}_{r}")

                    try:
                        if bp_len >= 2:
                            mdl.add_sos2(lam_list, name=f"tech_sos2_ret_{i}_{k}_{r}")
                    except DOcplexException:
                        pass

    for d in D_drones_idx:
        for r in R_trips_idx:
            for j in C_A_idx:
                if (0, j, d, r) in Y_vars and (0, j) in T_drone and (0, d, r) in S_drone_vars and (j, d, r) in S_drone_vars:
                    indicator_eq(
                        mdl,
                        Y_vars[0, j, d, r],
                        S_drone_vars[j, d, r],
                        S_drone_vars[0, d, r] + T_drone[0, j],
                        basename=f"Yeq_time_depot_cust_{j}_{d}_{r}",
                    )

            for i in C_A_idx:
                for j in C_A_idx:
                    if i == j or (i, j, d, r) not in Y_vars or (i, j) not in T_drone:
                        continue
                    indicator_eq(
                        mdl,
                        Y_vars[i, j, d, r],
                        S_drone_vars[j, d, r],
                        S_drone_vars[i, d, r] + sigma_drone[i] + T_drone[i, j],
                        basename=f"Yeq_time_cust_cust_{i}_{j}_{d}_{r}",
                    )

            for i in C_A_idx:
                if (i, 0, d, r) in Y_vars and (i, 0) in T_drone and (d, r) in A_ret_drone_vars:
                    indicator_eq(
                        mdl,
                        Y_vars[i, 0, d, r],
                        A_ret_drone_vars[d, r],
                        S_drone_vars[i, d, r] + sigma_drone[i] + T_drone[i, 0],
                        basename=f"Yeq_time_cust_depot_{i}_{d}_{r}",
                    )

    for d in D_drones_idx:
        for r in R_trips_idx:
            if (0, d, r) in L_drone_vars:
                mdl.add_constraint(L_drone_vars[0, d, r] == 0, ctname=f"drone_payload_start_{d}_{r}")

            for j in C_A_idx:
                if (0, j, d, r) in Y_vars and (j, d, r) in L_drone_vars:
                    mdl.add_indicator(Y_vars[0, j, d, r], L_drone_vars[j, d, r] >= weights[j], name=f"ifY_payload_depot_cust_{j}_{d}_{r}")

            for i in C_A_idx:
                for j in C_A_idx:
                    if i == j or (i, j, d, r) not in Y_vars or (i, d, r) not in L_drone_vars or (j, d, r) not in L_drone_vars:
                        continue
                    mdl.add_indicator(
                        Y_vars[i, j, d, r],
                        L_drone_vars[j, d, r] >= L_drone_vars[i, d, r] + weights[j],
                        name=f"ifY_payload_cust_cust_{i}_{j}_{d}_{r}",
                    )

            for i in N_minus_CT_idx:
                if (i, d, r) in L_drone_vars:
                    sum_leaving_y = mdl.sum(Y_vars[i, j, d, r] for j in N_minus_CT_idx if i != j and (i, j, d, r) in Y_vars)
                    mdl.add_constraint(L_drone_vars[i, d, r] <= Wmax_drone * sum_leaving_y, ctname=f"drone_payload_max_{i}_{d}_{r}")

    for d in D_drones_idx:
        for r in R_trips_idx:
            if (0, d, r) in E_drone_vars:
                mdl.add_constraint(E_drone_vars[0, d, r] == 0, ctname=f"drone_energy_start_{d}_{r}")

            for j in C_A_idx:
                if (0, j, d, r) in Y_vars and (0, j) in T_drone and (j, d, r) in E_drone_vars and (0, d, r) in E_drone_vars:
                    energy_0j = (beta_drone * 0 + gamma_drone) * T_drone[0, j]
                    indicator_eq(
                        mdl,
                        Y_vars[0, j, d, r],
                        E_drone_vars[j, d, r],
                        E_drone_vars[0, d, r] + energy_0j,
                        basename=f"ifY_energy_depot_cust_{j}_{d}_{r}",
                    )

            for i in C_A_idx:
                for j in C_A_idx:
                    if i == j or (i, j, d, r) not in Y_vars or (i, j) not in T_drone:
                        continue
                    rhs_E = E_drone_vars[i, d, r] + (beta_drone * L_drone_vars[i, d, r] + gamma_drone) * T_drone[i, j]
                    indicator_eq(mdl, Y_vars[i, j, d, r], E_drone_vars[j, d, r], rhs_E, basename=f"ifY_energy_cust_cust_{i}_{j}_{d}_{r}")

            for i in C_A_idx:
                if (i, 0, d, r) in Y_vars and (i, 0) in T_drone and (d, r) in E_ret_drone_vars:
                    rhs_Eret = E_drone_vars[i, d, r] + (beta_drone * L_drone_vars[i, d, r] + gamma_drone) * T_drone[i, 0]
                    indicator_eq(mdl, Y_vars[i, 0, d, r], E_ret_drone_vars[d, r], rhs_Eret, basename=f"ifY_energy_cust_depot_{i}_{d}_{r}")

            if (d, r) in E_ret_drone_vars:
                mdl.add_constraint(E_ret_drone_vars[d, r] <= E_drone, ctname=f"drone_energy_max_{d}_{r}")

    for k in K_techs_idx:
        for r in RT_trips_idx:
            if (k, r) in A_ret_tech_vars:
                mdl.add_constraint(Cmax_var >= A_ret_tech_vars[k, r], ctname=f"makespan_tech_{k}_{r}")
    for d in D_drones_idx:
        for r in R_trips_idx:
            if (d, r) in A_ret_drone_vars:
                mdl.add_constraint(Cmax_var >= A_ret_drone_vars[d, r], ctname=f"makespan_drone_{d}_{r}")

    for i in C_customers_idx:
        for k in K_techs_idx:
            for r in RT_trips_idx:
                mdl.add_indicator(
                    Vtech_in[i, k, r],
                    W_vars[i] == A_ret_tech_vars[k, r] - (S_tech_vars[i, k, r] + sigma_tech[i]),
                    name=f"if_visit_Wi_tech_{i}_{k}_{r}",
                )

        if i in C_A_idx and i in sigma_drone:
            for d in D_drones_idx:
                for r in R_trips_idx:
                    mdl.add_indicator(
                        Vdrone_in[i, d, r],
                        W_vars[i] == A_ret_drone_vars[d, r] - (S_drone_vars[i, d, r] + sigma_drone[i]),
                        name=f"if_visit_Wi_drone_{i}_{d}_{r}",
                    )

        mdl.add_constraint(W_vars[i] <= Wi_limit[i], ctname=f"wait_cap_{i}")

    if valid_inequalities:
        fleet_count = num_technicians + num_drones
        if fleet_count and num_customers:
            min_service = min((*sigma_tech.values(), *sigma_drone.values()))
            mdl.add_constraint(Cmax_var >= math.ceil(num_customers / fleet_count) * min_service, ctname="VI1")

        truck_durations = {edge: d_matrix[edge] / max(speeds) for edge, speeds in tech_edge_speeds.items()}
        for k in K_techs_idx:
            mdl.add_constraint(
                Cmax_var >= mdl.sum(
                    X_vars[i, j, k, r] * (duration + sigma_tech.get(j, 0))
                    for (i, j), duration in truck_durations.items() for r in RT_trips_idx
                ),
                ctname=f"VI2_{k}",
            )
        for d in D_drones_idx:
            mdl.add_constraint(
                Cmax_var >= mdl.sum(
                    Y_vars[i, j, d, r] * (duration + sigma_drone.get(j, 0))
                    for (i, j), duration in T_drone.items() if i != j for r in R_trips_idx
                ),
                ctname=f"VI3_{d}",
            )

    if mip_start_routes is not None:
        if len(mip_start_routes["truck"]) != num_technicians or len(mip_start_routes["drone"]) != num_drones:
            raise ValueError("MIP start fleet sizes must match the instance")
        _add_route_mip_start(
            mdl, mip_start_routes,
            (X_vars, Vtech_in, Utech_trip), (Y_vars, Vdrone_in, Udrone_trip),
            num_customers,
        )

    mdl.set_time_limit(time_limit)
    if cplex_threads > 0:
        mdl.parameters.threads.set(int(cplex_threads))
    if cplex_workmem_mb > 0:
        mdl.parameters.workmem.set(float(cplex_workmem_mb))
    if cplex_treememory_mb > 0:
        mdl.parameters.mip.limits.treememory.set(float(cplex_treememory_mb))
    if cplex_nodefile >= 0:
        mdl.parameters.mip.strategy.file.set(int(cplex_nodefile))
    if cplex_workdir:
        Path(cplex_workdir).mkdir(parents=True, exist_ok=True)
        mdl.parameters.workdir.set(str(cplex_workdir))
    if cplex_memory_emphasis:
        mdl.parameters.emphasis.memory.set(1)

    def extract_solution(solution):
        obj_value = None
        total_wait_time = None
        routes_tech: List[Dict[str, Any]] = []
        routes_drone: List[Dict[str, Any]] = []
        waiting_times: Dict[int, float] = {}
        energies: List[Dict[str, Any]] = []
        extraction_warnings: List[str] = []
        solution_available = solution is not None
        selected_tech_arcs = 0
        selected_drone_arcs = 0
        if solution_available:
            value = solution.get_value
            obj_value = value(Cmax_var)
            total_wait_time = sum(value(W_vars[i]) for i in C_customers_idx if i in W_vars)
            selected_tech_arcs = sum(1 for var in X_vars.values() if value(var) > 0.5)
            selected_drone_arcs = sum(1 for var in Y_vars.values() if value(var) > 0.5)

            trip_map_tech = {k: {} for k in K_techs_idx}
            trip_map_drone = {d: {} for d in D_drones_idx}

            for k in K_techs_idx:
                disp = 0
                for r in RT_trips_idx:
                    u = value(Utech_trip[k, r]) if (k, r) in Utech_trip else 0
                    if u and u > 0.5:
                        disp += 1
                        trip_map_tech[k][r] = disp

            for d in D_drones_idx:
                disp = 0
                for r in R_trips_idx:
                    u = value(Udrone_trip[d, r]) if (d, r) in Udrone_trip else 0
                    if u and u > 0.5:
                        disp += 1
                        trip_map_drone[d][r] = disp

            for k in K_techs_idx:
                for r in RT_trips_idx:
                    try_depart = sum(
                        value(X_vars[0, j, k, r]) for j in C_customers_idx if (0, j, k, r) in X_vars
                    )
                    if try_depart > 0.5:
                        route = []
                        current = 0
                        for _ in range(num_customers + 3):
                            nxt = None
                            for j in N_nodes_idx:
                                if current != j and (current, j, k, r) in X_vars and value(X_vars[current, j, k, r]) > 0.5:
                                    nxt = j
                                    break
                            if nxt is None:
                                break
                            route.append((current, nxt))
                            current = nxt
                            if current == 0:
                                break
                        if route:
                            start_t = float(value(S_dep_tech_vars[0, k, r])) if (0, k, r) in S_dep_tech_vars else 0.0
                            ret_t = float(value(A_ret_tech_vars[k, r])) if (k, r) in A_ret_tech_vars else None
                            routes_tech.append(
                                {
                                    "tech": k,
                                    "trip": trip_map_tech.get(k, {}).get(r, r),
                                    "arcs": route,
                                    "start_time": start_t,
                                    "return_time": ret_t,
                                    "trip_time": (ret_t - start_t) if (ret_t is not None) else None,
                                }
                            )

            for d in D_drones_idx:
                for r in R_trips_idx:
                    try_depart = sum(value(Y_vars[0, j, d, r]) for j in C_A_idx if (0, j, d, r) in Y_vars)
                    if try_depart > 0.5:
                        route = []
                        current = 0
                        for _ in range(len(C_A_idx) + 3):
                            nxt = None
                            for j in N_minus_CT_idx:
                                if current != j and (current, j, d, r) in Y_vars and value(Y_vars[current, j, d, r]) > 0.5:
                                    nxt = j
                                    break
                            if nxt is None:
                                break
                            route.append((current, nxt))
                            current = nxt
                            if current == 0:
                                break
                        if route:
                            start_t = float(value(S_drone_vars[0, d, r])) if (0, d, r) in S_drone_vars else 0.0
                            ret_t = float(value(A_ret_drone_vars[d, r])) if (d, r) in A_ret_drone_vars else None
                            routes_drone.append(
                                {
                                    "drone": d,
                                    "trip": trip_map_drone.get(d, {}).get(r, r),
                                    "arcs": route,
                                    "start_time": start_t,
                                    "return_time": ret_t,
                                    "trip_time": (ret_t - start_t) if (ret_t is not None) else None,
                                    "return_energy": float(value(E_ret_drone_vars[d, r])) if (d, r) in E_ret_drone_vars else None,
                                    "energy_cap": float(E_drone),
                                }
                            )

            for i in C_customers_idx:
                if i in W_vars:
                    waiting_times[i] = float(value(W_vars[i]))

            for d in D_drones_idx:
                for r in R_trips_idx:
                    if (d, r) in E_ret_drone_vars and value(Udrone_trip[d, r]) > 0.5:
                        energies.append({"drone": d, "trip": r, "energy": float(value(E_ret_drone_vars[d, r])), "cap": float(E_drone)})

            if selected_tech_arcs and not routes_tech:
                extraction_warnings.append("Technician arcs were selected, but no technician route was extracted from depot arcs.")
            if selected_drone_arcs and not routes_drone:
                extraction_warnings.append("Drone arcs were selected, but no drone route was extracted from depot arcs.")
        return {
            "objective_Cmax": float(obj_value) if obj_value is not None else None,
            "total_wait_time": float(total_wait_time) if total_wait_time is not None else None,
            "routes_tech": routes_tech,
            "routes_drone": routes_drone,
            "waiting_times": waiting_times,
            "energies": energies,
            "solution_available": solution_available,
            "selected_arc_counts": {
                "technician": selected_tech_arcs,
                "drone": selected_drone_arcs,
            },
            "extraction_warnings": extraction_warnings,
        }

    if checkpoint is not None:
        from docplex.mp.progress import ProgressClock, SolutionListener

        class IncumbentWriter(SolutionListener):
            best = math.inf

            def notify_solution(self, sol):
                if sol.objective_value >= self.best:
                    return
                progress = self.current_progress_data
                bound = progress.best_bound if progress else None
                if bound is not None and (not math.isfinite(bound) or abs(bound) >= 1e20):
                    bound = None
                try:
                    checkpoint(extract_solution(sol), bound, time.time() - t0)
                    self.best = sol.objective_value
                except Exception as error:
                    print(f"Checkpoint failed: {error}", flush=True)

        mdl.add_progress_listener(IncumbentWriter(ProgressClock.Objective, absdiff=1e-12, reldiff=0))

    memory_start_mb = _get_memory_usage_mb()
    extracted = extract_solution(None)
    try:
        solution = _solve_with_stop_request(mdl, verbose, stop_requested, solve_started)
        status = mdl.get_solve_status()
        extracted = extract_solution(solution)
        if solution is None and ("feasible" in str(status).lower() or "optimal" in str(status).lower()):
            extracted["extraction_warnings"].append("Solver status suggests a solution, but docplex returned no solution object.")
    except DOcplexException as e:
        status = f"CPLEX Error: {e}"
    except Exception as e:
        status = f"Unexpected Error: {e}"

    stats = {
        "constraints": mdl.number_of_constraints,
        "variables": mdl.number_of_variables,
        "binary": mdl.number_of_binary_variables,
        "continuous": mdl.number_of_continuous_variables,
    }

    details = getattr(mdl, "solve_details", None)
    solve_details = {}
    if details is not None:
        for attr in (
            "status",
            "time",
            "problem_type",
            "mip_relative_gap",
            "best_bound",
            "nb_nodes_processed",
            "nb_iterations",
        ):
            try:
                value = getattr(details, attr)
            except Exception:
                value = None
            if value is not None:
                solve_details[attr] = str(value) if attr in {"status", "problem_type"} else value
    best_bound = solve_details.get("best_bound")
    # DOcplex can return no incumbent on a solver limit while CPLEX still has a bound.
    try:
        native_bound = mdl.get_cplex().solution.MIP.get_best_objective()
        if math.isfinite(native_bound) and abs(native_bound) < 1e20:
            best_bound = native_bound
    except Exception:
        pass
    if best_bound is not None and (not math.isfinite(best_bound) or abs(best_bound) >= 1e20):
        best_bound = None
    result = {
        "status": str(status),
        **extracted,
        "best_bound": best_bound,
        "model_stats": stats,
        "solve_details": solve_details,
        "memory_start_mb": memory_start_mb,
        "memory_end_mb": _get_memory_usage_mb(),
        "precompute_time_sec": round(pre_time, 3),
        "solve_time_sec": round(time.time() - t0, 3),
        "instance": instance_path,
    }
    mdl.end()
    return result


def _fmt_route(route: Dict[str, Any]) -> str:
    who = "Tech" if "tech" in route else "Drone"
    idx = route.get("tech", route.get("drone"))
    trip = route["trip"]
    arcs = " -> ".join(str(a[1]) for a in route["arcs"])
    arcs = f"0 -> {arcs}" if arcs and not arcs.startswith("0") else arcs
    extra = []
    if "trip_time" in route and route["trip_time"] is not None:
        extra.append(f"Trip t={route['trip_time']:.2f}s")
    if "start_time" in route and route["start_time"] is not None:
        extra.append(f"Start={route['start_time']:.2f}s")
    if "return_time" in route and route["return_time"] is not None:
        extra.append(f"End={route['return_time']:.2f}s")
    if "return_energy" in route and route["return_energy"] is not None:
        extra.append(f"Eret={route['return_energy']:.2f}/{route.get('energy_cap','?')}")
    extra_str = ("  [" + ", ".join(extra) + "]") if extra else ""
    return f"{who} {idx}, Trip {trip}: {arcs}{extra_str}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--instance", required=True)
    parser.add_argument("--time-limit", type=int, default=300)
    parser.add_argument("--big-m", type=float, default=1e7)
    parser.add_argument("--epsilon", type=float, default=1e-6)
    parser.add_argument("--cplex-threads", type=int, default=0)
    parser.add_argument("--cplex-workmem-mb", type=float, default=0.0)
    parser.add_argument("--cplex-treememory-mb", type=float, default=0.0)
    parser.add_argument("--cplex-nodefile", type=int, default=-1)
    parser.add_argument("--cplex-workdir", default="")
    parser.add_argument("--cplex-memory-emphasis", action="store_true")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--json-out", default="")

    args = parser.parse_args()

    result = solve(
        args.config,
        args.instance,
        big_m=args.big_m,
        epsilon=args.epsilon,
        time_limit=args.time_limit,
        cplex_threads=args.cplex_threads,
        cplex_workmem_mb=args.cplex_workmem_mb,
        cplex_treememory_mb=args.cplex_treememory_mb,
        cplex_nodefile=args.cplex_nodefile,
        cplex_workdir=args.cplex_workdir,
        cplex_memory_emphasis=args.cplex_memory_emphasis,
        verbose=args.verbose,
    )

    print("\n==================== RESULT ====================")
    print(f"Instance: {result['instance']}")
    print(f"Status  : {result['status']}")
    if result["objective_Cmax"] is not None:
        print(f"Cmax    : {result['objective_Cmax']:.4f} s")
    if result["total_wait_time"] is not None:
        print(f"Sum(Wi) : {result['total_wait_time']:.4f} s")
    print(f"Model   : {result['model_stats']}")
    print(f"Solution object: {result['solution_available']}")
    print(f"Selected arcs  : {result['selected_arc_counts']}")
    if result.get("solve_details"):
        print(f"Solve details  : {result['solve_details']}")
    if result.get("extraction_warnings"):
        print("\n-- Extraction Warnings --")
        for warning in result["extraction_warnings"]:
            print("  " + warning)

    if result.get("routes_tech"):
        print("\n-- Technician Routes --")
        for rt in result["routes_tech"]:
            print("  " + _fmt_route(rt))
    else:
        print("\n-- Technician Routes --")
        print("  No technician route extracted.")
    if result.get("routes_drone"):
        print("\n-- Drone Routes --")
        for rd in result["routes_drone"]:
            print("  " + _fmt_route(rd))
    else:
        print("\n-- Drone Routes --")
        print("  No drone route extracted.")

    if result.get("waiting_times"):
        print("\n-- Waiting Times (per customer) --")
        for i in sorted(result["waiting_times"].keys()):
            print(f"  Customer {i}: {result['waiting_times'][i]:.2f}")

    if result.get("energies"):
        print("\n-- Drone Trip Energies --")
        for e in result["energies"]:
            print(f"  Drone {e['drone']}, Trip {e['trip']}: {e['energy']:.2f} / {e['cap']}")

    print(f"\nPrecompute time: {result['precompute_time_sec']} s")
    print(f"Total solve time: {result['solve_time_sec']} s")
    print(f"Memory start: {result['memory_start_mb']}")
    print(f"Memory end  : {result['memory_end_mb']}")

    if args.json_out:
        try:
            with open(args.json_out, "w", encoding="utf-8") as f:
                json.dump(result, f, ensure_ascii=False, indent=2)
            print(f"\nSaved JSON to: {args.json_out}")
        except Exception as e:
            print(f"\nWARNING: Could not write JSON to {args.json_out}: {e}")


if __name__ == "__main__":
    main()
