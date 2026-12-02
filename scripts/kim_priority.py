"""
kim_priority.py

Priority-metric signal control from:
    M. Kim, M. Schrader, H.-S. Yoon, J. A. Bittle,
    "Optimal Traffic Signal Control Using Priority Metric Based on Real-Time Measured
    Traffic Information", Sustainability 15(9), 7637, 2023.
    https://www.mdpi.com/2071-1050/15/9/7637

What the paper does
    Every phase combination j gets a priority score; the highest score gets the next green.
        VCP_j = alpha * vc_j + beta * wt_j + gamma       (vehicle count priority)
        VSP_j = alpha * vs_j + beta * wt_j + gamma       (vehicle speed priority, best in the paper)
    vc = number of detected vehicles, vs = sum of their speeds, wt = combined waiting time of
    the stopped vehicles. alpha/beta/gamma have one value for the PRIMARY phase combination
    (the main road's straight movements, NEMA 2+6) and a smaller one for all SECONDARY ones.
    The values below are the paper's GA-optimized values (Table 4).
    A secondary phase, once green, keeps green until the vehicles that were waiting for it
    have cleared (to avoid switching too often).
    Detection: radar, 140 m from the stop line (set DETECT_RANGE = 140 in signal_controller.py).

How it is mapped onto our 4 phases (our adaptation, not in the paper)
    - Primary = the straight phase of the main road at each junction (the road with more lanes).
      J0 (Highland/Sunset) has two main roads of equal size, so both straight phases are primary.
    - Secondary = the other straight phase and both protected-left phases.
    - "Vehicles that have arrived have cleared" = no detected vehicle left in that phase's lanes.
      MIN_GREEN / MAX_GREEN from signal_controller.py still apply (the paper uses ALDOT minimum greens).
    - Speeds in m/s and waiting times in s (SUMO/TraCI units; the paper used SUMO/TraCI too).
    - The truck variant (TSP) is not used: our demand has only one vehicle type.
"""

METRIC = "VSP"   # "VSP" (best in the paper) or "VCP"

# Table 4 of the paper: (alpha_p, alpha_s, beta_p, beta_s, gamma_p, gamma_s)
WEIGHTS = {
    "VCP": {"alpha_p": 1.0, "alpha_s": 0.098, "beta_p": 0.278, "beta_s": 0.010, "gamma_p": 0.816, "gamma_s": 0.071},
    "VSP": {"alpha_p": 1.0, "alpha_s": 0.844, "beta_p": 0.391, "beta_s": 0.006, "gamma_p": 0.782, "gamma_s": 0.389},
}

PHASES = ["NS", "NS_LEFT", "EW", "EW_LEFT"]
SIDES = {"NS": ["N", "S"], "NS_LEFT": ["N", "S"], "EW": ["E", "W"], "EW_LEFT": ["E", "W"]}


def primary_phases(snapshot):
    """The main road's straight phase: the direction whose approaches have more lanes."""
    sides = snapshot["sides"]
    ns_lanes = sides["N"]["lanes"] + sides["S"]["lanes"]
    ew_lanes = sides["E"]["lanes"] + sides["W"]["lanes"]
    if ns_lanes > ew_lanes:
        return ["NS"]
    if ew_lanes > ns_lanes:
        return ["EW"]
    return ["NS", "EW"]          # equal (J0): both main roads


def phase_measurements(snapshot, phase):
    """Vehicle count, speed sum and waiting time of the lanes this phase serves."""
    count = 0
    speed_sum = 0.0
    wait = 0.0
    for side in SIDES[phase]:
        info = snapshot["sides"][side]
        if phase.endswith("_LEFT"):
            count += info["left_vehicles"]
            speed_sum += info["left_speed_sum"]
            wait += info["left_wait"]
        else:
            count += info["through_vehicles"]
            speed_sum += info["through_speed_sum"]
            wait += info["through_wait"]
    return count, speed_sum, wait


def priority(snapshot, phase, primaries):
    w = WEIGHTS[METRIC]
    kind = "p" if phase in primaries else "s"
    count, speed_sum, wait = phase_measurements(snapshot, phase)
    main_term = count if METRIC == "VCP" else speed_sum
    return w["alpha_" + kind] * main_term + w["beta_" + kind] * wait + w["gamma_" + kind]


def decide(snapshot):
    current = snapshot["current_phase"]
    primaries = primary_phases(snapshot)

    # Secondary phases hold their green until the vehicles waiting for them have cleared.
    if current not in primaries and not snapshot["must_switch"]:
        count, speed_sum, wait = phase_measurements(snapshot, current)
        if count > 0:
            return current

    # Highest priority gets the green. Fixed order on ties keeps runs repeatable;
    # the current phase wins a tie so the light does not switch for nothing.
    best = None
    best_score = None
    for phase in PHASES:
        if snapshot["must_switch"] and phase == current:
            continue                                   # MAX_GREEN reached: must leave
        score = priority(snapshot, phase, primaries)
        if best is None or score > best_score or (score == best_score and phase == current):
            best = phase
            best_score = score
    return best