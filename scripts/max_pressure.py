"""
max_pressure.py

Max-pressure signal control, from:
    P. Varaiya, "Max pressure control of a network of signalized intersections",
    Transportation Research Part C: Emerging Technologies, 36, 177-195, 2013.

The idea
    Each movement (an incoming approach -> an outgoing road) has a "weight":
        w = (cars queued upstream, waiting to make this movement)
          - (cars queued on the road it leads into, at the next intersection)
    A phase's pressure is the sum of the weights of the movements it serves. At every decision
    the junction gives green to the phase with the highest pressure. Sending cars into a road
    that is already full of queued cars is pointless, which is what the downstream term captures.
    Each junction only needs its own queues plus the queues of the junctions it feeds, so it is
    fully decentralized. The downstream queues come from the neighbor messages.

How it is mapped onto our network (our simplifications)
    - Upstream queue: straight + right share lanes, so the straight phase uses `through_queue`;
      a left phase uses `left_queue`.
    - Downstream queue: the neighbor's stopped cars on the approach the movement drives into
      (its message's traffic.queue_vehicles[side]). Straight movements use the straight
      destination; right turns are a small share and are folded into the straight lanes.
    - A road that leaves the network has downstream queue 0. So does a neighbor whose latest
      message is missing or stale: the junction then falls back to plain queue lengths.
    - Every movement counts equally (Varaiya weights movements by saturation flow; we do not
      model per-movement saturation flows).
    - MIN_GREEN / MAX_GREEN from signal_controller.py still apply (Varaiya uses fixed time slots).
    - STARVATION_GUARD is NOT part of max-pressure. It is a safety net so a small queue (for
      example one left-turner) is never ignored for minutes. Set it to False for pure max-pressure.
"""

STARVATION_GUARD = True

PHASES = ["NS", "NS_LEFT", "EW", "EW_LEFT"]
SIDES = {"NS": ["N", "S"], "NS_LEFT": ["N", "S"], "EW": ["E", "W"], "EW_LEFT": ["E", "W"]}

# Where a car ends up. Sides are the side a car ARRIVES FROM ("N" = coming from the north).
STRAIGHT = {"N": "S", "S": "N", "E": "W", "W": "E"}   # direction it leaves towards
LEFT = {"N": "E", "S": "W", "E": "S", "W": "N"}

# Leaving junction J towards direction D leads into neighbor X, arriving there from side Y.
# Directions not listed leave the network (downstream queue 0).
DOWNSTREAM = {
    "J0":  {"N": ("J1", "S"), "S": ("J18", "N"), "W": ("J2", "E"), "E": ("J17", "W")},
    "J1":  {"S": ("J0", "N")},
    "J18": {"N": ("J0", "S")},
    "J2":  {"E": ("J0", "W")},
    "J17": {"W": ("J0", "E")},
}


def downstream_queue(snapshot, leave_towards):
    """Stopped cars waiting on the road a movement drives into (0 if it leaves the network)."""
    target = DOWNSTREAM[snapshot["tls"]].get(leave_towards)
    if target is None:
        return 0
    neighbor_id, arrive_side = target
    message = snapshot["neighbors"].get(neighbor_id)     # only fresh messages are in here
    if message is None:
        return 0
    return message["traffic"]["queue_vehicles"][arrive_side]


def pressure(snapshot, phase):
    total = 0
    for side in SIDES[phase]:
        info = snapshot["sides"][side]
        if phase.endswith("_LEFT"):
            total += info["left_queue"] - downstream_queue(snapshot, LEFT[side])
        else:
            total += info["through_queue"] - downstream_queue(snapshot, STRAIGHT[side])
    return total


def starving_phase(snapshot):
    """The phase whose waiting cars have gone longest without green past STARVATION_LIMIT."""
    limit = snapshot["params"]["STARVATION_LIMIT"]
    worst = None
    worst_time = limit
    for phase in PHASES:
        if phase == snapshot["current_phase"]:
            continue
        for side in SIDES[phase]:
            info = snapshot["sides"][side]
            if phase.endswith("_LEFT"):
                waiting, since = info["left_queue"], info["time_since_left_green"]
            else:
                waiting, since = info["through_queue"], info["time_since_green"]
            if waiting > 0 and since > worst_time:
                worst = phase
                worst_time = since
    return worst


def decide(snapshot):
    current = snapshot["current_phase"]

    if STARVATION_GUARD:
        phase = starving_phase(snapshot)
        if phase is not None:
            return phase

    # Highest pressure wins. Fixed order on ties (repeatable runs); the current phase wins a tie.
    best = None
    best_score = None
    for phase in PHASES:
        if snapshot["must_switch"] and phase == current:
            continue
        score = pressure(snapshot, phase)
        if best is None or score > best_score or (score == best_score and phase == current):
            best = phase
            best_score = score
    return best