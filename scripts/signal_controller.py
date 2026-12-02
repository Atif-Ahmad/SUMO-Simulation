import argparse
import sys
from pathlib import Path


# Make "import run_scenario" work no matter which folder you run this from.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_scenario import run, traci
import neighbor_messages   # all message logic: what each junction sends and receives


# Constants
MIN_GREEN = 5.0
MAX_GREEN = 50.0
YELLOW_TIME = 3.0
ALL_RED = 0.0            
PERMISSIVE_LEFTS = True  
                         
LEFT_CLEARANCE_MIN = 3.0 
DECISION_INTERVAL = 1.0
STARVATION_LIMIT = 90.0
TIE_BREAK_RULE = "keep_current"
DETECT_RANGE = None  # meters from the stop line the camera sees; None = the whole road

PHASES = ["NS", "NS_LEFT", "EW", "EW_LEFT"]

SIDES_WITH_GREEN = {
    "NS": ["N", "S"],
    "NS_LEFT": ["N", "S"],
    "EW": ["E", "W"],
    "EW_LEFT": ["E", "W"],
}

JUNCTIONS = {
    "J1": {
        "name": "node1",
        "sides": {"N": "-E7", "S": "-E16", "E": "-E8", "W": "-E9"},
        "phases": {
            "NS":      "GGGGrrrrrGGGGrrrrr",
            "NS_LEFT": "rrrrGrrrrrrrrGrrrr",
            "EW":      "rrrrrGGGrrrrrrGGGr",
            "EW_LEFT": "rrrrrrrrGrrrrrrrrG",
        },
    },
    "J0": {
        "name": "node2",
        "sides": {"N": "E16", "S": "E23", "E": "E19", "W": "-E5"},
        "phases": {
            "NS":      "rrrrrGGGGrrrrrrGGGGr",
            "NS_LEFT": "rrrrrrrrrGrrrrrrrrrG",
            "EW":      "GGGGrrrrrrGGGGrrrrrr",
            "EW_LEFT": "rrrrGrrrrrrrrrGrrrrr",
        },
    },
    "J2": {
        "name": "node3",
        "sides": {"N": "-E6", "S": "-E17", "E": "E5", "W": "-E18"},
        "phases": {
            "NS":      "rrrrrGGGrrrrrrGGGr",
            "NS_LEFT": "rrrrrrrrGrrrrrrrrG",
            "EW":      "GGGGrrrrrGGGGrrrrr",
            "EW_LEFT": "rrrrGrrrrrrrrGrrrr",
        },
    },
    "J17": {
        "name": "node4",
        "sides": {"N": "-E20", "S": "-E21", "E": "-E22", "W": "-E19"},
        "phases": {
            "NS":      "GGGrrrrrrGGGrrrrrr",
            "NS_LEFT": "rrrGrrrrrrrrGrrrrr",
            "EW":      "rrrrGGGGrrrrrGGGGr",
            "EW_LEFT": "rrrrrrrrGrrrrrrrrG",
        },
    },
    "J18": {
        "name": "node5",
        "sides": {"N": "-E23", "S": "-E26", "E": "-E24", "W": "-E25"},
        "phases": {
            "NS":      "rrrrGGGGrrrrrGGGGr",
            "NS_LEFT": "rrrrrrrrGrrrrrrrrG",
            "EW":      "GGGrrrrrrGGGrrrrrr",
            "EW_LEFT": "rrrGrrrrrrrrGrrrrr",
        },
    },
}

# =============================================================================
# CHOOSE THE ALGORITHM HERE: keep exactly one block un-commented.
# ALGORITHM_NAME is written to run_info.json, so metrics.py can tell the runs apart.
# =============================================================================

# Max-pressure (Varaiya 2013): uses the neighbor messages, so keep
# neighbor_messages.USE_MESSAGES = True
import max_pressure
ALGORITHM = max_pressure.decide
ALGORITHM_NAME = "max_pressure"
MIN_GREEN = 15.0            # max-pressure switches too often with 5 s (tested)

# Kim et al. 2023, vehicle-count priority (VCP)
# import kim_priority
# kim_priority.METRIC = "VCP"
# ALGORITHM = kim_priority.decide
# ALGORITHM_NAME = "kim_vcp"
# DETECT_RANGE = 140          # the paper's radar range

# Kim et al. 2023, vehicle-speed priority (VSP)
# import kim_priority
# kim_priority.METRIC = "VSP"
# ALGORITHM = kim_priority.decide
# ALGORITHM_NAME = "kim_vsp"
# DETECT_RANGE = 140

# William's algorithm
# import controller_algorithm
# ALGORITHM = controller_algorithm.decide
# ALGORITHM_NAME = "our_own"


# Message settings (USE_MESSAGES, SEND_INTERVAL, LATENCY, ...) live in neighbor_messages.py

# Junction Class
class JunctionController:

    def __init__(self, tls_id, decide_function, bus):
        settings = JUNCTIONS[tls_id]
        self.tls_id = tls_id
        self.name = settings["name"]
        self.sides = settings["sides"]
        self.greens = dict(settings["phases"])

        # Permissive lefts: in the straight phase, the left-turn lane also gets a yielding green (g)
        # on the links that are G in that direction's left phase. Same as SUMO's own program.
        if PERMISSIVE_LEFTS:
            for through in ["NS", "EW"]:
                state = list(self.greens[through])
                left_state = self.greens[through + "_LEFT"]
                for i in range(len(state)):
                    if left_state[i] == "G":
                        state[i] = "g"
                self.greens[through] = "".join(state)   # {"NS": "...", "NS_LEFT": "...", ...}
        self.decide = decide_function

        self.lanes = {}       # all lane ids of each side
        self.left_lane = {}   # the left-turn-only lane of each side (always the highest number)
        for side in self.sides:
            edge = self.sides[side]
            num_lanes = traci.edge.getLaneNumber(edge)
            self.lanes[side] = []
            for i in range(num_lanes):
                self.lanes[side].append(edge + "_" + str(i))
            self.left_lane[side] = edge + "_" + str(num_lanes - 1)

        self.check_network()

        # For each straight phase: the left-turn lanes it lets go on gaps, and the lanes INSIDE
        # the junction that those left turns drive over. A car on those inside lanes is a
        # left-turner stuck in the middle of the junction, waiting for a gap.
        self.left_lanes_of = {}
        self.left_inside_lanes_of = {}
        links = traci.trafficlight.getControlledLinks(self.tls_id)
        for through in ["NS", "EW"]:
            left_state = self.greens[through + "_LEFT"]
            lanes = []
            inside = []
            for position in range(len(links)):
                if left_state[position] == "G" and links[position]:
                    incoming_lane, outgoing_lane, inside_lane = links[position][0]
                    if incoming_lane not in lanes:
                        lanes.append(incoming_lane)
                    # follow the inside lanes until the car is out of the junction
                    while inside_lane and inside_lane.startswith(":") and inside_lane not in inside:
                        inside.append(inside_lane)
                        next_lanes = traci.lane.getLinks(inside_lane)
                        inside_lane = next_lanes[0][0] if next_lanes else None
            self.left_lanes_of[through] = lanes
            self.left_inside_lanes_of[through] = inside

        # Current simulation stuff
        self.current_phase = "NS"
        self.next_phase = None
        self.pending_phase = None      # where to go after a forced left-turn clearance
        self.stage = "green"
        self.stage_start_time = 0.0
        self.next_decision_time = 0.0
        self.switch_count = 0

        # Last time each side had ANY green, and last time its left turn had a PROTECTED green.
        self.last_green_time = {}
        self.last_left_green_time = {}
        for side in self.sides:
            self.last_green_time[side] = 0.0
            self.last_left_green_time[side] = 0.0

        self.set_light(self.greens["NS"])

        # Talking to the neighbors (see neighbor_messages.py)
        self.messenger = neighbor_messages.NeighborMessenger(tls_id, bus)

    def left_clearance_needed(self, through):
        """True if a protected left is needed before leaving straight phase `through`:
        a left-turner is waiting in the junction, or stopped in a left-turn lane."""
        for lane in self.left_inside_lanes_of[through]:
            if traci.lane.getLastStepVehicleNumber(lane) > 0:
                return True
        for lane in self.left_lanes_of[through]:
            if traci.lane.getLastStepHaltingNumber(lane) > 0:
                return True
        return False

    def set_light(self, state):
        if not self.is_safe(state):
            raise RuntimeError(self.tls_id + ": refusing to show a conflicting state " + state)
        traci.trafficlight.setRedYellowGreenState(self.tls_id, state)

    def is_safe(self, state):
        """A state is safe if all its green letters are also green in ONE of our 4 phases."""
        for phase in PHASES:
            phase_state = self.greens[phase]
            ok = True
            for position in range(len(state)):
                if state[position] in "Gg" and phase_state[position] not in "Gg":
                    ok = False
                    break
            if ok:
                return True
        return False

    def yellow_state(self, current, nxt):
        """Links that stay green in the next phase keep their color; links that lose green turn yellow."""
        now_state = self.greens[current]
        next_state = self.greens[nxt]
        letters = []
        for position in range(len(now_state)):
            green_now = now_state[position] in "Gg"
            green_next = next_state[position] in "Gg"
            if green_now and green_next:
                letters.append(now_state[position])
            elif green_now:
                letters.append("y")
            else:
                letters.append("r")
        return "".join(letters)

    def all_red_state(self, current, nxt):
        """Everything red, except links that are green in both phases (none, with protected-only lefts)."""
        now_state = self.greens[current]
        next_state = self.greens[nxt]
        letters = []
        for position in range(len(now_state)):
            if now_state[position] in "Gg" and next_state[position] in "Gg":
                letters.append(now_state[position])
            else:
                letters.append("r")
        return "".join(letters)

    def check_network(self):
        """Safety check: the table must match the network that SUMO loaded."""

        links = traci.trafficlight.getControlledLinks(self.tls_id)

        # Turn {"N": "-E23", ...} around into {"-E23": "N", ...}.
        side_of_edge = {}
        for side in self.sides:
            side_of_edge[self.sides[side]] = side

        for phase in PHASES:
            state = self.greens[phase]

            if len(state) != len(links):
                sys.exit(
                    self.tls_id + ": the " + phase + " state has " + str(len(state))
                    + " letters but the network has " + str(len(links)) + " links"
                )

            for position in range(len(links)):
                incoming_lane = links[position][0][0]
                incoming_edge = traci.lane.getEdgeID(incoming_lane)
                side = side_of_edge.get(incoming_edge)

                if side is None:
                    sys.exit(
                        self.tls_id + ": letter " + str(position)
                        + " belongs to edge " + incoming_edge
                        + ", which is not in the JUNCTIONS table"
                    )

                if state[position] in "Gg":
                    if side not in SIDES_WITH_GREEN[phase]:
                        sys.exit(
                            self.tls_id + ": letter " + str(position) + " (cars from side " + side
                            + ") is green in " + phase + ". Update JUNCTIONS for this junction."
                        )
                    if phase.endswith("_LEFT") and incoming_lane != self.left_lane[side]:
                        sys.exit(
                            self.tls_id + ": letter " + str(position) + " is green in " + phase
                            + " but is not the left-turn lane. Update JUNCTIONS for this junction."
                        )

    def measure_side(self, side, now):
        vehicles = []

        for lane in self.lanes[side]:
            for vehicle in traci.lane.getLastStepVehicleIDs(lane):
                # If the camera range is limited, skip cars that are too far from the stop line.
                if DETECT_RANGE is not None:
                    distance = traci.lane.getLength(lane) - traci.vehicle.getLanePosition(vehicle)
                    if distance > DETECT_RANGE:
                        continue
                vehicles.append(vehicle)

        queue = 0           # stopped cars on the whole side
        left_queue = 0      # stopped cars in the left-turn lane only
        total_wait = 0.0
        max_wait = 0.0
        left_max_wait = 0.0

        left_vehicles = 0        # cars (moving or not) in the left-turn lane
        left_speed_sum = 0.0     # sum of their speeds, m/s
        left_wait = 0.0          # sum of their current standing times, s
        through_speed_sum = 0.0
        through_wait = 0.0

        for vehicle in vehicles:
            speed = traci.vehicle.getSpeed(vehicle)
            stopped = speed < 0.1
            in_left_lane = traci.vehicle.getLaneID(vehicle) == self.left_lane[side]
            wait = traci.vehicle.getAccumulatedWaitingTime(vehicle)
            standing = traci.vehicle.getWaitingTime(vehicle)

            if in_left_lane:
                left_vehicles += 1
                left_speed_sum += speed
                left_wait += standing
            else:
                through_speed_sum += speed
                through_wait += standing

            if stopped:
                queue += 1
                if in_left_lane:
                    left_queue += 1

            total_wait += traci.vehicle.getWaitingTime(vehicle)

            if wait > max_wait:
                max_wait = wait
            if in_left_lane and wait > left_max_wait:
                left_max_wait = wait

        return {
            "edge": self.sides[side],
            "lanes": len(self.lanes[side]),
            "vehicles": len(vehicles),
            "queue": queue,                       # all lanes
            "through_queue": queue - left_queue,  # lanes for straight and right
            "left_queue": left_queue,             # left-turn lane
            "total_wait": total_wait,
            "max_wait": max_wait,
            "left_max_wait": left_max_wait,
            "time_since_green": now - self.last_green_time[side],
            "time_since_left_green": now - self.last_left_green_time[side],
            "through_vehicles": len(vehicles) - left_vehicles,
            "left_vehicles": left_vehicles,
            "through_speed_sum": through_speed_sum,
            "left_speed_sum": left_speed_sum,
            "through_wait": through_wait,
            "left_wait": left_wait
        }


    def measure_all_sides(self, now):
        sides_info = {}
        for side in self.sides:
            sides_info[side] = self.measure_side(side, now)
        return sides_info

    def signal_state(self):
        """What the neighbors are told about this light."""
        if self.stage == "green":
            earliest = self.stage_start_time + MIN_GREEN
            latest = self.stage_start_time + MAX_GREEN
        else:
            earliest = None
            latest = None
        return {
            "phase": self.current_phase,
            "stage": self.stage,
            "next_phase": self.next_phase,
            "earliest_change": earliest,
            "latest_change": latest,
        }


    def make_snapshot(self, now, switch_now):
        sides_info = self.measure_all_sides(now)

        # Each side gets "neighbor": the forecast from the junction on the other end of
        # that road, or None (no neighbor there, or no fresh message).
        self.messenger.add_neighbor_info(sides_info, now)

        return {
            "tls": self.tls_id,
            "junction": self.name,
            "time": now,
            "current_phase": self.current_phase,  # "NS", "NS_LEFT", "EW" or "EW_LEFT"
            "time_in_phase": now - self.stage_start_time,
            "must_switch": switch_now,
            "sides": sides_info,
            "params": {
                "MIN_GREEN": MIN_GREEN,
                "MAX_GREEN": MAX_GREEN,
                "YELLOW_TIME": YELLOW_TIME,
                "ALL_RED": ALL_RED,
                "DECISION_INTERVAL": DECISION_INTERVAL,
                "STARVATION_LIMIT": STARVATION_LIMIT,
                "TIE_BREAK_RULE": TIE_BREAK_RULE,
            },
        }


    def step(self, now):
        # Messages first: collect what arrived, and send ours every SEND_INTERVAL seconds.
        self.messenger.receive(now)
        if self.messenger.time_to_send(now):
            self.messenger.send(now, self.measure_all_sides(now), self.signal_state())

        time_in_stage = now - self.stage_start_time

        if self.stage == "green":
            for side in SIDES_WITH_GREEN[self.current_phase]:
                self.last_green_time[side] = now
                if self.current_phase.endswith("_LEFT"):
                    self.last_left_green_time[side] = now

            # An inserted left clearance may end early: after LEFT_CLEARANCE_MIN, as soon as
            # no left-turner is left. Every other green waits for MIN_GREEN.
            if self.pending_phase is not None:
                own_through = self.current_phase.replace("_LEFT", "")
                clearance_done = (time_in_stage >= LEFT_CLEARANCE_MIN
                                  and not self.left_clearance_needed(own_through))
                ready = clearance_done or time_in_stage >= MIN_GREEN
            else:
                ready = time_in_stage >= MIN_GREEN

            if ready and now >= self.next_decision_time:
                self.next_decision_time = now + DECISION_INTERVAL
                switch_now = time_in_stage >= MAX_GREEN

                if self.pending_phase is not None:
                    # This left phase was inserted only to clear left-turners (see below).
                    # It is done: go where the algorithm wanted to go.
                    new_phase = self.pending_phase
                    self.pending_phase = None
                else:
                    snapshot = self.make_snapshot(now, switch_now)
                    new_phase = self.decide(snapshot)

                    if new_phase not in PHASES:
                        raise ValueError("decide function must return one of " + str(PHASES)
                                         + ", got " + str(new_phase))

                    # At MAX_GREEN, if the algorithm wants to keep it, move to the next phase in PHASES.
                    if switch_now and new_phase == self.current_phase:
                        position = PHASES.index(self.current_phase)
                        new_phase = PHASES[(position + 1) % len(PHASES)]

                    # Permissive left-turners may be waiting inside the junction. Before any other
                    # phase gets green, give them their protected left phase to clear out
                    # (SUMO's program does the same; skipping it caused junction collisions).
                    # That left phase lasts MIN_GREEN, then goes on to the phase the algorithm
                    # asked for, so the light cannot bounce between NS and NS_LEFT.
                    # Only when a left-turner is actually there; otherwise skip the left arrow.
                    if PERMISSIVE_LEFTS and self.current_phase in ["NS", "EW"]:
                        own_left = self.current_phase + "_LEFT"
                        if (new_phase != self.current_phase and new_phase != own_left
                                and self.left_clearance_needed(self.current_phase)):
                            self.pending_phase = new_phase
                            new_phase = own_left

                if new_phase != self.current_phase:
                    self.next_phase = new_phase
                    self.stage = "yellow"
                    self.stage_start_time = now
                    self.set_light(self.yellow_state(self.current_phase, self.next_phase))

        elif self.stage == "yellow":
            if time_in_stage >= YELLOW_TIME:
                self.stage = "all_red"
                self.stage_start_time = now
                self.set_light(self.all_red_state(self.current_phase, self.next_phase))

        if self.stage == "all_red":
            if now - self.stage_start_time >= ALL_RED:
                self.current_phase = self.next_phase
                self.next_phase = None
                self.stage = "green"
                self.stage_start_time = now
                self.next_decision_time = now
                self.switch_count += 1
                self.set_light(self.greens[self.current_phase])


class NetworkController:

    def __init__(self, decide_function, name="NetworkController"):
        self.decide = decide_function
        self.name = name          # written to run_info.json as "controller"
        self.junctions = None
        self.bus = neighbor_messages.make_bus(seed=1)   # None when messages are off

    def step(self, now):
        if self.junctions is None:
            self.junctions = {}

            for tls_id in JUNCTIONS:
                self.junctions[tls_id] = JunctionController(tls_id, self.decide, self.bus)

        for tls_id in self.junctions:
            self.junctions[tls_id].step(now)


def placeholder(snapshot):
    sides = snapshot["sides"]
    limit = snapshot["params"]["STARVATION_LIMIT"]

    for phase in PHASES:
        for side in SIDES_WITH_GREEN[phase]:
            info = sides[side]
            if phase.endswith("_LEFT"):
                starving = info["left_queue"] > 0 and info["time_since_left_green"] > limit
            else:
                starving = info["through_queue"] > 0 and info["time_since_green"] > limit
            if starving:
                return phase

    scores = {
        "NS": sides["N"]["through_queue"] + sides["S"]["through_queue"],
        "NS_LEFT": sides["N"]["left_queue"] + sides["S"]["left_queue"],
        "EW": sides["E"]["through_queue"] + sides["W"]["through_queue"],
        "EW_LEFT": sides["E"]["left_queue"] + sides["W"]["left_queue"],
    }

    best_phase = snapshot["current_phase"]   # 3. a tie keeps the current phase
    for phase in PHASES:
        if scores[phase] > scores[best_phase]:
            best_phase = phase

    return best_phase


def main():
    parser = argparse.ArgumentParser(
        description="Run one scenario with our own signal controller."
    )
    parser.add_argument(
        "--routes",
        required=True,
        help="route file, e.g. la_routes/AM_70.rou.xml",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=1,
        help="random seed (use the same ones as the baseline)",
    )
    parser.add_argument("--out", required=True, help="folder for the output files")
    parser.add_argument("--gui", action="store_true", help="watch it in sumo-gui")

    args = parser.parse_args()

    decide_function = ALGORITHM
    if decide_function is None:
        decide_function = placeholder
    name = ALGORITHM_NAME
    if not neighbor_messages.USE_MESSAGES:
        name = name + "_nomsg"
    print("algorithm:", name, "| messages:", neighbor_messages.USE_MESSAGES, "| detect range:", DETECT_RANGE)

    controller = NetworkController(decide_function, name)
    info = run(
        args.routes,
        1.0,
        args.seed,
        args.out,
        controller=controller,
        gui=args.gui,
    )

    if controller.bus is not None:
        print("messages:", controller.bus.stats())

    print("phase changes per junction:")

    for tls_id in controller.junctions:
        junction = controller.junctions[tls_id]
        print("   ", junction.name, junction.switch_count)

    print(
        "done: sim time",
        round(info["end_time"]),
        "s, emptied =",
        info["emptied"],
        ", took",
        info["wall_seconds"],
        "s",
    )

    if not info["emptied"]:
        print("WARNING: hit max-time with vehicles still in the network")


if __name__ == "__main__":
    main()