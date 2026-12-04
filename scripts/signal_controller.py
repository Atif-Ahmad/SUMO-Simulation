"""
signal_controller.py

Our own decentralized signal control, with the algorithm built in (no separate decide file).
Inspired by SURTRAC / schedule-driven intersection control (Xie, Smith, Lu, Barlow 2012):
junctions tell each other about the groups of cars ("platoons") they release, and every
junction plans its greens with that look-ahead.

Each of the 5 junctions is one Junction object. It only uses
    - its own measurements (what its camera sees, DETECT_RANGE metres from the stop line), and
    - the messages in its own inbox (see neighbor_messages.py).
It never looks at another junction directly. That is what makes it distributed.

HOW ONE JUNCTION DECIDES (every second while it is green)
    1. Demand per movement (through or left, on each side):
         - Q: cars stopped in those lanes (camera)
         - arrivals: cars still on their way, each with a time it reaches the stop line:
             * cars the camera sees moving:           distance / speed
             * cars in a neighbor's platoon (beyond camera range):  release time + travel time,
               split into through/left with the turning shares (TURN_SHARES)
             * roads coming from outside the network (no neighbor): a measured arrival rate
    2. Green needed for a phase = time until its longest side has cleared its queue plus the
       cars that join while it drains (both sides drain at the same time, so the longer wins).
    3. Hold: keep the green a few seconds longer when the cars about to arrive on it (a platoon,
       or a steady stream) would lose more by stopping than the cars on the other phases lose by
       waiting. A car stopped by a switch waits for EVERY other phase that has cars, plus the
       switches, so this is usually worth it until the other phases have built up a real queue.
    4. When the planned green is over, pick the next phase:
         a. starvation first: a movement with cars that has had no green for STARVATION_LIMIT
         b. otherwise the phase that moves the most cars per second, counting the time lost
            switching to it (yellow + all-red + start-up), and not sending more cars into a
            neighbor's road than fit (from the neighbor's STATUS message)
    5. Once yellow starts the switch is committed: nothing brings the old green back.
    6. Left-turners waiting in the middle of the junction (permissive lefts) are let out with
       their own protected arrow before the cross street gets green (CLEAR_WITH_ARROW), and the
       all-red is held while one is still inside. This is what keeps junction collisions at 0.

Run it like the old one:
    python scripts/signal_controller.py --routes la_routes/AM_100.rou.xml --seed 1 --out results/raw/platoon/AM_100_seed1
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_scenario import run, traci
import neighbor_messages as nm

ALGORITHM_NAME = "platoon_control"   # written to run_info.json, so metrics.py can tell runs apart

# -----------------------------------------------------------------------------
# Timing limits (the executor part)
# -----------------------------------------------------------------------------
MIN_GREEN = 5.0
MAX_GREEN = 50.0
YELLOW_TIME = 3.0
ALL_RED = 0.0
MAX_ALL_RED = 5.0          # all-red may be stretched to this while a left-turner is stuck inside
STARVATION_LIMIT = 90.0    # seconds a movement with waiting cars may go without green
PERMISSIVE_LEFTS = True    # left-turners may go on gaps during their straight phase (like SUMO's own program)
CLEAR_WITH_ARROW = True    # leaving a straight phase with a left-turner inside: give its left arrow first

# -----------------------------------------------------------------------------
# Traffic model (measured in the baseline, AM/PM 100%, seed 1)
# -----------------------------------------------------------------------------
SAT_FLOW = 0.41            # cars per second per lane while a queue drains (one car every 2.4 s)
LOST_TIME = 2.0            # seconds lost at the start of every green (reaction + speeding up)
SWITCH_TIME = YELLOW_TIME + ALL_RED + LOST_TIME   # seconds nobody moves when we switch phase
HOLD_MAX = 8.0             # how far ahead (s) the hold rule looks for arriving cars
DETECT_RANGE = 150.0       # metres from the stop line the camera sees
APPROACH_SPEED = 10.5      # m/s, average speed of a car driving towards the stop line
RATE_TIME_CONSTANT = 60.0  # seconds; how quickly the outer-road arrival rate follows changes

PHASES = ["NS", "NS_LEFT", "EW", "EW_LEFT"]
SIDES_OF_PHASE = {"NS": ["N", "S"], "NS_LEFT": ["N", "S"], "EW": ["E", "W"], "EW_LEFT": ["E", "W"]}
MOVEMENT_OF_PHASE = {"NS": "through", "NS_LEFT": "left", "EW": "through", "EW_LEFT": "left"}

# Where a car goes. Sides are the side a car ARRIVES FROM ("N" = coming from the north).
STRAIGHT = {"N": "S", "S": "N", "E": "W", "W": "E"}   # the direction it leaves towards
LEFT = {"N": "E", "S": "W", "E": "S", "W": "N"}
RIGHT = {"N": "W", "S": "E", "E": "N", "W": "S"}

# -----------------------------------------------------------------------------
# The 5 junctions (same table as before)
# -----------------------------------------------------------------------------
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

# -----------------------------------------------------------------------------
# Turning shares: of the cars arriving on a side, the share that goes straight / left / right.
# From the LA turning-movement counts (the same counts the route files were built from).
# A platoon from a neighbor is split with these: through = straight + right, left = left.
# -----------------------------------------------------------------------------
TURN_SHARES = {
    "AM": {
        "J0":  {"N": {"straight": 0.84, "left": 0.02, "right": 0.14},
                "S": {"straight": 0.87, "left": 0.04, "right": 0.09},
                "E": {"straight": 0.88, "left": 0.10, "right": 0.03},
                "W": {"straight": 0.72, "left": 0.23, "right": 0.05}},
        "J1":  {"N": {"straight": 0.86, "left": 0.02, "right": 0.12},
                "S": {"straight": 0.96, "left": 0.02, "right": 0.02},
                "E": {"straight": 0.68, "left": 0.26, "right": 0.06},
                "W": {"straight": 0.54, "left": 0.38, "right": 0.08}},
        "J2":  {"N": {"straight": 0.78, "left": 0.05, "right": 0.17},
                "S": {"straight": 0.64, "left": 0.17, "right": 0.19},
                "E": {"straight": 0.81, "left": 0.16, "right": 0.03},
                "W": {"straight": 0.79, "left": 0.12, "right": 0.08}},
        "J17": {"N": {"straight": 0.72, "left": 0.14, "right": 0.14},
                "S": {"straight": 0.68, "left": 0.11, "right": 0.21},
                "E": {"straight": 0.91, "left": 0.07, "right": 0.02},
                "W": {"straight": 0.93, "left": 0.05, "right": 0.02}},
        "J18": {"N": {"straight": 0.80, "left": 0.05, "right": 0.15},
                "S": {"straight": 0.86, "left": 0.04, "right": 0.11},
                "E": {"straight": 0.80, "left": 0.17, "right": 0.03},
                "W": {"straight": 0.84, "left": 0.13, "right": 0.03}},
    },
    "PM": {
        "J0":  {"N": {"straight": 0.79, "left": 0.07, "right": 0.14},
                "S": {"straight": 0.89, "left": 0.04, "right": 0.07},
                "E": {"straight": 0.87, "left": 0.08, "right": 0.05},
                "W": {"straight": 0.80, "left": 0.16, "right": 0.03}},
        "J1":  {"N": {"straight": 0.86, "left": 0.04, "right": 0.09},
                "S": {"straight": 0.95, "left": 0.03, "right": 0.02},
                "E": {"straight": 0.64, "left": 0.19, "right": 0.17},
                "W": {"straight": 0.56, "left": 0.37, "right": 0.07}},
        "J2":  {"N": {"straight": 0.74, "left": 0.12, "right": 0.15},
                "S": {"straight": 0.63, "left": 0.20, "right": 0.18},
                "E": {"straight": 0.78, "left": 0.14, "right": 0.08},
                "W": {"straight": 0.79, "left": 0.13, "right": 0.08}},
        "J17": {"N": {"straight": 0.75, "left": 0.11, "right": 0.15},
                "S": {"straight": 0.76, "left": 0.07, "right": 0.17},
                "E": {"straight": 0.90, "left": 0.03, "right": 0.06},
                "W": {"straight": 0.92, "left": 0.06, "right": 0.02}},
        "J18": {"N": {"straight": 0.83, "left": 0.06, "right": 0.10},
                "S": {"straight": 0.81, "left": 0.03, "right": 0.16},
                "E": {"straight": 0.78, "left": 0.16, "right": 0.06},
                "W": {"straight": 0.86, "left": 0.10, "right": 0.04}},
    },
}

PERIOD = "AM"   # set from the route file name in main()


# =============================================================================
# One junction
# =============================================================================
class Junction:

    def __init__(self, tls_id, bus):
        settings = JUNCTIONS[tls_id]
        self.tls_id = tls_id
        self.name = settings["name"]
        self.sides = settings["sides"]
        self.shares = TURN_SHARES[PERIOD][tls_id]
        self.bus = bus

        # Light states for the 4 phases. With permissive lefts, the left lane also gets a
        # yielding green (g) in its straight phase.
        self.greens = dict(settings["phases"])
        if PERMISSIVE_LEFTS:
            for through in ["NS", "EW"]:
                state = list(self.greens[through])
                left_state = self.greens[through + "_LEFT"]
                for i in range(len(state)):
                    if left_state[i] == "G":
                        state[i] = "g"
                self.greens[through] = "".join(state)

        # Lanes of each side. The left-turn lane is always the highest number.
        self.lanes = {}
        self.left_lane = {}
        for side in self.sides:
            edge = self.sides[side]
            count = traci.edge.getLaneNumber(edge)
            self.lanes[side] = [edge + "_" + str(i) for i in range(count)]
            self.left_lane[side] = edge + "_" + str(count - 1)
        self.check_network()
        self.find_left_turn_inside_lanes()

        # Neighbors: which side their cars arrive on, and one watcher per road we send cars into.
        self.neighbors = nm.NEIGHBORS[tls_id]
        self.neighbor_on_side = {}           # {"E": "J0"} for J2
        for neighbor in self.neighbors:
            self.neighbor_on_side[nm.LINKS[(neighbor, tls_id)]["arrives_at_side"]] = neighbor
        self.watchers = {}
        for neighbor in self.neighbors:
            self.watchers[neighbor] = nm.PlatoonWatcher(tls_id, neighbor)
        self.next_status_time = 0.0

        # Inbox: platoons by id (each update overwrites), and the newest STATUS of each neighbor.
        self.inbox_platoons = {}
        self.inbox_status = {}

        # Arrival rate on the roads that come from outside the network (sides with no neighbor).
        self.arrival_rate = {}
        self.cars_in_range_last_step = {}
        for side in self.sides:
            if side not in self.neighbor_on_side:
                self.arrival_rate[side] = 0.0
                self.cars_in_range_last_step[side] = set()

        # Signal state
        self.current_phase = "NS"
        self.stage = "green"          # "green", "yellow" or "all_red"
        self.stage_start = 0.0
        self.next_phase = None
        self.switch_count = 0
        self.last_green = {}          # {(side, "through"/"left"): time it last had green}
        for side in self.sides:
            self.last_green[(side, "through")] = 0.0
            self.last_green[(side, "left")] = 0.0

        # Filled in every step by measure()
        self.queue = {}               # {(side, movement): stopped cars}
        self.arrivals = {}            # {(side, movement): [(time it reaches the stop line, cars), ...]}

        self.set_light(self.greens["NS"])

    # =========================================================================
    # Network checks and the lanes left-turners drive over inside the junction
    # =========================================================================
    def check_network(self):
        """Safety check: the JUNCTIONS table must match the network that SUMO loaded."""
        links = traci.trafficlight.getControlledLinks(self.tls_id)
        side_of_edge = {}
        for side in self.sides:
            side_of_edge[self.sides[side]] = side
        for phase in PHASES:
            state = self.greens[phase]
            if len(state) != len(links):
                sys.exit(self.tls_id + ": the " + phase + " state has " + str(len(state))
                         + " letters but the network has " + str(len(links)) + " links")
            for position in range(len(links)):
                incoming_lane = links[position][0][0]
                side = side_of_edge.get(traci.lane.getEdgeID(incoming_lane))
                if side is None:
                    sys.exit(self.tls_id + ": letter " + str(position) + " is not on a road in JUNCTIONS")
                if state[position] in "Gg" and side not in SIDES_OF_PHASE[phase]:
                    sys.exit(self.tls_id + ": letter " + str(position) + " is green in " + phase
                             + " for side " + side + ". Update JUNCTIONS.")

    def find_left_turn_inside_lanes(self):
        """For NS and EW: the lanes INSIDE the junction that their left turns drive over.
        A car on one of them is a left-turner still in the middle of the junction."""
        links = traci.trafficlight.getControlledLinks(self.tls_id)
        self.left_inside_lanes = {}
        for direction in ["NS", "EW"]:
            left_state = self.greens[direction + "_LEFT"]
            inside = []
            for position in range(len(links)):
                if left_state[position] == "G" and links[position]:
                    # A left turn drives over 2 inside lanes: the first one up to the spot where it
                    # waits for a gap, then a second one (SUMO calls it the "via" lane) to the exit.
                    inside_lane = links[position][0][2]
                    while inside_lane and inside_lane.startswith(":") and inside_lane not in inside:
                        inside.append(inside_lane)
                        next_links = traci.lane.getLinks(inside_lane)
                        inside_lane = None
                        if next_links:
                            via_lane = next_links[0][4]       # the next inside lane, if any
                            next_lane = next_links[0][0]
                            inside_lane = via_lane if via_lane else next_lane
            self.left_inside_lanes[direction] = inside

    def left_turner_inside(self, direction):
        for lane in self.left_inside_lanes[direction]:
            if traci.lane.getLastStepVehicleNumber(lane) > 0:
                return True
        return False

    # =========================================================================
    # Lights
    # =========================================================================
    def set_light(self, state):
        if not self.is_safe(state):
            raise RuntimeError(self.tls_id + ": refusing to show a conflicting state " + state)
        traci.trafficlight.setRedYellowGreenState(self.tls_id, state)

    def is_safe(self, state):
        """Safe if all its green letters are also green in ONE of our 4 phases."""
        for phase in PHASES:
            phase_state = self.greens[phase]
            if all(phase_state[i] in "Gg" for i in range(len(state)) if state[i] in "Gg"):
                return True
        return False

    def yellow_state(self, current, nxt):
        """A link that loses green, or loses priority (G -> g), turns yellow. A link that keeps
        green (or gains priority, g -> G) keeps its letter. Everything else is red."""
        now_state = self.greens[current]
        next_state = self.greens[nxt]
        letters = []
        for i in range(len(now_state)):
            if now_state[i] in "Gg" and (next_state[i] == "G" or next_state[i] == now_state[i]):
                letters.append(now_state[i])
            elif now_state[i] in "Gg":
                letters.append("y")
            else:
                letters.append("r")
        return "".join(letters)

    def all_red_state(self, current, nxt):
        """Everything red, except links that keep their green into the next phase."""
        now_state = self.greens[current]
        next_state = self.greens[nxt]
        letters = []
        for i in range(len(now_state)):
            if now_state[i] in "Gg" and (next_state[i] == "G" or next_state[i] == now_state[i]):
                letters.append(now_state[i])
            else:
                letters.append("r")
        return "".join(letters)

    # =========================================================================
    # Messages
    # =========================================================================
    def receive_messages(self, now):
        if self.bus is None:
            return
        for message in self.bus.receive(self.tls_id, now):
            if message["message_type"] == "STATUS":
                self.inbox_status[message["sender_id"]] = message
            else:   # NEW_PLATOON or PLATOON_UPDATE: keep the newest version of each platoon
                self.inbox_platoons[message["platoon_id"]] = message

        # Forget platoons whose last car should have arrived a while ago.
        for platoon_id in list(self.inbox_platoons):
            if now > self.inbox_platoons[platoon_id]["last_eta_s"] + 30:
                del self.inbox_platoons[platoon_id]

    def fresh_status(self, neighbor, now):
        """The neighbor's newest STATUS, or None if there is none or it is too old."""
        message = self.inbox_status.get(neighbor)
        if message is None or now - message["sim_time_s"] > nm.STATUS_VALID_FOR:
            return None
        return message

    def send_messages(self, now):
        if self.bus is None:
            return
        # Platoons: watch every road we send cars into.
        for neighbor in self.neighbors:
            road = nm.LINKS[(self.tls_id, neighbor)]["road"]
            cars = set(traci.edge.getLastStepVehicleIDs(road))
            for message in self.watchers[neighbor].update(now, cars):
                self.bus.send(message, now)

        # STATUS every STATUS_INTERVAL seconds.
        if now < self.next_status_time:
            return
        self.next_status_time = now + nm.STATUS_INTERVAL
        for neighbor in self.neighbors:
            # Our queued cars that will drive towards this neighbor.
            waiting = 0.0
            for side in self.sides:
                waiting += self.queue[(side, "through")] * self.share_towards(side, "through", neighbor)
                waiting += self.queue[(side, "left")] * self.share_towards(side, "left", neighbor)
            # The neighbor's own cars, stopped here on the road from it.
            side_from_neighbor = nm.LINKS[(neighbor, self.tls_id)]["arrives_at_side"]
            queue_from_you = self.queue[(side_from_neighbor, "through")] + self.queue[(side_from_neighbor, "left")]
            self.bus.send(nm.status_message(self.tls_id, neighbor, now, waiting, queue_from_you,
                                            self.current_phase, self.stage), now)

    def share_towards(self, side, movement, neighbor):
        """Of the cars in this movement (through or left) on this side, the share that drives
        to `neighbor` next. 0 if none of its turns lead there."""
        shares = self.shares[side]
        if movement == "left":
            turns = {"left": LEFT[side]}
            total = shares["left"]
        else:
            turns = {"straight": STRAIGHT[side], "right": RIGHT[side]}
            total = shares["straight"] + shares["right"]
        if total <= 0:
            return 0.0
        towards = 0.0
        for turn, direction in turns.items():
            if nm.NEIGHBOR_IN_DIRECTION[self.tls_id].get(direction) == neighbor:
                towards += shares[turn]
        return towards / total

    # =========================================================================
    # Measuring: queues and arrivals
    # =========================================================================
    def measure(self, now):
        """Fill self.queue and self.arrivals for every side and movement."""
        for side in self.sides:
            self.queue[(side, "through")] = 0
            self.queue[(side, "left")] = 0
            self.arrivals[(side, "through")] = []
            self.arrivals[(side, "left")] = []
            cars_in_range = set()

            # 1. What the camera sees.
            for lane in self.lanes[side]:
                movement = "left" if lane == self.left_lane[side] else "through"
                lane_length = traci.lane.getLength(lane)
                for car in traci.lane.getLastStepVehicleIDs(lane):
                    distance = lane_length - traci.vehicle.getLanePosition(car)
                    if distance > DETECT_RANGE:
                        continue
                    cars_in_range.add(car)
                    speed = traci.vehicle.getSpeed(car)
                    if speed < 0.1:
                        self.queue[(side, movement)] += 1
                    else:
                        eta = now + distance / max(speed, 2.0)
                        self.arrivals[(side, movement)].append((eta, 1.0))

            # 2. Cars further away: from the neighbor's platoons, or from the arrival rate.
            if side in self.neighbor_on_side:
                self.add_platoon_arrivals(side, now)
            else:
                new_cars = len(cars_in_range - self.cars_in_range_last_step[side])
                self.cars_in_range_last_step[side] = cars_in_range
                self.arrival_rate[side] += (new_cars - self.arrival_rate[side]) / RATE_TIME_CONSTANT

    def add_platoon_arrivals(self, side, now):
        """Cars of the neighbor's platoons that the camera cannot see yet."""
        neighbor = self.neighbor_on_side[side]
        link = nm.LINKS[(neighbor, self.tls_id)]
        speed = link["speed_ms"]
        share_through = self.shares[side]["straight"] + self.shares[side]["right"]
        share_left = self.shares[side]["left"]

        for platoon in self.inbox_platoons.values():
            if platoon["sender_id"] != neighbor:
                continue
            cars = platoon["cars"]
            first = platoon["first_release_s"]
            last = platoon["last_release_s"]
            for i in range(cars):
                # Spread the cars evenly between the first and the last release.
                released = first if cars == 1 else first + (last - first) * i / (cars - 1)
                enters_camera = released + (link["length_m"] - DETECT_RANGE) / speed
                if now >= enters_camera:
                    continue          # the camera sees it (or it already passed): not counted twice
                eta = released + link["length_m"] / speed
                self.arrivals[(side, "through")].append((eta, share_through))
                self.arrivals[(side, "left")].append((eta, share_left))

    def cars_arriving(self, side, movement, t_from, t_to, now):
        """Expected cars of this movement reaching the stop line between t_from and t_to."""
        total = 0.0
        for eta, cars in self.arrivals[(side, movement)]:
            if t_from <= eta < t_to:
                total += cars
        if side in self.arrival_rate:
            # Cars entering camera range from now on reach the stop line DETECT_RANGE later.
            rate_start = now + DETECT_RANGE / APPROACH_SPEED
            overlap = min(t_to, now + 3600) - max(t_from, rate_start)
            if overlap > 0:
                shares = self.shares[side]
                share = shares["left"] if movement == "left" else shares["straight"] + shares["right"]
                total += self.arrival_rate[side] * share * overlap
        return total

    def lanes_of(self, side, movement):
        return 1 if movement == "left" else len(self.lanes[side]) - 1

    # =========================================================================
    # The algorithm
    # =========================================================================
    def green_start_and_lost_time(self, phase, now):
        """When this phase's green would start, and how much start-up time it still loses."""
        if phase == self.current_phase and self.stage == "green":
            elapsed = now - self.stage_start
            return now, max(0.0, LOST_TIME - elapsed)
        return now + YELLOW_TIME + ALL_RED, LOST_TIME

    def clear_time(self, side, movement, start, lost, now):
        """Seconds of green (from start) until this movement's queue, plus the cars that join it
        while it drains, has crossed the stop line."""
        capacity_per_second = SAT_FLOW * self.lanes_of(side, movement)
        queue = self.queue[(side, movement)]
        green = lost + queue / capacity_per_second
        for _ in range(10):   # cars arriving while it drains make the queue longer: repeat
            cars = queue + self.cars_arriving(side, movement, start - 1000, start + green, now)
            new_green = lost + cars / capacity_per_second
            if abs(new_green - green) < 0.5:
                green = new_green
                break
            green = new_green
        if queue == 0 and self.cars_arriving(side, movement, start - 1000, start + green, now) < 0.5:
            return 0.0       # nothing to serve
        return green

    def green_needed(self, phase, start, lost, now):
        """Green (from start) this phase needs: its slowest side, plus a platoon hold."""
        movement = MOVEMENT_OF_PHASE[phase]
        green = 0.0
        for side in SIDES_OF_PHASE[phase]:
            green = max(green, self.clear_time(side, movement, start, lost, now))
        # Even with no queue left, cars about to arrive may be worth holding the green for.
        return self.platoon_hold(phase, start, green, now)

    def platoon_hold(self, phase, start, green, now):
        """Keep the green longer while that saves more waiting than it causes.

        Holding the green `w` more seconds:
            cost    = every car stopped on the other phases waits w seconds longer
                      (waiting_elsewhere * w)
            benefit = every car of THIS phase arriving in those w seconds passes without stopping.
                      If we switched instead, each of them would wait for the whole red: the light
                      serves every other phase that has cars (switch + its green each) and then
                      switches back (red_time). So the benefit is cars_arriving * red_time.
        Try w = 2, 4, 6, 8 s (so a platoon a few seconds away still counts), hold for the longest
        w that is worth it, and check again from the new end.
        """
        movement = MOVEMENT_OF_PHASE[phase]
        while start + green < start + MAX_GREEN:
            end = start + green

            # Cars waiting on the other phases by then, and how long this phase would be red.
            waiting_elsewhere = 0.0
            red_time = SWITCH_TIME                       # the switch back to this phase
            for other in PHASES:
                if other == phase:
                    continue
                other_movement = MOVEMENT_OF_PHASE[other]
                other_cars = 0.0
                other_green = 0.0
                for side in SIDES_OF_PHASE[other]:
                    cars = self.queue[(side, other_movement)] + self.cars_arriving(side, other_movement, now, end, now)
                    other_cars += cars
                    drain = LOST_TIME + cars / (SAT_FLOW * self.lanes_of(side, other_movement))
                    other_green = max(other_green, drain)
                if other_cars >= 0.5:
                    waiting_elsewhere += other_cars
                    red_time += SWITCH_TIME + min(max(other_green, MIN_GREEN), MAX_GREEN)

            best_hold = 0.0
            for w in [2.0, 4.0, 6.0, HOLD_MAX]:
                arriving = 0.0
                for side in SIDES_OF_PHASE[phase]:
                    arriving += self.cars_arriving(side, movement, end, end + w, now)
                if arriving * red_time > waiting_elsewhere * w:
                    best_hold = w
            if best_hold == 0.0:
                break
            green += best_hold
        return min(green, MAX_GREEN)

    def cars_served(self, phase, start, green, lost, now):
        """Cars that would cross during this green, capped by room on the neighbor's road."""
        movement = MOVEMENT_OF_PHASE[phase]
        served_total = 0.0
        towards_neighbor = {}
        for side in SIDES_OF_PHASE[phase]:
            can_cross = SAT_FLOW * self.lanes_of(side, movement) * max(0.0, green - lost)
            want_to_cross = self.queue[(side, movement)] + self.cars_arriving(side, movement, start - 1000, start + green, now)
            served = min(want_to_cross, can_cross)
            served_total += served
            for neighbor in self.neighbors:
                share = self.share_towards(side, movement, neighbor)
                if share > 0:
                    towards_neighbor[neighbor] = towards_neighbor.get(neighbor, 0.0) + served * share

        # Do not count cars that would not fit on the road into a neighbor.
        for neighbor, cars in towards_neighbor.items():
            status = self.fresh_status(neighbor, now)
            if status is None:
                continue
            room = nm.LINKS[(self.tls_id, neighbor)]["storage_cars"] - status["queue_from_you"]
            if cars > room:
                served_total -= cars - max(room, 0.0)
        return max(served_total, 0.0)

    def starving_phase(self, now):
        """The phase of the movement that has waited longest past STARVATION_LIMIT, or None."""
        worst_phase = None
        worst_time = STARVATION_LIMIT
        for phase in PHASES:
            if phase == self.current_phase:
                continue
            movement = MOVEMENT_OF_PHASE[phase]
            for side in SIDES_OF_PHASE[phase]:
                waited = now - self.last_green[(side, movement)]
                if self.queue[(side, movement)] > 0 and waited > worst_time:
                    worst_phase = phase
                    worst_time = waited
        return worst_phase

    def choose_next_phase(self, now, must_leave):
        """The phase that moves the most cars per second, counting the time lost switching.
        Returns None if no phase has anything to serve."""
        starving = self.starving_phase(now)
        if starving is not None:
            return starving

        best_phase = None
        best_rate = 0.0
        for phase in PHASES:
            if must_leave and phase == self.current_phase:
                continue
            start, lost = self.green_start_and_lost_time(phase, now)
            green = self.green_needed(phase, start, lost, now)
            if green <= 0.0:
                continue
            green = max(green, MIN_GREEN) if phase != self.current_phase else green
            served = self.cars_served(phase, start, green, lost, now)
            switch = 0.0 if phase == self.current_phase else SWITCH_TIME
            rate = served / (green + switch)
            better = rate > best_rate + 1e-9
            tie_keeps_current = abs(rate - best_rate) < 1e-9 and phase == self.current_phase
            if served > 0 and (best_phase is None or better or tie_keeps_current):
                best_phase = phase
                best_rate = rate
        return best_phase

    # =========================================================================
    # One simulation step: the state machine green -> yellow -> all_red -> green
    # =========================================================================
    def step(self, now):
        self.receive_messages(now)
        self.measure(now)
        self.send_messages(now)

        if self.stage == "green":
            movement = MOVEMENT_OF_PHASE[self.current_phase]
            for side in SIDES_OF_PHASE[self.current_phase]:
                self.last_green[(side, movement)] = now

            elapsed = now - self.stage_start
            start, lost = self.green_start_and_lost_time(self.current_phase, now)
            remaining = self.green_needed(self.current_phase, start, lost, now)
            planned_end = now + remaining
            planned_end = max(planned_end, self.stage_start + MIN_GREEN)
            planned_end = min(planned_end, self.stage_start + MAX_GREEN)

            if now >= planned_end:
                must_leave = elapsed >= MAX_GREEN
                nxt = self.choose_next_phase(now, must_leave)
                # A permissive left-turner waiting in the middle of the junction: let it out with
                # its own protected arrow before anything else (SUMO's own program does the same).
                if (CLEAR_WITH_ARROW and PERMISSIVE_LEFTS and nxt is not None
                        and self.current_phase in ["NS", "EW"]
                        and nxt != self.current_phase and nxt != self.current_phase + "_LEFT"
                        and self.left_turner_inside(self.current_phase)):
                    nxt = self.current_phase + "_LEFT"
                if nxt is not None and nxt != self.current_phase:
                    # Committed from here on: yellow cannot go back to green.
                    self.next_phase = nxt
                    self.stage = "yellow"
                    self.stage_start = now
                    self.set_light(self.yellow_state(self.current_phase, self.next_phase))
                # else: no other phase has cars (or this one is still best): stay green.

        elif self.stage == "yellow":
            if now - self.stage_start >= YELLOW_TIME:
                self.stage = "all_red"
                self.stage_start = now
                self.set_light(self.all_red_state(self.current_phase, self.next_phase))

        if self.stage == "all_red":
            waited = now - self.stage_start
            # A permissive left-turner may still be in the middle of the junction. Keep everything
            # red until it is out, unless the next phase is its own protected left.
            direction = self.current_phase.replace("_LEFT", "")
            stuck = (PERMISSIVE_LEFTS
                     and self.next_phase != direction + "_LEFT"
                     and self.left_turner_inside(direction))
            if waited >= ALL_RED and (not stuck or waited >= MAX_ALL_RED):
                self.current_phase = self.next_phase
                self.next_phase = None
                self.stage = "green"
                self.stage_start = now
                self.switch_count += 1
                self.set_light(self.greens[self.current_phase])


# =============================================================================
# All 5 junctions together (what run_scenario.py calls every simulated second)
# =============================================================================
class NetworkController:

    def __init__(self, name):
        self.name = name                       # written to run_info.json as "controller"
        self.bus = nm.make_bus(seed=1)         # None when messages are off
        self.junctions = None

    def step(self, now):
        if self.junctions is None:             # traci is only connected once the run has started
            self.junctions = {}
            for tls_id in JUNCTIONS:
                self.junctions[tls_id] = Junction(tls_id, self.bus)
        for tls_id in self.junctions:
            self.junctions[tls_id].step(now)


def main():
    global PERIOD
    parser = argparse.ArgumentParser(description="Run one scenario with our platoon controller.")
    parser.add_argument("--routes", required=True, help="route file, e.g. la_routes/AM_100.rou.xml")
    parser.add_argument("--seed", type=int, default=1, help="random seed (use the same ones as the baseline)")
    parser.add_argument("--out", required=True, help="folder for the output files")
    parser.add_argument("--gui", action="store_true", help="watch it in sumo-gui")
    args = parser.parse_args()

    PERIOD = "PM" if Path(args.routes).name.startswith("PM") else "AM"
    name = ALGORITHM_NAME if nm.USE_MESSAGES else ALGORITHM_NAME + "_nomsg"
    print("algorithm:", name, "| period:", PERIOD, "| camera range:", DETECT_RANGE, "m")

    controller = NetworkController(name)
    info = run(args.routes, 1.0, args.seed, args.out, controller=controller, gui=args.gui)

    if controller.bus is not None:
        print("messages:", controller.bus.stats())
    print("phase changes per junction:")
    for tls_id in controller.junctions:
        print("   ", controller.junctions[tls_id].name, controller.junctions[tls_id].switch_count)
    print("done: sim time", round(info["end_time"]), "s, emptied =", info["emptied"],
          ", took", info["wall_seconds"], "s")
    if not info["emptied"]:
        print("WARNING: hit max-time with vehicles still in the network")


if __name__ == "__main__":
    main()