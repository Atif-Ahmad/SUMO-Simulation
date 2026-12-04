"""
neighbor_messages.py

What the junctions tell each other. Everything is hard-coded for our 5-junction cross:

                 J1
                 ||
        J2 ===== J0 ===== J17
                 ||
                 J18

J0 talks to all four. Each fringe junction (J1, J2, J17, J18) only talks to J0.
That gives 8 directed links (sender -> receiver), listed in LINKS below.

There are three kinds of message, all plain dictionaries (sent as JSON by message_bus.py):

    NEW_PLATOON      the first car of a new group of cars was just released onto the road
                     towards the receiver
    PLATOON_UPDATE   more cars joined that same group (same platoon_id, new total), or the
                     group is finished ("closed": True)
    STATUS           every STATUS_INTERVAL seconds: how many cars are queued here that will
                     come to you, and how many of YOUR cars are stuck here (so you know if the
                     road into me is full)

A "platoon" is a group of cars released one after another onto the same road. If more than
PLATOON_GAP seconds pass without a new car, the platoon is closed and the next car starts a
new one. This is the grouping rule from SURTRAC (Xie et al. 2012).

The receiver keeps one entry per platoon_id and simply overwrites it with every update, so a
lost NEW_PLATOON message does no harm: the next PLATOON_UPDATE carries everything.
"""

from message_bus import MessageBus

# -----------------------------------------------------------------------------
# Settings
# -----------------------------------------------------------------------------
USE_MESSAGES = True     # False = junctions never hear from each other (for a with/without test)
LATENCY = 0.5           # seconds a message takes to arrive
DROP_RATE = 0.0         # share of messages lost (0.1 = 10%)
STATUS_INTERVAL = 2.0   # seconds between STATUS messages on each link
STATUS_VALID_FOR = 5.0  # a STATUS older than this is ignored
PLATOON_GAP = 3.0       # seconds without a new car that closes a platoon
CAR_SPACE_M = 7.5       # road length one stopped car takes (5 m car + 2.5 m gap)

# -----------------------------------------------------------------------------
# The 8 directed links.
#   road            : the SUMO edge the cars drive on, from sender to receiver
#   length_m        : length of that road
#   lanes           : lanes on that road
#   speed_ms        : average driving speed measured on that road in the baseline
#                     (moving cars only, AM and PM 100%, seed 1). Lower than the 13.89 m/s
#                     speed limit because cars start from a stop at the sender.
#   travel_s        : length_m / speed_ms = time from the sender's stop line to the receiver's
#   arrives_at_side : the side of the RECEIVER the cars arrive from
#                     ("N" = they come from the north, driving south)
# -----------------------------------------------------------------------------
LINKS = {
    ("J1", "J0"):  {"road": "E16",  "length_m": 259.8, "lanes": 4, "speed_ms": 9.9, "arrives_at_side": "N"},
    ("J0", "J1"):  {"road": "-E16", "length_m": 259.8, "lanes": 4, "speed_ms": 10.0, "arrives_at_side": "S"},

    ("J17", "J0"): {"road": "E19",  "length_m": 336.4, "lanes": 4, "speed_ms": 10.4, "arrives_at_side": "E"},
    ("J0", "J17"): {"road": "-E19", "length_m": 336.4, "lanes": 4, "speed_ms": 11.4, "arrives_at_side": "W"},

    ("J2", "J0"):  {"road": "-E5",  "length_m": 355.3, "lanes": 4, "speed_ms": 10.8, "arrives_at_side": "W"},
    ("J0", "J2"):  {"road": "E5",   "length_m": 355.3, "lanes": 4, "speed_ms": 10.2, "arrives_at_side": "E"},

    ("J18", "J0"): {"road": "E23",  "length_m": 282.6, "lanes": 4, "speed_ms": 10.6, "arrives_at_side": "S"},
    ("J0", "J18"): {"road": "-E23", "length_m": 282.6, "lanes": 4, "speed_ms": 10.1, "arrives_at_side": "N"},
}
for link in LINKS.values():
    link["travel_s"] = link["length_m"] / link["speed_ms"]
    link["storage_cars"] = link["length_m"] / CAR_SPACE_M * link["lanes"]

# Who each junction talks to.
NEIGHBORS = {
    "J0":  ["J1", "J2", "J17", "J18"],
    "J1":  ["J0"],
    "J2":  ["J0"],
    "J17": ["J0"],
    "J18": ["J0"],
}

# Which neighbor a car reaches when it LEAVES a junction towards a direction.
# J0: leaving towards the north reaches J1, and so on. A fringe junction has only one such
# direction; every other direction leaves the network.
NEIGHBOR_IN_DIRECTION = {
    "J0":  {"N": "J1", "S": "J18", "W": "J2", "E": "J17"},
    "J1":  {"S": "J0"},
    "J2":  {"E": "J0"},
    "J17": {"W": "J0"},
    "J18": {"N": "J0"},
}


def make_bus(seed=1):
    """One bus for the whole network, or None when message passing is off."""
    if not USE_MESSAGES:
        return None
    return MessageBus(latency_s=LATENCY, drop_rate=DROP_RATE, seed=seed)


# -----------------------------------------------------------------------------
# Building the three kinds of message
# -----------------------------------------------------------------------------
def platoon_message(message_type, src, dst, platoon, now):
    """NEW_PLATOON or PLATOON_UPDATE. Both carry the whole platoon, so either one is enough."""
    link = LINKS[(src, dst)]
    return {
        "message_type": message_type,             # "NEW_PLATOON" or "PLATOON_UPDATE"
        "sender_id": src,
        "receiver_id": dst,
        "sim_time_s": now,
        "platoon_id": platoon["id"],
        "cars": platoon["cars"],                  # cars released so far
        "first_release_s": platoon["first_release"],
        "last_release_s": platoon["last_release"],
        "travel_s": round(link["travel_s"], 1),   # stop line to stop line at the average speed
        "first_eta_s": round(platoon["first_release"] + link["travel_s"], 1),
        "last_eta_s": round(platoon["last_release"] + link["travel_s"], 1),
        "closed": platoon["closed"],              # True = no more cars will join
    }


def status_message(src, dst, now, waiting_for_you, queue_from_you, phase, stage):
    return {
        "message_type": "STATUS",
        "sender_id": src,
        "receiver_id": dst,
        "sim_time_s": now,
        "waiting_for_you": round(waiting_for_you, 1),  # cars queued here that will drive to you
        "queue_from_you": queue_from_you,              # your cars stopped here, on the road from you
        "phase": phase,
        "stage": stage,
    }


# -----------------------------------------------------------------------------
# Watching one outgoing road and turning the cars on it into platoon messages
# -----------------------------------------------------------------------------
class PlatoonWatcher:
    """
    One per directed link, owned by the SENDER. Every simulation step it is given the cars that
    are on the start of the road right now. A car that was not there last step has just been
    released by the sender, so it joins the open platoon (or starts a new one).
    On the hardware this is the camera counting cars crossing the stop line towards that road.
    """

    def __init__(self, src, dst):
        self.src = src
        self.dst = dst
        self.cars_last_step = set()
        self.platoon = None        # the open platoon, or None
        self.next_id = 1

    def update(self, now, cars_now):
        """cars_now: set of car ids on the road this step. Returns the messages to send."""
        messages = []
        new_cars = cars_now - self.cars_last_step
        self.cars_last_step = cars_now

        # Close the open platoon if the road has been quiet for too long.
        if self.platoon is not None and now - self.platoon["last_release"] > PLATOON_GAP:
            self.platoon["closed"] = True
            messages.append(platoon_message("PLATOON_UPDATE", self.src, self.dst, self.platoon, now))
            self.platoon = None

        if not new_cars:
            return messages

        if self.platoon is None:
            self.platoon = {
                "id": self.src + "-" + self.dst + "-" + str(self.next_id),
                "cars": len(new_cars),
                "first_release": now,
                "last_release": now,
                "closed": False,
            }
            self.next_id += 1
            messages.append(platoon_message("NEW_PLATOON", self.src, self.dst, self.platoon, now))
        else:
            self.platoon["cars"] += len(new_cars)
            self.platoon["last_release"] = now
            messages.append(platoon_message("PLATOON_UPDATE", self.src, self.dst, self.platoon, now))

        return messages