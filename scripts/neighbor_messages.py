"""
neighbor_messages.py

Everything about WHAT the junctions tell each other. signal_controller.py only calls
this file; message_bus.py only carries the JSON.

The layout is a cross, with J0 in the middle:

                 J1
                 ||
        J2 ===== J0 ===== J17
                 ||
                 J18

Each wired link carries a message tailored to the receiver: "here is the traffic I am
sending towards you, and how long it takes to reach you". Everything about the links is
hard-coded below (8 directed links), which keeps it easy to read and explain.

What a receiver gets in its snapshot (filled in by add_neighbor_info):
    snapshot["sides"]["N"]["neighbor"] = {
        "id": "J1",                         # who is on the other end of this side's road
        "message_age_s": 1.5,               # how old the newest message is
        "cars_moving_toward_me": 6,         # cars the neighbor is releasing towards me right now
        "cars_waiting_toward_me": 3,        # cars queued at the neighbor that will come to me later
        "eta_s": 22.2,                      # seconds until cars released now reach me
        "earliest_release_sim_time_s": ..., # when the waiting cars could get green there (None if unknown)
        "latest_release_sim_time_s": ...,
        "queue_at_neighbor": 4,             # MY cars stopped at the neighbor (on the road I feed it)
        "neighbor_phase": "EW",
        "neighbor_stage": "green",
    }
    Sides with no neighbor (roads that leave the network) get "neighbor": None, and so does a
    side whose newest message is too old (lost messages or a broken link).

Simplifications (note these in the report):
    - ETA = free-flow travel time on the link + ETA_BUFFER_S for the queue at the receiver.
    - Right turns are a fixed share (RIGHT_TURN_SHARE) of the cars in the straight lanes,
      the same for every approach.
    - Left-turners are counted as released only in their protected left phase (they can also
      go on gaps during the straight phase, which is not forecast).
"""

from message_bus import MessageBus

# -----------------------------------------------------------------------------
# Settings
# -----------------------------------------------------------------------------
USE_MESSAGES = True       # False = every junction works alone (for the with/without comparison)
SEND_INTERVAL = 2.0       # seconds between periodic messages on each link
MESSAGE_VALID_FOR = 5.0   # a message is used for this long (> SEND_INTERVAL + LATENCY)
LATENCY = 0.5             # seconds a message takes to arrive
DROP_RATE = 0.0           # share of messages lost (0.1 = 10%)
ETA_BUFFER_S = 5.0        # added to free-flow time, for the queue at the receiver
RIGHT_TURN_SHARE = 0.2    # share of straight-lane cars assumed to turn right (all approaches)

# -----------------------------------------------------------------------------
# The 8 directed links (lengths from network5.net.xml, speed limit 13.89 m/s = 50 km/h)
#   road            : the SUMO edge the cars drive on
#   travel_s        : free-flow travel time = length / speed limit
#   arrives_at_side : the side of the RECEIVER the cars arrive from
#                     (also the side of the SENDER the link leaves towards, seen from the receiver)
#   feeders         : the sender's movements that drive onto this road (side they come from, turn)
# Sides are always the side a car ARRIVES FROM ("N" = coming from the north, driving south).
# -----------------------------------------------------------------------------
LINKS = {
    ("J1", "J0"):  {"road": "E16",  "length_m": 259.8, "travel_s": 18.7, "arrives_at_side": "N",
                    "feeders": [("N", "straight"), ("W", "right"), ("E", "left")]},
    ("J0", "J1"):  {"road": "-E16", "length_m": 259.8, "travel_s": 18.7, "arrives_at_side": "S",
                    "feeders": [("S", "straight"), ("E", "right"), ("W", "left")]},

    ("J17", "J0"): {"road": "E19",  "length_m": 336.4, "travel_s": 24.2, "arrives_at_side": "E",
                    "feeders": [("E", "straight"), ("N", "right"), ("S", "left")]},
    ("J0", "J17"): {"road": "-E19", "length_m": 336.4, "travel_s": 24.2, "arrives_at_side": "W",
                    "feeders": [("W", "straight"), ("S", "right"), ("N", "left")]},

    ("J2", "J0"):  {"road": "-E5",  "length_m": 355.3, "travel_s": 25.6, "arrives_at_side": "W",
                    "feeders": [("W", "straight"), ("S", "right"), ("N", "left")]},
    ("J0", "J2"):  {"road": "E5",   "length_m": 355.3, "travel_s": 25.6, "arrives_at_side": "E",
                    "feeders": [("E", "straight"), ("N", "right"), ("S", "left")]},

    ("J18", "J0"): {"road": "E23",  "length_m": 282.6, "travel_s": 20.3, "arrives_at_side": "S",
                    "feeders": [("S", "straight"), ("E", "right"), ("W", "left")]},
    ("J0", "J18"): {"road": "-E23", "length_m": 282.6, "travel_s": 20.3, "arrives_at_side": "N",
                    "feeders": [("N", "straight"), ("W", "right"), ("E", "left")]},
}

# Who each junction talks to (derived from LINKS so the two can never disagree).
NEIGHBORS = {}
for (sender, receiver) in LINKS:
    NEIGHBORS.setdefault(sender, []).append(receiver)

# Which phase releases each kind of movement, by the side it comes from.
STRAIGHT_PHASE = {"N": "NS", "S": "NS", "E": "EW", "W": "EW"}     # straight and right
LEFT_PHASE = {"N": "NS_LEFT", "S": "NS_LEFT", "E": "EW_LEFT", "W": "EW_LEFT"}


def make_bus(seed=1):
    """One bus for the whole network, or None when message passing is off."""
    if not USE_MESSAGES:
        return None
    return MessageBus(latency_s=LATENCY, drop_rate=DROP_RATE, seed=seed)


# -----------------------------------------------------------------------------
# One messenger per junction
# -----------------------------------------------------------------------------
class NeighborMessenger:

    def __init__(self, tls_id, bus):
        self.tls_id = tls_id
        self.bus = bus                              # None = messages off
        self.neighbors = NEIGHBORS.get(tls_id, [])
        self.inbox = {}                             # newest message from each neighbor (fixed size)
        self.sequence = 0
        self.next_send_time = 0.0

    # ---------------------------------------------------------------- receiving
    def receive(self, now):
        """Collect arrived messages; keep only the newest one per neighbor."""
        if self.bus is None:
            return
        for message in self.bus.receive(self.tls_id, now):
            sender = message["sender_id"]
            old = self.inbox.get(sender)
            if old is None or message["sequence"] > old["sequence"]:
                self.inbox[sender] = message

    # ---------------------------------------------------------------- sending
    def time_to_send(self, now):
        return self.bus is not None and now >= self.next_send_time

    def send(self, now, sides_info, signal):
        """
        Send one tailored message to each neighbor.
        sides_info : this junction's measurements, {"N": measure_side(...), ...}
        signal     : {"phase", "stage", "next_phase", "earliest_change", "latest_change"}
        """
        for receiver in self.neighbors:
            self.bus.send(self.build_message(receiver, now, sides_info, signal), now)
        self.next_send_time = now + SEND_INTERVAL

    def build_message(self, receiver, now, sides_info, signal):
        link = LINKS[(self.tls_id, receiver)]

        # Cars heading towards the receiver, split into "released now" and "still waiting".
        moving = 0.0
        waiting = 0.0
        for side, turn in link["feeders"]:
            info = sides_info[side]
            if turn == "left":
                cars = info["left_vehicles"]
                phase = LEFT_PHASE[side]
            elif turn == "straight":
                cars = info["through_vehicles"] * (1 - RIGHT_TURN_SHARE)
                phase = STRAIGHT_PHASE[side]
            else:  # right
                cars = info["through_vehicles"] * RIGHT_TURN_SHARE
                phase = STRAIGHT_PHASE[side]

            if signal["stage"] == "green" and signal["phase"] == phase:
                moving += cars
            else:
                waiting += cars

        # The receiver's own cars, stopped here on the road it feeds me.
        # (The road from the receiver arrives at my side = LINKS[(receiver, me)]["arrives_at_side"].)
        back_side = LINKS[(receiver, self.tls_id)]["arrives_at_side"]
        queue_from_you = sides_info[back_side]["queue"]

        self.sequence += 1
        return {
            "schema_version": "2.0",
            "message_type": "link_update",
            "trigger": "periodic",
            "sender_id": self.tls_id,
            "receiver_id": receiver,
            "sequence": self.sequence,
            "sim_time_s": now,
            "valid_for_s": MESSAGE_VALID_FOR,
            "road": link["road"],
            "to_you": {
                "cars_moving": round(moving, 1),
                "cars_waiting": round(waiting, 1),
                "eta_s": link["travel_s"] + ETA_BUFFER_S,
            },
            "from_you": {
                "cars_queued": queue_from_you,
            },
            "signal": {
                "phase": signal["phase"],
                "stage": signal["stage"],
                "next_phase": signal["next_phase"],
                "earliest_change_sim_time_s": signal["earliest_change"],
                "latest_change_sim_time_s": signal["latest_change"],
            },
        }

    # ---------------------------------------------------------------- for the snapshot
    def add_neighbor_info(self, sides_info, now):
        """Add a "neighbor" entry to every side: the tailored forecast, or None."""
        for side in sides_info:
            sides_info[side]["neighbor"] = None

        for sender in self.neighbors:
            message = self.inbox.get(sender)
            if message is None:
                continue
            age = now - message["sim_time_s"]
            if age > message["valid_for_s"]:
                continue                                  # too old: don't trust it

            side = LINKS[(sender, self.tls_id)]["arrives_at_side"]
            remaining_eta = message["to_you"]["eta_s"] - age
            if remaining_eta < 0:
                remaining_eta = 0.0

            sides_info[side]["neighbor"] = {
                "id": sender,
                "message_age_s": age,
                "cars_moving_toward_me": message["to_you"]["cars_moving"],
                "cars_waiting_toward_me": message["to_you"]["cars_waiting"],
                "eta_s": remaining_eta,
                "earliest_release_sim_time_s": message["signal"]["earliest_change_sim_time_s"],
                "latest_release_sim_time_s": message["signal"]["latest_change_sim_time_s"],
                "queue_at_neighbor": message["from_you"]["cars_queued"],
                "neighbor_phase": message["signal"]["phase"],
                "neighbor_stage": message["signal"]["stage"],
            }