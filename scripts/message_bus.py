"""
message_bus.py

A pretend network between the traffic lights, for the simulation.

On the real hardware, nodes send JSON messages to their neighbors over wired links
(TCP). In the simulation all 5 junctions live inside one Python program, so instead
of real sockets we keep a list of messages "on the wire", each with the SIMULATION
time at which it arrives.

Why simulation time and not real time?
    SUMO runs an hour of traffic in under a minute. Real sockets would deliver in
    real milliseconds, which means nothing in simulated seconds, and the timing would
    change from run to run. With simulation time, the same seed always gives the
    same result, so the baseline-vs-controller comparison stays fair.

How it is used (from signal_controller.py, later):
    bus = MessageBus(latency_s=0.5, drop_rate=0.0, seed=1)   # one bus for the whole network
    bus.send(message, now)                 # a junction sends one JSON message
    messages = bus.receive("J0", now)      # a junction collects what has arrived for it

On the hardware, this class is replaced by the TCP sender/receiver with the same two
functions (send and receive). The controller code does not need to change.
"""

import json
import random


class MessageBus:

    def __init__(self, latency_s=0.5, drop_rate=0.0, seed=1):
        """
        latency_s : seconds (simulation time) between sending and arriving. Must be > 0,
                    so a message always arrives in a LATER simulation step than it was sent.
                    That way it does not matter in which order the junctions take their step.
        drop_rate : share of messages that are lost on the wire (0.0 = none, 0.1 = 10%).
        seed      : seed for the random message loss, so every run is repeatable.
        """
        if latency_s <= 0:
            raise ValueError("latency_s must be greater than 0")
        if drop_rate < 0 or drop_rate > 1:
            raise ValueError("drop_rate must be between 0 and 1")

        self.latency_s = latency_s
        self.drop_rate = drop_rate
        self.rng = random.Random(seed)

        # Messages that were sent but have not been received yet.
        # Each item is a dictionary: {"deliver_at": float, "receiver_id": str, "text": str}
        self.in_flight = []

        # Counters, useful for the report (how much network traffic did we need?).
        self.sent_count = 0
        self.dropped_count = 0
        self.delivered_count = 0
        self.bytes_sent = 0

    # -------------------------------------------------------------------------
    def send(self, message, now):
        """
        Put one message on the wire.

        message : a dictionary in our JSON message format. It must contain at least
                  "sender_id", "receiver_id" and "sim_time_s".
        now     : the current simulation time in seconds.
        """
        for key in ["sender_id", "receiver_id", "sim_time_s"]:
            if key not in message:
                raise ValueError("message is missing the field '" + key + "'")

        # Turn the message into JSON text, exactly as it would travel over TCP.
        # allow_nan=False refuses NaN/Infinity, which are not valid JSON.
        text = json.dumps(message, allow_nan=False)

        self.sent_count += 1
        self.bytes_sent += len(text.encode("utf-8"))

        # Some messages get lost, if drop_rate > 0.
        if self.rng.random() < self.drop_rate:
            self.dropped_count += 1
            return

        self.in_flight.append({
            "deliver_at": now + self.latency_s,
            "receiver_id": message["receiver_id"],
            "text": text,
        })

    # -------------------------------------------------------------------------
    def receive(self, receiver_id, now):
        """
        Collect every message for receiver_id that has arrived by time `now`.
        Each message is returned only once. They come back in the order they arrive.

        Returns a list of dictionaries (the JSON text turned back into Python).
        """
        arrived = []
        still_waiting = []

        for item in self.in_flight:
            if item["receiver_id"] == receiver_id and item["deliver_at"] <= now:
                arrived.append(item)
            else:
                still_waiting.append(item)

        self.in_flight = still_waiting

        # Oldest arrival first.
        arrived.sort(key=lambda item: item["deliver_at"])

        messages = []
        for item in arrived:
            messages.append(json.loads(item["text"]))
            self.delivered_count += 1
        return messages

    # -------------------------------------------------------------------------
    def stats(self):
        """Totals for the end of a run."""
        return {
            "sent": self.sent_count,
            "dropped": self.dropped_count,
            "delivered": self.delivered_count,
            "still_in_flight": len(self.in_flight),
            "bytes_sent": self.bytes_sent,
        }


# -----------------------------------------------------------------------------
# Quick self-test: python scripts/message_bus.py
# -----------------------------------------------------------------------------
if __name__ == "__main__":
    bus = MessageBus(latency_s=0.5, drop_rate=0.0, seed=1)

    message = {
        "schema_version": "1.0",
        "message_type": "state_update",
        "trigger": "periodic",
        "sender_id": "J1",
        "receiver_id": "J0",
        "sequence": 1,
        "sim_time_s": 10.0,
        "valid_for_s": 3.0,
        "traffic": {"queue_vehicles": {"N": 4, "S": 3, "E": 8, "W": 6}},
        "signal": {"phase": "NS", "elapsed_s": 10.0},
    }

    bus.send(message, now=10.0)

    print("t=10.0, J0 receives:", bus.receive("J0", now=10.0))   # nothing yet (latency)
    received = bus.receive("J0", now=11.0)
    print("t=11.0, J0 receives:", received)                      # the message
    print("t=12.0, J0 receives:", bus.receive("J0", now=12.0))   # nothing: already taken
    print("J2 receives:", bus.receive("J2", now=12.0))            # nothing: not for J2

    assert received == [message], "message changed on the way"
    print("stats:", bus.stats())
    print("MESSAGE BUS SELF-TEST PASSED")