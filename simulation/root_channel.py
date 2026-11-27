"""Simulate messages between roots arriving late or being lost independently."""

from copy import deepcopy
import heapq
import math
from numbers import Integral
import random


class RootChannel:
    def __init__(self, delay_samples=0, p_loss=0.0, rng=None):
        if (
            isinstance(delay_samples, bool)
            or not isinstance(delay_samples, Integral)
            or delay_samples < 0
        ):
            raise ValueError("delay_samples must be a nonnegative integer")

        if not math.isfinite(p_loss) or not 0 <= p_loss <= 1:
            raise ValueError("p_loss must be in [0, 1]")

        self.delay_samples = int(delay_samples)
        self.p_loss = float(p_loss)
        # Use a separate random generator so message loss does not change the camera or heading
        # random draws.
        if rng is None:
            rng = random.Random()
        self.rng = rng

        self._queue = []
        self.sent = 0
        self.dropped = 0
        self.delivered = 0

    @property
    def pending(self):
        return len(self._queue)

    def send(self, sender_id, recipient_id, payload, current_step):
        self.sent += 1
        if self.p_loss and self.rng.random() < self.p_loss:
            self.dropped += 1
            return

        delivery_step = current_step + self.delay_samples
        # Save a copy of the message so later changes to the sender cannot alter a packet in
        # transit.
        queued_message = (
            delivery_step,
            self.sent,
            sender_id,
            recipient_id,
            deepcopy(payload),
        )
        heapq.heappush(self._queue, queued_message)

    def deliver(self, current_step):
        messages = []
        while self._queue and self._queue[0][0] <= current_step:
            _delivery_step, _send_order, sender, recipient, payload = heapq.heappop(self._queue)
            messages.append((sender, recipient, payload))

        self.delivered += len(messages)
        return messages


class RootMotionTransport:
    """Keep the last received movement message from each peer. Messages that only carry a target
    estimate do not enter the flocking calculations. The initial roots and groups do not change.
    """

    def __init__(self, channel, roots, on_parcel=None):
        self.channel = channel
        self.roots = {root.agent_id: root for root in roots}
        self.motion = {root.agent_id: {} for root in roots}
        self.on_parcel = on_parcel

    def deliver(self, step):
        for sender, recipient, packet in self.channel.deliver(step):
            if (
                sender not in self.roots
                or recipient not in self.roots
                or sender == recipient
            ):
                continue

            # Only movement packets enter the cache; parcel-only packets go to the callback.
            if packet["kind"] == "motion":
                self.motion[recipient][sender] = packet

            if self.on_parcel is not None:
                self.on_parcel(self.roots[recipient], packet, step)

        for recipient, root in self.roots.items():
            root.clear_root_motion()
            # Keep sender order fixed so even floating-point rounding matches the original
            # calculation.
            packets_by_sender = self.motion[recipient]
            for sender in self.roots:
                if sender in packets_by_sender:
                    root.receive_root_motion(packets_by_sender[sender])

    def exchange(self, step):
        for sender, root in self.roots.items():
            packet = dict(root.send_motion(), kind="motion", sent_step=step)
            for recipient in self.roots:
                if sender != recipient:
                    self.channel.send(sender, recipient, packet, step)
        self.deliver(step)

    def broadcast_parcel(self, root, step):
        packet = {}
        for key, value in root.send_motion().items():
            if key.startswith("track_"):
                packet[key] = value

        packet.update(kind="parcel", sent_step=step)
        for recipient in self.roots:
            if recipient != root.agent_id:
                self.channel.send(root.agent_id, recipient, packet, step)
        self.deliver(step)

    def ages(self, step):
        ages = []
        for packets_by_sender in self.motion.values():
            for packet in packets_by_sender.values():
                age = step - packet["sent_step"]
                ages.append(age)

        return ages
