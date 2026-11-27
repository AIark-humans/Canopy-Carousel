"""Optional communication tests for Carousel. This file delays or drops messages between roots and
measures how old the target estimate is when camera duty changes hands.
"""

from carousel import ingest_track_from_peers
from root_channel import RootMotionTransport


class CarouselRootTransport(RootMotionTransport):
    def __init__(self, channel, agents):
        self.agents = agents
        self.transfer_ages = []
        self.transfer_missing = 0
        roots = [agent for agent in agents if agent.root_status]
        super().__init__(channel, roots, self.ingest)

    def ingest(self, root, packet, step):
        if packet.get("kind") == "seed_reports":
            return
        if "track_seq" not in packet:
            return

        previous_sequence = root.track_seq
        previous_position = root.track_position
        previous_holder = root.track_holder_id
        # Temporarily present just the arriving packet to the existing parcel reader, then
        # restore the motion inbox.
        saved_motion = root.received_root_motion
        root.received_root_motion = [packet]
        ingest_track_from_peers(root)
        root.received_root_motion = saved_motion

        accepted = root.track_seq > previous_sequence or (
            root.track_seq == previous_sequence
            and previous_position is None
            and root.track_position is not None
        )
        if not accepted:
            return
        # Only count a handoff if this root has just become the new holder.
        if root.track_holder_id != root.agent_id or previous_holder == root.agent_id:
            return

        if root.track_position is None or root.track_state_step is None:
            self.transfer_missing += 1
        else:
            transfer_age = step - root.track_state_step
            self.transfer_ages.append(transfer_age)

    def exchange(self, step):
        self.transfer_ages = []
        self.transfer_missing = 0
        super().exchange(step)

    def diagnostics(self, step):
        peer_count = len(self.roots) - 1
        missing_peers = sum(
            peer_count - len(packets_by_sender)
            for packets_by_sender in self.motion.values())
        motion_ages = self.ages(step)

        return {
            "root_delay_samples": self.channel.delay_samples,
            "root_p_loss": self.channel.p_loss,
            "holder_staleness_samples": ";".join(map(str, self.transfer_ages)),
            "holder_missing_parcel_events": self.transfer_missing,
            "root_motion_staleness_samples": ";".join(map(str, motion_ages)),
            "root_motion_missing_peers": missing_peers,
            "root_messages_sent": self.channel.sent,
            "root_messages_dropped": self.channel.dropped,
            "root_messages_delivered": self.channel.delivered,
            "root_messages_pending": self.channel.pending,
        }
