"""Real-only check for a registered, but silent, downstream IK publisher.

This monitor cannot arbitrate messages already delivered to the robot. Its
permission covers a silent /arms_ik_node, never two active command sources.
ROS imports are deferred so the decision policy can be checked offline.
"""

import threading
import time


ARM_TOPIC = "/kuavo_arm_traj"
LEGACY_IK_TOPIC = "/ik/two_arm_hand_pose_cmd"
ADAPTER_NODE = "/quest_webxr_real/quest_webxr_control_contract_adapter"
IDLE_IK_NODE = "/arms_ik_node"


class RealArmOutputPolicy:
    def __init__(self, quiet_s=2.0, graph_timeout_s=1.5):
        self.quiet_s = quiet_s
        self.graph_timeout_s = graph_timeout_s
        self.graph_time = None
        self.quiet_since = None
        self.latched_fault = None
        self.arm_nodes = None

    def observe_graph(self, publishers, arm_connections, now):
        arm_nodes = set(publishers.get(ARM_TOPIC, []))
        if (self.graph_time is None or
                now - self.graph_time > self.graph_timeout_s or
                self.arm_nodes != arm_nodes):
            self.quiet_since = None
        self.graph_time = now
        self.arm_nodes = arm_nodes
        unexpected = arm_nodes - {ADAPTER_NODE, IDLE_IK_NODE}
        legacy_sources = publishers.get(LEGACY_IK_TOPIC, [])
        if unexpected:
            self.latched_fault = "UNEXPECTED_ARM_PUBLISHERS: " + ",".join(sorted(unexpected))
        elif legacy_sources:
            self.latched_fault = "LEGACY_IK_INPUT_PUBLISHERS: " + ",".join(sorted(legacy_sources))
        if arm_connections < len(arm_nodes):
            self.quiet_since = None
        elif self.quiet_since is None:
            # Silence counts only after TCPROS monitors have connected.
            self.quiet_since = now

    def observe_command(self, topic, caller):
        if topic == ARM_TOPIC and caller == ADAPTER_NODE:
            return
        self.latched_fault = "EXTERNAL_COMMAND on {} from {}".format(
            topic, caller or "UNKNOWN_CALLER"
        )

    def block_reason(self, now):
        if self.latched_fault:
            return self.latched_fault
        if self.graph_time is None or now - self.graph_time > self.graph_timeout_s:
            return "ROS_GRAPH_NOT_FRESH"
        if self.quiet_since is None:
            return "WAITING_FOR_COMMAND_MONITOR_CONNECTIONS"
        if now - self.quiet_since < self.quiet_s:
            return "WAITING_FOR_SILENT_DOWNSTREAM_IK"
        return None


class RealArmOutputGuard:
    """Read-only graph and TCPROS observer; never publishes or calls services."""

    def __init__(self):
        import rosgraph
        import rospy

        self._lock = threading.RLock()
        self._policy = RealArmOutputPolicy()
        self._master = rosgraph.Master(rospy.get_name())
        self._arm_sub = rospy.Subscriber(
            ARM_TOPIC, rospy.AnyMsg, self._arm_callback, queue_size=10
        )
        self._legacy_sub = rospy.Subscriber(
            LEGACY_IK_TOPIC, rospy.AnyMsg, self._legacy_callback, queue_size=10
        )
        self._timer = rospy.Timer(rospy.Duration(0.5), self._check_graph)

    def _arm_callback(self, message):
        self._observe(ARM_TOPIC, message)

    def _legacy_callback(self, message):
        self._observe(LEGACY_IK_TOPIC, message)

    def _observe(self, topic, message):
        caller = (getattr(message, "_connection_header", None) or {}).get("callerid")
        with self._lock:
            self._policy.observe_command(topic, caller)

    def _check_graph(self, _event):
        try:
            publishers, _subscribers, _services = self._master.getSystemState()
            connections = self._arm_sub.get_num_connections()
        except Exception:
            # A failed/hung master query cannot refresh the permission lease.
            return
        with self._lock:
            self._policy.observe_graph(dict(publishers), connections, time.monotonic())

    def block_reason(self):
        with self._lock:
            return self._policy.block_reason(time.monotonic())
