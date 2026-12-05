"""Optional legacy ROS 1 subscriber wrapper (lazy-imports rospy only when instantiated)."""

from __future__ import annotations

from typing import Any, Callable


class RosSubscriber:
    def __init__(self, node: str, topic: str, msgType: Any, callBack: Callable[[Any], None]):
        import rospy  # type: ignore

        if not rospy.core.is_initialized():
            rospy.init_node(node, anonymous=True, disable_signals=True)
        self.topic = topic
        self.msgType = msgType
        self.callBack = callBack
        self._rospy = rospy
        self.sub = self.listener()

    def listener(self) -> Any:
        return self._rospy.Subscriber(self.topic, self.msgType, self.callBack)
