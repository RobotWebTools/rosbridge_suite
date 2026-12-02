from __future__ import annotations

import importlib.machinery
import importlib.util
import unittest
from pathlib import Path
from typing import TYPE_CHECKING

from rosapi_msgs.srv import (
    ActionFeedbackDetails,
    ActionGoalDetails,
    ActionResultDetails,
    MessageDetails,
    ServiceRequestDetails,
    ServiceResponseDetails,
)

if TYPE_CHECKING:
    from collections.abc import Callable

# rosapi_node is a script without a .py extension, so load it by path.
_loader = importlib.machinery.SourceFileLoader(
    "rosapi_node", str(Path(__file__).parents[1] / "scripts" / "rosapi_node")
)
_spec = importlib.util.spec_from_loader("rosapi_node", _loader)
assert _spec is not None
rosapi_node = importlib.util.module_from_spec(_spec)
_loader.exec_module(rosapi_node)
Rosapi = rosapi_node.Rosapi

SRV = "example_interfaces/srv/AddTwoInts"
ACTION = "example_interfaces/action/Fibonacci"
MSG = "geometry_msgs/msg/Twist"


class TestDetailsInvalidInput(unittest.TestCase):
    """
    The *_details services must answer, not raise, for types they cannot describe.

    An exception in a service callback ends rclpy.spin() and with it rosapi_node.
    """

    def call(self, handler: Callable[..., object], srv_type: type, type_name: str) -> list:
        response = handler(None, srv_type.Request(type=type_name), srv_type.Response())  # type: ignore[attr-defined]
        return list(response.typedefs)  # type: ignore[attr-defined]

    def test_wrong_interface_kind_returns_empty(self) -> None:
        cases = [
            (Rosapi.get_message_details, MessageDetails, SRV),
            (Rosapi.get_message_details, MessageDetails, ACTION),
            (Rosapi.get_service_request_details, ServiceRequestDetails, MSG),
            (Rosapi.get_service_request_details, ServiceRequestDetails, ACTION),
            (Rosapi.get_service_response_details, ServiceResponseDetails, MSG),
            (Rosapi.get_service_response_details, ServiceResponseDetails, ACTION),
            (Rosapi.get_action_goal_details, ActionGoalDetails, MSG),
            (Rosapi.get_action_goal_details, ActionGoalDetails, SRV),
            (Rosapi.get_action_result_details, ActionResultDetails, MSG),
            (Rosapi.get_action_result_details, ActionResultDetails, SRV),
            (Rosapi.get_action_feedback_details, ActionFeedbackDetails, MSG),
            (Rosapi.get_action_feedback_details, ActionFeedbackDetails, SRV),
        ]
        for handler, srv_type, type_name in cases:
            with self.subTest(service=handler.__name__, type=type_name):
                self.assertEqual(self.call(handler, srv_type, type_name), [])

    def test_matching_kind_still_works(self) -> None:
        cases = [
            (Rosapi.get_message_details, MessageDetails, MSG),
            (Rosapi.get_service_request_details, ServiceRequestDetails, SRV),
            (Rosapi.get_action_goal_details, ActionGoalDetails, ACTION),
        ]
        for handler, srv_type, type_name in cases:
            with self.subTest(service=handler.__name__, type=type_name):
                self.assertNotEqual(self.call(handler, srv_type, type_name), [])

    def test_time_and_duration(self) -> None:
        # Leftover ROS 1 special types. Used to put the builtin `type` into
        # TypeDef.type, which aborts the process in the C conversion on
        # Jazzy and later.
        for name in ["time", "duration"]:
            with self.subTest(type=name):
                typedefs = self.call(Rosapi.get_message_details, MessageDetails, name)
                self.assertEqual(len(typedefs), 1)
                self.assertEqual(typedefs[0].type, name)
                self.assertEqual(list(typedefs[0].fieldnames), ["secs", "nsecs"])


if __name__ == "__main__":
    unittest.main()
