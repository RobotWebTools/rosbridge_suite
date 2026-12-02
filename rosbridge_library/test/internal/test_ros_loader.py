#!/usr/bin/env python3
from __future__ import annotations

import unittest

from rosbridge_library.internal import ros_loader
from rosidl_runtime_py.utilities import get_message


class TestROSLoader(unittest.TestCase):
    #################
    # Message Tests #
    #################
    def test_bad_msg_names(self) -> None:
        bad = [
            "",
            "/",
            "//",
            "///",
            "////",
            "/////",
            "bad",
            "stillbad",
            "better/",
            "better//",
            "better///",
            "/better",
            "//better",
            "///better",
            r"this\isbad",
            "\\",
        ]
        for x in bad:
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_message_class, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_message_instance, x
            )

    def test_irregular_msg_names(self) -> None:
        irregular = [
            "std_msgs//String",
            "//std_msgs/String",
            "/std_msgs//String",
            "/std_msgs/String",
            "//std_msgs//String",
            "/std_msgs/String/",
            "//std_msgs//String//",
            "std_msgs/String/",
            "std_msgs//String//",
        ]
        for x in irregular:
            self.assertNotEqual(ros_loader.get_message_class(x), None)
            self.assertNotEqual(ros_loader.get_message_instance(x), None)

    def test_std_msg_names(self) -> None:
        stdmsgs = [
            "std_msgs/Bool",
            "std_msgs/Byte",
            "std_msgs/ByteMultiArray",
            "std_msgs/ColorRGBA",
            "std_msgs/Empty",
            "std_msgs/Float32",
            "std_msgs/Float32MultiArray",
            "std_msgs/Float64",
            "std_msgs/Header",
            "std_msgs/Int16",
            "std_msgs/Int16MultiArray",
            "std_msgs/Int32",
            "std_msgs/Int32MultiArray",
            "std_msgs/Int64",
            "std_msgs/Int64MultiArray",
            "std_msgs/Int8",
            "std_msgs/Int8MultiArray",
            "std_msgs/MultiArrayDimension",
            "std_msgs/MultiArrayLayout",
            "std_msgs/String",
            "std_msgs/UInt16",
            "std_msgs/UInt16MultiArray",
            "std_msgs/UInt32MultiArray",
            "std_msgs/UInt64MultiArray",
            "std_msgs/UInt32",
            "std_msgs/UInt64",
            "std_msgs/UInt8",
            "std_msgs/UInt8MultiArray",
        ]
        for x in stdmsgs:
            self.assertNotEqual(ros_loader.get_message_class(x), None)
            inst = ros_loader.get_message_instance(x)
            self.assertNotEqual(inst, None)
            self.assertEqual(get_message(x), type(inst))

    def test_msg_cache(self) -> None:
        stdmsgs = [
            "std_msgs/Bool",
            "std_msgs/Byte",
            "std_msgs/ByteMultiArray",
            "std_msgs/ColorRGBA",
            "std_msgs/Empty",
            "std_msgs/Float32",
            "std_msgs/Float32MultiArray",
            "std_msgs/Float64",
            "std_msgs/Header",
            "std_msgs/Int16",
            "std_msgs/Int16MultiArray",
            "std_msgs/Int32",
            "std_msgs/Int32MultiArray",
            "std_msgs/Int64",
            "std_msgs/Int64MultiArray",
            "std_msgs/Int8",
            "std_msgs/Int8MultiArray",
            "std_msgs/MultiArrayDimension",
            "std_msgs/MultiArrayLayout",
            "std_msgs/String",
            "std_msgs/UInt16",
            "std_msgs/UInt16MultiArray",
            "std_msgs/UInt32MultiArray",
            "std_msgs/UInt64MultiArray",
            "std_msgs/UInt32",
            "std_msgs/UInt64",
            "std_msgs/UInt8",
            "std_msgs/UInt8MultiArray",
        ]
        for x in stdmsgs:
            self.assertNotEqual(ros_loader.get_message_class(x), None)
            inst = ros_loader.get_message_instance(x)
            self.assertNotEqual(inst, None)
            self.assertEqual(get_message(x), type(inst))
            self.assertTrue(x in ros_loader._loaded_msgs)

    def test_assorted_msg_names(self) -> None:
        assortedmsgs = [
            "geometry_msgs/Pose",
            "action_msgs/GoalStatus",
            "geometry_msgs/WrenchStamped",
            "stereo_msgs/DisparityImage",
            "nav_msgs/OccupancyGrid",
            "geometry_msgs/Point32",
            "std_msgs/String",
            "trajectory_msgs/JointTrajectoryPoint",
            "diagnostic_msgs/KeyValue",
            "visualization_msgs/InteractiveMarkerUpdate",
            "nav_msgs/GridCells",
            "sensor_msgs/PointCloud2",
            "example_interfaces/action/Fibonacci_FeedbackMessage",
        ]
        for x in assortedmsgs:
            self.assertNotEqual(ros_loader.get_message_class(x), None)
            inst = ros_loader.get_message_instance(x)
            self.assertNotEqual(inst, None)
            self.assertEqual(get_message(x), type(inst))

    def test_invalid_msg_names_primitives(self) -> None:
        invalid = [
            "bool",
            "int8",
            "uint8",
            "int16",
            "uint16",
            "int32",
            "uint32",
            "int64",
            "uint64",
            "float32",
            "float64",
            "string",
            "time",
            "duration",
        ]
        for x in invalid:
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_message_class, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException,
                ros_loader.get_message_instance,
                x,
            )

    def test_nonexistent_package_names(self) -> None:
        nonexistent = [
            "wangle_msgs/Jam",
            "whistleblower_msgs/Document",
            "coercion_msgs/Bribe",
            "airconditioning_msgs/Cold",
            "pr2thoughts_msgs/Escape",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_message_class, x)
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_message_instance, x)

    def test_packages_without_msgs(self) -> None:
        no_msgs = [
            "roslib/Time",
            "roslib/Duration",
            "roslib/Header",
            "std_srvs/ConflictedMsg",
        ]
        for x in no_msgs:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_message_class, x)
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_message_instance, x)

    def test_nonexistent_msg_class_names(self) -> None:
        nonexistent = [
            "rcl_interfaces/Time",
            "rcl_interfaces/Duration",
            "rcl_interfaces/Header",
            "std_msgs/Spool",
            "geometry_msgs/Tetrahedron",
            "sensor_msgs/TelepathyUnit",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidClassException, ros_loader.get_message_class, x)
            self.assertRaises(ros_loader.InvalidClassException, ros_loader.get_message_instance, x)

    #################
    # Service Tests #
    #################
    def test_bad_service_names(self) -> None:
        bad = [
            "",
            "/",
            "//",
            "///",
            "////",
            "/////",
            "bad",
            "stillbad",
            "not/better/even/still",
            "not//better//even//still",
            "not///better///even///still",
            "better/",
            "better//",
            "better///",
            "/better",
            "//better",
            "///better",
            r"this\isbad",
            "\\",
        ]
        for x in bad:
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_service_class, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_service_request_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_service_response_instance, x
            )

    def test_irregular_service_names(self) -> None:
        irregular = [
            "rcl_interfaces//GetParameters",
            "/rcl_interfaces/GetParameters/",
            "/rcl_interfaces/GetParameters",
            "//rcl_interfaces/GetParameters",
            "/rcl_interfaces//GetParameters",
            "rcl_interfaces/GetParameters//",
            "/rcl_interfaces/GetParameters//",
            "rcl_interfaces/GetParameters/",
            "rcl_interfaces//GetParameters//",
        ]
        for x in irregular:
            self.assertNotEqual(ros_loader.get_service_class(x), None)
            self.assertNotEqual(ros_loader.get_service_request_instance(x), None)
            self.assertNotEqual(ros_loader.get_service_response_instance(x), None)

    def test_common_service_names(self) -> None:
        common = [
            "rcl_interfaces/GetParameters",
            "rcl_interfaces/SetParameters",
            "std_srvs/Empty",
            "nav_msgs/GetMap",
            "nav_msgs/GetPlan",
            "sensor_msgs/SetCameraInfo",
            "tf2_msgs/FrameGraph",
            "example_interfaces/AddTwoInts",
        ]
        for x in common:
            self.assertNotEqual(ros_loader.get_service_class(x), None)
            self.assertNotEqual(ros_loader.get_service_request_instance(x), None)
            self.assertNotEqual(ros_loader.get_service_response_instance(x), None)

    def test_srv_cache(self) -> None:
        common = [
            "rcl_interfaces/GetParameters",
            "rcl_interfaces/SetParameters",
            "std_srvs/Empty",
            "nav_msgs/GetMap",
            "nav_msgs/GetPlan",
            "sensor_msgs/SetCameraInfo",
            "tf2_msgs/FrameGraph",
            "example_interfaces/AddTwoInts",
        ]
        for x in common:
            self.assertNotEqual(ros_loader.get_service_class(x), None)
            self.assertNotEqual(ros_loader.get_service_request_instance(x), None)
            self.assertNotEqual(ros_loader.get_service_response_instance(x), None)
            self.assertTrue(x in ros_loader._loaded_srvs)

    def test_packages_without_srvs(self) -> None:
        no_msgs = ["roslib/A", "roslib/B", "roslib/C", "std_msgs/CuriousSrv"]
        for x in no_msgs:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_service_class, x)
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_service_request_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_service_response_instance, x
            )

    def test_nonexistent_service_package_names(self) -> None:
        nonexistent = [
            "butler_srvs/FetchDrink",
            "money_srvs/MoreMoney",
            "snoopdogg_srvs/SipOnGinAndJuice",
            "revenge_srvs/BackStab",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_service_class, x)
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_service_request_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_service_response_instance, x
            )

    def test_nonexistent_service_class_names(self) -> None:
        nonexistent = [
            "std_srvs/Reboot",
            "std_srvs/Full",
            "nav_msgs/LoseMap",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidClassException, ros_loader.get_service_class, x)
            self.assertRaises(
                ros_loader.InvalidClassException, ros_loader.get_service_request_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidClassException, ros_loader.get_service_response_instance, x
            )

    ################
    # Action Tests #
    ################
    def test_bad_action_names(self) -> None:
        bad = [
            "",
            "/",
            "//",
            "///",
            "////",
            "/////",
            "bad",
            "stillbad",
            "not/better/even/still",
            "not//better//even//still",
            "not///better///even///still",
            "better/",
            "better//",
            "better///",
            "/better",
            "//better",
            "///better",
            r"this\isbad",
            "\\",
        ]
        for x in bad:
            self.assertRaises(ros_loader.InvalidTypeStringException, ros_loader.get_action_class, x)
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_action_goal_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_action_feedback_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidTypeStringException, ros_loader.get_action_result_instance, x
            )

    def test_irregular_action_names(self) -> None:
        irregular = [
            "example_interfaces//Fibonacci",
            "/example_interfaces/Fibonacci/",
            "/example_interfaces/Fibonacci",
            "//example_interfaces/Fibonacci",
            "/example_interfaces//Fibonacci",
            "example_interfaces/Fibonacci//",
            "/example_interfaces/Fibonacci//",
            "example_interfaces/Fibonacci/",
            "example_interfaces//Fibonacci//",
        ]
        for x in irregular:
            self.assertNotEqual(ros_loader.get_action_class(x), None)
            self.assertNotEqual(ros_loader.get_action_goal_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_feedback_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_result_instance(x), None)

    def test_common_action_names(self) -> None:
        common = [
            "control_msgs/FollowJointTrajectory",
            "tf2_msgs/LookupTransform",
            "example_interfaces/Fibonacci",
        ]
        for x in common:
            self.assertNotEqual(ros_loader.get_action_class(x), None)
            self.assertNotEqual(ros_loader.get_action_goal_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_feedback_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_result_instance(x), None)

    def test_action_cache(self) -> None:
        common = [
            "control_msgs/FollowJointTrajectory",
            "tf2_msgs/LookupTransform",
            "example_interfaces/Fibonacci",
        ]
        for x in common:
            self.assertNotEqual(ros_loader.get_action_class(x), None)
            self.assertNotEqual(ros_loader.get_action_goal_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_feedback_instance(x), None)
            self.assertNotEqual(ros_loader.get_action_result_instance(x), None)
            self.assertTrue(x in ros_loader._loaded_actions)

    def test_packages_without_actions(self) -> None:
        no_msgs = ["roslib/A", "roslib/B", "roslib/C", "std_msgs/CuriousSrv"]
        for x in no_msgs:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_action_class, x)
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_goal_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_feedback_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_result_instance, x
            )

    def test_nonexistent_action_package_names(self) -> None:
        nonexistent = [
            "butler_srvs/SetTable",
            "money_srvs/WithdrawMoreMoney",
            "snoopdogg_actions/LayBackWithMyMindOnMyMoneyAndMyMoneyOnMyMind",
            "revenge_actions/PlotRevenge",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidModuleException, ros_loader.get_action_class, x)
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_goal_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_feedback_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidModuleException, ros_loader.get_action_result_instance, x
            )

    def test_nonexistent_action_class_names(self) -> None:
        nonexistent = [
            "control_msgs/ControlFusionReactor",
            "tf2_msgs/GetDualQuaternionRepresentation",
            "example_interfaces/DoNonexistentAction",
        ]
        for x in nonexistent:
            self.assertRaises(ros_loader.InvalidClassException, ros_loader.get_action_class, x)
            self.assertRaises(
                ros_loader.InvalidClassException, ros_loader.get_action_goal_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidClassException, ros_loader.get_action_feedback_instance, x
            )
            self.assertRaises(
                ros_loader.InvalidClassException, ros_loader.get_action_result_instance, x
            )

    def test_wrong_interface_kind(self) -> None:
        # The class loads, but is not the kind that was asked for.
        cases = [
            (ros_loader.get_message_instance, "std_srvs/srv/SetBool"),
            (ros_loader.get_message_instance, "tf2_msgs/action/LookupTransform"),
            (ros_loader.get_service_request_instance, "geometry_msgs/msg/Twist"),
            (ros_loader.get_service_response_instance, "tf2_msgs/action/LookupTransform"),
            (ros_loader.get_action_goal_instance, "std_srvs/srv/SetBool"),
            (ros_loader.get_action_feedback_instance, "geometry_msgs/msg/Twist"),
            (ros_loader.get_action_result_instance, "geometry_msgs/msg/Twist"),
        ]
        for getter, x in cases:
            with self.subTest(getter=getter.__name__, type=x):
                self.assertRaises(ros_loader.InvalidClassException, getter, x)

    def test_wrong_interface_kind_message(self) -> None:
        cases = [
            (ros_loader.get_message_class, "std_srvs/srv/SetBool", "message"),
            (ros_loader.get_service_class, "geometry_msgs/msg/Twist", "service"),
            (ros_loader.get_action_class, "std_srvs/srv/SetBool", "action"),
        ]
        for getter, x, kind in cases:
            with self.subTest(getter=getter.__name__, type=x):
                with self.assertRaises(ros_loader.InterfaceKindMismatchException) as cm:
                    getter(x)
                self.assertEqual(str(cm.exception), f"{x} is not a {kind}")


if __name__ == "__main__":
    unittest.main()
