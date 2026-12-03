from ctypes import c_float
from unittest.mock import Mock, patch

import pytest
from rclpy.node import Node
from std_msgs.msg import Float32

from franka_gripper_manager.franka_gripper_client import GripperClient


def make_client(force):
    # Exercise startup and callbacks without creating ROS endpoints or homing hardware.
    with patch.object(Node, '__init__', return_value=None), \
            patch.object(Node, 'declare_parameter'), patch.object(Node, 'get_logger'), \
            patch.object(Node, 'get_parameter') as parameter, \
            patch.object(Node, 'create_subscription'), \
            patch.object(GripperClient, '_home_gripper'), \
            patch.object(GripperClient, '_get_max_gripper_width',
                         lambda client, _: setattr(client, '_max_width', 0.08)), \
            patch('franka_gripper_manager.franka_gripper_client.ActionClient',
                  side_effect=lambda *args: Mock()):
        parameter.return_value.value = force
        client = GripperClient()
        client.get_logger = Mock()
        return client


def trigger(client, value):
    client._gripper_command_callback(Float32(data=c_float(value).value))


@pytest.mark.parametrize('close,opened', [(0.10, 0.95), (0.09999999, 0.9500001)])
def test_binary_gripper(close, opened):
    client = make_client(30.0)
    for value in (1.0, 0.5, 0.10000001):
        trigger(client, value)
    client._grasp_client.send_goal_async.assert_not_called()
    for value in (close, close, 0.5, 0.9499999):
        trigger(client, value)
    client._get_result_callback(Mock())
    client._action_client.send_goal_async.assert_not_called()
    goal, = client._grasp_client.send_goal_async.call_args.args
    assert (goal.force, goal.speed) == (30.0, 0.05)
    assert (goal.width, goal.epsilon.inner, goal.epsilon.outer) == (0.04,) * 3
    trigger(client, opened)
    trigger(client, opened)
    # While opening, the last crossed endpoint wins even after returning to midstroke.
    for value in (close, opened, close, 0.5):
        trigger(client, value)
    client._grasp_client.send_goal_async.assert_called_once()
    client._get_result_callback(Mock())
    assert client._grasp_client.send_goal_async.call_count == 2
    client._action_client.send_goal_async.assert_called_once()
    goal, = client._action_client.send_goal_async.call_args.args
    assert (goal.width, goal.speed) == (0.08, 0.05)


def test_continuous_move_without_grasp_force():
    client = make_client(0.0)
    trigger(client, 0.5)
    trigger(client, 0.75)
    client._get_result_callback(Mock())
    client._action_client.send_goal_async.assert_called_once()
    goal, = client._action_client.send_goal_async.call_args.args
    assert (goal.width, goal.speed) == (0.04, 1.0)
