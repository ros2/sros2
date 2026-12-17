# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    listener = Node(package='demo_nodes_py', executable='listener',
                    ros_arguments=['--enclave', '/secure_chatter/listener'])
    return LaunchDescription([
        Node(package='demo_nodes_py', executable='talker',
             ros_arguments=['--enclave', '/secure_chatter/talker']),
        listener,
        launch_testing.actions.ReadyToTest(),
    ]), {'listener': listener}


class TestSecureChatter(unittest.TestCase):

    def test_security_is_enabled(self):
        self.assertEqual(os.environ.get('ROS_SECURITY_ENABLE'), 'true')

    def test_listener_hears_talker(self, proc_output, listener):
        proc_output.assertWaitFor('I heard: [Hello World', process=listener,
                                  stream='stderr', timeout=15)
