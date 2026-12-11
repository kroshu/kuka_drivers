# Copyright 2026 KUKA Hungaria Kft.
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

import unittest
from pathlib import Path

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

ROBOT_MODEL = "kr6_r700_2"
CONTROLLER_IP = "192.0.2.1"


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    startup_launch = (
        Path(get_package_share_directory("kuka_eki_rsi_driver")) / "launch" / "startup.launch.py"
    )
    return launch.LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(startup_launch)),
                launch_arguments={
                    "mode": "hardware",
                    "robot_family": "agilus",
                    "robot_model": ROBOT_MODEL,
                    "controller_ip": CONTROLLER_IP,
                    "read_timeout_ms": "1000",
                    "lock_memory": "false",
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestEkiRsiPluginInitialization(unittest.TestCase):
    def test_legacy_xacro_plugin_initializes_without_configuring(self, proc_output):
        # The unmodified robot xacro must load the real plugin through the legacy ID.
        proc_output.assertWaitFor(
            f"[KukaEkiRsiHardwareInterface]: Controller IP: {CONTROLLER_IP}", timeout=15
        )
        proc_output.assertWaitFor(
            f"Successful initialization of hardware '{ROBOT_MODEL}'", timeout=5
        )
        proc_output.assertWaitFor(
            f"Setting component '{ROBOT_MODEL}' to 'unconfigured' state.", timeout=5
        )
