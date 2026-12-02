# Copyright 2026 Intelligent Robotics Lab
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

"""
Two PlanSys2, blue and red, fight each other until one of them wins, in HDDL.

Klimax plans the orders of each round as tasks.
"""

import os
import re
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    battle = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('plansys2_combat_example'), 'launch',
                'duel.launch.yaml')),
        launch_arguments=[('rviz', 'false'), ('shutdown_at_end', 'true'), ('hddl', 'true'),
                          # Shots that end with a winner: with others, both sides may lose
                          # every robot that can capture or hit, and the battle never ends
                          ('seed', '3')])
    return launch.LaunchDescription([
        # A domain of its own: what another test left shutting down does not answer here
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(1 + os.getpid() % 100)),
        battle, launch_testing.actions.ReadyToTest()])


class TestBattle(unittest.TestCase):

    def test_the_battle_ends(self, proc_output):
        proc_output.assertWaitFor('THE BATTLE IS OVER', timeout=240, stream='stderr')
        # The controllers hear it from the arbiter: one has won, or it is a draw
        proc_output.assertWaitFor(
            re.compile(r'\] (VICTORY|DRAW) after'), timeout=30, stream='stderr')


@launch_testing.post_shutdown_test()
class TestBattleEnd(unittest.TestCase):

    def test_every_controller_knows_the_result(self, proc_output):
        lines = [line for process in proc_output.processes() for output in proc_output[process]
                 for line in output.text.decode().splitlines()]
        over = [line for line in lines if 'THE BATTLE IS OVER' in line]
        self.assertEqual(len(over), 1, over)
        if 'a draw' in over[0]:
            self.assertIn('] DRAW after', '\n'.join(lines))
            return
        winner = over[0].split()[-2]
        self.assertIn('[%s] VICTORY' % winner, '\n'.join(lines))

    def test_the_planner_was_klimax(self, proc_output):
        said = '\n'.join(output.text.decode() for process in proc_output.processes()
                         for output in proc_output[process])
        self.assertIn('HDDL mode', said)
        self.assertIn('KLIMAX of type plansys2/KlimaxPlanSolver', said)
