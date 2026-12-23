# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_gazebo.
#
#    sas_robot_driver_gazebo is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_gazebo is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_gazebo.  If not, see <https://www.gnu.org/licenses/>.
"""
Tests of the launch files, the nodes, the scenes and the Gazebo plugins of this package.

They run Gazebo without a window.
"""

import contextlib
import math
import os
import random
import re
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from dqrobotics import DQ, E_, j_, k_
from gz.math7 import Quaterniond
from gz.msgs10.pose_v_pb2 import Pose_V  # pyright: ignore[reportAttributeAccessIssue]
from gz.transport13 import Node as GazeboNode

from marinholab.sas.core.modeling import ActuationType, SerialManipulatorSimulatorFriendly
from sas_common import (
    ObjectClient,
    SimulatorClient,
    rclcpp_init,
    rclcpp_Node,
    rclcpp_shutdown,
    rclcpp_spin_some,
)
from sas_robot_driver import RobotDriverClient

# config.yaml has the name of a real robot, so nothing of this may reach other computers or programs.
DOMAINS = {str(i) for i in range(1, 102)} - {os.environ.get("ROS_DOMAIN_ID")}
os.environ["ROS_DOMAIN_ID"] = random.choice(sorted(DOMAINS))
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ["GZ_PARTITION"] = f"sas_robot_driver_gazebo_test_{os.getpid()}"
os.environ["GZ_IP"] = "127.0.0.1"

TIMEOUT = 60.0
PACKAGE = "sas_robot_driver_gazebo"
SDF = Path(get_package_share_directory(PACKAGE)) / "sdf"
EXECUTABLES = Path(get_package_prefix(PACKAGE)) / "lib" / PACKAGE
R820 = Path(__file__).parent / "r820.yaml"

# In place of the meshes that are not in this package. Gazebo does not load a scene when a file is missing.
TETRAHEDRON = "solid tetrahedron\n" + "".join(
    "facet normal 0 0 0\nouter loop\n" + "".join(f"vertex {vertex}\n" for vertex in facet) + "endloop\nendfacet\n"
    for facet in (("0 0 0", "0 .01 0", ".01 0 0"), ("0 0 0", ".01 0 0", "0 0 .01"),
                  ("0 0 0", "0 0 .01", "0 .01 0"), (".01 0 0", "0 .01 0", "0 0 .01"))
) + "endsolid tetrahedron\n"


class Program:
    """A program in its own process group, whose output is in a file."""

    def __init__(self, folder, *command):
        self.name = Path(command[0]).name + " " + " ".join(str(x) for x in command[1:])
        self.log = folder / f"{time.monotonic_ns()}.log"
        with self.log.open("w") as output:
            self.process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)

    def output(self):
        return self.log.read_text()

    def ctrl_c(self):
        """Press CTRL+C, and provide the exit code."""
        os.killpg(self.process.pid, signal.SIGINT)
        return self.process.wait(TIMEOUT)

    def kill(self):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(self.process.pid, signal.SIGKILL)
        self.process.wait()


@contextlib.contextmanager
def programs(folder):
    """Provide a function that starts a program. In the end, stop them all and show what they said."""
    started = []

    def start(*command):
        started.append(Program(folder, *command))
        return started[-1]

    try:
        yield start
    finally:
        for program in started:
            program.kill()
            print(f"=== {program.name}\n{program.output()}")


@pytest.fixture(scope="module")
def node():
    """Provide a node to talk to the nodes of the package."""
    rclcpp_init()
    yield rclcpp_Node("sas_robot_driver_gazebo_test")
    rclcpp_shutdown()


@pytest.fixture
def start(tmp_path):
    """Provide a function that starts a program that is stopped after the test."""
    with programs(tmp_path) as start:
        yield start


def wait_until(predicate, node=None, programs=()):
    """Wait for something that happens while the programs run."""
    deadline = time.monotonic() + TIMEOUT
    while not predicate():
        for program in programs:
            if program.process.poll() is not None:
                pytest.fail(f"It did not happen before the end of {program.name}\n{program.output()}")
        if time.monotonic() > deadline:
            pytest.fail("It did not happen.")
        if node is not None:
            rclcpp_spin_some(node)
        time.sleep(0.002)


class Poses:
    """The latest poses of an absolute pose publisher, as [x, y, z] and [w, x, y, z]."""

    def __init__(self, topic):
        self.poses = {}
        self.node = GazeboNode()
        assert self.node.subscribe(Pose_V, topic, self._callback)

    def _callback(self, message):
        self.poses = {
            pose.name: (np.array([pose.position.x, pose.position.y, pose.position.z]),
                        np.array([pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]))
            for pose in message.pose}


def start_scene(start, world, config_file=None, **arguments):
    """Start Gazebo and the launch files, and provide the programs of the latter."""
    start("gz", "sim", "-s", "-v", "2", SDF / f"{world}.sdf")
    config = [f"config_file:={config_file}"] if config_file else []
    return [start("ros2", "launch", PACKAGE, "robot_driver_server_launch.py", *config,
                  *(f"{argument}:={value}" for argument, value in arguments.items())),
            start("ros2", "launch", PACKAGE, "object_server_launch.py", *config),
            start("ros2", "launch", PACKAGE, "simulator_server_launch.py", *config)]


def test_examples(start):
    """The examples are alone with the nodes, because the driver stops when somebody else could move the robot too."""
    poses = Poses("/world/r820_world/absolute_pose/info")
    launches = start_scene(start, "r820_world", R820, name="r820_1")
    joints = start(EXECUTABLES / "joint_interface_example.py", "--ros-args", "-p", "robot_topic_name:=r820_1")
    objects = start(EXECUTABLES / "object_client_example.py", "--ros-args", "-p", "object_name:=frame_x")
    hand = "r820/r820_position_controller/r820/joint7_jointbody"
    wait_until(lambda: poses.poses, programs=launches)
    before = poses.poses
    for name in (hand, "frame_x"):
        wait_until(lambda name=name: np.abs(poses.poses[name][0] - before[name][0]).max() > 0.05, programs=launches)
    assert objects.process.wait(TIMEOUT) == 0
    assert "Statistics for the entire loop" in objects.output()
    joints.ctrl_c()
    assert "Interrupted by user" in joints.output()


@pytest.mark.parametrize("executable", ["sas_robot_driver_ros_gazebo_node", "sas_robot_driver_ros_gazebo.py"])
def test_ctrl_c_while_there_is_no_gazebo(start, executable):
    driver = start(EXECUTABLES / executable, "--ros-args", "-r", "__node:=r820_1",
                   "--params-file", R820)
    wait_until(lambda: "Initializing robot..." in driver.output())
    time.sleep(0.2)
    assert driver.process.poll() is None
    assert driver.ctrl_c() == 0
    assert "shutdown while waiting for joint states" in driver.output()


def test_view_of_the_window(start):
    """The simulator server waits for the window of Gazebo, and then sends it the pose of the camera."""
    server = start(EXECUTABLES / "sas_simulator_server_gazebo_node", "--ros-args", "-p", "service_name:=/world/w/control",
                   "-p", "gui_camera_pose:=[1.0, -2.0, 3.0, 0.1, 0.5, 2.0]")
    wait_until(lambda: "Autostarting" in server.output(), programs=[server])
    window = start(os.environ["FAKE_WINDOW"])
    wait_until(lambda: "Moved the Gazebo GUI's view" in server.output() and window.output(), programs=[server, window])
    pose = [float(x) for x in window.output().splitlines()[0].split()]
    orientation = Quaterniond(0.1, 0.5, 2.0)
    assert pose == pytest.approx(
        [1.0, -2.0, 3.0, orientation.w(), orientation.x(), orientation.y(), orientation.z()], abs=1e-9)
    assert server.ctrl_c() == 0


def test_plugins(start, tmp_path):
    """A turned model with another one inside, for the names and poses of the plugins."""
    world = tmp_path / "world.sdf"
    world.write_text("""<?xml version="1.0"?>
        <sdf version="1.11"><world name="w">
          <gravity>0 0 0</gravity>
          <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
          <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
          <plugin filename="ScopedSetPose" name="scoped_set_pose::ScopedSetPose"/>
          <plugin filename="AbsolutePosePublisher" name="absolute_pose_publisher::AbsolutePosePublisher">
            <topic>/poses</topic><publish_joints>true</publish_joints>
          </plugin>
          <model name="outer"><pose>0 2 0 0 0 1.5707963267948966</pose>
            <link name="base"/>
            <model name="inner"><pose>1 0 0 0 0 0</pose><link name="link"><pose>0 0 0.5 0 0 0</pose></link></model>
            <joint name="hinge" type="fixed"><parent>base</parent><child>inner::link</child></joint>
          </model>
        </world></sdf>""")
    poses = Poses("/poses")
    start("gz", "sim", "-s", "-r", world)
    wait_until(lambda: poses.poses)
    assert set(poses.poses) == {"outer", "outer/base", "outer/inner", "outer/inner/link", "outer/hinge"}
    turned = [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]
    for name, position in {"outer": [0, 2, 0], "outer/inner": [0, 3, 0], "outer/inner/link": [0, 3, 0.5]}.items():
        np.testing.assert_allclose(poses.poses[name][0], position, atol=1e-6)
        np.testing.assert_allclose(poses.poses[name][1], turned, atol=1e-6)

    def set_pose(name, x):
        # In another process: the Python binding of gz-transport 13.5 holds the GIL while it waits for the answer. The
        # callback of a pose that arrives before the answer needs the GIL too, and then the request always times out.
        return subprocess.check_output(
            ["gz", "service", "-s", "/world/w/set_pose_scoped", "--reqtype", "gz.msgs.Pose", "--reptype",
             "gz.msgs.Boolean", "--timeout", "10000", "--req", f'name: "{name}", position: {{x: {x}}}, orientation: {{w: 1}}'],
            stderr=subprocess.STDOUT, text=True, timeout=TIMEOUT).strip()

    for x, name in enumerate(["outer", "w/outer", "/w/outer", "w::outer"], start=1):
        assert set_pose(name, x) == "data: true"
        wait_until(lambda x=x: np.allclose(poses.poses["outer/inner/link"][0], [x + 1, 0, 0.5], atol=1e-6))
    assert set_pose("nothing", 0) == ""  # This is how the command shows false.


class Scene:
    """A robot in Gazebo, with the nodes that the launch files start and a client for each of them.

    The tests of the scenes are the last ones, because a scene stays for all of its tests.
    """

    def __init__(self, start, node, world, robot, **arguments):
        self.file = SDF / f"{world}.sdf"
        self.node = node
        self.launches = start_scene(start, world, **arguments)
        self.robot = RobotDriverClient(node, robot)
        self.object = ObjectClient(node, "frame_x")
        self.other_object = ObjectClient(node, "frame_xd")
        self.simulator = SimulatorClient(node, "sas_simulator_server_gazebo_node")
        self.poses = Poses(f"/world/{world}/absolute_pose/info")
        self.wait_until(lambda: self.robot.is_enabled() and self.simulator.is_enabled())
        self.wait_until(lambda: self.object.is_enabled() and self.other_object.is_enabled())

    def wait_until(self, predicate):
        wait_until(predicate, self.node, self.launches)

    def move_robot(self, target):
        """Send the target until the robot is there."""
        def there():
            self.robot.send_target_joint_positions(target)
            return np.abs(self.robot.get_joint_positions() - target).max() < 0.002

        self.wait_until(there)


@pytest.fixture(scope="module", params=["ur3e", "r820"])
def scene(request, node, tmp_path_factory):
    """Provide the scene of the default configuration, and one with the Python script instead of the C++ node."""
    meshes = tmp_path_factory.mktemp("meshes")
    folders = [Path(folder) for folder in os.environ["GZ_SIM_RESOURCE_PATH"].split(":") if folder]
    for sdf in SDF.glob("*.sdf"):
        for mesh in re.findall(r"<uri>model://(.*\.(?:dae|stl))</uri>", sdf.read_text()):
            if not any((folder / mesh).exists() for folder in [*folders, meshes]):
                (meshes / mesh).parent.mkdir(parents=True, exist_ok=True)
                (meshes / mesh).write_text(TETRAHEDRON)
    with pytest.MonkeyPatch.context() as environment, programs(tmp_path_factory.mktemp("logs")) as start:
        environment.setenv("GZ_SIM_RESOURCE_PATH", ":".join(str(folder) for folder in [*folders, meshes]))
        if request.param == "ur3e":
            yield Scene(start, node, "ur3e_world", "ur3e_1")
        else:
            yield Scene(start, node, "r820_world", "r820_1", config_file=R820, name="r820_1",
                        implementation="python")


def sdf2manipulator(scene):
    """Provide what the command prints for the scene, and the name of the model that it found."""
    output = subprocess.run([EXECUTABLES / "sdf2manipulator", scene.file, "--joint-limits"],
                            check=True, capture_output=True, text=True).stdout
    name = re.search(r"# loaded \d+ joints from (\S+)", output)
    assert name is not None, output
    return yaml.safe_load(output), name[1]


def test_joint_limits(scene):
    description, _ = sdf2manipulator(scene)
    lower, upper = scene.robot.get_joint_limits()
    np.testing.assert_allclose(lower, [float(x) for x in description["lower_q_limits"]], rtol=1e-5)
    np.testing.assert_allclose(upper, [float(x) for x in description["upper_q_limits"]], rtol=1e-5)


def test_robot_moves_to_its_target(scene):
    start = scene.robot.get_joint_positions()
    for target in (start + 0.2, start + 0.1 * (-1.0) ** np.arange(len(start))):
        scene.move_robot(target)


def test_kinematics_of_the_file_and_of_the_simulation(scene):
    """The last link has to be where the model that sdf2manipulator prints has it."""
    description, name = sdf2manipulator(scene)
    model = SerialManipulatorSimulatorFriendly(
        [DQ(x) for x in description["offsets_before"]], [DQ(x) for x in description["offsets_after"]],
        [getattr(ActuationType, x) for x in description["actuation_types"]])
    link = name.replace("::", "/") + "/" + description["link_names"][-1]
    scene.move_robot(np.array([0.3, -0.4, 0.5, -0.6, 0.7, -0.8, 0.9])[:len(description["joint_names"])])

    def same():
        pose = model.fkm(scene.robot.get_joint_positions())
        position, orientation = scene.poses.poses[link]
        return (np.abs(pose.translation().vec3() - position).max() < 1e-3
                and abs(pose.rotation().vec4() @ orientation) > 1 - 1e-6)

    scene.wait_until(same)


def test_object_moves_to_its_target(scene):
    other = scene.other_object.get_pose()
    rotation = math.cos(0.4) + k_ * math.sin(0.4)
    target = rotation + 0.5 * E_ * DQ([0.0, 1.0, 0.5, 0.25]) * rotation

    def there():
        scene.object.send_pose(target)
        return np.abs(scene.object.get_pose().vec8() - target.vec8()).max() < 1e-6

    scene.wait_until(there)
    assert np.abs(scene.other_object.get_pose().vec8() - other.vec8()).max() < 1e-6


def test_camera_looks_at_the_robot(scene):
    """The teleoperation of sas_ur_control_template maps the movements of the operator with this frame."""
    if scene.file.stem != "ur3e_world":
        pytest.skip("Only the scene of the teleoperation has a camera.")
    scene.wait_until(lambda: "frame_camera" in scene.poses.poses)
    position, orientation = scene.poses.poses["frame_camera"]
    r = DQ(orientation)
    np.testing.assert_allclose((r * j_ * r.conj()).vec3(), [0, 0, 1], atol=1e-6)
    to_the_robot = -position * [1, 1, 0]
    np.testing.assert_allclose((r * k_ * r.conj()).vec3(), to_the_robot / np.linalg.norm(to_the_robot), atol=1e-6)


def test_stop_and_start_the_simulation(scene):
    target = scene.robot.get_joint_positions() + 0.1
    assert scene.simulator.stop_simulation()
    time.sleep(0.5)
    rclcpp_spin_some(scene.node)
    stopped_at = scene.robot.get_joint_positions()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        scene.robot.send_target_joint_positions(target)
        rclcpp_spin_some(scene.node)
        time.sleep(0.01)
    assert np.abs(scene.robot.get_joint_positions() - stopped_at).max() < 1e-6

    assert scene.simulator.start_simulation()
    scene.move_robot(target)


def test_ctrl_c(scene):
    """The last test of a scene, because it stops the nodes."""
    for launch in scene.launches:
        launch.ctrl_c()
        assert "process has finished cleanly" in launch.output(), launch.output()
