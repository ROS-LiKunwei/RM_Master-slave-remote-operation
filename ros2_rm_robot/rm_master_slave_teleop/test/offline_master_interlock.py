"""只启动 C++ 主臂适配器。用隔离话题模拟两端，验证断流、故障与人工复位。"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger


def main():
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "187":
        raise RuntimeError("Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187")
    config = Path(sys.argv[1]).resolve(strict=True)
    package = "rm_master_slave_teleop"
    binary = Path(get_package_prefix(package)) / "lib" / package / "rm_physical_master"
    rclpy.init(args=[])
    node = rclpy.create_node("offline_interlock")
    remaps = []

    def isolated(topic):
        name = f"/offline_{os.getpid()}{topic}"
        remaps.extend(["-r", topic + ":=" + name])
        return name

    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    master = node.create_publisher(JointState, isolated("/master/validated_joint_states"), 1)
    fault = node.create_publisher(Bool, isolated("/master/fault_latched"), 1)
    slave = node.create_publisher(JointState, isolated("/joint_states"), 1)
    lock = node.create_publisher(Bool, isolated("/rm_teleop/hardware_enabled"), retained)
    enable = node.create_client(SetBool, isolated("/rm_teleop/set_physical_master_enabled"))
    reset = node.create_client(Trigger, isolated("/rm_teleop/reset_master_fault"))
    positions = [0.] * 6
    goals = []
    states = []
    status = []

    def follow(msg):
        positions[:] = msg.data

    node.create_subscription(Float64MultiArray, isolated("/master_position_controller/commands"), follow, 10)
    node.create_subscription(JointState, isolated("/rm_teleop/master/target"), goals.append, 10)
    node.create_subscription(Bool, isolated("/rm_teleop/physical_master/fault_latched"), states.append, retained)
    node.create_subscription(String, isolated("/rm_teleop/physical_master/status"), status.append, retained)
    isolated("/rm_teleop/physical_master/ready")
    proc = subprocess.Popen([str(binary), "--ros-args", "--params-file", str(config),
                             "-p", "sync_only:=false", *remaps])
    heartbeat = None

    def wait(condition):
        deadline = time.monotonic() + 8
        while not condition():
            assert proc.poll() is None and time.monotonic() < deadline, status[-2:]
            lock.publish(Bool(data=False))
            if heartbeat is not None:
                fault.publish(Bool(data=heartbeat))
            master.publish(JointState(name=[f"link{i}_joint" for i in range(1, 7)], position=positions))
            slave.publish(JointState(name=[f"joint{i}" for i in range(1, 7)], position=[0.] * 6))
            for _ in range(4):
                rclpy.spin_once(node, timeout_sec=.002)
            time.sleep(.003)

    def call(client, request):
        result = client.call_async(request)
        wait(result.done)
        return result.result().success

    try:
        wait(lambda: enable.service_is_ready() and states and master.get_subscription_count())
        start = SetBool.Request(data=True)
        assert not call(enable, start)
        heartbeat = False
        deadline = time.monotonic() + .4
        wait(lambda: time.monotonic() > deadline)
        assert call(enable, start)
        wait(lambda: goals)
        heartbeat = None  # 保持有效位置流，仅停心跳
        wait(lambda: states[-1].data)
        assert not call(reset, Trigger.Request())
        heartbeat = False
        deadline = time.monotonic() + .7
        count = len(goals)
        wait(lambda: time.monotonic() > deadline)
        assert len(goals) == count and not call(enable, start)
        assert call(reset, Trigger.Request())
        wait(lambda: not states[-1].data)
        assert len(goals) == count
        assert call(enable, start)
        heartbeat = True  # 对齐过程中收到主动故障
        wait(lambda: states[-1].data)
        assert len(goals) == count
        print("PASS master interlock")
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
