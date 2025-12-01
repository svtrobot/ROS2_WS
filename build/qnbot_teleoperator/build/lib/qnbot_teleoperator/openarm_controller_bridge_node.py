#!/usr/bin/env python3
"""
OpenArm 控制桥接节点
====================

功能（方案2）：
- 订阅 retargeting 后的关节命令：
  * /left_arm/joint_command   (sensor_msgs/JointState)
  * /right_arm/joint_command  (sensor_msgs/JointState)
- 将 7 个关节位置转换并发布给 ros2_control ForwardCommandController：
  * /left_forward_position_controller/commands   (std_msgs/Float64MultiArray)
  * /right_forward_position_controller/commands  (std_msgs/Float64MultiArray)
- 将夹爪关节位置转换为 GripperCommand Action：
  * /left_gripper_controller/gripper_cmd   (control_msgs/action/GripperCommand)
  * /right_gripper_controller/gripper_cmd  (control_msgs/action/GripperCommand)

使用前提：
- 已根据 openarm_v10_bimanual_controllers.yaml 启动 controller_manager 以及
  left/right_forward_position_controller 与 left/right_gripper_controller。
- exo_retargeting_node 已经在发布 /left_arm/right_arm/joint_command。
"""

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from control_msgs.action import GripperCommand


class OpenArmControllerBridgeNode(Node):
    """将外骨骼 retargeting 之后的 JointState 转为 ros2_control 控制命令的桥接节点。"""

    def __init__(self) -> None:
        super().__init__("openarm_controller_bridge_node")

        # ---------------- 参数 ----------------
        # 订阅的关节命令话题（来自 exo_retargeting_node）
        self.declare_parameter("left_joint_command_topic", "/left_arm/joint_command")
        self.declare_parameter("right_joint_command_topic", "/right_arm/joint_command")

        # 发布给 forward_position_controller 的命令话题
        self.declare_parameter(
            "left_position_command_topic",
            "/left_forward_position_controller/commands",
        )
        self.declare_parameter(
            "right_position_command_topic",
            "/right_forward_position_controller/commands",
        )

        # 夹爪 Action 名称
        self.declare_parameter(
            "left_gripper_action_name",
            "/left_gripper_controller/gripper_cmd",
        )
        self.declare_parameter(
            "right_gripper_action_name",
            "/right_gripper_controller/gripper_cmd",
        )

        # 夹爪行程与力矩参数
        # 外骨骼 retargeting 输出的 gripper_position 为 0.0~1.0 的归一化值
        # 这里映射为物理开合距离 position[m] = gripper_position * gripper_max_opening
        self.declare_parameter("gripper_max_opening", 0.044)  # m，最大开合距离
        self.declare_parameter("gripper_max_effort", 10.0)  # N，最大力

        # 夹爪目标变化阈值，小于该变化则不发送新的 Action 目标，避免刷屏
        self.declare_parameter("gripper_position_epsilon", 1e-3)

        # 读取参数
        self.left_joint_command_topic = (
            self.get_parameter("left_joint_command_topic").value
        )
        self.right_joint_command_topic = (
            self.get_parameter("right_joint_command_topic").value
        )
        self.left_position_command_topic = (
            self.get_parameter("left_position_command_topic").value
        )
        self.right_position_command_topic = (
            self.get_parameter("right_position_command_topic").value
        )
        self.left_gripper_action_name = (
            self.get_parameter("left_gripper_action_name").value
        )
        self.right_gripper_action_name = (
            self.get_parameter("right_gripper_action_name").value
        )
        self.gripper_max_opening = float(
            self.get_parameter("gripper_max_opening").value
        )
        self.gripper_max_effort = float(
            self.get_parameter("gripper_max_effort").value
        )
        self.gripper_position_epsilon = float(
            self.get_parameter("gripper_position_epsilon").value
        )

        # ---------------- QoS 配置 ----------------
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---------------- 发布器 ----------------
        self.left_pos_pub = self.create_publisher(
            Float64MultiArray,
            self.left_position_command_topic,
            qos,
        )
        self.right_pos_pub = self.create_publisher(
            Float64MultiArray,
            self.right_position_command_topic,
            qos,
        )

        # ---------------- Action Client（夹爪） ----------------
        self.left_gripper_client: ActionClient = ActionClient(
            self,
            GripperCommand,
            self.left_gripper_action_name,
        )
        self.right_gripper_client: ActionClient = ActionClient(
            self,
            GripperCommand,
            self.right_gripper_action_name,
        )

        # 记录上一次发送的夹爪目标，避免重复发送
        self._last_left_gripper_target: Optional[float] = None
        self._last_right_gripper_target: Optional[float] = None

        # ---------------- 订阅器 ----------------
        self.left_joint_sub = self.create_subscription(
            JointState,
            self.left_joint_command_topic,
            self.left_joint_callback,
            qos,
        )
        self.right_joint_sub = self.create_subscription(
            JointState,
            self.right_joint_command_topic,
            self.right_joint_callback,
            qos,
        )

        self.get_logger().info("✅ OpenArm 控制桥接节点已启动")
        self.get_logger().info(
            f"   订阅左臂: {self.left_joint_command_topic}  → 发布: {self.left_position_command_topic}, action: {self.left_gripper_action_name}"
        )
        self.get_logger().info(
            f"   订阅右臂: {self.right_joint_command_topic} → 发布: {self.right_position_command_topic}, action: {self.right_gripper_action_name}"
        )
        self.get_logger().info(
            f"   夹爪参数: max_opening={self.gripper_max_opening:.4f} m, max_effort={self.gripper_max_effort:.1f} N"
        )

    # ------------------------------------------------------------------ #
    #  左臂处理
    # ------------------------------------------------------------------ #
    def left_joint_callback(self, msg: JointState) -> None:
        """处理左臂 JointState：转发 7 关节到 Float64MultiArray，并驱动左夹爪 Action。"""
        try:
            # 1. 处理 7 个关节位置 -> Float64MultiArray
            if len(msg.position) >= 7:
                positions = list(msg.position[:7])
                cmd_msg = Float64MultiArray()
                cmd_msg.data = [float(p) for p in positions]
                self.left_pos_pub.publish(cmd_msg)

            # 2. 处理夹爪（归一化 0~1 -> 物理位置）
            left_gripper_norm = self._extract_gripper_position(
                msg,
                joint_name="left_gripper_joint",
            )
            if left_gripper_norm is not None:
                self._handle_left_gripper(left_gripper_norm)

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"处理左臂 JointState 时出错: {exc}")

    def _handle_left_gripper(self, gripper_norm: float) -> None:
        """将左臂归一化夹爪值映射到 GripperCommand 目标并发送 Action。"""
        gripper_norm_clamped = max(0.0, min(1.0, float(gripper_norm)))
        target_pos = gripper_norm_clamped * self.gripper_max_opening

        # 若变化太小则不发送新的 goal
        if (
            self._last_left_gripper_target is not None
            and abs(target_pos - self._last_left_gripper_target)
            < self.gripper_position_epsilon
        ):
            return

        # Action server 尚未 ready，则跳过（只打印一次警告）
        if not self.left_gripper_client.server_is_ready():
            # 只在第一次失败时提示，避免刷屏
            if self._last_left_gripper_target is None:
                self.get_logger().warn(
                    "左夹爪 Action server 未就绪，暂不发送 GripperCommand 目标"
                )
            return

        goal = GripperCommand.Goal()
        goal.command.position = float(target_pos)
        goal.command.max_effort = float(self.gripper_max_effort)

        self._last_left_gripper_target = target_pos

        # 异步发送，不关心结果（纯开环位置命令）
        self.left_gripper_client.send_goal_async(goal)

    # ------------------------------------------------------------------ #
    #  右臂处理
    # ------------------------------------------------------------------ #
    def right_joint_callback(self, msg: JointState) -> None:
        """处理右臂 JointState：转发 7 关节到 Float64MultiArray，并驱动右夹爪 Action。"""
        try:
            # 1. 处理 7 个关节位置 -> Float64MultiArray
            if len(msg.position) >= 7:
                positions = list(msg.position[:7])
                cmd_msg = Float64MultiArray()
                cmd_msg.data = [float(p) for p in positions]
                self.right_pos_pub.publish(cmd_msg)

            # 2. 处理夹爪（归一化 0~1 -> 物理位置）
            right_gripper_norm = self._extract_gripper_position(
                msg,
                joint_name="right_gripper_joint",
            )
            if right_gripper_norm is not None:
                self._handle_right_gripper(right_gripper_norm)

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"处理右臂 JointState 时出错: {exc}")

    def _handle_right_gripper(self, gripper_norm: float) -> None:
        """将右臂归一化夹爪值映射到 GripperCommand 目标并发送 Action。"""
        gripper_norm_clamped = max(0.0, min(1.0, float(gripper_norm)))
        target_pos = gripper_norm_clamped * self.gripper_max_opening

        if (
            self._last_right_gripper_target is not None
            and abs(target_pos - self._last_right_gripper_target)
            < self.gripper_position_epsilon
        ):
            return

        if not self.right_gripper_client.server_is_ready():
            if self._last_right_gripper_target is None:
                self.get_logger().warn(
                    "右夹爪 Action server 未就绪，暂不发送 GripperCommand 目标"
                )
            return

        goal = GripperCommand.Goal()
        goal.command.position = float(target_pos)
        goal.command.max_effort = float(self.gripper_max_effort)

        self._last_right_gripper_target = target_pos

        self.right_gripper_client.send_goal_async(goal)

    # ------------------------------------------------------------------ #
    #  工具函数
    # ------------------------------------------------------------------ #
    @staticmethod
    def _extract_gripper_position(
        msg: JointState,
        joint_name: str,
    ) -> Optional[float]:
        """
        从 JointState 中提取夹爪归一化位置。

        优先按照关节名查找（exo_retargeting_node 中的约定为 left/right_gripper_joint），
        若找不到则尝试使用第 8 个 position（索引 7）作为兜底。
        """
        # 优先按名字查找
        if joint_name in msg.name:
            idx = msg.name.index(joint_name)
            if idx < len(msg.position):
                return float(msg.position[idx])

        # 兜底：若有第 8 个元素，视为夹爪归一化位置
        if len(msg.position) >= 8:
            return float(msg.position[7])

        return None


def main(args=None) -> None:
    rclpy.init(args=args)

    node = OpenArmControllerBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()


