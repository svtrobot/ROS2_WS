#!/usr/bin/env python3
"""
外骨骼数据重定向节点（Exo Retargeting Node）
从 WebSocket 外骨骼数据进行重定向映射到目标机器人关节

功能特点：
1. 订阅 /exo/joint_command 话题（16个关节数据）
2. 通过配置化方式映射到目标机器人的关节
3. 支持多种机器人适配
4. 进程内优化，减少内存复制
5. 实时retargeting变换

数据流：
/exo/joint_command (16关节) -> retargeting -> /target_robot/joint_command (7+7关节)

配置化设计：
- 源关节名称映射
- 目标关节名称映射  
- retargeting参数配置
- 发布话题配置
"""

import numpy as np
from typing import Dict, List, Optional, Tuple
import yaml
import os
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

import tf2_ros
from tf2_ros import TransformListener, Buffer
from tf2_ros import TransformBroadcaster
import tf_transformations

from sensor_msgs.msg import JointState
from std_msgs.msg import Header


class ExoRetargetingNode(Node):
    """
    外骨骼重定向节点
    
    功能：
    - 订阅外骨骼关节数据 /exo/joint_command
    - 通过retargeting算法映射到目标机器人关节
    - 发布到目标机器人控制话题
    
    配置化设计：
    - 支持多种目标机器人
    - 关节名称映射配置
    - retargeting参数配置
    """
    
    def __init__(self):
        super().__init__('exo_retargeting_node')
        
        # 参数声明 - 只保留最基本的参数
        self.declare_parameter('robot_type', 'OpenArm')
        self.declare_parameter('enable_left_arm_retargeting', True)
        self.declare_parameter('enable_right_arm_retargeting', True)
        
        # 获取参数
        self.robot_type = self.get_parameter('robot_type').value
        self.enable_left_arm_retargeting = self.get_parameter('enable_left_arm_retargeting').value
        self.enable_right_arm_retargeting = self.get_parameter('enable_right_arm_retargeting').value
        
        # 根据机器人类型自动构造配置文件路径
        self._setup_config_file_path()
        
        # 加载配置 - 话题配置也在这里获取
        self.load_retargeting_config()
        
        # 在配置加载完成后创建ROS通信
        self._setup_ros_communication()
        
        # 初始化TF相关组件（用于获取外骨骼link2朝向）
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 状态变量
        self.last_exo_data = None
        self.retargeting_stats = {
            'total_received': 0,
            'total_published_left': 0,
            'total_published_right': 0,
            'retargeting_errors': 0,
            'last_process_time': 0.0,
        }
        # 记录上一次肩关节(pitch, roll)解析解，用于连续性分支选择，消除小扰动下的大跳变
        self._last_shoulder_solution = {
            'left_arm': None,
            'right_arm': None,
        }
        
        self.get_logger().info(
            f'外骨骼重定向节点已启动'
            f'\n  目标机器人: {self.robot_info["name"]} ({self.robot_info["description"]})'
            f'\n  配置文件: {self.config_file_path}'
            f'\n  外骨骼数据话题: {self.exo_joint_topic}'
            f'\n  左臂目标话题: {self.target_left_arm_topic} ({"启用" if self.enable_left_arm_retargeting else "禁用"})'
            f'\n  右臂目标话题: {self.target_right_arm_topic} ({"启用" if self.enable_right_arm_retargeting else "禁用"})'
            f'\n  📡 等待外骨骼数据...'
        )
    
    def _setup_config_file_path(self):
        """根据机器人类型自动设置配置文件路径"""
        from ament_index_python.packages import get_package_share_directory
        
        try:
            # 获取包路径
            package_dir = get_package_share_directory('qnbot_teleoperator')
            config_dir = os.path.join(package_dir, 'config')
            
            # 构造配置文件名：retargeting_{robot_type}.yaml
            config_filename = f'retargeting_{self.robot_type}.yaml'
            self.config_file_path = os.path.join(config_dir, config_filename)
            
            self.get_logger().info(f'🔧 自动设置配置文件路径: {self.config_file_path}')
            
        except Exception as e:
            # 如果获取包路径失败，尝试相对路径
            current_dir = os.path.dirname(os.path.dirname(__file__))
            config_dir = os.path.join(current_dir, 'config')
            config_filename = f'retargeting_{self.robot_type}.yaml'
            self.config_file_path = os.path.join(config_dir, config_filename)
            
            self.get_logger().warn(f'⚠️ 使用相对路径配置文件: {self.config_file_path}')
    
    def load_retargeting_config(self):
        """加载重定向配置 - 完全从YAML配置文件加载"""
        if not os.path.exists(self.config_file_path):
            raise FileNotFoundError(f"配置文件不存在: {self.config_file_path}")
        
        try:
            # 加载YAML配置文件
            with open(self.config_file_path, 'r', encoding='utf-8') as f:
                self.current_robot_config = yaml.safe_load(f)
                
            if not self.current_robot_config:
                raise ValueError("配置文件为空或格式错误")
                
            self.get_logger().info(f'✅ 已从YAML文件加载配置: {self.config_file_path}')
            
            # 验证配置完整性
            self._validate_robot_config()
            
            # 加载机器人信息
            self._load_robot_info()
            
            # 从YAML配置中获取话题配置
            self._load_topic_config()
            
            self.get_logger().info(f'✅ 成功加载 {self.robot_info["name"]} 机器人配置')
            
        except Exception as e:
            self.get_logger().error(f'加载配置文件失败: {e}')
            raise
    
    def _validate_robot_config(self):
        """验证机器人配置的完整性"""
        required_keys = ['robot_info', 'topics', 'exo_joint_mapping', 'target_joint_mapping', 'retargeting_params']
        
        for key in required_keys:
            if key not in self.current_robot_config:
                raise ValueError(f'配置文件缺少必需的配置项: {key}')
        
        # 验证机器人信息
        robot_info = self.current_robot_config['robot_info']
        required_info = ['name', 'description']
        for info in required_info:
            if info not in robot_info:
                raise ValueError(f'robot_info 缺少必需信息: {info}')
        
        # 验证话题配置
        topics = self.current_robot_config['topics']
        required_topics = ['exo_joint_topic', 'target_left_arm_topic', 'target_right_arm_topic']
        for topic in required_topics:
            if topic not in topics:
                raise ValueError(f'topics 配置缺少必需的话题: {topic}')
        
        # 验证外骨骼关节映射
        exo_mapping = self.current_robot_config['exo_joint_mapping']
        if 'left_arm' not in exo_mapping or 'right_arm' not in exo_mapping:
            raise ValueError('exo_joint_mapping 必须包含 left_arm 和 right_arm 配置')
        
        # 验证目标机器人关节映射
        target_mapping = self.current_robot_config['target_joint_mapping']
        if 'left_arm' not in target_mapping or 'right_arm' not in target_mapping:
            raise ValueError('target_joint_mapping 必须包含 left_arm 和 right_arm 配置')
        
        # 验证retargeting参数
        params = self.current_robot_config['retargeting_params']
        required_params = ['scaling_factors', 'offset_angles', 'joint_limits']
        for param in required_params:
            if param not in params:
                raise ValueError(f'retargeting_params 缺少必需参数: {param}')

        # 允许 offset_angles 为长度为7的列表或包含左右臂的字典
        offset_cfg = params['offset_angles']
        if isinstance(offset_cfg, dict):
            for side in ['left_arm', 'right_arm']:
                if side not in offset_cfg:
                    raise ValueError('retargeting_params.offset_angles 需要包含 left_arm 和 right_arm')
                if not isinstance(offset_cfg[side], list) or len(offset_cfg[side]) != 7:
                    raise ValueError('retargeting_params.offset_angles 每个手臂需要7个偏移角')
        elif not isinstance(offset_cfg, list) or len(offset_cfg) != 7:
            raise ValueError('retargeting_params.offset_angles 需要为长度为7的列表，或包含 left_arm/right_arm 的字典')

        # 允许 scaling_factors 为长度为7的列表或包含左右臂的字典
        scaling_cfg = params['scaling_factors']
        if isinstance(scaling_cfg, dict):
            for side in ['left_arm', 'right_arm']:
                if side not in scaling_cfg:
                    raise ValueError('retargeting_params.scaling_factors 需要包含 left_arm 和 right_arm')
                if not isinstance(scaling_cfg[side], list) or len(scaling_cfg[side]) != 7:
                    raise ValueError('retargeting_params.scaling_factors 每个手臂需要7个缩放因子')
        elif not isinstance(scaling_cfg, list) or len(scaling_cfg) != 7:
            raise ValueError('retargeting_params.scaling_factors 需要为长度为7的列表，或包含 left_arm/right_arm 的字典')

        # 独立左右臂限位
        joint_limits_cfg = params['joint_limits']
        if not isinstance(joint_limits_cfg, dict):
            raise ValueError('retargeting_params.joint_limits 必须为字典格式')
        for side in ['left_arm', 'right_arm']:
            if side not in joint_limits_cfg:
                raise ValueError(f'retargeting_params.joint_limits 必须包含 {side}')
            arm_limits = joint_limits_cfg[side]
            if 'lower' not in arm_limits or 'upper' not in arm_limits:
                raise ValueError(f'retargeting_params.joint_limits.{side} 需要包含 lower 和 upper')
            if not isinstance(arm_limits['lower'], list) or len(arm_limits['lower']) != 7:
                raise ValueError(f'retargeting_params.joint_limits.{side}.lower 需要为长度为7的列表')
            if not isinstance(arm_limits['upper'], list) or len(arm_limits['upper']) != 7:
                raise ValueError(f'retargeting_params.joint_limits.{side}.upper 需要为长度为7的列表')
        
        self.get_logger().info('✅ 配置文件验证通过')
    
    def _load_robot_info(self):
        """加载机器人基本信息"""
        self.robot_info = self.current_robot_config['robot_info']
        
        self.get_logger().info(f'🤖 机器人信息:')
        self.get_logger().info(f'   名称: {self.robot_info["name"]}')
        self.get_logger().info(f'   描述: {self.robot_info["description"]}')
        if 'manufacturer' in self.robot_info:
            self.get_logger().info(f'   制造商: {self.robot_info["manufacturer"]}')
        if 'version' in self.robot_info:
            self.get_logger().info(f'   版本: {self.robot_info["version"]}')
    
    def _load_topic_config(self):
        """从YAML配置加载话题配置"""
        topics_config = self.current_robot_config['topics']
        
        # 从YAML配置获取话题名称
        self.exo_joint_topic = topics_config['exo_joint_topic']
        self.target_left_arm_topic = topics_config['target_left_arm_topic']
        self.target_right_arm_topic = topics_config['target_right_arm_topic']
        
        # 可选话题
        self.status_topic = topics_config.get('status_topic', '/exo_retargeting/status')
        
        self.get_logger().info(f'📡 话题配置加载完成:')
        self.get_logger().info(f'   订阅: {self.exo_joint_topic}')
        self.get_logger().info(f'   发布左臂: {self.target_left_arm_topic}')
        self.get_logger().info(f'   发布右臂: {self.target_right_arm_topic}')
        self.get_logger().info(f'   状态话题: {self.status_topic}')
    
    def _setup_ros_communication(self):
        """创建ROS订阅器和发布器"""
        # 创建回调组（进程内优化）
        self.callback_group = ReentrantCallbackGroup()
        
        # 创建订阅器（进程内优化，减少内存复制）
        self.exo_joint_sub = self.create_subscription(
            JointState,
            self.exo_joint_topic,
            self.exo_joint_callback,
            10,
            callback_group=self.callback_group
        )
        
        # 创建发布器
        if self.enable_left_arm_retargeting:
            self.left_arm_pub = self.create_publisher(
                JointState,
                self.target_left_arm_topic,
                10
            )
        
        if self.enable_right_arm_retargeting:
            self.right_arm_pub = self.create_publisher(
                JointState,
                self.target_right_arm_topic,
                10
            )
        
        # 可选：创建状态发布器
        self.status_pub = self.create_publisher(
            JointState,  # 可以后续改为自定义消息
            self.status_topic,
            10
        )
        
        self.get_logger().info('✅ ROS通信设置完成')
    
    def exo_joint_callback(self, msg: JointState):
        """处理外骨骼关节数据回调（进程内优化版本）"""
        try:
            # 更新统计信息
            self.retargeting_stats['total_received'] += 1
            
            # 存储最新数据（避免内存复制，直接引用）
            self.last_exo_data = msg
            
            # 立即进行retargeting处理
            self.process_retargeting(msg)
            
            # 定期输出统计信息（降低频率）
            if self.retargeting_stats['total_received'] % 2000 == 0:
                self.get_logger().info(
                    f'重定向统计 - 接收: {self.retargeting_stats["total_received"]}, '
                    f'左臂发布: {self.retargeting_stats["total_published_left"]}, '
                    f'右臂发布: {self.retargeting_stats["total_published_right"]}, '
                    f'错误: {self.retargeting_stats["retargeting_errors"]}'
                )
        
        except Exception as e:
            self.retargeting_stats['retargeting_errors'] += 1
            self.get_logger().error(f'处理外骨骼数据失败: {e}')
    
    def process_retargeting(self, exo_msg: JointState):
        """处理retargeting变换"""
        try:
            start_time = self.get_clock().now().nanoseconds
            
            # 提取外骨骼关节位置数据并处理不同长度的情况
            exo_positions = list(exo_msg.position)
            if len(exo_positions) == 14:
                # 如果是14个关节，补全后面两个为0.0
                exo_positions.extend([0.0, 0.0])
                if self.retargeting_stats['total_received'] % 1000 == 1:  # 偶尔提示一次，避免日志过多
                    self.get_logger().info('收到14个关节数据，已自动补全为16个（后两个设为0.0）')
            elif len(exo_positions) == 16:
                # 16个关节数据，直接使用
                pass
            else:
                # 除了14和16之外的其他长度都是错误
                self.get_logger().warn(f'外骨骼关节数量错误，期望14或16个关节，收到{len(exo_positions)}个，跳过处理')
                return
            
            # 进行左臂retargeting
            if self.enable_left_arm_retargeting:
                left_arm_result = self.retarget_left_arm(exo_positions)
                if left_arm_result is not None:
                    left_arm_joints, left_gripper_position = left_arm_result
                    self.publish_left_arm_command(left_arm_joints, left_gripper_position, exo_msg.header.stamp)
                    self.retargeting_stats['total_published_left'] += 1
            
            # 进行右臂retargeting
            if self.enable_right_arm_retargeting:
                right_arm_result = self.retarget_right_arm(exo_positions)
                if right_arm_result is not None:
                    right_arm_joints, right_gripper_position = right_arm_result
                    self.publish_right_arm_command(right_arm_joints, right_gripper_position, exo_msg.header.stamp)
                    self.retargeting_stats['total_published_right'] += 1
            
            # 更新处理时间统计
            end_time = self.get_clock().now().nanoseconds
            self.retargeting_stats['last_process_time'] = (end_time - start_time) / 1e6  # ms
            
        except Exception as e:
            self.retargeting_stats['retargeting_errors'] += 1
            self.get_logger().error(f'Retargeting处理失败: {e}')
    
    def retarget_left_arm(self, exo_positions: List[float]) -> Optional[Tuple[List[float], float]]:
        """
        左臂数据提取层 - 负责从16个外骨骼关节中提取左臂7个关节数据和夹爪数据
        
        Args:
            exo_positions: 外骨骼16个关节位置
            
        Returns:
            (变换后的7个左臂关节位置, 夹爪开合程度)，失败返回None
        """
        try:
            # 获取配置的关节索引映射
            left_arm_config = self.current_robot_config['exo_joint_mapping']['left_arm']
            left_arm_indices = left_arm_config['indices']
            
            # 提取左臂7个关节数据
            exo_left_arm = [exo_positions[i] for i in left_arm_indices]
            
            # 提取左臂夹爪数据（从triggers中获取）
            triggers_config = self.current_robot_config['exo_joint_mapping']['triggers']
            left_trigger_index = triggers_config['indices'][0]  # 左扳机索引14
            left_gripper_raw = exo_positions[left_trigger_index] if left_trigger_index < len(exo_positions) else 0.0
            
            # 将扳机数据转换为夹爪开合程度（0.0-1.0）
            # 扳机数据范围是0到0.067，对应完全夹紧到完全松开
            # 转换为标准的0.0-1.0范围（0.0=完全夹紧，1.0=完全松开）
            left_gripper_position = max(0.0, min(1.0, left_gripper_raw / 0.067))
            
            # 每1000次处理输出一次夹爪调试信息
            if self.retargeting_stats['total_received'] % 1000 == 1:
                self.get_logger().info(
                    f'左臂夹爪数据转换: 原始扳机值={left_gripper_raw:.4f} -> 夹爪位置={left_gripper_position:.3f}'
                )
            
            # 调用算法层进行retargeting变换
            retargeted_joints = self.apply_retargeting_transform(exo_left_arm, 'left_arm')
            
            return retargeted_joints, left_gripper_position
            
        except Exception as e:
            self.get_logger().error(f'左臂数据提取失败: {e}')
            return None
    
    def retarget_right_arm(self, exo_positions: List[float]) -> Optional[Tuple[List[float], float]]:
        """
        右臂数据提取层 - 负责从16个外骨骼关节中提取右臂7个关节数据和夹爪数据
        
        Args:
            exo_positions: 外骨骼16个关节位置
            
        Returns:
            (变换后的7个右臂关节位置, 夹爪开合程度)，失败返回None
        """
        try:
            # 获取配置的关节索引映射
            right_arm_config = self.current_robot_config['exo_joint_mapping']['right_arm']
            right_arm_indices = right_arm_config['indices']
            
            # 提取右臂7个关节数据
            exo_right_arm = [exo_positions[i] for i in right_arm_indices]
            
            # 提取右臂夹爪数据（从triggers中获取）
            triggers_config = self.current_robot_config['exo_joint_mapping']['triggers']
            right_trigger_index = triggers_config['indices'][1]  # 右扳机索引15
            right_gripper_raw = exo_positions[right_trigger_index] if right_trigger_index < len(exo_positions) else 0.0
            
            # 将扳机数据转换为夹爪开合程度（0.0-1.0）
            # 扳机数据范围是0到0.067，对应完全夹紧到完全松开
            # 转换为标准的0.0-1.0范围（0.0=完全夹紧，1.0=完全松开）
            right_gripper_position = max(0.0, min(1.0, right_gripper_raw / 0.067))
            
            # 每1000次处理输出一次夹爪调试信息
            if self.retargeting_stats['total_received'] % 1000 == 1:
                self.get_logger().info(
                    f'右臂夹爪数据转换: 原始扳机值={right_gripper_raw:.4f} -> 夹爪位置={right_gripper_position:.3f}'
                )
            
            # 调用算法层进行retargeting变换
            retargeted_joints = self.apply_retargeting_transform(exo_right_arm, 'right_arm')
            
            return retargeted_joints, right_gripper_position
            
        except Exception as e:
            self.get_logger().error(f'右臂数据提取失败: {e}')
            return None
    
    def apply_retargeting_transform(self, joint_angles: List[float], arm_side: str) -> List[float]:
        """
        核心retargeting算法层 - 实现外骨骼到目标机器人的关节映射变换
        
        OpenArm处理：
        - 所有关节统一使用缩放和偏移映射
        
        支持新的左右臂分离配置格式：
        - scaling_factors.left_arm/right_arm: 左右臂专用缩放因子
        - offset_angles.left_arm/right_arm: 左右臂专用偏移角度
        - joint_limits.left_arm/right_arm: 左右臂专用关节限位
        - 向后兼容旧的统一配置格式
        
        Args:
            joint_angles: 输入关节角度（7个）
            arm_side: 'left_arm' 或 'right_arm'
            
        Returns:
            变换后的关节角度（7个）
        """
        # 复制输入角度以避免修改原始数据
        retargeted = list(joint_angles)
        
        # 所有关节统一处理
        start_idx = 0
        
        # 应用传统的retargeting逻辑
        params = self.current_robot_config['retargeting_params']
        
        # 获取缩放因子 - 支持左右臂分离配置
        scaling_cfg = params['scaling_factors']
        if isinstance(scaling_cfg, dict):
            scaling_factors = scaling_cfg.get(arm_side, [1.0] * 7)
        else:
            scaling_factors = scaling_cfg
            
        # 获取偏移角度 - 支持左右臂分离配置
        offset_cfg = params['offset_angles']
        if isinstance(offset_cfg, dict):
            offset_angles = offset_cfg.get(arm_side, [0.0] * 7)
        else:
            offset_angles = offset_cfg
            
        joint_limits = params['joint_limits']
        
        # 处理关节（从start_idx开始）
        for i in range(start_idx, 7):
            # 应用缩放和偏移
            transformed_angle = retargeted[i] * scaling_factors[i] + offset_angles[i]
            
            # 应用关节限位 - 支持新的左右臂分离结构
            if arm_side in joint_limits:
                # 新格式：joint_limits分别为left_arm和right_arm
                arm_limits = joint_limits[arm_side]
                lower_limit = arm_limits['lower'][i]
                upper_limit = arm_limits['upper'][i]
            else:
                raise RuntimeError("joint_limits 配置格式错误：未找到对应的左右臂分离结构，请检查配置文件。")
            
            clamped_angle = np.clip(transformed_angle, lower_limit, upper_limit)
            retargeted[i] = float(clamped_angle)
        
        return retargeted
    
    def publish_left_arm_command(self, joint_positions: List[float], gripper_position: float, timestamp):
        """
        获取机器人在 `*_upper_arm_roll_link` 坐标系下，指向 `*_upper_arm_yaw_link` 的关节轴方向（单位向量）。
        数据来自 URDF：`*_shoulder_yaw_joint` 的 origin rpy 与 axis。
        左臂: rpy="-0.52348 0 0", axis="0 0 1"
        右臂: rpy="+0.52348 0 0", axis="0 0 1"
        """
        if arm_side == 'left_arm':
            rpy = [-0.52348, 0.0, 0.0]
        else:
            rpy = [0.52348, 0.0, 0.0]
        R = tf_transformations.euler_matrix(rpy[0], rpy[1], rpy[2], 'sxyz')[:3, :3]
        axis_local = R @ np.array([0.0, 0.0, 1.0])
        # 归一化
        n = np.linalg.norm(axis_local)
        if n < 1e-9:
            return np.array([0.0, 0.0, 1.0])
        return axis_local / n

    def get_robot_yaw_fixed_offset_matrix(self, arm_side: str) -> np.ndarray:
        """
        获取 yaw 关节的固定偏移矩阵（URDF中 *_shoulder_yaw_joint 的 origin rpy）
        左臂: rpy="-0.52348 0 0"，右臂: rpy="+0.52348 0 0"
        """
        if arm_side == 'left_arm':
            rpy = [-0.52348, 0.0, 0.0]
        else:
            rpy = [0.52348, 0.0, 0.0]
        return tf_transformations.euler_matrix(rpy[0], rpy[1], rpy[2], 'sxyz')[:3, :3]

    def solve_shoulder_joints_analytical(self, target_rotation: np.ndarray, arm_side: str) -> Tuple[float, float]:
        """
        解析求解机械臂肩关节角度，使 `*_upper_arm_roll_link -> *_upper_arm_yaw_link` 的轴与外骨骼
        `exo_*_link2 -> exo_*_link3` 的轴对齐。
        
        机械臂关节序列：
        1. shoulder_pitch_joint (绕Y轴旋转)
        2. shoulder_roll_joint (绕X轴旋转)
        
        Args:
            target_rotation: 目标旋转矩阵 (3x3)
            arm_side: 'left_arm' 或 'right_arm'
            
        Returns:
            (shoulder_pitch_angle, shoulder_roll_angle) 关节角度（弧度）
        """
        try:
            # 固定偏移
            R_fixed = self.get_robot_shoulder_fixed_offset_matrix(arm_side)

            # 机器人局部要对齐的轴（在 upper_arm_roll_link 坐标系）
            v0 = self.get_robot_yaw_axis_in_roll_link(arm_side)  # 单位向量

            # 外骨骼目标轴：exo_link2 -> exo_link3 的关节轴（在 exo_link2 坐标系为 [0,0,-1]）
            t_world = target_rotation @ np.array([0.0, 0.0, -1.0])  # torso坐标系

            # 去掉固定偏移，将目标轴变换到关节链前（Ry·Rx）的坐标系下
            t_goal = np.linalg.inv(R_fixed) @ t_world

            # 归一化
            nv0 = np.linalg.norm(v0)
            ntg = np.linalg.norm(t_goal)
            if nv0 < 1e-9 or ntg < 1e-9:
                raise ValueError('轴向量范数过小')
            v0 = v0 / nv0
            t_goal = t_goal / ntg

            vx, vy, vz = float(v0[0]), float(v0[1]), float(v0[2])
            tx, ty, tz = float(t_goal[0]), float(t_goal[1]), float(t_goal[2])

            # 第一步：依据 y 分量求解 roll（与之前Z轴特例一致的通用化）
            a, b = vy, vz
            U = math.hypot(a, b)
            if U < 1e-9:
                # v0 与 X 轴平行，roll 对对齐无影响，置0
                roll_candidates = [0.0]
            else:
                # cos(r - phi) = ty / U，其中 phi = atan2(-b, a)
                phi = math.atan2(-b, a)
                cval = float(np.clip(ty / U, -1.0, 1.0))
                delta = math.acos(cval)
                roll_candidates = [phi + delta, phi - delta]

            # 连续性辅助函数
            def wrap_angle(angle: float) -> float:
                return (angle + math.pi) % (2 * math.pi) - math.pi

            def ang_diff(a: float, b: float) -> float:
                return abs(wrap_angle(a - b))

            best_err = 1e9
            best_pitch = 0.0
            best_roll = 0.0
            best_cost = 1e18

            last_sol = self._last_shoulder_solution.get(arm_side)

            # 读取关节限位（用于在候选评估内先裁剪，避免先选后裁剪导致的分支跳变）
            params = self.current_robot_config['retargeting_params']
            joint_limits = params['joint_limits']
            if arm_side in joint_limits:
                arm_limits = joint_limits[arm_side]
                pitch_min, pitch_max = arm_limits['lower'][0], arm_limits['upper'][0]
                roll_min, roll_max = arm_limits['lower'][1], arm_limits['upper'][1]
            else:
                raise RuntimeError(f"未找到 {arm_side} 的关节限位配置，请检查 joint_limits 配置")

            for roll in roll_candidates:
                # 原始（未裁剪）roll分支用于初始选择避免符号错误
                cr_raw = math.cos(roll)
                sr_raw = math.sin(roll)
                y1_raw = cr_raw * vy - sr_raw * vz
                z1_raw = sr_raw * vy + cr_raw * vz
                denom_raw = vx * vx + z1_raw * z1_raw
                if denom_raw < 1e-10:
                    pitch_star_raw = 0.0
                else:
                    cos_p_raw = (vx * tx + z1_raw * tz) / denom_raw
                    sin_p_raw = (-vx * tz + z1_raw * tx) / denom_raw
                    cos_p_raw = float(np.clip(cos_p_raw, -1.0, 1.0))
                    sin_p_raw = float(np.clip(sin_p_raw, -1.0, 1.0))
                    pitch_star_raw = math.atan2(sin_p_raw, cos_p_raw)
                cp_raw = math.cos(pitch_star_raw)
                sp_raw = math.sin(pitch_star_raw)
                x_out_raw = cp_raw * vx + sp_raw * z1_raw
                y_out_raw = y1_raw
                z_out_raw = -sp_raw * vx + cp_raw * z1_raw
                err_raw = (x_out_raw - tx) ** 2 + (y_out_raw - ty) ** 2 + (z_out_raw - tz) ** 2
                dot_raw = x_out_raw * tx + y_out_raw * ty + z_out_raw * tz

                # 在候选评估前先进行限位裁剪，避免选中需大幅裁剪的分支
                roll_eval = float(np.clip(roll, roll_min, roll_max))
                cr = math.cos(roll_eval)
                sr = math.sin(roll_eval)
                y1 = cr * vy - sr * vz
                z1 = sr * vy + cr * vz
                denom = vx * vx + z1 * z1
                if denom < 1e-10:
                    pitch_star = 0.0
                else:
                    cos_p = (vx * tx + z1 * tz) / denom
                    sin_p = (-vx * tz + z1 * tx) / denom
                    cos_p = float(np.clip(cos_p, -1.0, 1.0))
                    sin_p = float(np.clip(sin_p, -1.0, 1.0))
                    pitch_star = math.atan2(sin_p, cos_p)
                pitch_eval = float(np.clip(pitch_star, pitch_min, pitch_max))
                cp = math.cos(pitch_eval)
                sp = math.sin(pitch_eval)
                x_out = cp * vx + sp * z1
                y_out = y1
                z_out = -sp * vx + cp * z1
                err = (x_out - tx) ** 2 + (y_out - ty) ** 2 + (z_out - tz) ** 2

                if last_sol is None:
                    # 启动阶段：用未裁剪误差优先，且偏好与目标同向（dot_raw大）
                    cost_raw = err_raw * 1e6 - dot_raw * 1e3
                    if cost_raw < best_cost:
                        best_cost = cost_raw
                        best_err = err
                        best_pitch = pitch_eval
                        best_roll = roll_eval
                else:
                    # 正常阶段：几何误差极小 + 连续性
                    cont_cost = 0.0
                    last_pitch, last_roll = last_sol
                    cont_cost = ang_diff(pitch_eval, last_pitch) + ang_diff(roll_eval, last_roll)
                    cost = err * 1e6 + cont_cost
                    if cost < best_cost:
                        best_cost = cost
                        best_err = err
                        best_pitch = pitch_eval
                        best_roll = roll_eval

            # 关节限位裁剪（左右臂独立）
            params = self.current_robot_config['retargeting_params']
            joint_limits = params['joint_limits']
            if arm_side in joint_limits:
                arm_limits = joint_limits[arm_side]
                pitch_min, pitch_max = arm_limits['lower'][0], arm_limits['upper'][0]
                roll_min, roll_max = arm_limits['lower'][1], arm_limits['upper'][1]
                best_pitch = float(np.clip(best_pitch, pitch_min, pitch_max))
                best_roll = float(np.clip(best_roll, roll_min, roll_max))
            else:
                raise RuntimeError(f"未找到 {arm_side} 的关节限位配置，请检查 joint_limits 配置")

            # 记住本次解用于下次连续性选择
            self._last_shoulder_solution[arm_side] = (float(best_pitch), float(best_roll))

            return float(best_pitch), float(best_roll)

        except Exception as e:
            self.get_logger().error(f'解析求解{arm_side}肩关节失败: {e}')
            return 0.0, 0.0
    
    def apply_special_joint12_retargeting(self, joint_angles: List[float], arm_side: str) -> List[float]:
        """
        对Joint1和Joint2应用特殊的retargeting逻辑
        
        目标：对齐“机器人 `*_upper_arm_roll_link -> *_upper_arm_yaw_link` 的轴”
        与“外骨骼 `exo_*_link2 -> exo_*_link3` 的轴”。
        通过控制shoulder_pitch_joint和shoulder_roll_joint来实现。
        
        Args:
            joint_angles: 输入关节角度（7个）
            arm_side: 'left_arm' 或 'right_arm'
            
        Returns:
            变换后的关节角度（7个）
        """
        try:
            # 获取外骨骼link2的朝向
            exo_link2_rotation = self.calculate_exo_link2_orientation(arm_side)
            
            # 输出旋转矩阵

            if exo_link2_rotation is not None:
                # 解析求解机械臂肩关节角度（轴对齐）
                pitch_angle, roll_angle = self.solve_shoulder_joints_analytical(exo_link2_rotation, arm_side)

                # 应用offset_angles到 Joint1/Joint2 并限位
                params = self.current_robot_config['retargeting_params']
                offset_cfg = params['offset_angles']
                if isinstance(offset_cfg, dict):
                    offset_angles = offset_cfg.get(arm_side, [0.0] * 7)
                else:
                    offset_angles = offset_cfg
                joint_limits = params['joint_limits']
                if arm_side in joint_limits:
                    arm_limits = joint_limits[arm_side]
                    pitch_angle = float(np.clip(pitch_angle + offset_angles[0], arm_limits['lower'][0], arm_limits['upper'][0]))
                    roll_angle  = float(np.clip(roll_angle  + offset_angles[1], arm_limits['lower'][1], arm_limits['upper'][1]))
                else:
                    pitch_angle = float(pitch_angle + offset_angles[0])
                    roll_angle  = float(roll_angle  + offset_angles[1])

                # 更新Joint1(shoulder_pitch)和Joint2(shoulder_roll)
                joint_angles[0] = pitch_angle  # shoulder_pitch_joint
                joint_angles[1] = roll_angle   # shoulder_roll_joint

                # 计算upper_arm_roll_link的朝向（显式矩阵，避免欧拉序列歧义）
                cp = math.cos(pitch_angle)
                sp = math.sin(pitch_angle)
                cr = math.cos(roll_angle)
                sr = math.sin(roll_angle)
                R_pitch = np.array([[ cp, 0.0,  sp],
                                    [0.0, 1.0, 0.0],
                                    [-sp, 0.0,  cp]])
                R_roll  = np.array([[1.0, 0.0, 0.0],
                                    [0.0,  cr, -sr],
                                    [0.0,  sr,  cr]])
                
                # 获取固定偏移矩阵
                R_fixed = self.get_robot_shoulder_fixed_offset_matrix(arm_side)
                
                # 注意顺序：R_fixed · Ry(pitch) · Rx(roll)（固定偏移左乘在最前面）
                upper_arm_roll_link_rotation = R_fixed @ R_pitch @ R_roll

                # 机器人要对齐的轴（在 torso 坐标系）
                yaw_axis_local = self.get_robot_yaw_axis_in_roll_link(arm_side)
                robot_axis_world = upper_arm_roll_link_rotation @ yaw_axis_local

                # 外骨骼 link2->link3 轴（在 torso 坐标系）
                exo_axis_world = exo_link2_rotation @ np.array([0.0, 0.0, -1.0])

                # 计算 Joint3（yaw）以对齐 yaw_link 参考方向
                try:
                    exo_link3_rotation = self.calculate_exo_link3_orientation(arm_side)
                    if exo_link3_rotation is not None:
                        # 目标：对齐 yaw_link 的 X 方向与 exo_link3 的 X 方向（在轴法平面内）
                        R_yaw_fixed = self.get_robot_yaw_fixed_offset_matrix(arm_side)
                        exo_x_world = exo_link3_rotation @ np.array([1.0, 0.0, 0.0])

                        # 将目标X投影到轴法平面（垂直于 robot_axis_world）
                        n = robot_axis_world / (np.linalg.norm(robot_axis_world) + 1e-12)
                        exo_x_proj = exo_x_world - np.dot(exo_x_world, n) * n
                        if np.linalg.norm(exo_x_proj) < 1e-9:
                            yaw_angle = 0.0
                        else:
                            exo_x_proj = exo_x_proj / np.linalg.norm(exo_x_proj)
                            # 计算当前 yaw_link 的参考X（yaw=0时）
                            yaw_ref_world = (upper_arm_roll_link_rotation @ R_yaw_fixed) @ np.array([1.0, 0.0, 0.0])
                            yaw_ref_proj = yaw_ref_world - np.dot(yaw_ref_world, n) * n
                            yaw_ref_proj = yaw_ref_proj / (np.linalg.norm(yaw_ref_proj) + 1e-12)
                            # 绕 n 轴从 yaw_ref_proj 旋到 exo_x_proj 的角度
                            v = np.cross(yaw_ref_proj, exo_x_proj)
                            s = np.dot(n, v)
                            c = float(np.clip(np.dot(yaw_ref_proj, exo_x_proj), -1.0, 1.0))
                            yaw_angle = math.atan2(s, c)

                        # 应用offset_angles到 Joint3 并限位
                        params = self.current_robot_config['retargeting_params']
                        offset_cfg = params['offset_angles']
                        if isinstance(offset_cfg, dict):
                            offset_angles = offset_cfg.get(arm_side, [0.0] * 7)
                        else:
                            offset_angles = offset_cfg
                        yaw_angle = yaw_angle + offset_angles[2]

                        joint_limits = params['joint_limits']
                        if arm_side in joint_limits:
                            arm_limits = joint_limits[arm_side]
                            yaw_min, yaw_max = arm_limits['lower'][2], arm_limits['upper'][2]
                            yaw_angle = float(np.clip(yaw_angle, yaw_min, yaw_max))
                        # 更新Joint3
                        joint_angles[2] = yaw_angle
                except Exception as _:
                    pass

                # 每1000次处理输出一次调试信息
                if hasattr(self, '_joint12_debug_counter'):
                    self._joint12_debug_counter += 1
                else:
                    self._joint12_debug_counter = 1
                
                if self._joint12_debug_counter % 10 == 1:
                    # 获取upper_arm_roll_link相对于torso_link的旋转矩阵（用于调试/验证）
                    try:
                        upper_arm_roll_link_name = f"{arm_side.replace('arm', 'upper_arm_roll_link')}"
                        # 例如 left_upper_arm_roll_link 或 right_upper_arm_roll_link
                        transform_uar = self.tf_buffer.lookup_transform(
                            'torso_link',
                            upper_arm_roll_link_name,
                            rclpy.time.Time(),
                            rclpy.duration.Duration(seconds=0.05)
                        )
                        rot_uar = transform_uar.transform.rotation
                        quat_uar = [rot_uar.x, rot_uar.y, rot_uar.z, rot_uar.w]
                        uar_rotation_matrix = tf_transformations.quaternion_matrix(quat_uar)[:3, :3]
                        self.get_logger().info(f"{arm_side} upper_arm_roll_link（TF）相对torso_link旋转矩阵:\n{uar_rotation_matrix}")

                        # 计算 TF 下的 yaw 轴（roll_link->yaw_link）
                        yaw_axis_local = self.get_robot_yaw_axis_in_roll_link(arm_side)
                        uar_axis_world_tf = uar_rotation_matrix @ yaw_axis_local
                        self.get_logger().info(
                            f"{arm_side} upper_arm_roll_link（TF）roll→yaw joint-axis: "
                            f"[{uar_axis_world_tf[0]:.3f}, {uar_axis_world_tf[1]:.3f}, {uar_axis_world_tf[2]:.3f}]"
                        )
                    except Exception as e:
                        self.get_logger().debug(f"获取{arm_side} upper_arm_roll_link相对torso_link的TF旋转矩阵失败: {e}")
                    self.get_logger().info(f"{arm_side} R_fixed（固定偏移旋转矩阵）:\n{R_fixed}")
                    self.get_logger().info(f"{arm_side} upper_arm_roll_link 旋转矩阵:\n{upper_arm_roll_link_rotation}")
                    self.get_logger().info(f"{arm_side} exo_link2_rotation 矩阵:\n{exo_link2_rotation}")
                    self.get_logger().info(
                        f'🎯 {arm_side} Joint1/2特殊retargeting: '
                        f'pitch={math.degrees(pitch_angle):.1f}°, '
                        f'roll={math.degrees(roll_angle):.1f}°\n'
                        f'    robot roll→yaw joint-axis: [{robot_axis_world[0]:.3f}, {robot_axis_world[1]:.3f}, {robot_axis_world[2]:.3f}]\n'
                        f'    exo   link2→link3 joint-axis: [{exo_axis_world[0]:.3f}, {exo_axis_world[1]:.3f}, {exo_axis_world[2]:.3f}]'
                    )
                    try:
                        # 余弦相似度（对齐程度）
                        num = float(np.dot(robot_axis_world, exo_axis_world))
                        denom = float(np.linalg.norm(robot_axis_world) * np.linalg.norm(exo_axis_world) + 1e-12)
                        cos_sim = num / denom
                        self.get_logger().info(f"{arm_side} roll→yaw joint-axis 对齐余弦: {cos_sim:.6f}")
                    except Exception:
                        pass
            else:
                # 如果无法获取外骨骼link2朝向，直接报错
                raise RuntimeError(f"无法获取{arm_side}的外骨骼link2朝向，无法进行Joint1/2特殊retargeting")
            
            return joint_angles
            
        except Exception as e:
            self.get_logger().error(f'{arm_side} Joint1/2特殊retargeting失败: {e}')
            return joint_angles
    
    def publish_left_arm_command(self, joint_positions: List[float], gripper_position: float, timestamp):
        """发布左臂关节命令"""
        try:
            # 创建关节命令消息
            joint_cmd = JointState()
            
            # 设置消息头
            joint_cmd.header = Header()
            joint_cmd.header.stamp = timestamp
            joint_cmd.header.frame_id = ''
            
            # 设置关节数据（创建新的列表，避免修改配置文件中的原始列表）
            target_config = self.current_robot_config['target_joint_mapping']['left_arm']
            joint_cmd.name = list(target_config['joint_names'])  # 创建副本
            joint_cmd.position = list(joint_positions)  # 创建副本
            joint_cmd.velocity = [0.0] * len(joint_positions)
            joint_cmd.effort = [0.0] * len(joint_positions)
            
            # 添加夹爪开合程度字段（从外骨骼扳机数据获取）
            # 将夹爪关节添加到关节列表中
            joint_cmd.name.append('left_gripper_joint')
            joint_cmd.position.append(gripper_position)
            joint_cmd.velocity.append(0.0)
            joint_cmd.effort.append(0.0)
            
            # 发布命令
            self.left_arm_pub.publish(joint_cmd)
            
        except Exception as e:
            self.get_logger().error(f'发布左臂命令失败: {e}')
    
    def publish_right_arm_command(self, joint_positions: List[float], gripper_position: float, timestamp):
        """发布右臂关节命令"""
        try:
            # 创建关节命令消息
            joint_cmd = JointState()
            
            # 设置消息头
            joint_cmd.header = Header()
            joint_cmd.header.stamp = timestamp
            joint_cmd.header.frame_id = ''
            
            # 设置关节数据（创建新的列表，避免修改配置文件中的原始列表）
            target_config = self.current_robot_config['target_joint_mapping']['right_arm']
            joint_cmd.name = list(target_config['joint_names'])  # 创建副本
            joint_cmd.position = list(joint_positions)  # 创建副本
            joint_cmd.velocity = [0.0] * len(joint_positions)
            joint_cmd.effort = [0.0] * len(joint_positions)
            
            # 添加夹爪开合程度字段（从外骨骼扳机数据获取）
            # 将夹爪关节添加到关节列表中
            joint_cmd.name.append('right_gripper_joint')
            joint_cmd.position.append(gripper_position)
            joint_cmd.velocity.append(0.0)
            joint_cmd.effort.append(0.0)
            
            # 发布命令
            self.right_arm_pub.publish(joint_cmd)
            
        except Exception as e:
            self.get_logger().error(f'发布右臂命令失败: {e}')
    
    def get_retargeting_statistics(self) -> Dict:
        """获取retargeting统计信息"""
        return {
            **self.retargeting_stats,
            'current_robot_config': self.robot_info["name"],
            'left_arm_enabled': self.enable_left_arm_retargeting,
            'right_arm_enabled': self.enable_right_arm_retargeting,
        }
    
    def destroy_node(self):
        """清理节点资源"""
        self.get_logger().info('正在关闭外骨骼重定向节点...')
        super().destroy_node()


def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    try:
        # 创建节点
        node = ExoRetargetingNode()
        
        # 使用多线程执行器
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        
        try:
            # 运行节点
            executor.spin()
        except KeyboardInterrupt:
            node.get_logger().info('收到中断信号，正在关闭...')
        finally:
            # 清理资源
            node.destroy_node()
            executor.shutdown()
            
    except Exception as e:
        print(f'重定向节点启动失败: {e}')
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main() 