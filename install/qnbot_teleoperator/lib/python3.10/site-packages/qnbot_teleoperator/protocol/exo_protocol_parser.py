#!/usr/bin/env python3
"""
外骨骼协议解析器
解析来自 WebSocket 的外骨骼数据，提取关节角度信息
"""

import struct
import numpy as np
from typing import Dict, List, Optional, Tuple


class ExoProtocolParser:
    """外骨骼数据协议解析器"""
    
    # 协议常量
    FRAME_HEADER = 0xAA
    FRAME_TAIL = 0x55
    DATA_SIZE = 48  # 有效载荷字节数
    FRAME_SIZE = 51  # 完整帧大小
    
    # 编码器转换常量
    ENCODER_TO_RADIAN = (2 * np.pi) / 16384
    
    # 数据字段偏移量 (字节)
    JOYSTICK_LEFT_OFFSET = 0      # 左摇杆数据，8字节
    JOYSTICK_RIGHT_OFFSET = 8     # 右摇杆数据，8字节
    ARM_JOINT_LEFT_OFFSET = 16    # 左臂关节数据，16字节 (8个int16)
    ARM_JOINT_RIGHT_OFFSET = 32   # 右臂关节数据，16字节 (8个int16)
    
    # 摇杆数据范围
    JOYSTICK_MIN = 500
    JOYSTICK_MAX = 3900
    JOYSTICK_CENTER = 2048
    JOYSTICK_DEADZONE = 200
    
    # 扳机数据范围
    TRIGGER_MIN = 700   # 松开
    TRIGGER_MAX = 3700  # 夹紧
    
    def __init__(self):
        """初始化解析器"""
        self.last_parsed_data = None
        self.parse_count = 0
        
    def calculate_checksum(self, data: bytes) -> int:
        """计算校验和"""
        checksum = 0
        for byte in data:
            checksum ^= byte
        return checksum
    
    def validate_frame(self, data: bytes) -> bool:
        """验证数据帧格式"""
        if len(data) < self.FRAME_SIZE:
            return False
            
        # 检查帧头
        if data[0] != self.FRAME_HEADER:
            return False
            
        # 检查帧尾
        if data[self.FRAME_SIZE - 1] != self.FRAME_TAIL:
            return False
            
        # 检查校验和
        payload = data[1:self.FRAME_SIZE - 2]
        expected_checksum = self.calculate_checksum(payload)
        actual_checksum = data[self.FRAME_SIZE - 2]
        
        return expected_checksum == actual_checksum
    
    def parse_websocket_message(self, message: Dict) -> Optional[Dict]:
        """
        解析来自 WebSocket 的消息
        
        Args:
            message: WebSocket 消息，格式如下：
            {
                "deviceId": "qnbot-exoskeleton",
                "timestamp": 1755862784204,
                "type": "exoskeleton-realtime",
                "data": {
                    "type": "binary",
                    "length": 51,
                    "data": [170, 0, 0, ...],  # 51个字节的数组
                    "parsed": {
                        "header": 170,
                        "payload": [...],  # 48字节
                        "checksum": 0,
                        "footer": 85,
                        "checksumValid": true
                    }
                }
            }
            
        Returns:
            解析后的关节数据字典，格式：
            {
                "timestamp": int,
                "device_id": str,
                "left_arm_joints": List[float],   # 7个关节的弧度值
                "right_arm_joints": List[float],  # 7个关节的弧度值
                "left_joystick": Dict,
                "right_joystick": Dict,
                "valid": bool
            }
        """
        try:
            # 验证消息格式
            if not isinstance(message, dict):
                return None
                
            if message.get("type") != "exoskeleton-realtime":
                return None
                
            data_section = message.get("data", {})
            if not data_section or data_section.get("type") != "binary":
                return None
                
            # 获取原始数据
            raw_data = data_section.get("data", [])
            if len(raw_data) != self.FRAME_SIZE:
                return None
                
            # 转换为字节数组
            data_bytes = bytes(raw_data)
            
            # 验证帧格式
            if not self.validate_frame(data_bytes):
                return None
                
            # 解析关节数据
            parsed_data = self._parse_joint_data(data_bytes)
            parsed_data["timestamp"] = message.get("timestamp", 0)
            parsed_data["device_id"] = message.get("deviceId", "unknown")
            parsed_data["valid"] = True
            
            self.last_parsed_data = parsed_data
            self.parse_count += 1
            
            return parsed_data
            
        except Exception as e:
            print(f"解析 WebSocket 消息失败: {e}")
            return None
    
    def _parse_joint_data(self, data_bytes: bytes) -> Dict:
        """
        解析关节数据
        
        Args:
            data_bytes: 完整的51字节数据帧
            
        Returns:
            解析后的关节数据
        """
        # 提取有效载荷 (跳过帧头，去掉校验和和帧尾)
        payload = data_bytes[1:self.FRAME_SIZE - 2]
        
        # 解析左摇杆数据 (4个int16)
        left_joystick_raw = struct.unpack('<4h', payload[self.JOYSTICK_LEFT_OFFSET:self.JOYSTICK_LEFT_OFFSET + 8])
        left_joystick = self._parse_joystick_data(left_joystick_raw)
        
        # 解析右摇杆数据 (4个int16)
        right_joystick_raw = struct.unpack('<4h', payload[self.JOYSTICK_RIGHT_OFFSET:self.JOYSTICK_RIGHT_OFFSET + 8])
        right_joystick = self._parse_joystick_data(right_joystick_raw)
        
        # 解析左臂关节数据 (8个int16，使用前7个)
        left_arm_raw = struct.unpack('<8h', payload[self.ARM_JOINT_LEFT_OFFSET:self.ARM_JOINT_LEFT_OFFSET + 16])
        left_arm_joints = [self._encoder_to_radian(joint) for joint in left_arm_raw[:7]]
        
        # 解析右臂关节数据 (8个int16，使用前7个)
        right_arm_raw = struct.unpack('<8h', payload[self.ARM_JOINT_RIGHT_OFFSET:self.ARM_JOINT_RIGHT_OFFSET + 16])
        right_arm_joints = [self._encoder_to_radian(joint) for joint in right_arm_raw[:7]]
        
        return {
            "left_arm_joints": left_arm_joints,
            "right_arm_joints": right_arm_joints,
            "left_joystick": left_joystick,
            "right_joystick": right_joystick,
        }
    
    def _parse_joystick_data(self, raw_data: Tuple[int, int, int, int]) -> Dict:
        """解析摇杆数据"""
        x, y, button, trigger = raw_data
        
        return {
            "x": self._normalize_joystick_axis(x),
            "y": self._normalize_joystick_axis(y),
            "button": button,
            "trigger": self._normalize_trigger(trigger)
        }
    
    def _normalize_joystick_axis(self, value: int) -> float:
        """归一化摇杆轴值到 [-1.0, 1.0]"""
        # 应用死区
        if abs(value - self.JOYSTICK_CENTER) < self.JOYSTICK_DEADZONE:
            return 0.0
            
        # 归一化
        if value > self.JOYSTICK_CENTER:
            return (value - self.JOYSTICK_CENTER) / (self.JOYSTICK_MAX - self.JOYSTICK_CENTER)
        else:
            return (value - self.JOYSTICK_CENTER) / (self.JOYSTICK_CENTER - self.JOYSTICK_MIN)
    
    def _normalize_trigger(self, value: int) -> float:
        """归一化扳机值到 [0.0, 1.0]，张开=1.0，夹紧=0.0"""
        if value <= self.TRIGGER_MIN:
            return 1.0  # 松开扳机 -> 夹爪张开
        elif value >= self.TRIGGER_MAX:
            return 0.0  # 按紧扳机 -> 夹爪夹紧
        else:
            # 反向映射：扳机值越大，归一化结果越小
            normalized = (value - self.TRIGGER_MIN) / (self.TRIGGER_MAX - self.TRIGGER_MIN)
            return 1.0 - normalized
    
    def _encoder_to_radian(self, encoder_value: int) -> float:
        """将编码器值转换为弧度"""
        return encoder_value * self.ENCODER_TO_RADIAN
    
    def get_statistics(self) -> Dict:
        """获取解析统计信息"""
        return {
            "total_parsed": self.parse_count,
            "last_parse_time": self.last_parsed_data.get("timestamp", 0) if self.last_parsed_data else 0,
        }


def main():
    """测试函数"""
    parser = ExoProtocolParser()
    
    # 测试数据
    test_message = {
        "deviceId": "qnbot-exoskeleton",
        "timestamp": 1755862784204,
        "type": "exoskeleton-realtime",
        "data": {
            "type": "binary",
            "length": 51,
            "data": [170] + [0] * 49 + [85],  # 简单的测试数据
        }
    }
    
    result = parser.parse_websocket_message(test_message)
    if result:
        print("解析成功:")
        print(f"  左臂关节: {result['left_arm_joints']}")
        print(f"  右臂关节: {result['right_arm_joints']}")
        print(f"  时间戳: {result['timestamp']}")
    else:
        print("解析失败")


if __name__ == "__main__":
    main() 