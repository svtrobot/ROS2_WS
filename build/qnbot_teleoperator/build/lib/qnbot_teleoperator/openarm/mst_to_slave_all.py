import mujoco.viewer
import time
import pinocchio as pin
import numpy as np
import math
from src import usb_class,can_value_type
from enum import IntEnum
import time
import struct
import sys
from typing import Optional
import threading
import signal
from dataclasses import dataclass
from typing import List


class DM_Motor_Type(IntEnum):
    DM3507 = 0
    DM4310 = 1
    DM4310_48V = 2
    DM4340 = 3
    DM4340_48V = 4
    DM6006 = 5
    DM6248 = 6
    DM8006 = 7
    DM8009 = 8
    DM10010L = 9
    DM10010 = 10
    DMH3510 = 11
    DMH6215 = 12
    DMS3519 = 13
    DMG6220 = 14
    Num_Of_Motor = 15

class Control_Mode(IntEnum):
    MIT_MODE = 0x000
    POS_VEL_MODE = 0x100
    VEL_MODE = 0x200
    POS_FORCE_MODE = 0x300

class Control_Mode_Code(IntEnum):
    MIT = 1
    POS_VEL = 2
    VEL = 3
    POS_FORCE = 4

@dataclass
class DmActData:
    motorType: DM_Motor_Type
    mode: Control_Mode
    can_id: int
    mst_id: int

class DM_REG(IntEnum):
    UV_Value = 0
    KT_Value = 1
    OT_Value = 2
    OC_Value = 3
    ACC = 4
    DEC = 5
    MAX_SPD = 6
    MST_ID = 7
    ESC_ID = 8
    TIMEOUT = 9
    CTRL_MODE = 10
    Damp = 11
    Inertia = 12
    hw_ver = 13
    sw_ver = 14
    SN = 15
    NPP = 16
    Rs = 17
    LS = 18
    Flux = 19
    Gr = 20
    PMAX = 21
    VMAX = 22
    TMAX = 23
    I_BW = 24
    KP_ASR = 25
    KI_ASR = 26
    KP_APR = 27
    KI_APR = 28
    OV_Value = 29
    GREF = 30
    Deta = 31
    V_BW = 32
    IQ_c1 = 33
    VL_c1 = 34
    can_br = 35
    sub_ver = 36
    u_off = 50
    v_off = 51
    k1 = 52
    k2 = 53
    m_off = 54
    dir = 55
    p_m = 80
    xout = 81

limit_param = [
    [12.566, 50, 5],   # DM3507         check 
    [12.5, 30, 10],   # DM4310          check
    [12.5, 50, 10],   # DM4310_48V
    [12.5, 10, 28],   # DM4340          check
    [12.5, 20, 28],   # DM4340_48V      check
    [12.5, 45, 12],   # DM6006          check
    [12.566, 20, 120],   # DM6248       check
    [12.5, 45, 20],   # DM8006          check
    [12.5, 45, 54],   # DM8009          check
    [12.5, 25, 200],  # DM10010L        check
    [12.5, 20, 200],  # DM10010         check
    [12.5, 280, 1],   # DMH3510         check
    [12.5, 45, 10],   # DMH6215
    [12.5, 2000, 2],    # DMS3519         check
    [12.5, 45, 10]    # DMG6220         check
]

class ValueUnion:
    def __init__(self):
        self.floatValue = 0.0
        self.intValue = 0  # 若以后用到，可扩展

class ValueType:
    def __init__(self):
        self.value = ValueUnion()
        self.isFloat = False

# 电机类
class Motor:
    def __init__(self, motor_type: DM_Motor_Type, ctrl_mode: Control_Mode, can_id: int, master_id: int):
        self.Motor_Type = motor_type
        self.mode = ctrl_mode
        self.Can_id = can_id
        self.Master_id = master_id

        self.state_q = 0.0      # 位置
        self.state_dq = 0.0     # 速度
        self.state_tau = 0.0    # 力矩

        if motor_type.value < len(limit_param):
            self.limit_param = limit_param[motor_type.value]
        else:
            raise ValueError(f"Invalid motor type: {motor_type}")
        self.param_map: dict[int, ValueType] = {}
        self.last_time_ = time.monotonic()
        self.delta_time_= 0

    def updateTimeInterval(self) -> float:
        now = time.monotonic()
        self.delta_time_ = now - self.last_time_
        self.last_time_ = now
        return self.delta_time_  # 单位为秒
    
    def getTimeInterval(self): 
        return self.delta_time_


    def receive_data(self, q: float, dq: float, tau: float):
        self.state_q = q
        self.state_dq = dq
        self.state_tau = tau

    def set_param(self, key: int, value):
        v = ValueType()
        if type(value) is int:
            v.value.uint32Value = value
            v.isFloat = False
        elif type(value) is float:
            v.value.floatValue = value
            v.isFloat = True
        self.param_map[key] = v

    def get_param_as_float(self, key: int) -> float:
        v = self.param_map.get(key)
        if v is not None:
            if v.isFloat:
                return v.value.floatValue
        return 0.0

    def get_param_as_uint32(self, key: int) -> int:
        v = self.param_map.get(key)
        if v is not None:
            if not v.isFloat:
                return v.value.uint32Value
        return 0
    
    def is_have_param(self, key: int) -> bool:
        return key in self.param_map

    def GetMotorType(self):
        return self.Motor_Type
    def GetMotorMode(self):
        return self.mode   

    def get_limit_param(self):
        return self.limit_param  # 获取电机限制参数   

    def GetMasterId(self):
        return self.Master_id  # 获取反馈ID    

    def GetCanId(self):
        return self.Can_id  # 获取电机CAN ID

    def Get_Position(self):
        return self.state_q

    def Get_Velocity(self):
        return self.state_dq

    def Get_tau(self):
        return self.state_tau

    def set_mode(self, value: Control_Mode):
        self.mode = value

class Motor_Control:
    def __init__(self, nom_baud: int, dat_baud: int, sn: str , data_ptr: list):
        self.data_ptr_ = data_ptr
        self.motors: dict[int, Motor] = {}
        self.read_write_save = threading.Event()# 初始为未设置状态
        self.read_write_save.clear()
        
        # 遍历该bus下所有电机
        for act_data in self.data_ptr_:
            motor = Motor(act_data.motorType, act_data.mode, act_data.can_id, act_data.mst_id)
            self.addMotor(motor)

        self.usb_hw = usb_class(nom_baud, dat_baud,sn)
        time.sleep(0.5)

        self.usb_hw.setFrameCallback(lambda val: self.canframeCallback(val))
        time.sleep(0.2)

        self.enable_all()  # 使能该接口下的所有电机
        print("**********Motor_Control init success**********\n")

    # def __del__(self):
    #       print("Enter ~Motor_Control")
    #       if self.getUSBHw().getDeviceHandle() is not None:
    #           self.disable_all()  # 使能该接口下的所有电机
    #           self.usb_hw.close()
     
    def __enter__(self):
        # 必须返回 self 才能赋值给 usb2
        print("__enter__  Motor_Control")
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        print("__exit__  Motor_Control")
        if self.getUSBHw().getDeviceHandle() is not None:
            self.disable_all()  # 失能该接口下的所有电机
            self.usb_hw.close()

    def close(self):
        print("close  Motor_Control")
        if self.getUSBHw().getDeviceHandle() is not None:
            self.disable_all()  # 使能该接口下的所有电机
            self.usb_hw.close()

    @staticmethod
    def is_in_ranges(number: int) -> bool:
        return (7 <= number <= 10) or (13 <= number <= 16) or (35 <= number <= 36)

    @staticmethod
    def float_to_uint32(value: float) -> int:
        return int(value)

    @staticmethod
    def uint32_to_float(value: int) -> float:
        return float(value)

    @staticmethod
    def uint8_to_float(data: List[int]) -> float:
        """
        参数 `data` 应为长度为 4 的整数列表（0-255）。
        例如：data = [0xDB, 0x0F, 0x49, 0x40] 表示 float 3.1415927
        """
        if len(data) != 4:
            raise ValueError("data must be a list of 4 bytes")
        byte_data = bytes(data)
        return struct.unpack('<f', byte_data)[0]
    
    def getMotor(self, id: int) -> Optional[Motor]:
        motor = self.motors.get(id)
        if motor is not None:
            return motor
        else:
            print(f"[Error] In getMotor, no motor with id {id} is registered.")
            return None

    def getUSBHw(self) -> Optional[usb_class]:
        return self.usb_hw
    
    def addMotor(self, DM_Motor:Motor):
        self.motors[DM_Motor.GetCanId()] = DM_Motor
        self.motors[DM_Motor.GetMasterId()] = DM_Motor

    def enable_all(self):
        # data=[4,0,0,0]
        # for motor in self.motors.values():
        #         for _ in range(5):
        #             self.write_motor_param(motor,0x23,data)
        #             time.sleep(0.002)  # 2000 microseconds = 2 milliseconds
        #             self.write_motor_param(motor,0x23,data)
        #             time.sleep(0.002)
        # for motor in self.motors.values():
        #     self.read_motor_param(motor,10)
        # for motor in self.motors.values():
        #     parm=motor.get_param_as_uint32(10)
        #     print(f"id: {motor.GetCanId()} mode is {parm}", file=sys.stderr)

        # for motor in self.motors.values():
        #     self.switchControlMode(motor,Control_Mode_Code.MIT)
        # for motor in self.motors.values():
        #     self.read_motor_param(motor,10)
        # for motor in self.motors.values():
        #     parm=motor.get_param_as_uint32(10)
        #     print(f"id: {motor.GetCanId()} mode is {parm}", file=sys.stderr)

        for motor in self.motors.values():
            self.switchControlMode(motor,Control_Mode_Code.MIT)
        for motor in self.motors.values():
            self.read_motor_param(motor,10)
        for motor in self.motors.values():
            parm=motor.get_param_as_uint32(10)
            print(f"id: {motor.GetCanId()} mode is {parm}", file=sys.stderr)

        for motor in self.motors.values():
            for _ in range(5):
                self.control_cmd(motor.GetCanId() + motor.GetMotorMode(), 0xFC)
                time.sleep(0.002)  

    def disable_all(self):
        for key, motor in self.motors.items():  # motors 是一个字典
            for _ in range(5):
                self.control_cmd(motor.GetCanId() + motor.GetMotorMode(), 0xFD)
                time.sleep(0.002)  # 2000 微秒 = 2 毫秒

    def read_motor_param(self, DM_Motor, RID: int) -> float:
        self.read_write_save.set()  # 表示正在进行参数读取

        can_id = DM_Motor.GetCanId()
        id_low = can_id & 0xFF
        id_high = (can_id >> 8) & 0xFF

        mydata = bytes([id_low, id_high, 0x33, RID, 0x00, 0x00, 0x00, 0x00])
        self.usb_hw.fdcanFrameSend(mydata, 0x7FF)
        time.sleep(0.002)
        return 0.0

    def save_motor_param(self, DM_Motor):
        id = DM_Motor.GetCanId()
        mode = DM_Motor.GetMotorMode()
        self.control_cmd(id + mode, 0xFD)  # 失能
        time.sleep(0.01)  # 10000 微秒 = 10 毫秒

        self.read_write_save.set()  # 标志位

        id_low = id & 0xFF
        id_high = (id >> 8) & 0xFF

        mydata = bytes([id_low, id_high, 0xAA, 0x01, 0x00, 0x00, 0x00, 0x00])
        self.usb_hw.fdcanFrameSend(mydata, 0x7FF)

        time.sleep(0.1)  # 100000 微秒 = 100 毫秒

    def refresh_motor_status(self, motor):
        id_low = motor.GetCanId() & 0xFF
        id_high = (motor.GetCanId() >> 8) & 0xFF

        mydata = bytes([id_low, id_high, 0xCC, 0x00])
        self.usb_hw.fdcanFrameSend(mydata, 0x7FF)

    def control_cmd(self, id: int, cmd: int):
        mydata = bytes([0xFF] * 7 + [cmd])
        self.usb_hw.fdcanFrameSend(mydata, id)

    def write_motor_param(self, DM_Motor, RID: int, data: list):
        self.read_write_save.set()

        id = DM_Motor.GetCanId()
        id_low = id & 0xFF
        id_high = (id >> 8) & 0xFF

        mydata = bytes([id_low, id_high, 0x55, RID, data[0], data[1], data[2], data[3]])
        self.usb_hw.fdcanFrameSend(mydata, 0x7FF)
        time.sleep(0.002)

    def set_zero_position(self, DM_Motor):
        self.control_cmd(DM_Motor.GetCanId() + DM_Motor.GetMotorMode(), 0xFE)
        time.sleep(0.002)

    def control_mit(self, DM_Motor, kp: float, kd: float, q: float, dq: float, tau: float):
        float_to_uint = lambda x, xmin, xmax, bits: int((x - xmin) / (xmax - xmin) * ((1 << bits) - 1))

        id = DM_Motor.GetCanId()
        if id not in self.motors:
            print(f"[Error] In control_mit, no motor with id {DM_Motor.GetCanId()} is registered.")
            sys.exit(-1)

        m = self.motors[id]
        kp_uint = float_to_uint(kp, 0, 500, 12)
        kd_uint = float_to_uint(kd, 0, 5, 12)

        limit_param_cmd = m.get_limit_param()

        q_uint = float_to_uint(q, -limit_param_cmd[0], limit_param_cmd[0], 16)
        dq_uint = float_to_uint(dq, -limit_param_cmd[1], limit_param_cmd[1], 12)
        tau_uint = float_to_uint(tau, -limit_param_cmd[2], limit_param_cmd[2], 12)

        can_id = id + Control_Mode.MIT_MODE

        data = [0] * 8
        data[0] = (q_uint >> 8) & 0xff
        data[1] = q_uint & 0xff
        data[2] = dq_uint >> 4
        data[3] = ((dq_uint & 0xf) << 4) | ((kp_uint >> 8) & 0xf)
        data[4] = kp_uint & 0xff
        data[5] = kd_uint >> 4
        data[6] = ((kd_uint & 0xf) << 4) | ((tau_uint >> 8) & 0xf)
        data[7] = tau_uint & 0xff

        self.usb_hw.fdcanFrameSend(data, can_id)

    def control_pos_vel(self, DM_Motor, pos: float, vel: float):
        id_ = DM_Motor.GetCanId()
        if id_ not in self.motors:
            print(f"[Error] In control_pos_vel, no motor with id {id_} is registered.", file=sys.stderr)
            sys.exit(-1)  # 终止程序，返回非 0 表示错误

        can_id = id_ + Control_Mode.POS_VEL_MODE  # 需要保证 self.POS_VEL_MODE 定义了

        # 把 float 按 4 字节小端序转换为 bytes
        pbuf = struct.pack('<f', pos)
        vbuf = struct.pack('<f', vel)

        # 组合数据成长度8的list
        mydata = list(pbuf + vbuf)  # bytes 拼接后转成列表

        self.usb_hw.fdcanFrameSend(mydata, can_id)

    def control_vel(self, DM_Motor, vel: float):
        id_ = DM_Motor.GetCanId()
        if id_ not in self.motors:
            print(f"[Error] In control_vel, no motor with id {id_} is registered.", file=sys.stderr)
            sys.exit(-1)

        can_id = id_ + Control_Mode.VEL_MODE

        # 把 float 按 4 字节小端序转换成 bytes
        vbuf = struct.pack('<f', vel)

        # 只取4个字节，转换成列表
        mydata = list(vbuf)

        self.usb_hw.fdcanFrameSend(mydata, can_id)

    def receive_param(self, data: bytes):
        canID = (data[1] << 8) | data[0]
        RID = data[3]
        if canID not in self.motors:
            print(f"[Error] In receive_param, no motor with id {canID} is registered.", file=sys.stderr)
            sys.exit(-1)

        if self.is_in_ranges(RID):
            data_uint32 = (data[7] << 24) | (data[6] << 16) | (data[5] << 8) | data[4]
            self.motors[canID].set_param(RID, data_uint32)

            if RID == 10:
                if data_uint32 == 1:
                    self.motors[canID].set_mode(Control_Mode.MIT_MODE)
                elif data_uint32 == 2:
                    self.motors[canID].set_mode(Control_Mode.POS_VEL_MODE)
                elif data_uint32 == 3:
                    self.motors[canID].set_mode(Control_Mode.VEL_MODE)
                elif data_uint32 == 4:
                    self.motors[canID].set_mode(Control_Mode.POS_FORCE_MODE)
        else:
            data_float = self.uint8_to_float(data[4:8])  # 取4个字节，转float
            self.motors[canID].set_param(RID, data_float)
    
    def switchControlMode(self, DM_Motor, mode:Control_Mode_Code):
        write_data = bytes([mode, 0x00, 0x00, 0x00])
        RID = 10
        self.write_motor_param(DM_Motor, RID, write_data)

        can_id = DM_Motor.GetCanId()
        if can_id not in self.motors:
            print(f"[Error] In switchControlMode, no motor with id {can_id} is registered.", file=sys.stderr)
            sys.exit(-1)
            return False

        return True

    def change_motor_param(self, DM_Motor, RID, data):
        if self.is_in_ranges(RID):
            # 传入的应转换为整型表示
            data_uint32 = self.float_to_uint32(data)
            data_bytes = data_uint32.to_bytes(4, byteorder='little')
            self.write_motor_param(DM_Motor, RID, data_bytes)
        else:
            data_bytes = struct.pack('f', data)
            self.write_motor_param(DM_Motor, RID, data_bytes)

        can_id = DM_Motor.GetCanId()
        if can_id not in self.motors:
            print(f"[Error] In change_motor_param, no motor with id {can_id} is registered.", file=sys.stderr)
            sys.exit(-1)
            return False

        return True

    def changeMotorLimit(self, DM_Motor, P_MAX, Q_MAX, T_MAX):
        motor_type = DM_Motor.GetMotorType()
        self.limit_param[motor_type] = [P_MAX, Q_MAX, T_MAX]

    """ 
    can_value_type在usb_class类里面是这样定义的
        class can_head_type:
            def __init__(self):
                self.id = 0
                self.time_stamp = 0
                self.reserve = [0, 0, 0]
                self.fram_type = 0
                self.can_type = 0
                self.id_type = 0
                self.dir = 0
                self.dlc = 0  

        class can_value_type:
            def __init__(self):
                self.head = can_head_type()
                self.data = [0] * 64
    """
    def canframeCallback(self, value:can_value_type):
        uint_to_float = lambda x, xmin, xmax, bits: ((float(x) / ((1 << bits) - 1)) * (xmax - xmin)) + xmin

        canID = value.head.id

        if self.read_write_save.is_set() and canID in self.motors:
            if value.data[2] in (0x33, 0x55, 0xAA):
                if value.data[2] in (0x33, 0x55):
                    #print(value.data[4])
                    self.receive_param(bytes(value.data))
                    self.read_write_save.clear()
                self.read_write_save.clear()
        else:
            q_uint = (value.data[1] << 8) | value.data[2]
            dq_uint = (value.data[3] << 4) | (value.data[4] >> 4)
            tau_uint = ((value.data[4] & 0xf) << 8) | value.data[5]

            if canID not in self.motors:
                return

            m = self.motors[canID]
            limit_param_receive = m.get_limit_param()
            receive_q = uint_to_float(q_uint, -limit_param_receive[0], limit_param_receive[0], 16)
            receive_dq = uint_to_float(dq_uint, -limit_param_receive[1], limit_param_receive[1], 12)
            receive_tau = uint_to_float(tau_uint, -limit_param_receive[2], limit_param_receive[2], 12)

            m.receive_data(receive_q, receive_dq, receive_tau)

            interval=m.updateTimeInterval()
            
            #print(f"motor id is: {canID}: {interval}", file=sys.stderr)
            
            
           
running =threading.Event()
running.set()  # 初始为 True

# Ctrl+C 信号处理函数
def signal_handler(signum, frame):
    running.clear()
    sys.stderr.write(f"\nInterrupt signal ({signum}) received.\n")
    sys.stderr.flush()



running =threading.Event()
running.set()  # 初始为 True

# Ctrl+C 信号处理函数
def signal_handler(signum, frame):
    running.clear()
    sys.stderr.write(f"\nInterrupt signal ({signum}) received.\n")
    sys.stderr.flush()

# 注册 SIGINT 处理（即 Ctrl+C）
signal.signal(signal.SIGINT, signal_handler)

def main():
    # 设置模型路径
    xml_path = "/home/jyzx/openarm/mode/scene.xml"
    urdf_path = "/home/jyzx/openarm/mode/openarm_bimanual.urdf"

    # 加载MuJoCo模型和数据
    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)

    # 初始化Pinocchio模型
    print("正在从URDF文件加载Pinocchio模型...")
    try:
        robot_model = pin.buildModelFromUrdf(urdf_path)
        robot_data = robot_model.createData()
        print(f"Pinocchio模型加载成功！关节数量: {robot_model.nq}")
        print(f"可控关节数量: {robot_model.nv}")
    except Exception as e:
        print(f"加载Pinocchio模型失败: {e}")
        return

    # 获取关节数量并设置控制信号
    num_joints = model.nu
    print(f"MuJoCo模型关节数量: {num_joints}")
    data.ctrl[:] = [0.0] * num_joints

    # 定义关节名称列表（与URDF中的关节名称对应）
    joint_names = [
        # 左臂关节
        "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
        "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
        "openarm_left_joint7", "openarm_left_finger_joint1", "openarm_left_finger_joint2",
        # 右臂关节
        "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
        "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
        "openarm_right_joint7", "openarm_right_finger_joint1", "openarm_right_finger_joint2"
    ]

    # 验证关节名称是否存在
    valid_joint_ids = []
    for name in joint_names:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id != -1:
            valid_joint_ids.append(joint_id)
        else:
            print(f"警告: 关节 '{name}' 在MuJoCo模型中未找到")

    print(f"找到的有效关节数量: {len(valid_joint_ids)}")
    num_valid_joints = len(valid_joint_ids)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 设置相机位置，便于观察
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 160
        viewer.cam.lookat[0] = 0.3
        viewer.cam.lookat[1] = 0.0
        viewer.cam.lookat[2] = 0.4
        viewer.cam.elevation = -10

        print("\n=== OpenArm机械臂重力补偿力矩实时计算 ===")
        print("外部角度数组将驱动机械臂运动，终端显示各关节的重力补偿力矩")
        print("=" * 60)

        # 初始化外部角度数组（与有效关节数量匹配）
        external_q = np.zeros(num_valid_joints)
        # 角度变化速率控制
        angle_speed = 0.5  # 弧度/秒

        while viewer.is_running():
            # 生成外部角度数组（示例：随时间正弦变化）
            current_time = time.time()
            for i in range(num_valid_joints):
                # 不同关节设置不同相位，避免同步运动
                phase = i * 0.5
                # 左臂关节幅度较小，右臂稍大，手指最小
                if i < 9:  # 左臂
                    amplitude = 0.3 if i <7 else 0.1  # 关节1-7幅度0.3，手指0.1
                else:  # 右臂
                    amplitude = 0.4 if i <16 else 0.15 # 关节1-7幅度0.4，手指0.15
                external_q[i] = amplitude * np.sin(angle_speed * current_time + phase)

            # 将外部角度同步到MuJoCo模型
            for i, joint_id in enumerate(valid_joint_ids):
                if i < len(external_q):
                    data.qpos[joint_id] = external_q[i]
            
            # 更新MuJoCo模型状态（重要：修改qpos后需要更新动力学状态）
            mujoco.mj_forward(model, data)

            try:
                # 截取与Pinocchio模型匹配的角度数量
                q = external_q[:robot_model.nq]

                # 计算重力补偿力矩
                pin.computeGeneralizedGravity(robot_model, robot_data, q)
                tau_gravity = robot_data.g

                # 清除之前的输出并打印新结果
                print("\033c", end="")  # 清屏
                print("=== OpenArm机械臂重力补偿力矩实时计算 ===")
                print(f"更新时间: {time.strftime('%H:%M:%S')}")
                print("=" * 60)

                # 打印左臂力矩
                print("\n【左臂关节重力补偿力矩】 (单位: Nm)")
                print("-" * 40)
                left_joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "finger1", "finger2"]
                for i, joint_name in enumerate(left_joints):
                    if i < len(tau_gravity[:9]):
                        print(f"  left_{joint_name}: {tau_gravity[i]:8.4f}")

                # 打印右臂力矩
                print("\n【右臂关节重力补偿力矩】 (单位: Nm)")
                print("-" * 40)
                right_joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "finger1", "finger2"]
                for i, joint_name in enumerate(right_joints):
                    idx = i + 9
                    if idx < len(tau_gravity):
                        print(f"  right_{joint_name}: {tau_gravity[idx]:8.4f}")

                print("\n" + "=" * 60)
                print("提示: 机械臂由外部角度数组驱动，实时显示对应重力补偿力矩")

            except Exception as e:
                print(f"\n计算重力补偿力矩时出错: {e}")

            # 执行一个仿真步长
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.01)  # 控制更新频率


if __name__ == "__main__":
    # 设置模型路径
    xml_path = "/home/jyzx/openarm/mode/scene.xml"
    urdf_path = "/home/jyzx/openarm/mode/openarm_bimanual.urdf"

    # 加载MuJoCo模型和数据
    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)

    # 初始化Pinocchio模型
    print("正在从URDF文件加载Pinocchio模型...")
    try:
        robot_model = pin.buildModelFromUrdf(urdf_path)
        robot_data = robot_model.createData()
        print(f"Pinocchio模型加载成功！关节数量: {robot_model.nq}")
        print(f"可控关节数量: {robot_model.nv}")
    except Exception as e:
        print(f"加载Pinocchio模型失败: {e}")
        # return

    # 获取关节数量并设置控制信号
    num_joints = model.nu
    print(f"MuJoCo模型关节数量: {num_joints}")
    data.ctrl[:] = [0.0] * num_joints

    # 定义关节名称列表（与URDF中的关节名称对应）
    joint_names = [
        # 左臂关节
        "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3",
        "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6",
        "openarm_left_joint7", "openarm_left_finger_joint1", "openarm_left_finger_joint2",
        # 右臂关节
        "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3",
        "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6",
        "openarm_right_joint7", "openarm_right_finger_joint1", "openarm_right_finger_joint2"
    ]

    # 验证关节名称是否存在
    valid_joint_ids = []
    for name in joint_names:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id != -1:
            valid_joint_ids.append(joint_id)
        else:
            print(f"警告: 关节 '{name}' 在MuJoCo模型中未找到")

    print(f"找到的有效关节数量: {len(valid_joint_ids)}")
    num_valid_joints = len(valid_joint_ids)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 设置相机位置，便于观察
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 160
        viewer.cam.lookat[0] = 0.3
        viewer.cam.lookat[1] = 0.0
        viewer.cam.lookat[2] = 0.4
        viewer.cam.elevation = -10


        try:
            
            init_data1= []
            init_data2 = []

            canid1=0x01
            canid2=0x02
            canid3=0x03
            canid4=0x04
            canid5=0x05
            canid6=0x06
            canid7=0x07
            canid8=0x08
            canid9=0x09
            canid10=0x10
            canid11=0x11
            canid12=0x12
            canid13=0x13
            canid14=0x14
            canid15=0x15
            canid16=0x16

            mstid1=0x33
            mstid2=0x34
            mstid3=0x35
            mstid4=0x36
            mstid5=0x37
            mstid6=0x38
            mstid7=0x39
            mstid8=0x40
            mstid9=0x41
            mstid10=0x42
            mstid11=0x43
            mstid12=0x44
            mstid13=0x45
            mstid14=0x46
            mstid15=0x47
            mstid16=0x48




            can2id1=0x17
            can2id2=0x18
            can2id3=0x19
            can2id4=0x20
            can2id5=0x21
            can2id6=0x22
            can2id7=0x23
            can2id8=0x24
            can2id9=0x25
            can2id10=0x26
            can2id11=0x27
            can2id12=0x28
            can2id13=0x29
            can2id14=0x30
            can2id15=0x31
            can2id16=0x32

            mst2id1=0x49
            mst2id2=0x50
            mst2id3=0x51
            mst2id4=0x52
            mst2id5=0x53
            mst2id6=0x54
            mst2id7=0x55
            mst2id8=0x56
            mst2id9=0x57
            mst2id10=0x58
            mst2id11=0x59
            mst2id12=0x60
            mst2id13=0x61
            mst2id14=0x62
            mst2id15=0x63
            mst2id16=0x64


            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid1,
                        mst_id=mstid1))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid2,
                        mst_id=mstid2))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid3,
                        mst_id=mstid3))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid4,
                        mst_id=mstid4))
            
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid5,
                        mst_id=mstid5))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid6,
                        mst_id=mstid6))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid7,
                        mst_id=mstid7))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid8,
                        mst_id=mstid8))
            
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid9,
                        mst_id=mstid9))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid10,
                        mst_id=mstid10))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid11,
                        mst_id=mstid11))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid12,
                        mst_id=mstid12))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid13,
                        mst_id=mstid13))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid14,
                        mst_id=mstid14))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid15,
                        mst_id=mstid15))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=canid16,
                        mst_id=mstid16))

            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id1,
                        mst_id=mst2id1))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id2,
                        mst_id=mst2id2))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id3,
                        mst_id=mst2id3))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM8009,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id4,
                        mst_id=mst2id4))
            
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id5,
                        mst_id=mst2id5))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id6,
                        mst_id=mst2id6))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id7,
                        mst_id=mst2id7))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4340,  # 或者具体类型，如 DM_Motor_Type.DM4340
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id8,
                        mst_id=mst2id8))
            
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id9,
                        mst_id=mst2id9))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id10,
                        mst_id=mst2id10))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id11,
                        mst_id=mst2id11))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id12,
                        mst_id=mst2id12))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id13,
                        mst_id=mst2id13))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id14,
                        mst_id=mst2id14))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id15,
                        mst_id=mst2id15))
            init_data1.append(DmActData(
                        motorType=DM_Motor_Type.DM4310,  # 或者具体类型，如 DM_Motor_Type.DM4310
                        mode=Control_Mode.MIT_MODE,        # 如 Control_Mode.MIT_MODE
                        can_id=can2id16,
                        mst_id=mst2id16))

            external_q = np.zeros(num_valid_joints)
            
            with Motor_Control(1000000, 5000000,"FF6FDE8794E0A426999AC97505C7566B",init_data1) as control:
                # 初始化完成后，打印电机信息
                print("初始化的电机信息：")
                # 遍历所有电机（通过CAN ID）
                for can_id, motor in control.motors.items():
                    # 避免重复打印（如果之前修复了addMotor方法，这里每个电机只会出现一次）
                    print(f"CAN ID: {hex(can_id)}, Master ID: {hex(motor.GetMasterId())}, "
                        f"电机类型: {motor.GetMotorType().name}, 控制模式: {motor.GetMotorMode().name}")

                # 主循环
                
                while running.is_set():
                        
                        desired_duration = 0.001  # 秒
                        current_time = time.perf_counter()
                        # # control.control_mit(control.getMotor(canid1), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # # control.control_mit(control.getMotor(canid2), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid3), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid4), 0.0, 0.0, 0.0, 0.0, 0.0)

                        # control.control_mit(control.getMotor(canid5), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid6), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # # control.control_mit(control.getMotor(canid7), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # # control.control_mit(control.getMotor(canid8), 0.0, 0.0, 0.0, 0.0, 0.0)

                        # control.control_mit(control.getMotor(canid9), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid10), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid11), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid12), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # # control.control_mit(control.getMotor(canid13), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # # control.control_mit(control.getMotor(canid14), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid15), 0.0, 0.0, 0.0, 0.0, 0.0)
                        # control.control_mit(control.getMotor(canid16), 0.0, 0.0, 0.0, 0.0, 0.0)

                        pos1 = control.getMotor(canid1).Get_Position()
                        vel1 = control.getMotor(canid1).Get_Velocity()
                        tau1 = control.getMotor(canid1).Get_tau()
                        interval1 = control.getMotor(canid1).getTimeInterval()

                        pos2 = control.getMotor(canid2).Get_Position()
                        vel2 = control.getMotor(canid2).Get_Velocity()
                        tau2 = control.getMotor(canid2).Get_tau()
                        interval2 = control.getMotor(canid2).getTimeInterval()

                        pos3 = control.getMotor(canid3).Get_Position()
                        vel3 = control.getMotor(canid3).Get_Velocity()
                        tau3 = control.getMotor(canid3).Get_tau()
                        interval3 = control.getMotor(canid3).getTimeInterval()

                        pos4 = control.getMotor(canid4).Get_Position()
                        vel4 = control.getMotor(canid4).Get_Velocity()
                        tau4 = control.getMotor(canid4).Get_tau()
                        interval4 = control.getMotor(canid4).getTimeInterval()

                        pos5 = control.getMotor(canid5).Get_Position()
                        vel5 = control.getMotor(canid5).Get_Velocity()
                        tau5 = control.getMotor(canid5).Get_tau()
                        interval5 = control.getMotor(canid5).getTimeInterval()

                        pos6 = control.getMotor(canid6).Get_Position()
                        vel6 = control.getMotor(canid6).Get_Velocity()
                        tau6 = control.getMotor(canid6).Get_tau()
                        interval6 = control.getMotor(canid6).getTimeInterval()

                        pos7 = control.getMotor(canid7).Get_Position()
                        vel7 = control.getMotor(canid7).Get_Velocity()
                        tau7 = control.getMotor(canid7).Get_tau()
                        interval7 = control.getMotor(canid7).getTimeInterval()

                        pos8 = control.getMotor(canid8).Get_Position()
                        vel8 = control.getMotor(canid8).Get_Velocity()
                        tau8 = control.getMotor(canid8).Get_tau()
                        interval8 = control.getMotor(canid8).getTimeInterval()

                        pos9 = control.getMotor(canid9).Get_Position()
                        vel9 = control.getMotor(canid9).Get_Velocity()
                        tau9 = control.getMotor(canid9).Get_tau()
                        interval9 = control.getMotor(canid9).getTimeInterval()

                        pos10 = control.getMotor(canid10).Get_Position()
                        vel10 = control.getMotor(canid10).Get_Velocity()
                        tau10 = control.getMotor(canid10).Get_tau()
                        interval10 = control.getMotor(canid10).getTimeInterval()

                        pos11 = control.getMotor(canid11).Get_Position()
                        vel11 = control.getMotor(canid11).Get_Velocity()
                        tau11 = control.getMotor(canid11).Get_tau()
                        interval11 = control.getMotor(canid11).getTimeInterval()

                        pos12 = control.getMotor(canid12).Get_Position()
                        vel12 = control.getMotor(canid12).Get_Velocity()
                        tau12 = control.getMotor(canid12).Get_tau()
                        interval12 = control.getMotor(canid12).getTimeInterval()

                        pos13 = control.getMotor(canid13).Get_Position()
                        vel13 = control.getMotor(canid13).Get_Velocity()
                        tau13 = control.getMotor(canid13).Get_tau()
                        interval13 = control.getMotor(canid13).getTimeInterval()

                        pos14 = control.getMotor(canid14).Get_Position()
                        vel14 = control.getMotor(canid14).Get_Velocity()
                        tau14 = control.getMotor(canid14).Get_tau()
                        interval14 = control.getMotor(canid14).getTimeInterval()

                        pos15 = control.getMotor(canid15).Get_Position()
                        vel15 = control.getMotor(canid15).Get_Velocity()
                        tau15 = control.getMotor(canid15).Get_tau()
                        interval15 = control.getMotor(canid15).getTimeInterval()

                        pos16 = control.getMotor(canid16).Get_Position()
                        vel16 = control.getMotor(canid16).Get_Velocity()
                        tau16 = control.getMotor(canid16).Get_tau()
                        interval16 = control.getMotor(canid16).getTimeInterval()
                        
                        external_q[0]=pos1
                        external_q[1]=pos3
                        external_q[2]=pos5
                        external_q[3]=pos7
                        external_q[4]=pos9
                        external_q[5]=pos11
                        external_q[6]=pos13
                        external_q[7]=pos15
                        external_q[8]=pos15

                        external_q[9]=pos2
                        external_q[10]=pos4
                        external_q[11]=pos6
                        external_q[12]=pos8
                        external_q[13]=pos10
                        external_q[14]=pos12
                        external_q[15]=pos14
                        external_q[16]=pos16
                        external_q[17]=pos16

                        # 将外部角度同步到MuJoCo模型
                        for i, joint_id in enumerate(valid_joint_ids):
                            if i < len(external_q):
                                data.qpos[joint_id] = external_q[i]

                        # 更新MuJoCo模型状态（重要：修改qpos后需要更新动力学状态）
                        mujoco.mj_forward(model, data)

                        try:
                            # 截取与Pinocchio模型匹配的角度数量
                            q = external_q[:robot_model.nq]

                            # 计算重力补偿力矩
                            pin.computeGeneralizedGravity(robot_model, robot_data, q)
                            tau_gravity = robot_data.g

                            # # 清除之前的输出并打印新结果
                            # print("\033c", end="")  # 清屏
                            # print("=== OpenArm机械臂重力补偿力矩实时计算 ===")
                            # print(f"更新时间: {time.strftime('%H:%M:%S')}")
                            # print("=" * 60)

                            # # 打印左臂力矩
                            # print("\n【左臂关节重力补偿力矩】 (单位: Nm)")
                            # print("-" * 40)
                            # left_joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "finger1", "finger2"]
                            # for i, joint_name in enumerate(left_joints):
                            #     if i < len(tau_gravity[:9]):
                            #         print(f"  left_{joint_name}: {tau_gravity[i]:8.4f}")

                            # # 打印右臂力矩
                            # print("\n【右臂关节重力补偿力矩】 (单位: Nm)")
                            # print("-" * 40)
                            # right_joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "finger1", "finger2"]
                            # for i, joint_name in enumerate(right_joints):
                            #     idx = i + 9
                            #     if idx < len(tau_gravity):
                            #         print(f"  right_{joint_name}: {tau_gravity[idx]:8.4f}")

                            # print("\n" + "=" * 60)
                            # print(time.time())

                        except Exception as e:
                            print(f"\n计算重力补偿力矩时出错: {e}")

                        # 执行一个仿真步长
                        mujoco.mj_step(model, data)
                        viewer.sync()
                        time.sleep(0.01)  # 控制更新频率

                        # print("11111:")
                        # print(f"pos1: {pos1:.4f} pos2: {pos2:.4f} pos3: {pos3:.4f} pos4: {pos4:.4f}", file=sys.stderr)
                        # print(f"pos5: {pos5:.4f} ")
                        # print(f"pos6: {pos6:.4f} ")
                        # print(f"pos7: {pos7:.4f} ")
                        # print(f"pos8: {pos8:.4f} ")
                        # print(f"pos9: {pos9:.4f} pos10: {pos10:.4f} pos11: {pos11:.4f} pos12: {pos12:.4f} pos13: {pos13:.4f} pos14: {pos14:.4f} pos15: {pos15:.4f} pos16: {pos16:.4f}", file=sys.stderr)
                    # print(f"pos1: {pos1} pos3: {pos3} pos4: {pos4}", file=sys.stderr)
                        # print(f"pos1: {pos1} pos3: {pos3}", file=sys.stderr)
                        pos2_1 = control.getMotor(can2id1).Get_Position()
                        vel1 = control.getMotor(can2id1).Get_Velocity()
                        tau1 = control.getMotor(can2id1).Get_tau()
                        interval1 = control.getMotor(can2id1).getTimeInterval()

                        pos2_2 = control.getMotor(can2id2).Get_Position()
                        vel2 = control.getMotor(can2id2).Get_Velocity()
                        tau2 = control.getMotor(can2id2).Get_tau()
                        interval2 = control.getMotor(can2id2).getTimeInterval()

                        pos2_3 = control.getMotor(can2id3).Get_Position()
                        vel3 = control.getMotor(can2id3).Get_Velocity()
                        tau3 = control.getMotor(can2id3).Get_tau()
                        interval3 = control.getMotor(can2id3).getTimeInterval()

                        pos2_4 = control.getMotor(can2id4).Get_Position()
                        vel4 = control.getMotor(can2id4).Get_Velocity()
                        tau4 = control.getMotor(can2id4).Get_tau()
                        interval4 = control.getMotor(can2id4).getTimeInterval()

                        pos2_5 = control.getMotor(can2id5).Get_Position()
                        vel5 = control.getMotor(can2id5).Get_Velocity()
                        tau5 = control.getMotor(can2id5).Get_tau()
                        interval5 = control.getMotor(can2id5).getTimeInterval()

                        pos2_6 = control.getMotor(can2id6).Get_Position()
                        vel6 = control.getMotor(can2id6).Get_Velocity()
                        tau6 = control.getMotor(can2id6).Get_tau()
                        interval6 = control.getMotor(can2id6).getTimeInterval()

                        pos2_7 = control.getMotor(can2id7).Get_Position()
                        vel7 = control.getMotor(can2id7).Get_Velocity()
                        tau7 = control.getMotor(can2id7).Get_tau()
                        interval7 = control.getMotor(can2id7).getTimeInterval()

                        pos2_8 = control.getMotor(can2id8).Get_Position()
                        vel8 = control.getMotor(can2id8).Get_Velocity()
                        tau8 = control.getMotor(can2id8).Get_tau()
                        interval8 = control.getMotor(can2id8).getTimeInterval()

                        pos2_9 = control.getMotor(can2id9).Get_Position()
                        vel9 = control.getMotor(can2id9).Get_Velocity()
                        tau9 = control.getMotor(can2id9).Get_tau()
                        interval9 = control.getMotor(can2id9).getTimeInterval()

                        pos2_10 = control.getMotor(can2id10).Get_Position()
                        vel10 = control.getMotor(can2id10).Get_Velocity()
                        tau10 = control.getMotor(can2id10).Get_tau()
                        interval10 = control.getMotor(can2id10).getTimeInterval()

                        pos2_11 = control.getMotor(can2id11).Get_Position()
                        vel11 = control.getMotor(can2id11).Get_Velocity()
                        tau11 = control.getMotor(can2id11).Get_tau()
                        interval11 = control.getMotor(can2id11).getTimeInterval()

                        pos2_12 = control.getMotor(can2id12).Get_Position()
                        vel12 = control.getMotor(can2id12).Get_Velocity()
                        tau12 = control.getMotor(can2id12).Get_tau()
                        interval12 = control.getMotor(can2id12).getTimeInterval()

                        pos2_13 = control.getMotor(can2id13).Get_Position()
                        vel13 = control.getMotor(can2id13).Get_Velocity()
                        tau13 = control.getMotor(can2id13).Get_tau()
                        interval13 = control.getMotor(can2id13).getTimeInterval()

                        pos2_14 = control.getMotor(can2id14).Get_Position()
                        vel14 = control.getMotor(can2id14).Get_Velocity()
                        tau14 = control.getMotor(can2id14).Get_tau()
                        interval14 = control.getMotor(can2id14).getTimeInterval()

                        pos2_15 = control.getMotor(can2id15).Get_Position()
                        vel15 = control.getMotor(can2id15).Get_Velocity()
                        tau15 = control.getMotor(can2id15).Get_tau()
                        interval15 = control.getMotor(can2id15).getTimeInterval()

                        pos2_16 = control.getMotor(can2id16).Get_Position()
                        vel16 = control.getMotor(can2id16).Get_Velocity()
                        tau16 = control.getMotor(can2id16).Get_tau()
                        interval16 = control.getMotor(can2id16).getTimeInterval()

                        theta1 = pos1
                        theta2 = -pos1 + pos7 
                        theta3 = pos1 - pos7 + pos13

                        # theta4 = pos3

                        target1 = 0.50*math.sin(theta3)
                        target2 = -target1 + 2.5*math.sin(theta2)
                        target3 = -target2 + 6.5*math.sin(theta1)
                        # target4 = 7*math.sin(theta4)

                        # control.control_mit(control.getMotor(canid1), 0.0, 0.0, 0.0, 0.0, target3)
                        # control.control_mit(control.getMotor(canid7), 0.0, 0.0, 0.0, 0.0, target2)
                        # control.control_mit(control.getMotor(canid13), 0.0, 0.0, 0.0, 0.0, target1)
                        # # control.control_mit(control.getMotor(canid3), 0.0, 0.0, 0.0, 0.0, target4)

                        # print(f"theta: {theta1,theta2,theta3}")
                        # print(f"target: {target1,target2,target3}")

                        theta12 = pos2
                        theta22 = pos2 + pos8
                        theta32 = pos2 + pos8 + pos14

                        target12 = 0.60*math.sin(theta32)
                        target22 = target12 + 2.5*math.sin(theta22)
                        target32 = target22 + 6.5*math.sin(theta12)

                        # control.control_mit(control.getMotor(canid2), 0.0, 0.0, 0.0, 0.0, target32)
                        # control.control_mit(control.getMotor(canid8), 0.0, 0.0, 0.0, 0.0, target22)
                        # control.control_mit(control.getMotor(canid14), 0.0, 0.0, 0.0, 0.0, target12)

                        # print(f"theta2: {theta12,theta22,theta32}")
                        # print(f"target2: {target12,target22,target32}")

                        control.control_mit(control.getMotor(canid1), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[0])
                        control.control_mit(control.getMotor(canid2), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[9])
                        control.control_mit(control.getMotor(canid3), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[1])
                        control.control_mit(control.getMotor(canid4), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[10])

                        control.control_mit(control.getMotor(canid5), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[2])
                        control.control_mit(control.getMotor(canid6), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[11])
                        control.control_mit(control.getMotor(canid7), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[3])
                        control.control_mit(control.getMotor(canid8), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[12])

                        control.control_mit(control.getMotor(canid9), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[4])
                        control.control_mit(control.getMotor(canid10), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[13])
                        control.control_mit(control.getMotor(canid11), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[5])
                        control.control_mit(control.getMotor(canid12), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[14])
                        control.control_mit(control.getMotor(canid13), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[6])
                        control.control_mit(control.getMotor(canid14), 0.0, 0.0, 0.0, 0.0,  0.8*tau_gravity[15])
                        control.control_mit(control.getMotor(canid15), 0.0, 0.0, 0, 0.0, 0)
                        control.control_mit(control.getMotor(canid16), 0.0, 0.0, 0, 0.0, 0)


                        # 夹爪张开助力
                        # control.control_mit(control.getMotor(canid14), 0.0, 0.0, 0.0, 0.0, 0.15)
                        # control.control_mit(control.getMotor(canid16), 0.0, 0.0, 0.0, 0.0, 0.15)

# !!!下面记得取消注释
                        control.control_mit(control.getMotor(can2id1), 20.0, 0.5, pos1, 0.0,  0.8*tau_gravity[0])
                        control.control_mit(control.getMotor(can2id2), 20.0, 0.5, pos2, 0.0,   0.85*tau_gravity[9])
                        control.control_mit(control.getMotor(can2id3), 20.0, 0.5, pos3, 0.0,  0.8*tau_gravity[1])
                        control.control_mit(control.getMotor(can2id4), 20.0, 0.5, pos4, 0.0,  0.8*tau_gravity[10])

                        control.control_mit(control.getMotor(can2id5), 20.0, 0.5, pos5, 0.0,  0.8*tau_gravity[2])
                        control.control_mit(control.getMotor(can2id6), 20.0, 0.5, pos6, 0.0,  0.8*tau_gravity[11])
                        control.control_mit(control.getMotor(can2id7), 20.0, 0.5, pos7, 0.0,  0.8*tau_gravity[3])
                        control.control_mit(control.getMotor(can2id8), 20.0, 0.5, pos8, 0.0,  0.8*tau_gravity[12])

                        control.control_mit(control.getMotor(can2id9), 20.0, 0.5, pos9, 0.0,  0.8*tau_gravity[4])
                        control.control_mit(control.getMotor(can2id10), 20.0, 0.5, pos10, 0.0,  0.8*tau_gravity[13])
                        control.control_mit(control.getMotor(can2id11), 20.0, 0.5, pos11, 0.0,  0.8*tau_gravity[5])
                        control.control_mit(control.getMotor(can2id12), 20.0, 0.5, pos12, 0.0,  0.8*tau_gravity[14])

                        control.control_mit(control.getMotor(can2id13), 20.0, 0.5, pos13, 0.0,  0.8*tau_gravity[6])
                        control.control_mit(control.getMotor(can2id14), 20.0, 0.5, pos14, 0.0,  0.8*tau_gravity[15])
                        control.control_mit(control.getMotor(can2id15), 1.50, 0.5, pos15, 0.0, 0)
                        control.control_mit(control.getMotor(can2id16), 1.50, 0.5, pos16, 0.0, 0)

                        
                        
                        # print("2222:")
                        # print(f"pos1: {pos1:.4f} pos2: {pos2:.4f} pos3: {pos3:.4f} pos4: {pos4:.4f}", file=sys.stderr)
                        # print(f"pos5: {pos5:.4f} ")
                        # print(f"pos6: {pos6:.4f} ")
                        # print(f"pos7: {pos7:.4f} ")
                        # print(f"pos8: {pos8:.4f} ")
                        # print(f"pos9: {pos9:.4f} pos10: {pos10:.4f} pos11: {pos11:.4f} pos12: {0:.4f} pos13: {pos13:.4f} pos14: {pos14:.4f} pos15: {pos15:.4f} pos16: {pos16:.4f}", file=sys.stderr)
                        
                    # print(f"pos1: {pos1} pos3: {pos3} pos4: {pos4}", file=sys.stderr)
                        # print(f"pos1: {pos1} pos3: {pos3}", file=sys.stderr)

                        # theta1 = pos1
                        # theta2 = -pos1 + pos7 
                        # theta3 = pos1 - pos7 + pos13

                        # # theta4 = pos3

                        # target1 = 0.50*math.sin(theta3)
                        # target2 = -target1 + 2.5*math.sin(theta2)
                        # target3 = -target2 + 6.5*math.sin(theta1)
                        # target4 = 7*math.sin(theta4)

                        # control.control_mit(control.getMotor(can2id1), 20.0, 0.5, pos1, 0.0, target3)
                        # control.control_mit(control.getMotor(can2id7), 20.0, 0.5, pos7, 0.0, target2)
                        # control.control_mit(control.getMotor(can2id13), 20.0, 0.5, pos13, 0.0, target1)
                        # control.control_mit(control.getMotor(can2id3), 0.0, 0.5, 0.0, 0.0, target4)

                        # print(f"theta: {theta1,theta2,theta3}")
                        # print(f"target: {target1,target2,target3}")

                        # theta12 = pos2
                        # theta22 = pos2 + pos8
                        # theta32 = pos2 + pos8 + pos14

                        # target12 = 0.60*math.sin(theta32)
                        # target22 = target12 + 2.5*math.sin(theta22)
                        # target32 = target22 + 6.5*math.sin(theta12)

                        # control.control_mit(control.getMotor(can2id2), 20.0, 0.5, pos2, 0.0, target32)
                        # control.control_mit(control.getMotor(can2id8), 20.0, 0.5, pos8, 0.0, target22)
                        # control.control_mit(control.getMotor(can2id14), 20.0, 0.5, pos14, 0.0, target12)

                        # print(f"theta2: {theta12,theta22,theta32}")
                        # print(f"target2: {target12,target22,target32}")

                        sleep_till = current_time + desired_duration
                        now = time.perf_counter()
                        if sleep_till > now:
                            time.sleep(sleep_till - now)
                        
                print("The program exited safely.") 
        except Exception as e:
            print(f"Error: hardware interface exception: {e}", file=sys.stderr)
        finally:
            #control.close()
            #control2.close()
            pass


