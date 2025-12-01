import mujoco.viewer
import time
import pinocchio as pin
import numpy as np

def main():
    # 设置模型路径 - 根据您提供的文件结构
    xml_path = "./mode/scene.xml"
    urdf_path = "./mode/openarm_bimanual.urdf"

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

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 设置相机位置，便于观察
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 160
        viewer.cam.lookat[0] = 0.3
        viewer.cam.lookat[1] = 0.0
        viewer.cam.lookat[2] = 0.4
        viewer.cam.elevation = -10

        print("\n=== OpenArm机械臂重力补偿力矩实时计算 ===")
        print("拖动关节时，终端将显示各关节的重力补偿力矩")
        print("=" * 60)

        while viewer.is_running():
            # 获取当前关节角度
            q = np.zeros(robot_model.nq)
            for i, joint_id in enumerate(valid_joint_ids[:len(q)]):
                q[i] = data.qpos[joint_id]

            try:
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
                print("\n【右臂关节重力补偿补偿力矩】 (单位: Nm)")
                print("-" * 40)
                right_joints = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "finger1", "finger2"]
                for i, joint_name in enumerate(right_joints):
                    idx = i + 9
                    if idx < len(tau_gravity):
                        print(f"  right_{joint_name}: {tau_gravity[idx]:8.4f}")

                print("\n" + "=" * 60)
                print("提示: 在可视化窗口中拖动关节可实时查看力矩")

            except Exception as e:
                print(f"\n计算重力补偿补偿力矩时出错: {e}")

            # 执行一个仿真步长
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.01)  # 控制更新频率

if __name__ == "__main__":
    main()