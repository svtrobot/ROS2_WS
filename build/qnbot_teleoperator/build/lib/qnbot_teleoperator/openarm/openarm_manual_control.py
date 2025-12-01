import mujoco.viewer
import time

def main():
    xml_path = "./mode/scene.xml"

    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)

    # 获取关节数量并设置控制信号
    num_joints = model.nu
    print(f"模型关节数量: {num_joints}")
    data.ctrl[:] = [0.0] * num_joints

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 设置相机位置，便于观察
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 160
        viewer.cam.lookat[2] += 0.35
        viewer.cam.elevation = -10

        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.002) # 让动画速度变慢，不然更新太快看不清机械臂的运动过程

if __name__ == "__main__":
    main()