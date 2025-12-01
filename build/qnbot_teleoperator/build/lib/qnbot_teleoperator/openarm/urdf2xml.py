import mujoco

# 直接使用原始URDF文件进行转换
urdf_path = "/home/jyzx/openarm/mode/openarm_bimanual.urdf"
xml_path = "/home/jyzx/openarm/mode/openarm_bimanual.xml"

print("开始MuJoCo转换测试...")

try:
    mjcf_model = mujoco.MjModel.from_xml_path(urdf_path)
    mujoco.mj_saveLastXML(xml_path, mjcf_model)
    
    print(f"✅ 转换成功!")
    print(f"MuJoCo XML文件: {xml_path}")
    
except Exception as e:
    print(f"❌ 转换失败: {e}")