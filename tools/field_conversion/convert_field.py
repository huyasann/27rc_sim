"""Convert the existing field URDF to a static SDF without changing its layout."""

from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

SCRIPT_DIRECTORY = Path(__file__).resolve().parent  # 当前转换脚本所在目录
SOURCE_URDF_PATH = SCRIPT_DIRECTORY / "source" / "field.urdf"  # 只读原场地描述
SOURCE_MESH_DIRECTORY = SCRIPT_DIRECTORY / "source" / "meshes"  # 只读原坡道网格目录
OUTPUT_DIRECTORY = SCRIPT_DIRECTORY / "generated"  # Gazebo 模型生成目录
MODEL_NAME = "rc27_field"  # Gazebo 静态场地模型名
SDF_VERSION = "1.6"  # Gazebo Classic 11 支持的 SDF 版本
FLOAT_COMPARISON_TOLERANCE = 1e-12  # 数值等价检查允许的浮点舍入误差
IDENTITY_ROTATION = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))  # 单位旋转矩阵
ZERO_TRANSLATION = (0.0, 0.0, 0.0)  # 根坐标零平移，单位 m
COLLISION_FRICTION_COEFFICIENT = "1.0"  # 新增碰撞的 ODE 摩擦系数
MESH_URI_PREFIX = f"model://{MODEL_NAME}/meshes/"  # 复制后坡道网格的模型 URI 前缀
FLOAT_FORMAT = ".17g"  # 保留双精度数值的文本格式


def numbers(text):
    return tuple(float(value) for value in text.split())


def format_numbers(values):
    return " ".join(format(value, FLOAT_FORMAT) for value in values)


def rotation_from_rpy(angles):
    roll, pitch, yaw = angles  # 输入绕 X/Y/Z 的旋转角，单位 rad

    cosine_roll, sine_roll = math.cos(roll), math.sin(roll)  # 横滚角三角函数
    cosine_pitch, sine_pitch = math.cos(pitch), math.sin(pitch)  # 俯仰角三角函数
    cosine_yaw, sine_yaw = math.cos(yaw), math.sin(yaw)  # 偏航角三角函数

    return (
        (cosine_yaw * cosine_pitch, cosine_yaw * sine_pitch * sine_roll - sine_yaw * cosine_roll, cosine_yaw * sine_pitch * cosine_roll + sine_yaw * sine_roll),
        (sine_yaw * cosine_pitch, sine_yaw * sine_pitch * sine_roll + cosine_yaw * cosine_roll, sine_yaw * sine_pitch * cosine_roll - cosine_yaw * sine_roll),
        (-sine_pitch, cosine_pitch * sine_roll, cosine_pitch * cosine_roll),
    )


def rpy_from_rotation(rotation):
    pitch = math.asin(max(-1.0, min(1.0, -rotation[2][0])))  # 从旋转矩阵恢复俯仰角
    return (math.atan2(rotation[2][1], rotation[2][2]), pitch, math.atan2(rotation[1][0], rotation[0][0]))


def compose_transform(parent_transform, local_transform):
    parent_rotation, parent_translation = parent_transform  # 输入父坐标变换
    local_rotation, local_translation = local_transform  # 输入局部坐标变换

    rotation = tuple(tuple(sum(parent_rotation[row][index] * local_rotation[index][column] for index in range(3)) for column in range(3)) for row in range(3))  # 合成旋转
    translation = tuple(parent_translation[row] + sum(parent_rotation[row][index] * local_translation[index] for index in range(3)) for row in range(3))  # 合成平移

    return rotation, translation


def read_origin(origin):
    if origin is None:
        return IDENTITY_ROTATION, ZERO_TRANSLATION
    return rotation_from_rpy(numbers(origin.get("rpy", "0 0 0"))), numbers(origin.get("xyz", "0 0 0"))


def sdf_pose(transform):
    rotation, translation = transform  # 输入刚体变换
    return translation + rpy_from_rotation(rotation)


def geometry_signature(geometry, source_format):
    shape = geometry[0]  # 输入几何类型节点
    if source_format:
        if shape.tag == "box":
            return {"type": "box", "size": list(numbers(shape.get("size")))}
        if shape.tag == "cylinder":
            return {"type": "cylinder", "radius": float(shape.get("radius")), "length": float(shape.get("length"))}
        if shape.tag == "sphere":
            return {"type": "sphere", "radius": float(shape.get("radius"))}
        if shape.tag == "mesh":
            return {"type": "mesh", "filename": Path(shape.get("filename")).name, "scale": list(numbers(shape.get("scale", "1 1 1")))}
    else:
        if shape.tag == "box":
            return {"type": "box", "size": list(numbers(shape.findtext("size")))}
        if shape.tag == "cylinder":
            return {"type": "cylinder", "radius": float(shape.findtext("radius")), "length": float(shape.findtext("length"))}
        if shape.tag == "sphere":
            return {"type": "sphere", "radius": float(shape.findtext("radius"))}
        if shape.tag == "mesh":
            return {"type": "mesh", "filename": Path(shape.findtext("uri")).name, "scale": list(numbers(shape.findtext("scale", "1 1 1")))}
    raise ValueError(f"Unsupported geometry: {shape.tag}")


def make_sdf_geometry(source_geometry):
    signature = geometry_signature(source_geometry, True)  # 输入几何的数值描述

    geometry = ET.Element("geometry")  # 输出 SDF 几何根节点
    shape = ET.SubElement(geometry, signature["type"])  # 输出几何类型节点
    for key, value in signature.items():
        if key == "type":
            continue
        ET.SubElement(shape, "uri" if key == "filename" else key).text = MESH_URI_PREFIX + value if key == "filename" else format_numbers(value) if isinstance(value, list) else format(value, FLOAT_FORMAT)
    return geometry


def compare_values(expected, actual, location):
    if isinstance(expected, dict):
        assert expected.keys() == actual.keys(), location
        for key in expected:
            compare_values(expected[key], actual[key], f"{location}/{key}")
    elif isinstance(expected, (tuple, list)):
        assert len(expected) == len(actual), location
        for index, (expected_item, actual_item) in enumerate(zip(expected, actual)):
            compare_values(expected_item, actual_item, f"{location}/{index}")
    elif isinstance(expected, (int, float)):
        assert abs(expected - actual) <= FLOAT_COMPARISON_TOLERANCE, (location, expected, actual)
    else:
        assert expected == actual, (location, expected, actual)


def main():
    source_bytes = SOURCE_URDF_PATH.read_bytes()  # 输入文件原始字节，供完整性校验
    source_root = ET.fromstring(source_bytes)  # 输入 URDF 树

    source_links = {link.get("name"): link for link in source_root.findall("link")}  # 输入 link 索引
    source_joints = {joint.find("child").get("link"): joint for joint in source_root.findall("joint")}  # 子 link 到父关节的索引
    material_colors = {material.get("name"): numbers(material.find("color").get("rgba")) for material in source_root.findall("material")}  # 全局材质的原 RGBA
    transforms = {}  # 按 link 名缓存累计变换
    expected_links = {}  # 转换前的逐 link 可比较数值
    mesh_hashes = {}  # 复制前后网格的哈希清单

    def cumulative_transform(link_name):
        if link_name in transforms:
            return transforms[link_name]
        if link_name not in source_joints:
            transforms[link_name] = IDENTITY_ROTATION, ZERO_TRANSLATION
        else:
            joint = source_joints[link_name]  # 当前 link 对应的原关节
            assert joint.get("type") == "fixed", joint.get("name")
            transforms[link_name] = compose_transform(cumulative_transform(joint.find("parent").get("link")), read_origin(joint.find("origin")))
        return transforms[link_name]

    OUTPUT_DIRECTORY.mkdir(parents=True, exist_ok=True)
    (OUTPUT_DIRECTORY / "meshes").mkdir(exist_ok=True)
    sdf_root = ET.Element("sdf", {"version": SDF_VERSION})  # 输出 SDF 根节点
    model = ET.SubElement(sdf_root, "model", {"name": MODEL_NAME})  # 输出静态场地模型
    ET.SubElement(model, "static").text = "true"

    for link_name, source_link in source_links.items():
        link_pose = sdf_pose(cumulative_transform(link_name))  # 输入固定链合成后的 link 位姿
        sdf_link = ET.SubElement(model, "link", {"name": link_name})  # 输出同名 link
        ET.SubElement(sdf_link, "pose").text = format_numbers(link_pose)
        expected_links[link_name] = {"pose": list(link_pose), "visuals": []}
        for visual_index, source_visual in enumerate(source_link.findall("visual")):
            visual_pose = sdf_pose(read_origin(source_visual.find("origin")))  # 输入 visual 的局部位姿
            source_material = source_visual.find("material")  # 输入 visual 材质节点
            local_color = source_material.find("color") if source_material is not None else None  # 输入局部覆盖颜色
            rgba = numbers(local_color.get("rgba")) if local_color is not None else material_colors[source_material.get("name")]  # 解析原 visual 的 RGBA
            source_geometry = source_visual.find("geometry")  # 输入 visual 几何

            sdf_visual = ET.SubElement(sdf_link, "visual", {"name": f"visual_{visual_index}"})  # 输出 visual
            ET.SubElement(sdf_visual, "pose").text = format_numbers(visual_pose)
            sdf_visual.append(make_sdf_geometry(source_geometry))
            material = ET.SubElement(sdf_visual, "material")  # 输出数值材质，避免 Gazebo 命名色替换
            ET.SubElement(material, "ambient").text = format_numbers(rgba)
            ET.SubElement(material, "diffuse").text = format_numbers(rgba)
            ET.SubElement(material, "specular").text = "0 0 0 1"
            collision = ET.SubElement(sdf_link, "collision", {"name": f"collision_{visual_index}"})  # 新增同几何碰撞，包含薄色面
            ET.SubElement(collision, "pose").text = format_numbers(visual_pose)
            collision.append(deepcopy(sdf_visual.find("geometry")))
            friction = ET.SubElement(ET.SubElement(ET.SubElement(collision, "surface"), "friction"), "ode")  # 新增基本接触摩擦
            ET.SubElement(friction, "mu").text = COLLISION_FRICTION_COEFFICIENT
            ET.SubElement(friction, "mu2").text = COLLISION_FRICTION_COEFFICIENT
            expected_links[link_name]["visuals"].append({"pose": list(visual_pose), "geometry": geometry_signature(source_geometry, True), "rgba": list(rgba)})

            if source_geometry[0].tag == "mesh":
                mesh_name = Path(source_geometry[0].get("filename")).name  # 输入网格文件名
                source_mesh = SOURCE_MESH_DIRECTORY / mesh_name  # 原始网格路径
                destination_mesh = OUTPUT_DIRECTORY / "meshes" / mesh_name  # 复制后网格路径
                shutil.copyfile(source_mesh, destination_mesh)
                mesh_hashes[mesh_name] = {"source_sha256": hashlib.sha256(source_mesh.read_bytes()).hexdigest(), "copied_sha256": hashlib.sha256(destination_mesh.read_bytes()).hexdigest()}
                assert mesh_hashes[mesh_name]["source_sha256"] == mesh_hashes[mesh_name]["copied_sha256"]

    ET.indent(sdf_root, space="  ")
    ET.ElementTree(sdf_root).write(OUTPUT_DIRECTORY / "model.sdf", encoding="utf-8", xml_declaration=True)
    actual_links = {}  # 从落盘 SDF 重新读取的检查数据
    for sdf_link in ET.parse(OUTPUT_DIRECTORY / "model.sdf").getroot().findall("model/link"):
        actual_links[sdf_link.get("name")] = {"pose": list(numbers(sdf_link.findtext("pose"))), "visuals": []}
        for sdf_visual in sdf_link.findall("visual"):
            diffuse_rgba = list(numbers(sdf_visual.findtext("material/diffuse")))  # 落盘材质漫反射 RGBA
            assert diffuse_rgba == list(numbers(sdf_visual.findtext("material/ambient")))
            actual_links[sdf_link.get("name")]["visuals"].append({"pose": list(numbers(sdf_visual.findtext("pose"))), "geometry": geometry_signature(sdf_visual.find("geometry"), False), "rgba": diffuse_rgba})
        for collision, visual in zip(sdf_link.findall("collision"), sdf_link.findall("visual")):
            assert ET.tostring(collision.find("geometry")) == ET.tostring(visual.find("geometry"))
            assert collision.findtext("pose") == visual.findtext("pose")
    compare_values(expected_links, actual_links, "links")

    manifest = {  # 输出转换和逐项校验证据
        "status": "passed", "source_file": SOURCE_URDF_PATH.relative_to(SCRIPT_DIRECTORY).as_posix(),
        "source_sha256": hashlib.sha256(source_bytes).hexdigest(),
        "model_name": MODEL_NAME, "sdf_version": SDF_VERSION,
        "link_count": len(source_links), "visual_count": sum(len(record["visuals"]) for record in expected_links.values()),
        "collision_count": len(model.findall("link/collision")), "mesh_hashes": mesh_hashes,
        "comparison": "All source and generated link poses, local visual poses, geometry dimensions/scales and RGBA values match numerically; mesh bytes match SHA256.",
        "collision_policy": "Every visual receives the same collision geometry and local pose, including thin painted overlays; this preserves the existing geometry without inferring physical paint semantics. All source objects remain fixed/static.",
        "links": expected_links,
    }
    (OUTPUT_DIRECTORY / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUTPUT_DIRECTORY / "model.config").write_text(f'<?xml version="1.0"?>\n<model><name>{MODEL_NAME}</name><version>1.0</version><sdf version="{SDF_VERSION}">model.sdf</sdf><description>Existing 27rc field; unchanged visual geometry and colors, with matching static collisions.</description></model>\n', encoding="utf-8")
    print(json.dumps({key: value for key, value in manifest.items() if key != "links"}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
