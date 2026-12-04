"""Load tool geometry using the original checker's registered TCP transform."""
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

import hashlib


def file_hash(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def origin_matrix(element):
    matrix = np.eye(4)
    if element is not None:
        xyz = np.asarray([float(x) for x in element.get("xyz", "0 0 0").split()])
        rpy = np.asarray([float(x) for x in element.get("rpy", "0 0 0").split()])
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite(np.r_[xyz, rpy]).all():
            raise ValueError("Xacro origin must contain three finite numeric XYZ and RPY values")
        matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
        matrix[:3, 3] = xyz
    return matrix


def resolve_xacro(data_root, value=""):
    if value:
        path = Path(value).expanduser()
        return (path if path.is_absolute() else Path(data_root) / path).resolve(strict=True)
    for root in (Path(data_root), *Path(data_root).parents):
        path = root / "src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro"
        if path.is_file():
            return path.resolve()
    raise FileNotFoundError("Select the workcell_macro.xacro file under Collision checking")


def load_collada(path):
    """Apply COLLADA scene transforms and declared units, retaining every triangle."""
    import collada
    document = collada.Collada(str(path))
    if document.scene is None:
        raise ValueError("The COLLADA tool mesh has no active scene")
    vertices, faces, offset = [], [], 0
    for geometry in document.scene.objects("geometry"):
        for primitive in geometry.primitives():
            if isinstance(primitive, collada.polylist.BoundPolylist):
                primitive = primitive.triangleset()
            if not isinstance(primitive, collada.triangleset.BoundTriangleSet):
                continue
            points = np.asarray(primitive.vertex, float)
            indices = np.asarray(primitive.vertex_index, np.int32).reshape(-1, 3)
            vertices.append(points)
            faces.append(indices + offset)
            offset += len(points)
    if not faces:
        raise ValueError("The COLLADA tool mesh contains no triangles")
    # Asset up-axis describes the tool's local coordinates; preserve them as URDF does.
    return np.vstack(vertices) * float(document.assetInfo.unitmeter or 1), np.vstack(faces)


@dataclass(frozen=True)
class ToolGeometry:
    vertices: np.ndarray
    faces: np.ndarray
    target_from_model: np.ndarray
    xacro_path: Path
    mesh_path: Path
    metadata: dict
    pose_frame_yaw_deg: float = 0.

    def world_transform(self, endpoint, axis):
        """Place the registered nozzle TCP at the bead-generating endpoint."""
        from .extruder_collision import rotation_from_z_axis
        transform = np.eye(4)
        transform[:3, :3] = rotation_from_z_axis(axis)
        transform[:3, 3] = endpoint
        if self.pose_frame_yaw_deg:
            yaw = Rotation.from_euler("z", self.pose_frame_yaw_deg, degrees=True).as_matrix()
            transform[:3, :3] = yaw.T @ rotation_from_z_axis(yaw @ np.asarray(axis))
        return transform @ self.target_from_model

    @classmethod
    def load(cls, xacro_path, mesh_override=None, *, pose_frame_yaw_deg=0.):
        path = Path(xacro_path).resolve(strict=True)
        root = ET.parse(path).getroot()
        joints = {joint.get("name"): joint for joint in root.iter("joint")}
        joint = joints.get("tool0_to_extruder_tcp")
        if joint is None or joint.get("type") != "fixed":
            raise ValueError("Xacro requires a fixed tool0_to_extruder_tcp joint")
        parent = joint.find("parent")
        child = joint.find("child")
        if (parent is None or not parent.get("link", "").endswith("tool0")
                or child is None or child.get("link") != "extruder_tcp" or joint.find("origin") is None):
            raise ValueError("The TCP joint must be relative to tool0")
        source_robot_tcp = origin_matrix(joint.find("origin"))
        from .extruder_collision import TOOL0_TCP_XYZ, TOOL0_TCP_RPY, transform_from_xyz_rpy
        tool0_tcp = transform_from_xyz_rpy(TOOL0_TCP_XYZ, TOOL0_TCP_RPY)
        link = next((node for node in root.iter("link") if node.get("name") == "clay_extruder"), None)
        collision = link.find("collision") if link is not None else None
        mesh = collision.find("geometry/mesh") if collision is not None else None
        attachment = next((j for j in joints.values() if j.find("child") is not None
                           and j.find("child").get("link") == "clay_extruder"), None)
        if (mesh is None or attachment is None or attachment.get("type") != "fixed" or attachment.find("parent") is None
                or attachment.find("parent").get("link") != parent.get("link")):
            raise ValueError("Expected a clay_extruder collision mesh fixed directly to tool0")
        if mesh_override:
            mesh_path = Path(mesh_override).expanduser().resolve(strict=True)
        else:
            filename = mesh.get("filename", "")
            prefix = "package://ur20_workcell/"
            if not filename.startswith(prefix):
                raise ValueError("Select a tool mesh override for this Xacro mesh URI")
            mesh_path = (path.parent.parent / filename[len(prefix):]).resolve(strict=True)
        vertices, faces = load_collada(mesh_path)
        scale = np.array([float(x) for x in mesh.get("scale", "1 1 1").split()])
        if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale <= 0):
            raise ValueError("Invalid Xacro collision mesh scale")
        # Restore the complete calibration registered by the original checker.
        vertices = vertices * scale
        target_from_model = np.linalg.inv(tool0_tcp)
        if not np.isfinite(vertices).all():
            raise ValueError("Tool mesh contains non-finite vertices")
        metadata = dict(xacro=str(path), xacro_sha256=file_hash(path), mesh=str(mesh_path),
                        mesh_sha256=file_hash(mesh_path), tool0_tcp=tool0_tcp.tolist(),
                        anchor="registered_checker_tcp", tcp_translation_applied=True,
                        calibration_source="lib_scalar.extruder_collision.TOOL0_TCP_XYZ/TOOL0_TCP_RPY",
                        source_robot_tcp=source_robot_tcp.tolist(), xacro_tcp_applied=False,
                        pose_frame_yaw_deg=float(pose_frame_yaw_deg),
                        target_from_model=target_from_model.tolist(),
                        tool_vertices=len(vertices), tool_triangles=len(faces), excluded_tool_parts=False)
        return cls(vertices, faces, target_from_model, path, mesh_path, metadata, float(pose_frame_yaw_deg))
