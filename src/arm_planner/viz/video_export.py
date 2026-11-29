"""Multi-camera MP4 export matching canvas assets (URDF/tool STL + obstacles)."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Optional

import numpy as np

CAMERA_PRESETS: dict[str, dict[str, float]] = {
    "iso": {"elev": 28.0, "azim": -55.0, "dist": 2.4},
    "front": {"elev": 12.0, "azim": -90.0, "dist": 2.6},
    "side": {"elev": 12.0, "azim": 0.0, "dist": 2.6},
    "top": {"elev": 88.0, "azim": -90.0, "dist": 2.8},
    "rear": {"elev": 12.0, "azim": 90.0, "dist": 2.6},
}

# Canvas-like colors (bright enough for video players)
_BG = "#526882"
_ARM = "#e2e8f0"
_TOOL = "#c4b5fd"
_PATH = "#5eead4"
_TRAJ = "#fbbf24"
_OBS = "#f59e0b"
_GRID = "#64748b"


def list_camera_presets() -> list[dict[str, Any]]:
    return [
        {"id": k, "elev": v["elev"], "azim": v["azim"], "dist": v["dist"]}
        for k, v in CAMERA_PRESETS.items()
    ]


def _resolve_cameras(cameras: list[Any] | None) -> list[tuple[str, dict[str, float]]]:
    if not cameras:
        return [("iso", dict(CAMERA_PRESETS["iso"]))]
    out: list[tuple[str, dict[str, float]]] = []
    for item in cameras:
        if isinstance(item, str):
            key = item.strip().lower()
            if key not in CAMERA_PRESETS:
                raise ValueError(f"未知机位预设: {item}（可选 {list(CAMERA_PRESETS)}）")
            out.append((key, dict(CAMERA_PRESETS[key])))
        elif isinstance(item, dict):
            name = str(item.get("id") or item.get("name") or f"cam{len(out)}")
            base = dict(CAMERA_PRESETS.get(name, CAMERA_PRESETS["iso"]))
            for k in ("elev", "azim", "dist"):
                if item.get(k) is not None:
                    base[k] = float(item[k])
            out.append((name, base))
        else:
            raise ValueError("cameras[] 元素须为预设名字符串或 {id,elev,azim,dist}")
    if not out:
        raise ValueError("至少需要一个机位")
    if len(out) > 4:
        raise ValueError("最多 4 个机位（grid/sequence）")
    return out


def _find_frame_by_time(frames: list[dict[str, Any]], t: float) -> dict[str, Any]:
    if not frames:
        raise ValueError("无帧可渲染")
    if t <= 0:
        return frames[0]
    for fr in frames:
        ti = fr.get("t")
        if ti is not None and float(ti) >= t:
            return fr
    return frames[-1]


def _sample_playback_frames(
    frames: list[dict[str, Any]],
    *,
    source: str,
    speed: float,
    fps: float,
    max_duration_s: float,
) -> list[dict[str, Any]]:
    if not frames:
        raise ValueError("无路径/轨迹帧")
    speed = max(0.05, float(speed))
    fps = max(1.0, float(fps))
    max_n = max(1, int(float(max_duration_s) * fps))

    timed = source == "trajectory" and frames[0].get("t") is not None
    if timed:
        t_end = float(frames[-1].get("t") or 0.0)
        if t_end <= 1e-9:
            timed = False
    if timed:
        wall_dur = float(frames[-1]["t"]) / speed
        n = min(max_n, max(2, int(wall_dur * fps) + 1))
        sim_times = np.linspace(0.0, float(frames[-1]["t"]), n)
        return [_find_frame_by_time(frames, float(t)) for t in sim_times]

    step = max(1, int(round(speed)))
    idxs = list(range(0, len(frames), step))
    if idxs[-1] != len(frames) - 1:
        idxs.append(len(frames) - 1)
    reps = max(1, int(round(fps / max(speed, 0.25))))
    out: list[dict[str, Any]] = []
    for i in idxs:
        out.extend([frames[i]] * reps)
        if len(out) >= max_n:
            break
    return out[:max_n] or [frames[0]]


def _grid_shape(n: int) -> tuple[int, int]:
    if n <= 1:
        return 1, 1
    if n == 2:
        return 1, 2
    if n <= 4:
        return 2, 2
    rows = int(math.ceil(math.sqrt(n)))
    cols = int(math.ceil(n / rows))
    return rows, cols


def _ee_xyz(fr_list: list[dict[str, Any]] | None) -> Optional[np.ndarray]:
    if not fr_list:
        return None
    pts = []
    for fr in fr_list:
        ee = fr.get("ee")
        if ee is None and fr.get("links"):
            ee = fr["links"][-1]
        if ee is not None and len(ee) >= 3:
            pts.append([float(ee[0]), float(ee[1]), float(ee[2])])
    return np.asarray(pts, dtype=float) if pts else None


def _T_from_xyz_rpy(xyz: list[float], rpy: list[float]) -> np.ndarray:
    from arm_planner.robot.pose_math import T_from_pose

    return T_from_pose(xyz, rpy)


def _mesh_to_polydata(mesh: Any, *, max_tris: int = 12000):
    import pyvista as pv

    verts = np.asarray(mesh.vertices, dtype=np.float64)
    tris = np.asarray(mesh.triangles, dtype=np.int64)
    if tris.size == 0 or verts.size == 0:
        return None
    if len(tris) > max_tris:
        idx = np.linspace(0, len(tris) - 1, max_tris).astype(int)
        tris = tris[idx]
    faces = np.hstack(
        [np.full((len(tris), 1), 3, dtype=np.int64), tris]
    ).astype(np.int64)
    return pv.PolyData(verts, faces)


def _set_actor_pose(actor: Any, T: np.ndarray) -> None:
    """Apply 4x4 robot-frame pose to a VTK/PyVista actor."""
    import numpy as np
    import vtk

    M = np.asarray(T, dtype=float).reshape(4, 4)
    # Prefer PyVista property when present (handles VTK matrix correctly).
    try:
        actor.user_matrix = M
        return
    except Exception:
        pass
    m = vtk.vtkMatrix4x4()
    for i in range(4):
        for j in range(4):
            m.SetElement(i, j, float(M[i, j]))
    if hasattr(actor, "SetUserMatrix"):
        actor.SetUserMatrix(m)
    elif hasattr(actor, "GetProperty"):
        # Some wrappers expose .SetUserTransform
        tr = vtk.vtkTransform()
        tr.SetMatrix(m)
        actor.SetUserTransform(tr)


def _axis_angle_T(axis: np.ndarray, angle: float) -> np.ndarray:
    a = np.asarray(axis, dtype=float).reshape(3)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        return np.eye(4, dtype=float)
    a = a / n
    x, y, z = a
    c = math.cos(angle)
    s = math.sin(angle)
    C = 1.0 - c
    R = np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ],
        dtype=float,
    )
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    return T


def _parse_urdf_joints(urdf_path: Path) -> list[dict[str, Any]]:
    """Parse URDF joints for canvas-matching FK (origin + axis + type)."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    joints: list[dict[str, Any]] = []
    for joint in root.findall("joint"):
        parent_el = joint.find("parent")
        child_el = joint.find("child")
        if parent_el is None or child_el is None:
            continue
        parent = parent_el.get("link") or ""
        child = child_el.get("link") or ""
        if not parent or not child:
            continue
        origin = joint.find("origin")
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            if origin.get("xyz"):
                xyz = [float(x) for x in origin.get("xyz", "0 0 0").split()]
            if origin.get("rpy"):
                rpy = [float(x) for x in origin.get("rpy", "0 0 0").split()]
        while len(xyz) < 3:
            xyz.append(0.0)
        while len(rpy) < 3:
            rpy.append(0.0)
        axis = [0.0, 0.0, 1.0]
        axis_el = joint.find("axis")
        if axis_el is not None and axis_el.get("xyz"):
            axis = [float(x) for x in axis_el.get("xyz", "0 0 1").split()]
            while len(axis) < 3:
                axis.append(0.0)
        joints.append(
            {
                "name": joint.get("name") or "",
                "type": (joint.get("type") or "fixed").lower(),
                "parent": parent,
                "child": child,
                "T_origin": _T_from_xyz_rpy(xyz[:3], rpy[:3]),
                "axis": np.asarray(axis[:3], dtype=float),
            }
        )
    return joints


def _urdf_link_poses(
    joints: list[dict[str, Any]],
    *,
    q_by_joint: dict[str, float],
    mirror_y: bool = False,
) -> dict[str, np.ndarray]:
    """Canvas-aligned URDF FK: q_urdf = sign*(q_machine - offset) fed via q_by_joint."""
    children: dict[str, list[dict[str, Any]]] = {}
    links: set[str] = set()
    for j in joints:
        children.setdefault(j["parent"], []).append(j)
        links.add(j["parent"])
        links.add(j["child"])
    # root = link that is never a child
    child_set = {j["child"] for j in joints}
    roots = [n for n in links if n not in child_set]
    root = roots[0] if roots else "base_link"
    poses: dict[str, np.ndarray] = {root: np.eye(4, dtype=float)}
    stack = [root]
    while stack:
        parent = stack.pop()
        Tp = poses[parent]
        for j in children.get(parent, []):
            T = Tp @ j["T_origin"]
            if j["type"] in {"revolute", "continuous", "prismatic"}:
                q = float(q_by_joint.get(j["name"], 0.0))
                # case-insensitive joint name
                if j["name"] not in q_by_joint:
                    for k, v in q_by_joint.items():
                        if str(k).lower() == str(j["name"]).lower():
                            q = float(v)
                            break
                if j["type"] == "prismatic":
                    a = j["axis"] / (np.linalg.norm(j["axis"]) + 1e-15)
                    Tt = np.eye(4, dtype=float)
                    Tt[:3, 3] = a * q
                    T = T @ Tt
                else:
                    T = T @ _axis_angle_T(j["axis"], q)
            poses[j["child"]] = T
            stack.append(j["child"])
    if mirror_y:
        S = np.diag([1.0, -1.0, 1.0, 1.0]).astype(float)
        poses = {k: S @ T for k, T in poses.items()}
    # lower-case aliases
    for k, T in list(poses.items()):
        poses[k.lower()] = T
    return poses


def _machine_q_to_urdf_joint_map(robot: Any, q_machine: np.ndarray) -> dict[str, float]:
    """Match viz3d paintUrdfJoints: q_urdf = sign * (q_machine - offset)."""
    names = list(
        getattr(robot, "viz_joint_names", None)
        or getattr(robot, "joint_names", None)
        or []
    )
    offs = list(getattr(robot, "viz_joint_offset_rad", None) or [])
    signs = list(getattr(robot, "viz_joint_signs", None) or [])
    q = np.asarray(q_machine, dtype=float).reshape(-1)
    out: dict[str, float] = {}
    for i, name in enumerate(names):
        if i >= len(q):
            break
        off = float(offs[i]) if i < len(offs) else 0.0
        sign = float(signs[i]) if i < len(signs) else 1.0
        out[str(name)] = sign * (float(q[i]) - off)
    return out


def _build_mesh_actors(
    plotter: Any,
    robot: Any,
    *,
    hide_urdf_eoat: bool,
) -> list[dict[str, Any]]:
    """Create pyvista actors for URDF link STLs + tool STLs. Returns pose-able entries."""
    from arm_planner.robot.urdf_collision import parse_urdf_collision_meshes

    actors: list[dict[str, Any]] = []
    urdf_path = getattr(robot, "urdf_path", None)
    # Prefer a full visual pack (all URDF links, incl. flange/gripper) for video.
    pack = None
    if urdf_path and Path(urdf_path).is_file():
        try:
            pack = parse_urdf_collision_meshes(
                urdf_path,
                mesh_unit=getattr(robot, "mesh_unit", "m") or "m",
                chain_link_names=list(
                    getattr(getattr(robot, "collision_pack", None), "chain_link_names", None)
                    or []
                )
                or None,
            )
        except Exception:
            pack = getattr(robot, "collision_pack", None)
    if pack is None:
        pack = getattr(robot, "collision_pack", None)

    urdf_joints: list[dict[str, Any]] = []
    if urdf_path and Path(urdf_path).is_file():
        try:
            urdf_joints = _parse_urdf_joints(Path(urdf_path))
        except Exception:
            urdf_joints = []

    eoat_tokens = ("finger", "fingertip", "efg", "eoat", "gripper", "ag95", "kwr")
    if pack is not None:
        for link_name, geoms in pack.by_link.items():
            low = link_name.lower()
            if hide_urdf_eoat and any(t in low for t in eoat_tokens):
                continue
            for g in geoms:
                poly = _mesh_to_polydata(g.mesh)
                if poly is None:
                    continue
                actor = plotter.add_mesh(
                    poly,
                    color=_ARM,
                    smooth_shading=True,
                    specular=0.2,
                    ambient=0.35,
                    diffuse=0.7,
                    show_edges=False,
                    opacity=1.0,
                )
                actors.append(
                    {
                        "kind": "link",
                        "link": link_name,
                        "T_link_geom": np.asarray(g.T_link_geom, dtype=float),
                        "actor": actor,
                    }
                )

    all_link_names = list((pack.by_link.keys() if pack else []))
    urdf_has_gripper = any(
        any(t in str(n).lower() for t in ("gripper", "ag95", "efg_c65", "finger"))
        for n in all_link_names
    )
    tool_pack = getattr(robot, "tool_mesh_pack", None)
    # If URDF already carries the gripper/tool STL (EC616 AG95), skip flange
    # overlay to avoid a second wrongly-posed cloud; canvas URDFLoader is enough.
    if (
        (not urdf_has_gripper)
        and tool_pack is not None
        and getattr(robot, "tool", None)
        and robot.tool.enabled
        and getattr(robot, "tool_uses_mesh", lambda: False)()
    ):
        for g in getattr(tool_pack, "geoms", []) or []:
            poly = _mesh_to_polydata(g.mesh)
            if poly is None:
                continue
            actor = plotter.add_mesh(
                poly,
                color=_TOOL,
                smooth_shading=True,
                specular=0.25,
                opacity=0.95,
            )
            actors.append(
                {
                    "kind": "tool",
                    "T_flange_geom": np.asarray(
                        getattr(g, "T_flange_geom", np.eye(4)), dtype=float
                    ),
                    "actor": actor,
                }
            )

    return actors, urdf_joints, all_link_names


def _add_obstacles(plotter: Any, obstacles: list[dict[str, Any]]) -> None:
    import pyvista as pv

    for obs in obstacles or []:
        if not obs.get("enabled", True):
            continue
        xyz = obs.get("xyz") or [0, 0, 0]
        typ = str(obs.get("type") or "aabb")
        if typ == "sphere":
            r = float(obs.get("radius") or 0.05)
            mesh = pv.Sphere(radius=r, center=xyz, theta_resolution=24, phi_resolution=16)
        else:
            size = obs.get("size") or [0.1, 0.1, 0.1]
            mesh = pv.Cube(
                center=xyz,
                x_length=float(size[0]),
                y_length=float(size[1]),
                z_length=float(size[2]),
            )
        plotter.add_mesh(mesh, color=_OBS, opacity=0.4, smooth_shading=True)


def _add_polyline(
    plotter: Any, pts: np.ndarray, *, color: str, width: int = 3, spheres: bool = False
) -> None:
    import pyvista as pv

    if pts is None or len(pts) < 2:
        return
    poly = pv.lines_from_points(np.asarray(pts, dtype=float), close=False)
    plotter.add_mesh(poly, color=color, line_width=width, render_lines_as_tubes=False)
    if spheres:
        plotter.add_mesh(
            pv.PolyData(np.asarray(pts, dtype=float)),
            color=color,
            point_size=10,
            render_points_as_spheres=True,
        )


def _add_route_lines(
    plotter: Any,
    path_ee: Optional[np.ndarray],
    traj_ee: Optional[np.ndarray],
    *,
    show_path: bool,
    show_traj: bool,
) -> None:
    if show_path and path_ee is not None and len(path_ee) >= 2:
        _add_polyline(plotter, path_ee, color=_PATH, width=3, spheres=True)
    if show_traj and traj_ee is not None and len(traj_ee) >= 2:
        _add_polyline(plotter, traj_ee, color=_TRAJ, width=3, spheres=False)


def _apply_camera(plotter: Any, cam: dict[str, float], focus: np.ndarray) -> None:
    elev = float(cam["elev"])
    azim = float(cam["azim"])
    dist = float(cam["dist"])
    # Spherical camera in robot Z-up frame (same as matplotlib view_init semantics)
    elev_r = math.radians(elev)
    azim_r = math.radians(azim)
    x = focus[0] + dist * math.cos(elev_r) * math.cos(azim_r)
    y = focus[1] + dist * math.cos(elev_r) * math.sin(azim_r)
    z = focus[2] + dist * math.sin(elev_r)
    plotter.camera_position = [
        (x, y, z),
        (float(focus[0]), float(focus[1]), float(focus[2])),
        (0.0, 0.0, 1.0),
    ]


def _pose_actors(
    entries: list[dict[str, Any]],
    *,
    robot: Any,
    q: np.ndarray,
    urdf_joints: list[dict[str, Any]],
) -> None:
    q_a = np.asarray(q, dtype=float).reshape(-1)
    mirror_y = bool(getattr(robot, "viz_mirror_y", False))
    if urdf_joints:
        q_map = _machine_q_to_urdf_joint_map(robot, q_a)
        poses = _urdf_link_poses(urdf_joints, q_by_joint=q_map, mirror_y=mirror_y)
        # Flange ≈ Link6 (or last DH frame if missing)
        T_flange = poses.get("Link6")
        if T_flange is None:
            T_flange = poses.get("link6")
        if T_flange is None:
            T_flange = robot.fk(q_a)[-1]
            if mirror_y:
                S = np.diag([1.0, -1.0, 1.0, 1.0]).astype(float)
                T_flange = S @ T_flange
    else:
        link_ts = robot.fk(q_a)
        poses = {}
        T_flange = link_ts[-1]
    for e in entries:
        if e["kind"] == "link":
            name = e["link"]
            Tw = poses.get(name)
            if Tw is None:
                Tw = poses.get(str(name).lower())
            if Tw is None:
                Tw = T_flange
            _set_actor_pose(e["actor"], Tw @ e["T_link_geom"])
        elif e["kind"] == "tool":
            _set_actor_pose(e["actor"], T_flange @ e["T_flange_geom"])


def _open_scene(
    *,
    robot: Any,
    obstacles: list[dict[str, Any]],
    path_ee: Optional[np.ndarray],
    traj_ee: Optional[np.ndarray],
    width: int,
    height: int,
    show_path: bool,
    show_traj: bool,
    title: str,
    hide_urdf_eoat: bool,
    cam: dict[str, float],
    focus: np.ndarray,
) -> tuple[Any, list[dict[str, Any]], list[dict[str, Any]]]:
    import pyvista as pv

    plotter = pv.Plotter(off_screen=True, window_size=(width, height))
    plotter.set_background(_BG)
    try:
        plotter.enable_lightkit()
    except Exception:
        pass
    try:
        plotter.add_light(pv.Light(position=(2.5, 2.5, 3.5), light_type="scenelight"))
        plotter.add_light(pv.Light(position=(-2.0, 1.5, 2.0), light_type="scenelight"))
    except Exception:
        pass
    grid = pv.ImageData(
        dimensions=(25, 25, 1), spacing=(0.1, 0.1, 0.1), origin=(-0.4, -1.2, 0.0)
    )
    plotter.add_mesh(grid, style="wireframe", color=_GRID, opacity=0.55, line_width=1)

    entries, urdf_joints, _all_links = _build_mesh_actors(
        plotter, robot, hide_urdf_eoat=hide_urdf_eoat
    )
    if not entries:
        # Stick fallback only when no STL available
        q0 = np.zeros(getattr(robot, "dof", 6), dtype=float)
        try:
            links = robot.fk(q0)
            pts = np.asarray([[t[0, 3], t[1, 3], t[2, 3]] for t in links], dtype=float)
            _add_polyline(plotter, pts, color=_PATH, width=4, spheres=True)
        except Exception:
            pass

    _add_obstacles(plotter, obstacles)
    _add_route_lines(
        plotter, path_ee, traj_ee, show_path=show_path, show_traj=show_traj
    )
    plotter.add_text(title, font_size=9, color="white", position="upper_left")
    _apply_camera(plotter, cam, focus)
    plotter.show(auto_close=False)
    return plotter, entries, urdf_joints


def _screenshot_posed(
    plotter: Any,
    entries: list[dict[str, Any]],
    *,
    robot: Any,
    fr: dict[str, Any],
    urdf_joints: list[dict[str, Any]],
    cam: dict[str, float],
    focus: np.ndarray,
) -> np.ndarray:
    q = np.asarray(fr.get("q") or [0.0] * getattr(robot, "dof", 6), dtype=float)
    if entries:
        _pose_actors(entries, robot=robot, q=q, urdf_joints=urdf_joints)
    _apply_camera(plotter, cam, focus)
    plotter.render()
    img = plotter.screenshot(return_img=True)
    return np.ascontiguousarray(img)


def _composite_grid(images: list[np.ndarray], rows: int, cols: int) -> np.ndarray:
    h, w = images[0].shape[:2]
    canvas = np.zeros((rows * h, cols * w, 3), dtype=np.uint8)
    for i, img in enumerate(images):
        r, c = divmod(i, cols)
        canvas[r * h : (r + 1) * h, c * w : (c + 1) * w] = img[:, :, :3]
    return canvas


def _focus_from_frames(frames: list[dict[str, Any]]) -> np.ndarray:
    pts = []
    for fr in frames[: min(20, len(frames))]:
        for p in fr.get("links") or []:
            if p is not None and len(p) >= 3:
                pts.append(p[:3])
        ee = fr.get("ee")
        if ee is not None and len(ee) >= 3:
            pts.append(ee[:3])
    if not pts:
        return np.array([0.3, 0.0, 0.4], dtype=float)
    arr = np.asarray(pts, dtype=float)
    return arr.mean(axis=0)


def export_playback_video(
    *,
    robot: Any,
    frames: list[dict[str, Any]],
    obstacles: list[dict[str, Any]] | None = None,
    path_frames: list[dict[str, Any]] | None = None,
    traj_frames: list[dict[str, Any]] | None = None,
    source: str = "trajectory",
    speed: float = 1.0,
    fps: float = 24.0,
    width: int = 1280,
    height: int = 720,
    cameras: list[Any] | None = None,
    layout: str = "grid",
    show_path: bool = True,
    show_traj: bool = True,
    max_duration_s: float = 60.0,
    out_path: str | Path | None = None,
    job_id: str = "video",
) -> dict[str, Any]:
    """Render canvas-like mesh scene (URDF/tool STL + obstacles) to MP4."""
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("需要 opencv-python（cv2）以编码 MP4") from exc
    try:
        import pyvista as pv  # noqa: F401
    except ImportError as exc:
        raise RuntimeError("需要 pyvista 以离线渲染 STL 画布场景") from exc

    if robot is None:
        raise ValueError("robot 未加载，无法渲染数模")

    src = "path" if str(source).lower() == "path" else "trajectory"
    layout_l = str(layout or "grid").lower()
    if layout_l not in {"grid", "sequence"}:
        raise ValueError("layout 须为 grid | sequence")

    play_frames = _sample_playback_frames(
        frames,
        source=src,
        speed=speed,
        fps=fps,
        max_duration_s=max_duration_s,
    )
    cams = _resolve_cameras(cameras)
    obstacles = obstacles or []
    path_ee = _ee_xyz(path_frames)
    traj_ee = _ee_xyz(traj_frames)
    focus = _focus_from_frames(frames)

    width = int(max(320, min(width, 3840)))
    height = int(max(240, min(height, 2160)))
    fps_i = float(max(1.0, fps))

    # Hide URDF EOAT when multi-part tool mesh is drawn (same rule as canvas)
    tool_pack = getattr(robot, "tool_mesh_pack", None)
    n_tool = len(getattr(tool_pack, "geoms", []) or []) if tool_pack else 0
    hide_urdf_eoat = bool(
        getattr(robot, "tool_uses_mesh", lambda: False)() and n_tool >= 2
    )

    from arm_planner.paths import ensure_user_dirs

    exports = ensure_user_dirs()["exports"]
    out = Path(out_path) if out_path else (exports / f"{job_id}_playback.mp4")
    out.parent.mkdir(parents=True, exist_ok=True)

    rows, cols = _grid_shape(len(cams))
    if layout_l == "grid" and len(cams) > 1:
        panel_w = max(160, width // cols)
        panel_h = max(120, height // rows)
        out_w, out_h = panel_w * cols, panel_h * rows
    else:
        panel_w, panel_h = width, height
        out_w, out_h = width, height

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(out), fourcc, fps_i, (out_w, out_h))
    if not writer.isOpened():
        raise RuntimeError(f"无法创建视频文件: {out}")

    n_written = 0
    scenes: list[tuple[Any, list, list, dict[str, float]]] = []
    try:
        for name, cam in cams:
            plotter, entries, urdf_joints = _open_scene(
                robot=robot,
                obstacles=obstacles,
                path_ee=path_ee,
                traj_ee=traj_ee,
                width=panel_w,
                height=panel_h,
                show_path=show_path,
                show_traj=show_traj,
                title=name,
                hide_urdf_eoat=hide_urdf_eoat,
                cam=cam,
                focus=focus,
            )
            scenes.append((plotter, entries, urdf_joints, cam))

        if layout_l == "grid":
            for fr in play_frames:
                panels = [
                    _screenshot_posed(
                        plotter,
                        entries,
                        robot=robot,
                        fr=fr,
                        urdf_joints=urdf_joints,
                        cam=cam,
                        focus=focus,
                    )
                    for plotter, entries, urdf_joints, cam in scenes
                ]
                frame = (
                    panels[0][:, :, :3]
                    if len(panels) == 1
                    else _composite_grid(panels, rows, cols)
                )
                if frame.shape[1] != out_w or frame.shape[0] != out_h:
                    frame = cv2.resize(frame, (out_w, out_h), interpolation=cv2.INTER_AREA)
                frame = cv2.convertScaleAbs(frame, alpha=1.1, beta=10)
                writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                n_written += 1
        else:
            for plotter, entries, urdf_joints, cam in scenes:
                for fr in play_frames:
                    frame = _screenshot_posed(
                        plotter,
                        entries,
                        robot=robot,
                        fr=fr,
                        urdf_joints=urdf_joints,
                        cam=cam,
                        focus=focus,
                    )[:, :, :3]
                    if frame.shape[1] != out_w or frame.shape[0] != out_h:
                        frame = cv2.resize(
                            frame, (out_w, out_h), interpolation=cv2.INTER_AREA
                        )
                    frame = cv2.convertScaleAbs(frame, alpha=1.1, beta=10)
                    writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                    n_written += 1
    finally:
        writer.release()
        for plotter, *_rest in scenes:
            try:
                plotter.close()
            except Exception:
                pass

    duration_s = n_written / fps_i if fps_i else 0.0
    return {
        "path": str(out.resolve()),
        "job_id": job_id,
        "source": src,
        "layout": layout_l,
        "cameras": [c[0] for c in cams],
        "fps": fps_i,
        "width": out_w,
        "height": out_h,
        "speed": float(speed),
        "n_frames": int(n_written),
        "duration_s": float(duration_s),
        "size_bytes": out.stat().st_size if out.is_file() else 0,
        "renderer": "pyvista_mesh",
    }


def encode_rgb_frames_to_video(
    frames_rgb: list[np.ndarray],
    *,
    fps: float = 24.0,
    out_path: str | Path | None = None,
    job_id: str = "canvas",
) -> dict[str, Any]:
    """Encode a list of HxWx3 RGB uint8 frames (e.g. canvas captures) to MP4."""
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("需要 opencv-python（cv2）以编码 MP4") from exc
    if not frames_rgb:
        raise ValueError("无画布帧可编码")
    h, w = frames_rgb[0].shape[:2]
    fps_i = float(max(1.0, fps))
    from arm_planner.paths import ensure_user_dirs

    exports = ensure_user_dirs()["exports"]
    out = Path(out_path) if out_path else (exports / f"{job_id}_canvas.mp4")
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps_i, (w, h)
    )
    if not writer.isOpened():
        raise RuntimeError(f"无法创建视频文件: {out}")
    try:
        for fr in frames_rgb:
            img = np.ascontiguousarray(fr[:, :, :3])
            if img.shape[0] != h or img.shape[1] != w:
                img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)
            # Lift exposure so dark GUI themes stay readable on players
            img = cv2.convertScaleAbs(img, alpha=1.1, beta=10)
            writer.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    finally:
        writer.release()
    return {
        "path": str(out.resolve()),
        "job_id": job_id,
        "fps": fps_i,
        "width": w,
        "height": h,
        "n_frames": len(frames_rgb),
        "duration_s": len(frames_rgb) / fps_i,
        "size_bytes": out.stat().st_size if out.is_file() else 0,
        "renderer": "canvas",
        "ok": True,
    }
