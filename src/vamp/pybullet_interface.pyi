"""Type stubs for :mod:`vamp.pybullet_interface`."""

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Union

from pybullet_utils.bullet_client import BulletClient

from vamp.typing import *

@dataclass
class PyBulletSimulator:
    client: BulletClient
    skel_id: int
    urdf: str
    joints: List[int]
    lows: List[float]
    highs: List[float]
    link_map: Dict[str, int]
    objects: List[int]
    def __init__(self, urdf: str, joints: List[str], visualize: bool = ...) -> None: ...
    def set_joint_positions(self, positions: List[float]) -> None: ...
    def in_collision(self) -> bool: ...
    def set_camera(self, position: Position, look_at: Position) -> None: ...
    def add_capsule(
        self,
        radius: float,
        length: float,
        position: Position,
        rot_xyzw: XYZWQuaternion,
        name: Optional[str] = ...,
        color: Optional[Union[List[float], str]] = ...,
    ) -> Optional[int]: ...
    def add_cylinder(
        self,
        radius: float,
        length: float,
        position: Position,
        rot_xyzw: XYZWQuaternion,
        name: Optional[str] = ...,
        color: Optional[Union[List[float], str]] = ...,
    ) -> Optional[int]: ...
    def add_cuboid(
        self,
        half_extents: Vector3,
        position: Position,
        rot_xyzw: XYZWQuaternion,
        name: Optional[str] = ...,
        color: Optional[Union[List[float], str]] = ...,
    ) -> Optional[int]: ...
    def add_sphere(
        self,
        radius: float,
        position: Position,
        name: Optional[str] = ...,
        color: Optional[Union[List[float], str]] = ...,
    ) -> int: ...
    def add_polytope(
        self,
        polytope: Any,
        name: Optional[str] = ...,
        color: Optional[Union[List[float], str]] = ...,
    ) -> Optional[int]: ...
    def update_object_position(self, multibody_id: int, position: Position, rot_xywz: XYZWQuaternion = ...) -> None: ...
    def add_height_map(
        self,
        height_file: Path,
        texture_file: Optional[Path] = ...,
        scale: Vector3 = ...,
        center: Position = ...,
    ) -> None: ...
    def add_environment_from_problem_dict(self, problem: Dict[str, Any], add_names: bool = ...) -> None: ...
    def draw_roadmap(self, fk_function: Any, roadmap: Any) -> None: ...
    def draw_pointcloud(self, pc: Sequence[Sequence[float]], lifetime: float = ..., pointsize: int = ...) -> None: ...
    def clear_pointcloud(self) -> None: ...
    def play_once(self, plan: Any) -> None: ...
    def animate(self, plan: Any, callback: Any = ...) -> None: ...
