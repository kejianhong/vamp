"""Type stubs for the :mod:`vamp` package."""

__all__: list[str]

from pathlib import Path
from typing import Any, Dict, List, Tuple, Union

from typing_extensions import TypeAlias

from vamp._core import AORRTCSettings as AORRTCSettings
from vamp._core import Attachment as Attachment
from vamp._core import ConstraintSettings as ConstraintSettings
from vamp._core import Cuboid as Cuboid
from vamp._core import Cylinder as Cylinder
from vamp._core import Environment as Environment
from vamp._core import FCITNeighborParams as FCITNeighborParams
from vamp._core import FCITSettings as FCITSettings
from vamp._core import GRRTStarSettings as GRRTStarSettings
from vamp._core import PRMNeighborParams as PRMNeighborParams
from vamp._core import PRMSettings as PRMSettings
from vamp._core import ProjMethod as ProjMethod
from vamp._core import RRTCSettings as RRTCSettings
from vamp._core import SimplifyRoutine as SimplifyRoutine
from vamp._core import SimplifySettings as SimplifySettings
from vamp._core import Sphere as Sphere
from vamp._core import baxter as baxter
from vamp._core import bimanual_iiwa as bimanual_iiwa
from vamp._core import bimanual_panda as bimanual_panda
from vamp._core import digit as digit
from vamp._core import fetch as fetch
from vamp._core import filter_pointcloud as filter_pointcloud
from vamp._core import g1_unitree as g1_unitree
from vamp._core import panda as panda
from vamp._core import r2c6 as r2c6
from vamp._core import sphere as sphere
from vamp._core import ur5 as ur5
from vamp.constants import *

robots: list[str]

AnyPlanningResult: TypeAlias = Union[
    sphere.PlanningResult,
    ur5.PlanningResult,
    panda.PlanningResult,
    bimanual_panda.PlanningResult,
    fetch.PlanningResult,
    baxter.PlanningResult,
    digit.PlanningResult,
    r2c6.PlanningResult,
    bimanual_iiwa.PlanningResult,
    g1_unitree.PlanningResult,
]

def png_to_heightfield(
    filename: Path,
    center: Tuple[float, float, float],
    scaling: Tuple[float, float, float],
) -> Any: ...
def configure_robot_and_planner_with_kwargs(
    robot_name: str,
    planner_name: str,
    **kwargs: Any,
) -> Tuple[Any, Any, Any, SimplifySettings]: ...
def problem_dict_to_vamp(problem: Dict[str, Any], ignore_names: List[str] = ...) -> Environment: ...
def results_to_dict(
    planning_result: Any,
    simplification_result: Any = ...,
) -> Dict[str, Any]: ...
def __dir__() -> List[str]: ...
