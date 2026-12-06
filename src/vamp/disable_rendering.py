from dataclasses import dataclass
from typing import Any

import pybullet as _pb
from pybullet_utils.bullet_client import BulletClient  # pyright: ignore[reportMissingTypeStubs]

pb: Any = _pb


@dataclass(frozen=True)
class DisableRendering:
    sim: BulletClient

    def __enter__(self) -> None:
        self.sim.configureDebugVisualizer(pb.COV_ENABLE_RENDERING, 0)

    def __exit__(self, *_: object) -> None:
        self.sim.configureDebugVisualizer(pb.COV_ENABLE_RENDERING, 1)
