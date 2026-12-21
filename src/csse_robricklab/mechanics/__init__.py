"""BrickSim mechanics. Build the optional solver with ./lab solver."""

try:
    from ._bricksim import LoadResult, OverhangSolver
except ModuleNotFoundError as exc:
    if exc.name != f"{__name__}._bricksim":
        raise
    raise ModuleNotFoundError(
        "Build the BrickSim solver from the repository root with ./lab solver", name=exc.name
    ) from exc

from .overhang import Overhang, Stability
from .failure import BRICKSIM, PHASE7, CollapseConfig
from .ramp import collapse_ramp, ramp

__all__ = ["LoadResult", "OverhangSolver", "Overhang", "Stability", "Assembly", "ramp",
           "collapse_ramp", "CollapseConfig", "PHASE7", "BRICKSIM"]


def __getattr__(name):
    # Keep the standalone calibration independent of MuJoCo.
    if name == "Assembly":
        from .multibrick import Assembly
        return Assembly
    raise AttributeError(name)
