"""BrickSim mechanics for a seated pair. Build the optional solver with ./lab solver."""

try:
    from ._bricksim import LoadResult, OverhangSolver
except ModuleNotFoundError as exc:
    if exc.name != f"{__name__}._bricksim":
        raise
    raise ModuleNotFoundError(
        "Build the BrickSim solver from the repository root with ./lab solver", name=exc.name
    ) from exc

from .overhang import Overhang, Stability

__all__ = ["LoadResult", "OverhangSolver", "Overhang", "Stability"]
