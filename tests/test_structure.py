"""Grid checks and sequential suction assembly."""

import numpy as np
import pytest

from csse_robricklab.assembly import Strategy
from csse_robricklab.bricks import Brick, HEIGHT, PITCH
from csse_robricklab.scene import BASE
from csse_robricklab.structure import Placement, place, supports

BASEPLATE = Placement(Brick(12, 6, "0 0 1 1"), 0, 0, 0)
PIER = Brick(2, 4, "1 0 0 1")
LEFT = Placement(PIER, 1, 1, 1)
RIGHT = Placement(PIER, 9, 1, 1)
BEAM = Placement(Brick(10, 2, "1 1 0 1"), 1, 1, 2)


def test_build_across_two_piers():
    foundation = [BASEPLATE]
    first, _ = place(foundation, LEFT)
    piers, _ = place(first, RIGHT)
    assert supports(piers, BEAM) == [(LEFT, 4), (RIGHT, 4)]
    deck, trial = place(piers, BEAM)
    assert deck == [BASEPLATE, LEFT, RIGHT, BEAM]
    assert first == [BASEPLATE, LEFT]
    np.testing.assert_allclose(trial.data.body("piece").xpos,
                               BASE + [0, -PITCH, 2 * HEIGHT], atol=1e-5)


@pytest.mark.parametrize("build, part, reason", [
    ([], LEFT, "base at level 0"),
    ([BASEPLATE], BEAM, "No supporting studs"),
    ([BASEPLATE, LEFT], LEFT, "blocked"),
    ([BASEPLATE], Placement(PIER, 11, 1, 1), "beyond the base"),
])
def test_invalid_placement(build, part, reason):
    with pytest.raises(ValueError, match=reason):
        place(build, part)


def test_failed_snap_leaves_build_unchanged():
    build = [BASEPLATE]
    with pytest.raises(RuntimeError, match="missed snap"):
        place(build, LEFT, Strategy(place_mm=1))
    assert build == [BASEPLATE]
