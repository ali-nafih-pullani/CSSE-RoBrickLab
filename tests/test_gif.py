"""Exercise the GIF exporter without requiring an OpenGL display."""

from contextlib import nullcontext

import pytest
from PIL import Image

from csse_robricklab import views
from csse_robricklab.assembly import Experiment, Strategy
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy


@pytest.mark.parametrize("trial,strategy", [(Experiment, Strategy()), (JawExperiment, JawStrategy())])
def test_export_both_tools(monkeypatch, tmp_path, trial, strategy):
    cameras = set()

    def fake_frame(renderer, data, camera):
        cameras.add(camera)
        return Image.new("RGB", (448, 252))

    monkeypatch.setattr(views.mj, "Renderer", lambda *args, **kwargs: nullcontext())
    monkeypatch.setattr(views, "frame", fake_frame)
    path = tmp_path / "demo.gif"
    result = views.record(trial(), strategy, path)
    assert result.outcome == "assembled"
    assert cameras == {"arm", "bench", "pickup", "stack"}
    with Image.open(path) as gif:
        assert gif.is_animated
        assert gif.info["loop"] == 0
        gif.seek(gif.n_frames - 1)
        assert gif.info["duration"] == 2000
