"""Check Git's notebook representation without modifying the lessons."""

import json
from pathlib import Path

import nbformat

from scripts.clean_notebook import clean


def test_notebook_filter_preserves_lesson_edits():
    path = Path(__file__).resolve().parents[1] / "notebooks/00_fundamentals.ipynb"
    guide = json.loads(path.read_bytes())
    original = clean(guide)
    guide["metadata"]["widgets"] = {"state": {}}
    cell = next(c for c in guide["cells"] if c["cell_type"] == "code")
    cell["execution_count"] = 1
    cell["outputs"] = [{"output_type": "stream", "name": "stdout", "text": "ready"}]
    cell["metadata"]["execution"] = {"start": "now"}
    assert clean(guide) == original

    cell["source"].append("\nprint('changed')")
    cell["metadata"]["tags"] = ["exercise"]
    saved = clean(guide)
    nbformat.validate(json.loads(saved))
    assert "print('changed')" in saved and "exercise" in saved
    assert clean(json.loads(saved)) == saved
