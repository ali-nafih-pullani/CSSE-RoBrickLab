"""Check Git's notebook representation without modifying the lessons."""

import json
from pathlib import Path
import shutil
import subprocess

import nbformat

from scripts.clean_notebook import clean

ROOT = Path(__file__).resolve().parents[1]


def test_notebook_filter_preserves_lesson_edits():
    path = ROOT / "notebooks/00_fundamentals.ipynb"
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


def test_refresh_keeps_local_outputs_and_skips_source_edits(tmp_path):
    """Run the actual Git filter on two future lessons in a separate repository."""
    def run(*args):
        return subprocess.check_output(args, cwd=tmp_path, text=True)

    run("git", "init", "-q")
    (tmp_path / "scripts").mkdir()
    for path in (".gitattributes", "lab", "scripts/clean_notebook.py"):
        shutil.copy(ROOT / path, tmp_path / path)
    run("bash", "lab", "refresh-notebooks")
    folder = tmp_path / "notebooks"
    folder.mkdir()
    first, second = folder / "08 example.ipynb", folder / "09.ipynb"
    guide = json.loads((ROOT / "notebooks/00_fundamentals.ipynb").read_bytes())
    original = clean(guide)
    first.write_text(original)
    second.write_text(original)
    run("git", "add", "notebooks")
    index = run("git", "ls-files", "--stage")

    guide["metadata"].update(widgets={"state": {}}, vscode={"interpreter": "local"})
    guide["metadata"]["kernelspec"].update(name="python3", display_name="Local Python")
    markdown = next(c for c in guide["cells"] if c["cell_type"] == "markdown")
    markdown["metadata"]["jupyter"] = {"source_hidden": True}
    code = next(c for c in guide["cells"] if c["cell_type"] == "code")
    code["metadata"].update(collapsed=True, execution={"start": "now"})
    code["outputs"] = [{"output_type": "stream", "name": "stdout", "text": "ready"}]
    code["execution_count"] = 1
    local = json.dumps(guide)
    first.write_text(local)
    markdown["source"].append("\nNew exercise")
    second.write_text(json.dumps(guide))

    run("bash", "lab", "refresh-notebooks")
    assert first.read_text() == local
    assert run("git", "ls-files", "--stage") == index
    assert run("git", "ls-files", "--modified").splitlines() == ["notebooks/09.ipynb"]
    run("git", "add", "notebooks")
    assert run("git", "show", ":notebooks/08 example.ipynb") == original
    expected = json.loads(original)
    next(c for c in expected["cells"] if c["cell_type"] == "markdown")["source"].append("\nNew exercise")
    assert run("git", "show", ":notebooks/09.ipynb") == clean(expected)
