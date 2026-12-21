"""Execute each guide in a fresh kernel without writing outputs into Git."""
from pathlib import Path

import nbformat
from nbclient import NotebookClient

for path in sorted(Path("notebooks").glob("*.ipynb")):
    if path.stem in ("06_breakable_weld", "07_dynamic_weld", "08_dynamic_bridge",
                     "09_phase6_vs_phase7", "10_progressive_collapse", "11_collapse_modes"):
        try:
            import csse_robricklab.mechanics
        except ModuleNotFoundError as exc:
            if exc.name != "csse_robricklab.mechanics._bricksim":
                raise
            print(f"Skipping {path}. Run ./lab solver to enable it.", flush=True)
            continue
    print(path, flush=True)
    guide = nbformat.read(path, as_version=4)
    nbformat.validate(guide)
    # Notebook 11 advances both worlds through the entire motion on every trial.
    client = NotebookClient(guide, timeout=600 if path.stem == "11_collapse_modes" else 120)
    client.execute(cwd=str(path.parent.resolve()))
    for cell in guide.cells:
        for output in cell.get("outputs", []):
            if output.output_type == "stream":
                print(output.text, end="")
