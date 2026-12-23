"""Execute all guides, or the requested numbers, in fresh kernels without saving outputs."""
import argparse
from pathlib import Path

import nbformat
from nbclient import NotebookClient

guides = {int(p.name[:2]): p for p in sorted(Path("notebooks").glob("[0-9][0-9]_*.ipynb"))}
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("numbers", nargs="*", type=int)
numbers = parser.parse_args().numbers
if set(numbers) - guides.keys():
    parser.error("Choose notebook numbers from " + ", ".join(map(str, guides)))
for number in numbers or guides:
    path = guides[number]
    if path.stem in ("06_breakable_weld", "07_dynamic_weld", "08_dynamic_bridge",
                     "09_phase6_vs_phase7", "10_progressive_collapse", "11_collapse_modes",
                     "14_jaw_bridge", "15_verify_build"):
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
    client = NotebookClient(guide, timeout=600 if number in (11, 14, 15) else 120)
    client.execute(cwd=str(path.parent.resolve()))
    for cell in guide.cells:
        for output in cell.get("outputs", []):
            if output.output_type == "stream":
                print(output.text, end="")
