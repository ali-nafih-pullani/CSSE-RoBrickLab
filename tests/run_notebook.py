"""Execute each guide in a fresh kernel without writing outputs into Git."""
from pathlib import Path

import nbformat
from nbclient import NotebookClient

for path in sorted(Path("notebooks").glob("*.ipynb")):
    print(path, flush=True)
    guide = nbformat.read(path, as_version=4)
    nbformat.validate(guide)
    client = NotebookClient(guide, timeout=120)
    client.execute(cwd=str(path.parent.resolve()))
    for cell in guide.cells:
        for output in cell.get("outputs", []):
            if output.output_type == "stream":
                print(output.text, end="")
