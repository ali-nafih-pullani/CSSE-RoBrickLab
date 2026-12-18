"""Git clean filter for the lessons. Leave the working copy untouched."""

import json
import sys


def clean(notebook):
    # Keep the lesson kernel portable across Jupyter and VS Code environments.
    kernel = notebook["metadata"].get("kernelspec")
    if kernel and kernel.get("language") == "python":
        kernel = {"name": "csse-robricklab", "language": "python",
                  "display_name": "CSSE RoBrickLab (.venv)"}
    notebook["metadata"] = {"kernelspec": kernel} if kernel else {}
    for cell in notebook["cells"]:
        # Tags can mark exercises. Other editor and execution state is local.
        tags = cell["metadata"].get("tags")
        cell["metadata"] = {"tags": tags} if tags else {}
        if cell["cell_type"] == "code":
            cell["execution_count"] = None
            cell["outputs"] = []
        # Editors may save the same source as one string or a list of lines.
        cell["source"] = "".join(cell["source"]).splitlines(keepends=True)
    return json.dumps(notebook, ensure_ascii=False, indent=1, sort_keys=True) + "\n"


if __name__ == "__main__":
    sys.stdout.buffer.write(clean(json.load(sys.stdin.buffer)).encode("utf-8"))
