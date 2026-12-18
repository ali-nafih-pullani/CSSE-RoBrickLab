"""Git clean filter for the lessons. Leave the working copy untouched."""

import json
import sys


def clean(notebook):
    for key in ("language_info", "widgets"):
        notebook["metadata"].pop(key, None)
    for cell in notebook["cells"]:
        if cell["cell_type"] == "code":
            cell["execution_count"] = None
            cell["outputs"] = []
            for key in ("execution", "ExecuteTime", "trusted", "scrolled"):
                cell["metadata"].pop(key, None)
        # Editors may save the same source as one string or a list of lines.
        cell["source"] = "".join(cell["source"]).splitlines(keepends=True)
    return json.dumps(notebook, ensure_ascii=False, indent=1, sort_keys=True) + "\n"


if __name__ == "__main__":
    sys.stdout.buffer.write(clean(json.load(sys.stdin.buffer)).encode("utf-8"))
