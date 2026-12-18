"""Build the standalone overhang test, run it and check the new data."""

from pathlib import Path
import subprocess
import tempfile

from build_solver import CACHE, HERE, compile_cpp
from verify import verify

OUTPUT = HERE / "outputs"


def main():
    CACHE.mkdir(exist_ok=True)
    OUTPUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as temporary:
        binary = compile_cpp(Path(temporary))
        with (OUTPUT / "sweep.csv").open("w") as data, (OUTPUT / "geometry.txt").open("w") as log:
            try:
                subprocess.run([binary], stdout=data, stderr=log, check=True)
            except subprocess.CalledProcessError:
                raise SystemExit(f"Solver stopped. See {log.name}") from None
    verify(OUTPUT)
    print(f"New results in {OUTPUT}")


if __name__ == "__main__":
    main()
