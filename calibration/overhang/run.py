"""Build the standalone overhang test, run it and check the new data."""

import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

from verify import verify

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / ".cache"
OUTPUT = HERE / "outputs"
REVISION = "f8521493083f5d17942f0acff7d33564ded8b846"


def download(name, url, expected):
    """Reuse only archives that match the original experiment."""
    path = CACHE / name
    if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == expected:
        return path
    print(f"Downloading {name}", flush=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as temporary:
        fresh = Path(temporary) / name
        subprocess.run(["curl", "-fsSL", "--retry", "2", "-o", fresh, url], check=True)
        if hashlib.sha256(fresh.read_bytes()).hexdigest() != expected:
            raise SystemExit(f"Checksum mismatch for {url}")
        fresh.replace(path)
    return path


def build(directory):
    archive = download(
        "eigen-5.0.0.zip",
        "https://gitlab.com/libeigen/eigen/-/archive/5.0.0/eigen-5.0.0.zip",
        "795a5412b6ead1b82c43704b640d4642d75b5755a08d8f12b4f13615fea3f36d",
    )
    patch = download(
        "eigen.patch",
        f"https://raw.githubusercontent.com/intelligent-control-lab/BrickSim/{REVISION}"
        "/native/sdk_patches/eigen.patch",
        "604934740ea5367c223be3ea39b3fb0b516bd1e1f744a7d4adf9c86e5d178e60",
    )
    with zipfile.ZipFile(archive) as source:
        source.extractall(directory)
    eigen = directory / "eigen-5.0.0"
    subprocess.run(["patch", "--batch", "-s", "-p1", "-i", patch], cwd=eigen, check=True)

    print("Compiling the BrickSim solver and two-brick test...", flush=True)
    binary = directory / "sweep"
    subprocess.run([
        os.environ.get("CXX", "g++"), "-std=c++23", "-O1", "-march=x86-64-v3",
        "-DNDEBUG", "-I", eigen, HERE / "sweep.cpp", "-o", binary,
    ], check=True)
    return binary


def main():
    CACHE.mkdir(exist_ok=True)
    OUTPUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as temporary:
        binary = build(Path(temporary))
        with (OUTPUT / "sweep.csv").open("w") as data, (OUTPUT / "geometry.txt").open("w") as log:
            try:
                subprocess.run([binary], stdout=data, stderr=log, check=True)
            except subprocess.CalledProcessError:
                raise SystemExit(f"Solver stopped. See {log.name}") from None
    verify(OUTPUT)
    print(f"New results in {OUTPUT}")


if __name__ == "__main__":
    main()
