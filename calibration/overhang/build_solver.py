"""Build the standalone test or the optional Python module in this checkout."""

import hashlib
import os
from pathlib import Path
import subprocess
import sysconfig
import tempfile
import zipfile

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / ".cache"
ROOT = HERE.parents[1]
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


def eigen_headers(directory):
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

    return eigen


def python_headers(directory):
    include = Path(sysconfig.get_path("include"))
    if (include / "Python.h").exists():
        return [include]

    # Ubuntu can supply matching headers without changing the system Python.
    version = sysconfig.get_python_version()
    package = f"libpython{version}-dev"
    try:
        metadata = subprocess.check_output(["apt-cache", "show", package], text=True)
        fields = dict(line.split(": ", 1) for line in metadata.split("\n\n")[0].splitlines()
                      if ": " in line and not line.startswith(" "))
        archive = CACHE / Path(fields["Filename"]).name
        expected = fields["SHA256"]
        if not archive.exists() or hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
            subprocess.run(["apt-get", "download", f"{package}={fields['Version']}"],
                           cwd=CACHE, check=True)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
                raise SystemExit(f"Checksum mismatch for {archive.name}")
        subprocess.run(["dpkg-deb", "-x", archive, directory], check=True)
    except (OSError, KeyError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"Install the Python {version} development headers and retry.") from exc
    base = directory / "usr/include"
    return [base / f"python{version}", base]


def compile_cpp(directory, *, python=False):
    eigen = eigen_headers(directory)
    command = [os.environ.get("CXX", "g++"), "-std=c++23", "-O1", "-march=x86-64-v3",
               "-DNDEBUG", "-I", eigen]
    if python:
        pybind = download(
            "pybind11-2.12.0.tar.gz",
            "https://github.com/pybind/pybind11/archive/refs/tags/v2.12.0.tar.gz",
            "bf8f242abd1abcd375d516a7067490fb71abd79519a282d22b6e4d19282185a7",
        )
        subprocess.run(["tar", "-xzf", pybind, "-C", directory, "pybind11-2.12.0/include"],
                       check=True)
        for include in python_headers(directory):
            command.extend(["-I", include])
        command.extend(["-I", directory / "pybind11-2.12.0/include", "-shared", "-fPIC",
                        "-fvisibility=hidden", ROOT / "native/bricksim/bindings.cpp"])
        target = directory / ("_bricksim" + sysconfig.get_config_var("EXT_SUFFIX"))
    else:
        command.append(HERE / "sweep.cpp")
        target = directory / "sweep"
    print(f"Building {target.name}...", flush=True)
    subprocess.run([*command, "-o", target], check=True)
    return target


def build_python():
    CACHE.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as temporary:
        module = compile_cpp(Path(temporary), python=True)
        module.replace(ROOT / "src/csse_robricklab/mechanics" / module.name)
