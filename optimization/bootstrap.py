#!/usr/bin/env python3
"""Install pinned build dependencies inside this project, without sudo."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT / ".local"
CACHE = ROOT / "work/dependencies"


def run(args, **kwargs):
    subprocess.run([str(a) for a in args], check=True, **kwargs)


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch(name, url, digest):
    path = CACHE / name
    if path.exists() and sha256(path) == digest:
        return path
    # curl resumes a partial download; checksum validation happens only after
    # the complete transfer. Never extract an interrupted or corrupt archive.
    for attempt in range(12):
        print("Download %s (attempt %d/12)" % (name,attempt+1), flush=True)
        result = subprocess.run(["curl","--fail","--location","--continue-at","-",
                                 "--connect-timeout","20","--max-time","120",
                                 "--output",str(path),url])
        if result.returncode == 0:
            if sha256(path) != digest:
                path.unlink()
                raise RuntimeError("Checksum mismatch: " + name)
            return path
    raise RuntimeError("Download interrupted. Rerun bootstrap.py to resume: " + name)


def extract(path, expected_root):
    destination = CACHE / expected_root
    marker = destination / ".extracted-by-mapf"
    if marker.exists():
        return destination
    if destination.exists():
        shutil.rmtree(destination)
    with tarfile.open(path) as archive:
        for member in archive.getmembers():
            target = (CACHE / member.name).resolve()
            if CACHE.resolve() not in target.parents:
                raise RuntimeError("Unsafe archive path")
            if member.issym() or member.islnk():
                link = ((target.parent if member.issym() else CACHE) / member.linkname).resolve()
                if CACHE.resolve() not in link.parents:
                    raise RuntimeError("Unsafe archive link")
        archive.extractall(CACHE)
    marker.touch()
    return destination


def main():
    CACHE.mkdir(parents=True, exist_ok=True)
    LOCAL.mkdir(exist_ok=True)
    run([sys.executable,"-m","pip","install","--target",LOCAL/"python-tools",
         "cmake==3.31.10","PyYAML==6.0.3"])
    boost_archive = fetch("boost_1_86_0.tar.bz2",
        "https://archives.boost.io/release/1.86.0/source/boost_1_86_0.tar.bz2",
        "1bed88e40401b2cb7a1f76d4bab499e352fa4d0c5f31c0dbae64e24d34d7513b")
    boost = extract(boost_archive,"boost_1_86_0")
    yaml_archive = fetch("yaml-cpp-0.8.0.tar.gz",
        "https://codeload.github.com/jbeder/yaml-cpp/tar.gz/refs/tags/0.8.0",
        "fbe74bbdcee21d656715688706da3c8becfd946d92cd44705cc6098bb23b3a16")
    yaml_source = extract(yaml_archive,"yaml-cpp-0.8.0")
    shutil.copytree(boost/"boost",LOCAL/"include/boost",dirs_exist_ok=True)
    objects = CACHE / "boost-objects"
    objects.mkdir(exist_ok=True)
    compiler = shutil.which("clang++") or shutil.which("g++")
    if not compiler:
        raise RuntimeError("Install a C++14 compiler first (macOS: xcode-select --install)")
    def compile_one(source):
        obj = objects / (source.stem + ".o")
        run([compiler,"-std=c++14","-O2","-DNDEBUG","-I"+str(LOCAL/"include"),"-c",source,"-o",obj])
        return obj
    with ThreadPoolExecutor(max_workers=4) as pool:
        compiled = list(pool.map(compile_one,sorted((boost/"libs/program_options/src").glob("*.cpp"))))
    (LOCAL/"lib").mkdir(exist_ok=True)
    run(["ar","rcs",LOCAL/"lib/libboost_program_options.a"]+compiled)
    cmake = LOCAL/"python-tools/cmake/data/bin/cmake"
    run([cmake,"-S",yaml_source,"-B",CACHE/"yaml-build","-DCMAKE_BUILD_TYPE=Release",
         "-DYAML_CPP_BUILD_TESTS=OFF","-DYAML_CPP_BUILD_TOOLS=OFF","-DYAML_BUILD_SHARED_LIBS=OFF",
         "-DCMAKE_INSTALL_PREFIX="+str(LOCAL)])
    run([cmake,"--build",CACHE/"yaml-build","-j","4"])
    run([cmake,"--install",CACHE/"yaml-build"])
    licenses = LOCAL/"licenses"
    licenses.mkdir(exist_ok=True)
    shutil.copy2(boost/"LICENSE_1_0.txt",licenses/"Boost-LICENSE.txt")
    shutil.copy2(yaml_source/"LICENSE",licenses/"yaml-cpp-LICENSE.txt")
    print("Dependencies ready. Next: bash optimization/run.sh all", flush=True)


if __name__ == "__main__":
    main()
