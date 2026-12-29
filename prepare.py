#!/usr/bin/env python3
# SPDX-License-Identifier: CC0-1.0
"""Apply one source overlay to the unmodified Debian libcamera 0.7.2 source."""
import argparse
import hashlib
from pathlib import Path
import shutil
import tarfile
import tempfile
import urllib.request

VERSION = "libcamera-v0.7.2-191e202178f02430b5942397c70d215cdd2056fa"
URL = "https://snapshot.debian.org/file/0bf151348f76cfb63c0a28dfae6b45dcddd94fc4"
SHA256 = "e27f5670fe9443eebc8e2f24235cd20b533324ef481a3684d34c78f1c3a12afb"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", choices=["sunfish", "a52q"])
    parser.add_argument("destination", type=Path, help="new directory outside this repository")
    parser.add_argument("--archive", type=Path, help="use a local copy of libcamera_0.7.2.orig.tar.gz")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    dest = args.destination.resolve()
    if dest.exists() or dest.is_relative_to(root):
        parser.error("Choose a new directory outside the source repository")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        scratch = Path(tmp)
        archive = args.archive
        if archive is None:
            archive = scratch / "source.tar.gz"
            with urllib.request.urlopen(URL, timeout=60) as source, archive.open("wb") as target:
                shutil.copyfileobj(source, target)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != SHA256:
            parser.error("Wrong SHA-256 for libcamera 0.7.2")
        with tarfile.open(archive, "r:gz") as source:
            source.extractall(scratch, filter="data")
        tree = scratch / VERSION
        if not (tree / "meson.build").is_file():
            parser.error("Unexpected source layout")
        shutil.copytree(root / args.device, tree, dirs_exist_ok=True)
        tree.rename(dest)
    print(f"{args.device} source ready in {dest}")


if __name__ == "__main__":
    main()
