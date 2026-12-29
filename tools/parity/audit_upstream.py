"""Compare the C and Java public function inventories and reproduce the backport fixture."""

import argparse
import difflib
import gzip
import hashlib
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PIN = "f36d061ba26998c87cb7dc593a4065aaa03fb7eb"
REVIEW = "804557eb957ae77454c33f09b34a23bd4ffb0708"
PARITY = ROOT / "tools/parity"
FACADE = ROOT / "box3d/src/main/java/org/box3d4j/B3.java"


def inventory(include, java):
    headers = [header.read_text() for header in sorted(include.glob("*.h"))]
    if not headers:
        raise SystemExit(f"No public C headers in {include}")
    missing = set()
    for kind in ("API", "(?:ID_|FORCE_)?INLINE"):
        pattern = re.compile(r"B3_" + kind + r"\s+[^;{}]*?\b(b3\w+)\s*\(")
        functions = set().union(*(pattern.findall(header) for header in headers))
        gap = functions - java
        print(f"  {'Exported' if kind == 'API' else 'Inline'}: {len(functions)} names, {len(gap)} missing")
        missing.update(gap)
    for name in sorted(missing):
        print(f"    {name}")
    return missing


def check_fixture(source, output, stem):
    probe = PARITY / f"{stem}_probe.c"
    expected = PARITY / f"{stem}_804557e.txt"
    subprocess.run([
        "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DNDEBUG",
        "-I", source / "include", "-I", source / "src", probe,
        *sorted((source / "src").glob("*.c")), "-lm", "-pthread", "-o", output,
    ], check=True)
    if stem == "box3d_recording911":
        resource = ROOT / "box3d/src/test/resources/org/box3d4j/recordings911-804557e.bin.gz"
        if subprocess.check_output([output]) != gzip.decompress(resource.read_bytes()):
            raise SystemExit(f"Recording stream differs from {resource}")
        compare(PARITY / "box3d_joint_draw_804557e.txt",
                subprocess.check_output([output, "--draw"], text=True))
        print(f"Matched {resource.name}")
        return
    actual = subprocess.check_output([output], text=True)
    compare(expected, actual)
    if stem == "box3d_extensions":
        rows = subprocess.check_output([output, "--joint-sweep"], text=True).splitlines(keepends=True)
        if len(rows) != 72 * 32:
            raise SystemExit(f"Unexpected joint sweep length: {len(rows)}")
        traces = []
        for start in range(0, len(rows), 32):
            key = " ".join(rows[start].split()[:3])
            trace = "".join(rows[start:start + 32]).encode("ascii")
            traces.append(f"{key} {hashlib.sha256(trace).hexdigest()}\n")
        compare(PARITY / "box3d_joint_sweep_804557e.txt", "".join(traces))


def compare(expected, actual):
    reference = expected.read_text()
    if reference != actual:
        diff = difflib.unified_diff(reference.splitlines(True), actual.splitlines(True),
                                    fromfile=expected.name, tofile=REVIEW)
        raise SystemExit("".join(diff))
    print(f"{expected.name} matches all {len(actual.splitlines())} rows.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repository", type=Path, default=ROOT / "vendor/box3d",
                        help="local Box3D Git repository containing both revisions")
    parser.add_argument("--check-fixture", action="store_true", help="compile and run the review probe")
    args = parser.parse_args()
    java = set(re.findall(r"\bpublic\s+static\s+[\w.<>\[\]]+\s+(b3\w+)\s*\(", FACADE.read_text()))
    print("Function names only. This check does not compare signatures, layouts or behavior.")
    with tempfile.TemporaryDirectory() as tmp:
        for revision in (PIN, REVIEW):
            source = Path(tmp) / revision
            source.mkdir()
            archive = Path(tmp) / "box3d.tar"
            subprocess.run(["git", "-C", args.repository, "archive", "--output", archive, revision,
                            "include", "src"], check=True)
            subprocess.run(["tar", "-xf", archive, "-C", source], check=True)
            print(revision)
            missing = inventory(source / "include/box3d", java)
            if missing:
                raise SystemExit("Missing functions in the Java facade")
            if revision == REVIEW and args.check_fixture:
                for stem in ("box3d_extensions", "box3d_world_revolute_joint",
                             "box3d_world_spherical_joint", "box3d_distance", "box3d_world_ccd",
                             "box3d_world_parallel_joint", "box3d_world_prismatic_joint",
                             "box3d_world_wheel_joint", "box3d_geometry", "box3d_stages",
                             "box3d_mesh_contacts", "box3d_recording911", "box3d_hull_slabs",
                             "box3d_recycle"):
                    check_fixture(source, Path(tmp) / "probe", stem)


if __name__ == "__main__":
    main()
