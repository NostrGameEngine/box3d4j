"""Compare the C and Java public API inventories and reproduce the native regression fixtures."""

import argparse
import difflib
import gzip
import hashlib
import json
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


def java_api(classes):
    sources = sorted(FACADE.parent.glob("*.java"))
    subprocess.run(["javac", "-proc:none", "--release", "11", "-encoding", "UTF-8", "-d", classes,
                    *sources], check=True)
    names = ["org.box3d4j.B3"]
    names.extend("org.box3d4j." + file.stem for file in sorted((classes / "org/box3d4j").glob("b3*.class"))
                 if "$" not in file.stem)
    listing = subprocess.check_output(["javap", "-public", "-classpath", classes, *names], text=True)
    methods = set()
    fields = set()
    owner = None
    for line in listing.splitlines():
        if line.startswith("public "):
            name = re.search(r"\bclass org\.box3d4j\.(\w+)", line)
            owner = name[1] if name else None
        if owner == "B3":
            method = re.fullmatch(r"  public static .+? (b3\w+)\((.*)\);", line)
            if method:
                methods.add((method[1], len(method[2].split(", ")) if method[2] else 0))
        elif owner:
            field = re.fullmatch(r"  public (?:final )?[\w.\[\]<>]+ (\w+);", line)
            if field:
                fields.add((owner, field[1]))
    return methods, fields


def check_api(source, java):
    ast = subprocess.check_output([
        "clang", "-std=c17", "-x", "c", "-I", source / "include", "-Xclang", "-ast-dump=json",
        "-fsyntax-only", "-"
    ], input=b'#include "box3d/box3d.h"\n')
    methods = set()
    fields = set()
    for node in json.loads(ast)["inner"]:
        name = node.get("name", "")
        if not name.startswith("b3"):
            continue
        members = node.get("inner", [])
        if node["kind"] == "FunctionDecl":
            methods.add((name, sum(m["kind"] == "ParmVarDecl" for m in members)))
        if node["kind"] == "RecordDecl" and node.get("completeDefinition"):
            fields.update((name, m["name"]) for m in members if m["kind"] == "FieldDecl" and m.get("name"))
    if not methods or not fields:
        raise SystemExit("Empty Clang API inventory")
    for label, required, provided in (("function names and argument counts", methods, java[0]),
                                      ("direct public fields", fields, java[1])):
        missing = required - provided
        print(f"  {len(required)} {label}, {len(missing)} missing")
        if missing:
            raise SystemExit(f"Missing {label}: {sorted(missing)}")


def compile_reference(source, build):
    build.mkdir()
    flags = ["clang", "-std=c17", "-O2", "-ffp-contract=off", "-DNDEBUG",
             "-I", source / "include", "-I", source / "src"]
    subprocess.run([*flags, "-c", *sorted((source / "src").glob("*.c"))], cwd=build, check=True)
    return flags, sorted(build.glob("*.o"))


def check_fixture(reference, output, stem):
    probe = PARITY / f"{stem}_probe.c"
    expected = PARITY / f"{stem}_804557e.txt"
    flags, objects = reference
    subprocess.run([*flags, probe, *objects, "-lm", "-pthread", "-o", output], check=True)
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
    parser.add_argument("--check-api", action="store_true", help="compare Clang declarations with javap")
    parser.add_argument("--check-fixture", action="store_true", help="compile and run the review probes")
    args = parser.parse_args()
    java = set(re.findall(r"\bpublic\s+static\s+[\w.<>\[\]]+\s+(b3\w+)\s*\(", FACADE.read_text()))
    print("The API inventory cannot establish native layout or numerical equivalence.")
    with tempfile.TemporaryDirectory() as tmp:
        compiled = java_api(Path(tmp) / "classes") if args.check_api else None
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
            if compiled:
                check_api(source, compiled)
            if revision == REVIEW and args.check_fixture:
                reference = compile_reference(source, Path(tmp) / "objects")
                for stem in ("box3d_extensions", "box3d_world_revolute_joint",
                             "box3d_world_spherical_joint", "box3d_distance", "box3d_world_ccd",
                             "box3d_world_parallel_joint", "box3d_world_prismatic_joint",
                             "box3d_world_wheel_joint", "box3d_geometry", "box3d_stages",
                             "box3d_mesh_contacts", "box3d_recording911", "box3d_hull_slabs",
                             "box3d_recycle"):
                    check_fixture(reference, Path(tmp) / "probe", stem)


if __name__ == "__main__":
    main()
