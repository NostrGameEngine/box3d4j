"""Generate large-world test resources with the bundled Box3D C engine."""

import gzip
from pathlib import Path
import subprocess
import sys
import tempfile

from audit_upstream import PARITY, ROOT, compile_reference

# Some test resources predate the current names of their native probes.
TRACES = {
    "body-extents": "body_extents",
    "ccd": "ccd",
    "ccd-tree": "ccd_tree",
    "compound-contact": "compound_contact",
    "contact-equations": "contact_equations",
    "gyro-trajectory": "gyro_trajectory",
    "gyroscopic-solver-native": "gyroscopic_solver",
    "inertia": "inertia",
    "mesh-contact": "mesh_contact",
    "mesh-solver": "mesh_solver",
    "mixed-mesh-solver": "mixed_mesh_solver",
    "recordings911": "recording",
    "restitution": "restitution",
    "snapshots-complete": "complete_snapshot",
    "snapshots12": "snapshot12",
    "world-pairs": "world_pairs",
}


def generate(output, build):
    source = ROOT / "vendor/box3d"
    output.mkdir(parents=True, exist_ok=True)
    defines = ["-DBOX3D_DOUBLE_PRECISION", "-DBOX3D_DISABLE_SIMD"]
    flags, objects = compile_reference(source, build, defines)
    flags.extend(["-I", source / "shared", "-I", source / "test"])
    probe = build / "probe"
    link = [*objects, "-lm", "-pthread", "-o", probe]
    for name, stem in TRACES.items():
        path = PARITY / f"box3d_{stem}_fixture_probe.c"
        subprocess.run([*flags, path, *link], check=True)
        data = subprocess.check_output([probe])
        (output / f"{name}.bin.gz").write_bytes(gzip.compress(data, compresslevel=1, mtime=0))

    writer = PARITY / "box3d_sample_fixture_writer.c"
    subprocess.run([*flags, "-c", writer, source / "shared/utils.c"], cwd=build, check=True)
    for name, stem in [("current-samples", "current_sample_fixture"),
                       ("current-contact-event", "contact_event_sample")]:
        path = PARITY / f"box3d_{stem}_probe.cpp"
        subprocess.run(["clang++", "-std=c++20", *flags[2:], path, build / "utils.o",
                        build / "box3d_sample_fixture_writer.o", *link], check=True)
        data = subprocess.check_output([probe])
        if name == "current-samples":
            (output / f"{name}.bin.gz").write_bytes(gzip.compress(data, compresslevel=1, mtime=0))
        else:
            (output / f"{name}.bin").write_bytes(data)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        generate(Path(sys.argv[1]) / "org/ngengine/box3d4j", Path(work) / "objects")
