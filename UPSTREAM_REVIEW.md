# Migrating to Box3D 804557e

The [Box3D submodule](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708)
defines the behavior for every Java solver. Remove `useCurrentRevision` from
world initialization. The same settings apply to new worlds and replay.

## Updating callers

| Area | Change |
| --- | --- |
| Rotation | Use `fixedRotation` or `b3Body_SetFixedRotation` to lock all rotations. Use a motion lock joint to constrain individual translation axes or align rotation axes. |
| Motors | Express spherical motor velocity in frame A. Revolute springs accept a maximum torque and follow the shorter arc. |
| Wind and water | Remove the maximum speed argument from `b3Shape_ApplyWind`. Apply wind and buoyancy per shape each step. Drag uses the previous time step. |
| Scheduling | World steps use staged tasks. Use `workerCount` or an application scheduler. Pull schedulers must honor deferred joins. |
| Contacts | Mesh queries grow on demand and use neighbor data. Time-of-impact queries use the full radius. Hit events include both bodies' pre-step linear and angular velocities. |
| Geometry | Rebuild stored meshes, height fields and compounds and save with `toBytes()`. Hull construction checks minimum width and topology. |
| Replay | Re-record older captures. The reader accepts recording 9.11 with snapshot 12 and rejects incompatible versions. |

The mover, pogo, motion lock and tire joints share graph ordering and the
scalar joint passes used by both providers. SIMD accelerates supported
contact and body batches.

## Reproducing the comparisons

```bash
git submodule update --init --recursive
python3 tools/parity/audit_upstream.py --check-api
./gradlew unitTest :box3d:coreUnitTest debuggerTest parityTest
./gradlew simdUnitTest simdParityTest -PsimdVectorWide=true
```

The [audit script](tools/parity/audit_upstream.py) compares the mixed-precision
Clang declarations with compiled Java signatures using `javap`. Use
`python3 tools/parity/audit_upstream.py --check-fixture` to reproduce the
legacy single-precision traces separately. This builds the C reference once
with Clang C17, `-O2`, `-DNDEBUG` and `-ffp-contract=off`, then links each
probe and compares the output with checked-in fixtures. Use
`--repository /path/to/box3d` to inspect another local checkout.

## Additional native comparisons

| Probe | Comparison |
| --- | --- |
| [Stages](tools/parity/box3d_stages_probe.c) | 64 rows covering push and pull ordering, joins, counters and body state with one and four workers. |
| [Mesh contacts](tools/parity/box3d_mesh_contacts_probe.c) | 480 contact rows and nine geometry hashes. Covers ghost handling, speculative contacts, mirroring, rotation and output limits. |
| [Hull slabs](tools/parity/box3d_hull_slabs_probe.c) | 480 point clouds, 12 thicknesses and 40 seeds. Compares rejection or the complete native hull hash. |
| [Recycled contacts](tools/parity/box3d_recycle_probe.c) | 288 steps across nine scenes with 11 spheres or boxes on a hull, mesh or height field. Compares vertical position and velocity bits, contact counts, SAT cache hits and manifold buckets. Includes a zero-duration step. |
| [Recording and drawing](tools/parity/box3d_recording911_probe.c) | 68 recordings and 100 debug draw callbacks, including points, segments, colors and labels. |

[Recording911ParityTest](box3d/src/test/java/org/box3d4j/Recording911ParityTest.java)
uses 17 scenes at four capture times. They cover all 13 joint types, fixed
rotation and fluid forces, meshes, height fields and a compound containing
a mesh. Captures start before construction, after construction, after the
first step and after the second step. The test validates both streams,
seeks backwards and forwards in the native recording and compares the bytes.
It first checks consistent world handles within each stream, then normalizes
the process-specific world ID. The C probe clears the raw pointer-bearing
geometry union after checking its offset. The registry ID, scale, geometry,
command stream and state hashes remain in the comparison. The probe also
accepts a Java recording path as its argument to run native replay.

The Clang checks cover 1,582 trace rows, 72 additional trajectory digests
and 68 binary recordings. The Java suites also run live probes against the
pinned source. Both scalar configurations skip a SIMD-only storage test.
The SIMD suite executes it.
