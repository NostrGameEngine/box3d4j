# Box3D upstream review

The native compatibility baseline is
[`f36d061`](https://github.com/erincatto/box3d/tree/f36d061ba26998c87cb7dc593a4065aaa03fb7eb).
This review covers the
[15 later commits through `804557e`](https://github.com/erincatto/box3d/compare/f36d061ba26998c87cb7dc593a4065aaa03fb7eb...804557eb957ae77454c33f09b34a23bd4ffb0708).
The submodule stays at the baseline so that the live C probes can still
check the recording, snapshot, mesh and scheduler contracts they exercise.

## Public API inventory

| C revision | Exported names present in B3 | Inline names present in B3 |
| --- | ---: | ---: |
| `f36d061` | 596 / 596 | 122 / 122 |
| `804557e` | 651 / 651 | 126 / 126 |

The compiled Java facade provides an overload with the same argument count
for each of the 718 baseline and 777 revised C functions. The structure
inventory finds 698 of 698 baseline and 746 of 746 revised direct named
fields in the corresponding public Java classes. Java arrays, callbacks
and object references use JVM types. The inventory checks names and arity.
The probes below check selected layouts and behavior independently.

## Source and behavior

| Upstream change | Java implementation and remaining work |
| --- | --- |
| `3362633` Dynamic Mover | Mover joint, planar velocity and capped force. The 2D hull supports collinear vertices, exact merging and index order. The revised character samples remain open. |
| `38f2ae1` Reduce ghosts | Mesh cooking derives signed edge angles, vertex flags and rings. Revised worlds use neighbor filtering for mesh and height-field contacts. Both public mesh helpers accept a ghost-filter switch. |
| `5d6364d`, `a8ac09f` Static queries | Static-only AABB overlap, shape overlap, ray cast and shape cast. Keep the world alive and avoid static geometry mutations during a query. |
| `be8c731` Timing-sensitive test | Native test maintenance. The Java concurrency regression checks the query result while another thread holds the world monitor. |
| `8f3b2e1` Manifold allocation | Revised worlds use dynamically sized triangle queries, up to eight manifolds and eight counter buckets. Storage uses Java arrays and collections. |
| `1767150` Pull tasks | Begin/continue batches, deferred tree rebuilds, joins and synchronous push scheduling. The typed enqueue callback coexists with the earlier string callback. |
| `31d0e31` Motion locks | Motion lock joint with one-, two- and three-axis translation blocks and optional angular alignment. Fixed rotation maps to the three angular body locks. The old lock API remains available. The revolute reaction torque uses the prepared axes and counts the axial impulse once. |
| `e48b902` Joint fixes | Reset stale impulses for disabled constraints and motors, handle steering changes and unwind angular spring error. Spherical reaction torque uses the prepared swing axis and twist Jacobian. Set `b3SphericalJointDef.motorInFrameA` for the revised motor velocity convention. The default retains world-space velocity for older recordings. |
| `905a3b5` Geometry fixes | Correct the second vertex boundary in closest-point classification. Reject degenerate merges, inconsistent half edges and thin hulls. Revised worlds lift shallow post-impact contacts and use the full TOI radius. |
| `042be58`, `01a9785` Vehicle | Pogo and tire constraints, spring torque limits, braking, friction saturation, bump stops and joint-specific drawing. The upstream vehicle samples are outside the engine comparison. |
| `c49bcc6` Display scale and contacts | Defer separation updates until constraint preparation on solving steps. Update immediately when solving is skipped. The shared preparation runs before packing scalar or SIMD constraints. |
| `acf1467` Buoyancy | Sphere, capsule and hull buoyancy and the five-argument wind function. The original maximum-speed wind overload remains available for existing callers. |
| `804557e` Hit velocities | Capture both bodies' pre-step linear and angular velocities in each hit event. |

The prismatic and wheel reactions use the suspension or slider axis as X
and take the difference between lower and upper limit impulses. The wheel
warm start and reaction torque use the same angular impulse calculation.
A prismatic motor can drive translation even when both bodies have fixed
rotation. Parallel torque uses the most recent perpendicular axes.

The four new joint types share the existing graph ordering and the scalar
joint passes used by both backends. Selecting SIMD accelerates supported
contact and body batches. It does not vectorize the new joint equations.

## Experimental solver scheduling

The six commits on `docs03` after `804557e` are separate from the main
comparison. The Java option `b3WorldDef.enableAdaptiveSolverWorkers` ports
the [worker limit from e159273](https://github.com/erincatto/box3d/commit/e15927375af90ef69db28c701014eda5233bc31d).
It estimates work from blocks of 32 awake bodies and four constraints,
counting convex and mesh batches separately at the provider width.
The overflow color is serial. Each active color adds three stages to the
two body stages per substep. The solver uses the smallest worker count
whose square covers the average blocks per stage, up to the world limit.

The default preserves the existing number of scheduler callbacks. Enabling
the option only changes solver tasks and does not resize the executor.
The policy is local to the scheduler and is not written to recordings.
[MultithreadingTest](box3d/src/test/java/org/box3d4j/MultithreadingTest.java)
covers threshold boundaries, joins, callback names and world state with
colored contacts. The other changes on the experimental branch, including
API renames, are outside the compatibility baseline.

## Compatibility and scope

Set `b3WorldDef.useCurrentRevision` before creating a world for the
`804557e` settings. The default retains the baseline scheduler, native
recording 6.9 with snapshot 11 and the original time-of-impact target.
The player recognizes 9.11 with snapshot 12 and rejects mismatched pairs.
Use the newer format to capture the four extended joints, custom revolute
spring torque limits, frame-A spherical motors and dedicated wind and
buoyancy commands.

- In revised worlds, use a motion lock joint for individual axes. The
  fixed-rotation flag preserves inertia and zeros its inverse.
- For direct queries set `b3TOIInput.useFullTOIRadius`. In baseline worlds
  the Java-specific snapshot flags `0x20` and `0x40` select dynamic triangle
  queries and the full TOI radius. Leave these off for native 6.9 playback.
- `b3CreateHull` applies the revised width and topology checks. The
  deterministic `b3CreateComplexHull(radius)` factory retains the old
  small-radius behavior. Pass `true` as its second argument to enforce
  the revised minimum width.
- The mesh and height-field readers accept both native layouts. A baseline
  blob may lack neighbor data. Cook meshes with edge identification enabled
  and retain the new layout for ghost filtering.
- Native allocator and stack accounting, sample applications, and exact
  thread timing are outside the comparison. The JVM manages object storage.
  The tests cover the listed scenes, worker counts and input ranges.
  Other scenes may diverge, particularly over long runs.

The earlier [porting status](PORTING_STATUS.md) and
[parity report](FINAL_PARITY_REPORT.md) describe the pinned baseline.

## Reproduce the comparison

Use an initialized submodule with both Git objects available. The following
commands leave its checked-out revision unchanged.

```bash
git submodule update --init --recursive
git -C vendor/box3d fetch origin 804557eb957ae77454c33f09b34a23bd4ffb0708
python3 tools/parity/audit_upstream.py --check-api --check-fixture
./gradlew unitTest :box3d:coreUnitTest debuggerTest simdUnitTest
./gradlew parityTest simdParityTest -PsimdVectorWide=true
```

The [audit script](tools/parity/audit_upstream.py) exports both revisions
to a temporary directory and inventories public function names.
`--check-api` compares the Clang AST with `javap` output from a Java 11
build. `--check-fixture` compiles the newer C reference once with Clang
C17, `-O2`, `-DNDEBUG` and `-ffp-contract=off`, then links each probe
and compares its output with the checked-in fixtures.
Use `--repository /path/to/box3d` to read another local Git clone.

The [extension probe](tools/parity/box3d_extensions_probe.c) produces 88
rows. They cover 17 spring inputs, four static queries, a hit event,
33 fluid cases, six eight-step joint traces and four mesh constructions.
[UpstreamExtensionsParityTest](box3d/src/test/java/org/box3d4j/UpstreamExtensionsParityTest.java)
compares the recorded float bits and discrete results. The separate
[revolute probe](tools/parity/box3d_world_revolute_joint_probe.c) emits four
rows. It checks all columns against the revised implementation and keeps
a live baseline comparison for the columns unaffected by the torque fix.
Parallel, prismatic and wheel probes cover another 12 rows. A common
[reaction check](box3d/src/test/java/org/box3d4j/JointReactionParity.java)
compares all columns with the revised C results, then checks the unaffected
baseline columns. The suspension case also changes quaternion Z, angular
velocity Z and spin speed because the old warm start applied spin twice.

The [spherical joint probe](tools/parity/box3d_world_spherical_joint_probe.c)
checks four rows against each revision, including a combined spring, motor,
cone and twist limit case. It uses the original numerical tolerances.

The [geometry probe](tools/parity/box3d_geometry_probe.c) exercises all
eight flag combinations on a collinear set and a polygon. The other
14 rows compare triangle contacts against a box with a fresh and a warm
separating axis cache. They include a face crossing a triangle edge.
[UpstreamGeometryParityTest](box3d/src/test/java/org/box3d4j/UpstreamGeometryParityTest.java)
compares all 30 rows, including raw float bits, feature pairs and cache
indices. The overload without triangle flags uses the revised mesh rest
offset, edge selection and distance fallback. The baseline world mesh
pipeline continues to use the earlier overload.

The [distance probe](tools/parity/box3d_distance_probe.c) checks 12 rows
bit for bit. The [continuous collision probe](tools/parity/box3d_world_ccd_probe.c)
checks 11 rows with its existing 64-ULP tolerance, including sensors,
bullets, meshes, height fields and compounds. Each test runs against both
native versions. A separate replay test recovers both targets with one and
four workers.

Run the extension probe with `--joint-sweep` to print all 2,304 additional
rows. Six joint scenarios each run for 32 steps with a static, kinematic or
dynamic first body and one, two, four or eight substeps. The audit compares
one SHA-256 digest per trajectory with the [72 native digests](tools/parity/box3d_joint_sweep_804557e.txt).
The Java parity suites repeat the same traces with one and four workers.
The input to each digest consists of 32 ASCII lines, each terminated by LF.
The first four fields identify the body type, substep count, scenario and
step. The remaining fields encode raw float bits and discrete results.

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

## Solver branch decisions

The Java baseline already includes native AVX2 width selection, the direct
preparation path, world ID generation retirement, worker ownership checks,
the scalar provider artifact, output parameters and opt-in dense mesh
support. The old width, gather, direct dispatch and Unsafe branches predate
the current contact pipeline. The [historical measurements](BENCHMARK_RESULTS.md)
show indexed gathers taking 13.93 times as long and specialized Unsafe access
taking 2.61% longer on their respective workloads. The current implementation
keeps the existing dispatch and field-major layout.

The scalar path reuses point ranges when a persistent manifold changes
size and skips unused velocity projections. SIMD preparation counts mesh
contacts once, copies convex-only colors in bulk and skips sorting uniform
single-manifold batches. Neither path changes the order of contacts within
a bucket.
