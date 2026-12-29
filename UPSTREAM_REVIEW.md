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
| `804557e` | 647 / 651 | 126 / 126 |

The missing names are `b3World_BeginStep`, `b3World_ContinueStep`,
`b3CollideMeshAndHull` and `b3CollideMeshAndSphere`. Counting names cannot
verify argument lists, struct layouts, solver ordering or numerical behavior.
The three changed C function signatures have overloads in Java for both
revisions. These are `b3Hull2D`, `b3CollideTriangleAndHull` and
`b3Shape_ApplyWind`. The updated callback typedefs for staged tasks and
the mesh storage layout still differ from the newer source.

## Source and behavior

| Upstream change | Java implementation and remaining work |
| --- | --- |
| `3362633` Dynamic Mover | Mover joint, planar velocity and capped force. The 2D hull supports collinear vertices, exact merging and index order. The revised character samples remain open. |
| `38f2ae1` Reduce ghosts | Mesh cooking derives signed edge angles and vertex flags when edge identification is enabled. Vertex rings, the new cooked binary layout, ghost filtering and the two public mesh collision helpers remain open. |
| `5d6364d`, `a8ac09f` Static queries | Static-only AABB overlap, shape overlap, ray cast and shape cast. Keep the world alive and avoid static geometry mutations during a query. |
| `be8c731` Timing-sensitive test | Native test maintenance. The Java concurrency regression checks the query result while another thread holds the world monitor. |
| `8f3b2e1` Manifold allocation | The current native cap of eight manifolds and its allocation policy remain open. The older 512-triangle query limit is a separate setting. |
| `1767150` Pull tasks | Task names are available. Java keeps the push scheduler. Deferred work and join batches require a staged step implementation. |
| `31d0e31` Motion locks | Motion lock joint with one-, two- and three-axis translation blocks and optional angular alignment. Fixed rotation maps to the three angular body locks. The old lock API remains available. The revolute reaction torque uses the prepared axes and counts the axial impulse once. |
| `e48b902` Joint fixes | Reset stale impulses for disabled constraints and motors, handle steering changes and unwind angular spring error. Spherical reaction torque uses the prepared swing axis and twist Jacobian. Set `b3SphericalJointDef.motorInFrameA` for the revised motor velocity convention. The default retains world-space velocity for older recordings. |
| `905a3b5` Geometry fixes | Correct the second vertex boundary in closest-point classification. The revised time-of-impact target is available through `useFullTOIRadius`. Separation and degenerate-hull changes require further comparisons. |
| `042be58`, `01a9785` Vehicle | Pogo and tire constraints, spring torque limits, braking, friction saturation and bump stops. Vehicle samples and specialized debug drawings remain open. |
| `c49bcc6` Display scale and contacts | The commit also defers recycled contact separation work into wide preparation. Java still updates these contacts using the baseline pipeline. |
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

## Compatibility limits

- The baseline supports recording 6.9 and snapshot 11. Upstream recording
  9.11 and snapshot 12 require a separate migration. A world with a Mover,
  Pogo, Motion Lock or Tire joint, a spherical motor in frame A or a custom
  revolute spring torque limit rejects recording. Adding these while recording
  also fails before they enter the graph.
- Buoyancy and the revised wind function record the resulting forces and
  torques through the existing journal. Fixed rotation uses the existing
  motion-lock representation.
- Mesh adjacency arrays live outside the pinned hash and serialized layout.
  Their getters return null for geometry without that data, including
  imported baseline blobs. The default mesh query considers 512 triangles.
  `enableDynamicMeshContacts` opts into the Java extension via bit `0x20`.
- The full-radius option on `b3WorldDef` applies to continuous collisions
  and mover sweeps. Direct queries use `b3TOIInput.useFullTOIRadius`. Both
  targets have a lower bound of one linear slop. Existing recordings
  subtract one linear slop from the sum of radii. Bit `0x40` in the Java
  snapshot requests the full sum. Use the defaults for native 6.9 replay.
- The earlier [porting status](PORTING_STATUS.md) and
  [parity report](FINAL_PARITY_REPORT.md) describe the baseline inventory.
  New upstream scenes, binary formats and all possible trajectories are
  outside the demonstrated coverage.

## Reproduce the comparison

Use an initialized submodule with both Git objects available. The following
commands leave its checked-out revision unchanged.

```bash
git submodule update --init --recursive
git -C vendor/box3d fetch origin 804557eb957ae77454c33f09b34a23bd4ffb0708
python3 tools/parity/audit_upstream.py --check-fixture
./gradlew unitTest :box3d:coreUnitTest debuggerTest simdUnitTest
./gradlew parityTest simdParityTest -PsimdVectorWide=true
```

The [audit script](tools/parity/audit_upstream.py) exports both revisions
to a temporary directory, inventories public function names and optionally
builds the review probes with Clang C17, optimization and floating-point
contraction disabled. It compares their output with the checked-in fixtures.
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
offset, edge selection and distance fallback. The existing world mesh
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

## Validation on Apple Silicon

The December 2026 run used the Gradle 9.6.1 wrapper on JDK 21, the Java 11
core and scalar provider, Java 26 Vector API and Apple Clang on an M2.
The two scalar configurations skip the same SIMD-specific storage test.
The SIMD run executes it. The counts include repeated tests across backends.

| Task | Passed | Skipped |
| --- | ---: | ---: |
| `:box3d:coreUnitTest` | 544 | 1 |
| `unitTest` | 544 | 1 |
| `simdUnitTest` | 545 | 0 |
| `debuggerTest` | 34 | 0 |
| `parityTest` | 161 | 0 |
| `simdParityTest` | 161 | 0 |

All 1,989 executed cases passed. The native probes reproduced 161 reference
rows and all 72 trajectory digests. The remaining suites include live probes
against the pinned source. The [native probe helper](box3d/src/test/java/org/box3d4j/NativeProbe.java)
compiles the pinned scalar C sources once per test JVM and links 75
probes against those objects. It keeps the original C17, optimization,
threading and floating-point flags. Tests with other compiler options
compile separately. Each JVM starts with a fresh temporary directory.
The README example was also
compiled and run with just the core JAR on Java 11 and with both providers
on Java 26. Both printed `3.9982638`.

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
