# box3d4j

Pure Java port of Box3D commit `f36d061` (`v0.1.0-41-gf36d061`) with a Java 11
scalar runtime and an experimental Java 26 Vector API SIMD backend.

The source in `vendor/box3d` is the pinned upstream reference used during
porting and by C/Java parity tests. Java code intentionally keeps the upstream
`b3...` names, mutable data records, call boundaries, and algorithm ordering
where Java permits it.

World-slot metadata grows on demand beyond the upstream 128-world limit, up to
`B3_MAX_WORLD_IDS` (65,535). Physical memory can limit the number of live worlds.
An index is permanently retired after its 16-bit generation is exhausted, so an
old world ID cannot become valid again through generation wraparound.

Recordings use upstream format 6.9 with snapshot format 11. Loading or replaying
another recognized version throws `IllegalArgumentException` with the detected
and required versions. Recording 4.3 and snapshot 2 cannot reproduce the updated
physics faithfully; create new recordings with the current engine.

Recording can start from a live world, including mesh/compound contacts, sensors,
sleeping bodies and reused IDs. Player keyframes preserve that state for seeking.
Native snapshot compatibility follows the pinned 64-bit release-float ABI.

Mesh and height-field contacts preserve Box3D's 512-triangle query limit by default.
On dense surfaces, a wide body can overlap more triangles than that limit and lose
support. To retain every nearby triangle, configure the world before creating it:

```java
b3WorldDef def = B3.b3DefaultWorldDef();
def.enableDynamicMeshContacts = true;
b3WorldId world = B3.b3CreateWorld(def);
```

Extended queries can use more memory and collision work. The choice applies for
that world's lifetime and is preserved in Java recordings. Native and older Java
recordings keep the native limit. Extended-mode recordings use a Java-specific
flag and require a reader that supports it to reproduce the same simulation.

See `PORTING_STATUS.md` for the implemented surface and `FINAL_PARITY_REPORT.md`
for the executable parity audit and snapshot compatibility contract. A
symbol existing in the Java tree is not considered ported until its relevant
upstream unit test or an observable C parity probe passes.

See [`UPSTREAM_DIVERGENCES.md`](UPSTREAM_DIVERGENCES.md) for the deliberate Java,
solver, threading, and viewer divergences that must be preserved or consciously
reconciled when rebasing the port onto a newer Box3D revision.

## Build

The Gradle 9.6.1 wrapper uses the Foojay toolchain resolver. Java 11 and Java
26 are downloaded automatically when they are not already installed.

```bash
./gradlew test
```

The verification suite is split in the same way as Box2D4J:

```bash
./gradlew unitTest
./gradlew parityTest
./gradlew debuggerTest
./gradlew simdUnitTest
./gradlew simdParityTest -PsimdVectorWide=true
```

The source tree is split into independent Gradle projects:

- `box3d`: Java 11 public API, world/collision core and solver SPI;
- `box3d-solver-scalar`: Java 11 scalar solver provider;
- `box3d-solver-simd`: Java 26 persistent-SoA provider with complete adaptive-width
  Vector API contact and body-integration phases, scalar edge/non-wide fallbacks,
  and direct ordinary-state gather/scatter for wide batches in mixed joint graphs;
- `box3d-samples`: headless samples and the jMonkeyEngine viewer;
- `box3d-benchmarks`: renderer-free scalar/SIMD comparison harness.

The scalar provider produces the Maven artifact `org.ngengine:box3d4j-solver-scalar`.
It brings the Java 11 core artifact `org.ngengine:box3d4j` as a transitive dependency
and can be used without Java 26 or the Vector API:

```groovy
implementation 'org.ngengine:box3d4j-solver-scalar:0.1.0-SNAPSHOT'
```

The project exposes the current headless sample catalog and the separate
jMonkeyEngine debugger with:

```bash
./gradlew runSamples                         # Java 26, scalar default
./gradlew runDebugger                        # Java 26, scalar default
./gradlew runDebugger -Psolver=simd
./gradlew debuggerTest
```

The debugger dependency remains outside the published pure-Java core artifact.
Its jMonkeyEngine 3.10.0-beta1 viewer uses the SDL3/ANGLE Metal backend on macOS
and provides a scrollable live-sample browser, a procedural sky, opaque Phong
materials with state-driven color/specular response, debug-draw
toggles, sample-owned actions/toggles/choices/sliders,
orbit/zoom/fit controls, ray-cast mouse grabbing backed by a temporary Box3D
motor joint, and middle-button CCD projectiles for interacting with stacked
scenes. Live viewer worlds use a resizable viewer-owned Java task scheduler;
the sidebar can select 1-8 workers in place at a completed step boundary without
recreating the current world. The viewer runs fixed-step batches on a dedicated
physics lane: jMonkeyEngine polls completion without joining an unfinished tick,
then captures two completed poses and interpolates between them on its update thread.
Mouse grabs, projectiles, sample controls, and worker changes cross that boundary
through a command queue, while debug-shape destruction is handed back through a
lock-free render-thread queue. The default matches the upstream viewer policy of half the
available processors, capped at 8, and can be overridden with
`-Dbox3d4j.debugger.workers=N`. Headless samples and the published core remain
unchanged. Dense scenes share meshes and use hardware-instanced batches when
the backend supports them, with a software-batched fallback; asynchronous catch-up
is bounded per submitted batch so benchmarks cannot starve input and rendering.
Camera fitting ignores oversized static floors when moving shapes are available,
faces nearly planar scenes along their narrow axis, and continuously tightens the
near/far clip range around the fitted scene during orbit and zoom. This preserves
depth-buffer precision on large benchmarks and prevents the reference grid from
z-fighting with the floor.
Contacts are opt-in because dense benchmarks can otherwise generate tens of
thousands of debug lines per frame. The status bar samples counters at 4 Hz and
reports physics, solve, debug-draw time, and FPS separately. For repeatable
renderer-free profiling use `./gradlew profileLargePyramid` (optional
`-Psolver=scalar|simd -PprofileArgs=workers,warmup,measured`). For a forked,
same-workload comparison that rejects mismatching final state hashes and prints
a Markdown table, run:

```bash
./gradlew solverBenchmark
./gradlew solverBenchmarkAll -PbenchmarkArgs=1,120,240,3,large
./gradlew solverBenchmarkAll -PbenchmarkArgs=4,120,240,3,large
./gradlew solverBenchmarkAll -PbenchmarkArgs=4,60,120,5,wide \
  -PsimdVectorWide=true \
  -PsimdUnsafeBodyAccess=true \
  -PbenchmarkJavaExecutable="$HOME/.sdkman/candidates/java/26.ea.13-graal/bin/java"
```

`solverBenchmarkAll` builds and runs strict-scalar, compiler-autovectorized, and
explicit SIMD executables from the pinned C source as well as both Java providers,
and rejects a mismatching final state hash. `-PbenchmarkJavaExecutable=...` pins
the exact runtime when multiple Java 26 installations share a Gradle vendor ID.
See [`BENCHMARK_RESULTS.md`](BENCHMARK_RESULTS.md) for the Apple M2
and Linux AVX2 phase-by-phase results. The Java SIMD provider contains the complete
warm-start, normal, rolling/twist/tangent-friction, and restitution pipeline,
plus vector force/gyro and position/rotation integration for ordinary active body
blocks. It uses four lanes on SSE2/NEON and eight lanes on native AVX2.
Its `-PsimdVectorWide=auto|true|false` switch enables the Vector path by default
on both x86 and AArch64, including HotSpot C2. `false` selects the scalar-SoA
fallback; `true` forces the Vector path for cross-runtime measurements. The legacy
`simdVectorNormal` spelling remains an input alias. `-PsimdVectorBits=auto|128|256`
controls the lane width; `auto` keeps 128 bits on Apple Silicon and selects 256 bits
when x86 reports a native AVX2-or-better preferred species. Benchmark diagnostics
report the concrete choice. The viewer itself continues to default to the scalar provider.
The manually-dispatched `SIMD performance comparison` workflow repeats the same
hash-checked `wide` comparison on Linux x86-64 with both Temurin 26 and the exact
checksum-pinned Oracle GraalVM 26 EA.13 used for the Apple measurements, and uploads
every raw `RESULT` record.
Use the left mouse button to grab a dynamic body, the middle button to fire a
bounded-population heavy sphere, the right mouse button to orbit, and the wheel to zoom (or to scroll the sample list
while the pointer is over the sidebar). The Character samples add live
forward/strafe/sprint/jump controls and renderer-neutral overlays for mover
capsules, collision-plane normals, solved push-out poses, velocity, wish
velocity, ground normal, and center of mass. These overlays do not create
debug-only physics bodies. The Geometry category uses the same overlay path for
runtime-generated, reduced, transformed, and reflected hulls, with interactive
sliders and opaque Phong shading. The nine Manifold samples render their primitive
pairs, triangle normals, contact points, and contact normals through that same
opaque Phong path; the sidebar can translate and rotate shape B, reuse the native
simplex/SAT caches, or force each SAT feature family. Headless debugger tests
cover outward hull winding and normals, scaled/reflected meshes, height-field
holes, compound geometry, opaque Phong material state, sample-owned overlays, and
the physics-backed grab constraint without opening a window. The complete Mesh
category adds reflected-scale controls, primitive respawning, the four pinned
voxel assets, live median/SAH rebuilding, welding and concave-edge toggles, and
selectable BVH-level bounds rendered over the opaque mesh.
The World samples additionally use a floating render origin: Box3D keeps the
upstream global coordinates while jMonkeyEngine receives a precise local frame,
including at 10,000 km. Camera fitting, debug lines, overlays, mouse ray casts,
and physics-backed dragging all cross that same world/view transform.
All eighteen active Benchmark samples use the pinned non-debug release sizes;
in particular, `Benchmark / Large World` intentionally creates the upstream
`1000 × 1000` static floor and can take noticeably longer to open than ordinary
viewer scenes, while `Benchmark / Convex Pile` creates the current 5,120-body
seeded convex-pile workload.
`Tree / Benchmark` completes the active pinned sample registry and exposes its
three real bounds datasets, query profiling, top-down rebuild, tree-level
visualization, save/load controls, and query-only camera fitting through the
same sidebar and overlay path.

## Compatibility policy

- Java 11 language and bytecode for the core and scalar solver.
- Java 26 plus `jdk.incubator.vector` only for `box3d-solver-simd`; samples and
  the viewer run on Java 26 so either provider can be selected in the same UI.
- No JNI and no native runtime dependency in the published core artifact.
- C-style public names and mutable records when they preserve one-to-one source
  correspondence.
- Engine-owned allocator and task-system hooks. Like the pinned Box3D upstream,
  a world configured with more than one worker and no external callbacks owns a
  built-in scheduler and releases it during world destruction.
- Allocation callbacks use Java `ByteBuffer` capacities: each rounded request must
  fit in a signed `int`, while `b3GetByteCount()` and `b3Counters.byteCount` use
  `long` to count the total across allocations. Requests and release sizes are
  rounded to 32 bytes. The default direct buffers are aligned to 32 bytes;
  custom allocators own their buffer alignment. Use `b3SizedFreeFcn` (or a
  two-argument release lambda) for the aligned release size. Existing one-argument
  `b3FreeFcn` callbacks remain supported.
- The pinned Box3D commit `f36d061` is the source of truth for behavior.
