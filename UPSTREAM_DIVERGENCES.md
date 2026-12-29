# Box3D4J divergences from upstream Box3D

> Historical notes for Box3D `f36d061`. For the current implementation,
> see [porting status](PORTING_STATUS.md) and [migration notes](UPSTREAM_REVIEW.md).

This document is the maintenance map for rebasing Box3D4J onto a newer Box3D revision. It
describes deliberate Java adaptations, performance architecture, viewer-only additions, and the
invariants that must survive an upstream update. It also records explicit limits of native snapshot import.

The behavioral reference for the current milestone is Box3D commit `f36d061ba26998c87cb7dc593a4065aaa03fb7eb`
(`v0.1.0-41-gf36d061`) in `vendor/box3d`. The experimental `mover_02` branch is excluded.
The current verification matrix and snapshot compatibility are described in `FINAL_PARITY_REPORT.md`.

## Stable update to f36d061

The current scalar equations include Poisson restitution, inertia/safety-factor
configuration, paired trees, full-width rapidHash V3 geometry hashes, 16-bit material maps,
mesh multiple-manifold contacts and stable mover metadata. Keep the primitive-array tree,
thread-local query scratch and persistent four/eight-lane multiple-manifold workspaces when
rebasing these algorithms. Overflow warm start must aggregate impulses before applying them;
graph removal uses per-color remove-swap order; wake reinserts contacts before joints; island
splitting allocates all replacement IDs before releasing the original ID. These ordering
choices affect native sleep hashes and are guarded by current fixtures.

Allocator requests and sized frees are rounded/aligned to 32 bytes with 64-bit total accounting.
The sample Human fixture now uses twelve bodies. New renderer-neutral controls and labels adapt
native input/graphics; only the displayed Edge Axis Wedge acos angle has a final-rounding
allowance, while physical/query comparisons remain strict. The detailed performance experiments
below are historical measurements; `BENCHMARK_RESULTS.md` identifies the current run separately.

## How to interpret this document

- **Compatibility invariant** means a future update must preserve it.
- **Java adaptation** replaces a C/C++ mechanism while retaining observable behavior.
- **Local optimization** may change internal representation, but must preserve scalar/native
  parity and deterministic worker-count behavior.
- **Viewer enhancement** is intentionally outside the physics port and must not leak a
  jMonkeyEngine dependency into the core.

When upstream changes an algorithm, port the new scalar behavior first. Do not mechanically keep
old Java arithmetic merely because it was previously parity-correct. Once scalar parity is restored,
adapt the persistent storage and SIMD kernels to the new algorithm and prove state equivalence again.

## 1. Repository and runtime split

Upstream is a C library with a C++ sample application. Box3D4J is intentionally split into five
Gradle projects:

| Module | Runtime contract | Purpose |
| --- | --- | --- |
| `box3d` | Java 11 | Public API, collision/world implementation, task system, solver SPI, common persistent workspaces |
| `box3d-solver-scalar` | Java 11 | Reference scalar contact solver provider |
| `box3d-solver-simd` | HotSpot Java 26+ | Optional Vector API provider and persistent-SoA contact kernels |
| `box3d-samples` | Java 26 when launched | Headless sample catalog and jMonkeyEngine viewer |
| `box3d-benchmarks` | Java 26 plus native build tools | Renderer-free Java/C comparison harness |

Compatibility invariants:

- `box3d` and `box3d-solver-scalar` must remain Java 11 source and bytecode, with no Vector API,
  jMonkeyEngine, JNI, or native runtime dependency. This is the Android/TeaVM/non-HotSpot path.
- Vector API types may occur only in `box3d-solver-simd`. Merely selecting the scalar provider must
  not load or resolve that module.
- Solver discovery remains behind `B3SolverBackend` and `ServiceLoader`. The stable provider IDs are
  `scalar` and `simd`.
- The published core artifact must stay dependency-free. Samples, viewer, native benchmark binaries,
  and Java 26 classes do not belong in the core jar.

## 2. C representation adapted to Java

Public names deliberately retain the upstream `b3...` spelling and mutable record shape. Algorithm
order and single-precision arithmetic are retained where Java permits it. The following
representational differences are intentional Java adaptations:

- Typed arrays and Java collections replace private macro-generated C arrays and the private block
  allocator. Public allocation callbacks, byte accounting, alignment expectations, ownership, and
  lifecycle remain covered by tests.
- C unions, inline arrays, flexible arrays, pointer-plus-count fields, and promoted anonymous fields
  are represented by explicit Java fields/arrays. The public type and record-field inventory tests
  are the guard against silent structural drift.
- Native pointer identity is replaced by world-owned handles, generations, indexes, and explicit
  ownership. Java grows world-slot metadata from 128 slots to the unsigned 16-bit world-ID limit
  of 65,535 slots, retaining upstream's lowest-free-index allocation order and existing ID layouts.
  Destroying generation 65,535 retires that slot permanently instead of wrapping to zero and
  allowing an ancient world ID to become valid again. Slots are released only after disposal
  succeeds; replay replacement preserves the world's index, generation, and live count.
  `B3_MAX_WORLDS` remains a deprecated upstream sizing hint; `B3_MAX_WORLD_IDS` is the Java ID bound.
- Hull, mesh, height-field, and compound data retain native offset/count/byte-layout metadata even
  when Java uses object or primitive arrays. Recording and native blob tests depend on this metadata.
- Native debug callbacks are Java functional interfaces. Renderer-owned shape handles still have
  paired create/destroy ownership. `b3DrawShapeFcn` retains its boolean return for Java source
  compatibility; the engine ignores it, matching the current native void callback. `drawAnchorA`
  follows the current native boolean field.

Do not "Java-idiomatize" the public API during an upstream rebase. Close source correspondence is a
maintenance feature of this project.

Native instruction-set selectors are compatibility adapters. `b3IsAVX2Available()`
returns false because the Java library contains no native AVX2 kernel. The optional
Vector API provider is discovered separately through `B3SolverDiagnostics`.
`b3World_EnableSSE2Fallback()` validates the world handle without changing backend
settings; Java Vector species selection remains controlled by the existing backend
configuration. A world-local native dispatch hint must not silently change the
process-wide Java provider policy.

## 3. Recording, snapshots, and native layout

Java does not retain live C pointers, but recording/replay deliberately preserves the native wire
format. Snapshot POD images, opcodes, `u24` payload lengths, geometry registries, hashes, pool images,
solver sets, constraint graph data, and supported journal operations are checked against native C.

Current recording format is 6.9 and snapshot format is 11. Unsupported recognized versions,
including 4.3/2, fail with detected/required versions before world allocation. Compound registry
validation rejects malformed blobs before replay. The 232-opcode stream and current snapshot images are native-tested. Snapshot
capture/restore preserves sparse and free slots, reused/wrapped generations,
packed solver-set and intrusive-list order, graph colors, sleeping/disabled
constraints, all supported shape/joint kinds, multiple manifolds, compound/mesh
caches, and sensor histories and remove-swap order. Native recordings and Java
recaptures are continued in both runtimes. Keyframe capture must fail explicitly
on an invariant error; it must never silently discard a capture. Preserve the
canonical image check and restore graph membership before collision updates,
without using a zero-time simulation step as a reconstruction shortcut.
Compatibility is tied to the pinned 64-bit release-float ABI and recording geometry
registry. A new native layout requires a deliberate migration.

Maintenance rules:

1. Treat upstream struct-layout or recording-format changes as a separate migration inside the
   larger port update.
2. Update native size/offset constants and C parity probes before changing Java serialization.
3. Preserve canonical ordering and full-width hashes; do not substitute Java serialization.
4. Validate both directions where applicable: C recording in Java and Java recording in C.
5. Transient native pointers must continue to be normalized explicitly rather than accidentally
   included in Java state.
6. Compare only fields carried by each recorded query. Native overlap hits initialize shape IDs,
   but leave point, normal, and fraction scratch fields undefined; those fields are compared for casts.

## 4. Task scheduling and determinism

`B3TaskScheduler` and `B3BuiltInTaskScheduler` are Java adaptations of the upstream enqueue/finish
hook contract. A world with multiple workers and no external callbacks owns a scheduler, rebuilds it
when the worker count changes, and closes it on world destruction.

The built-in scheduler mirrors upstream's fixed-capacity design instead of delegating to
`ThreadPoolExecutor`: it owns `B3_MAX_TASKS` reusable slots, `workerCount - 1` daemon workers, a
semaphore, and an atomic rotating claim cursor. A completed world-step resets the slots and releases
callback/context references. Enqueue/finish therefore allocate no `FutureTask`, lambda wrapper, or
linked-queue node in steady state. Exceptions are retained in the claimed slot and rethrown by
`finish`, and the waiting thread continues to claim pending work just like the C scheduler.

The common solver keeps the upstream stage ordering and barriers. Persistent `solve[i]` tasks use
atomic block claiming and caller assistance. The overflow graph color remains serial. Work performed
in parallel writes per-item or graph-color-disjoint state; contact/island transitions, events, proxy
updates, and other deterministic commits remain serialized.

Compatibility invariants:

- State hashes must remain equal across 1, 2, 4, and 8 workers for covered worlds.
- A stage may not read the next stage's state before the current barrier completes.
- Resizing a scheduler is allowed only at a completed world-step boundary.
- Fixed scheduler slots may be reset only after every returned task handle is complete.
- Exceptions from workers must propagate to the stepping caller; worker loss must not silently hang
  a step.

## 5. Persistent common solver workspaces

Upstream can rely on native arrays and allocation patterns that are too expensive when translated
literally into short-lived Java objects. Box3D4J therefore owns reusable storage in each `WorldSlot`:

- solver-state objects and active-state arrays;
- contact/joint candidate and result arrays;
- graph-color lists and exact-size arrays;
- per-worker contact-constraint pools;
- sensor-hit lists, bullet lists, and sleep traversal bits;
- per-thread mathematical scratch objects;
- per-thread convex clipping vertices/local manifold points and local convex manifolds;
- reusable broad-phase callback contexts and dynamic-tree rebuild stacks/centers;
- `SolverBodyStore`, the persistent primitive-array body state used by the SIMD provider.

These are local optimizations, not changes to public physics semantics. Capacity grows geometrically
and is retained by the world. Steady-state steps must not resize these structures. Storage is never
shared between worlds; thread-local scratch never escapes a solver operation.

When updating upstream, look for newly introduced hot-loop temporaries. Extend an existing world,
worker, or thread-owned workspace instead of adding global mutable scratch or allocating inside the
loop.

Additional allocation-sensitive adaptations that a rebase must preserve or deliberately replace:

- broad-phase queries use static callbacks with a `ThreadLocal` context instead of a capturing lambda
  for every moved proxy; compound-child queries reuse the same synchronous context;
- dynamic-tree insertion, rotation, partition, and rebuild compute unions, centers, and perimeter
  costs into retained objects/primitive locals rather than short-lived AABBs and vectors;
- convex face clipping uses two per-thread 64-vertex buffers plus 64 local manifold points; reduction
  copies into the manifold's preallocated points and only swaps scratch references;
- convex manifold point reduction reuses four vector operands owned by the same face-contact
  scratch. Its `subInto`, `mulSubInto`, and `crossInto` helpers deliberately retain the upstream
  float operation order; nested allocating vector helpers produced the last sampled steady-state
  allocation in the SIMD-heavy JFR;
- ordinary convex and non-mesh compound contacts reuse one local manifold per physics thread. Mesh
  candidate manifolds are intentionally separate because accepted/tentative candidates coexist until
  clustering and ghost-feature filtering complete.

Thread-local collision scratch assumes synchronous, non-recursive narrow-phase work on a worker.
If upstream introduces reentrant callbacks inside manifold generation, either add a depth-indexed
scratch stack or disable reuse for that path; never allow nested calls to alias live clip buffers.

## 6. Persistent body SoA

`B3WorldPort.SolverBodyStore` is a Java 11 structure-of-arrays bridge between the common pipeline and
optimized providers. It contains primitive arrays for linear/angular velocity, delta position,
delta rotation, inverse mass, damping/gravity data, force/torque, local and world inertia, base
rotation, and the motion flags needed inside the substep loop.

Important layout and lifetime rules:

- Lane `0` is the immutable static-body lane: zero velocity/translation and identity delta rotation.
- A live body uses lane `body.index + 1`; body IDs can therefore stay sparse without a remap table.
- `begin(states)` loads eligible solver states once before substeps. Integration, warm start, bias,
  relaxation, friction, and restitution then operate on the primitive arrays. `finish(states)` writes
  back once after impulses are stored.
- Arrays grow geometrically and never shrink during a world's lifetime. `generation` changes only
  on capacity growth and exists to verify steady-state reuse.
- Loading at each eligible step is the invalidation boundary. Body creation, destruction, ID reuse,
  wake/sleep, and changes made between steps do not require a separate dirty-bit protocol.
- `BodySlot.gyroInertia` caches the float-exact inverse of `localInverseInertia` when mass data is
  updated. `SolverBodyStore` copies its six symmetric components once per eligible step. This
  replaces upstream's acknowledged wasteful per-body/per-substep inversion without changing the
  gyroscopic equations. Every mass-data mutation must refresh this derived matrix.
- Persistent primitive body ownership currently requires a contact-only graph in which every contact
  is a supported wide constraint. This body-store rule is all-or-nothing and prevents mixed ownership
  of a body state inside one step. It no longer controls SIMD eligibility: in a mixed graph, complete
  aligned convex batches gather/scatter the ordinary solver states and still execute every Vector API
  contact phase, while joints and overflow/non-wide contacts retain their scalar path.
- Integration ranges own distinct body lanes. Contact colors guarantee disjoint dynamic bodies
  within a parallel color, and stage barriers separate all phases. The overflow color is serial.

If upstream adds fields to solver body state, decide whether each field is read/written inside the
substep loop. Fields that are must be added to `SolverBodyStore`, its begin/finish copies, integration,
and every optimized contact kernel as one atomic change. Otherwise disable eligibility until the new
mapping is implemented.

## 7. Scalar and SIMD provider policy

The scalar provider is the behavioral reference and remains a close Java 11 port. The SIMD provider
transposes independent graph-color contacts into recyclable SoA constraint storage. It uses
`FloatVector.SPECIES_128` on SSE2/NEON and `FloatVector.SPECIES_256` on native AVX2. This is a
deliberate Java-only batching adaptation: each graph-color contact is independent, the equations
and per-lane update order are unchanged, and every retained width must match the scalar/C state
hash. Do not infer the width solely from `SPECIES_PREFERRED`: emulated 256-bit vectors were about
9-14x slower on measured Apple M2 runs, so automatic widening is restricted to x86.

The SIMD implementation mirrors the complete upstream convex-wide pipeline:

- persistent primitive body state for the full eligible step;
- four/eight-lane force/damping, gyroscopic Newton, speed-cap, translation, and quaternion integration for
  complete ordinary active-body blocks;
- four/eight-lane Vector API warm start, biased/relaxed normal solve, rolling resistance, twist friction,
  tangent friction, restitution, and impulse write-back;
- direct ordinary-state gather/scatter for aligned wide batches in mixed graphs;
- scalar-SoA or scalar-provider fallbacks only for a disabled Vector mode, non-wide/unsupported
  contacts, or task ranges that cannot safely own the selected lane count.

The common scheduler calls `prepareContactRange` only for each color's leading `directWide`
prefix. The SIMD lane loop relies on that contract and does not repeat a `directWide`/legacy
dispatch per contact. If preparation scheduling changes, preserve this invariant or restore an
explicit dispatch before passing non-direct constraints to the method. Two native-AVX2 A/B/B/A
attempts retained this specialization with identical state hashes and 3.15-3.68% complete-tick
improvements (Actions run `30371676883`).

The property `box3d4j.simd.vectorWide=auto|true|false` controls the complete Vector pipeline. Gradle
launches expose it as `-PsimdVectorWide=auto|true|false`. The old `vectorNormal`/`simdVectorNormal`
names remain compatibility aliases because early versions only vectorized the normal phase.

The separate property `box3d4j.simd.vectorBits=auto|128|256` (Gradle:
`-PsimdVectorBits=auto|128|256`) selects the species. `auto` is the supported default: it chooses
256 bits only on x86 when the JVM reports a preferred species of at least 256 bits, and otherwise
uses 128 bits. Explicit `128` and `256` exist for controlled A/B tests. Never force 256 on Apple
Silicon merely because the API exposes `SPECIES_256`; the current hardware/JVM combination
emulates it and is dramatically slower.

- `auto` enables the complete Vector pipeline on x86 and AArch64, including HotSpot C2.
- `true` forces every wide phase for correctness tests and cross-machine measurements.
- `false` retains the persistent SIMD-module SoA pipeline but uses its scalar-SoA kernels.

Keep `FloatVector.fromArray`, zero and broadcast construction directly at the arithmetic
call sites. Project load wrappers and static boxed vector constants prevented C2 from
eliminating vector objects in the large current kernels. Inlining those API calls preserves
all equations and float operation order; it removes the sampled vector/float-array allocation
hotspot and makes the complete path faster on C2/AArch64 too. Do not restore these abstractions
without whole-tick A/B evidence and an allocation profile. `BENCHMARK_RESULTS.md` records the
current one/four-worker comparison and the remaining native gap.

The current multiple-manifold kernels also keep C1's virtual-register allocation
bounded. Range drivers own the single body gather/scatter per batch. Dedicated
batch helpers handle biased normals, relaxed normals, rolling/twist friction and
tangent friction. The relaxed pass carries three lane-wise sums (`3 * WIDTH` floats) in persistent
per-worker scratch, with intermediate angular velocities in the existing body
scratch. Warm start loads velocity/inertia vectors after its nested impulse
reduction. Recombining these phases can make C1 reject the method and leave an
allocating generic path active; keep both-tier compilation and allocation profiles
alongside strict one/four-worker parity when changing these boundaries.

The warm-start, solve, and restitution methods loop over contiguous wide ranges like their native
counterparts and preserve one body gather/scatter per constraint and phase. Unlike upstream's
monolithic `b3BodyStateW` gather, warm-start and restitution load only linear/angular velocity;
delta position and rotation are gathered only by the biased/relaxed solve that consumes them. This
keeps the equations and scatter order unchanged while avoiding dead scratch traffic on every
substep. Current separation is kept in a reusable scratch kernel because measured inlining increased
Graal register pressure.

The original convex path in `B3SimdSolver` also compiles its `useBias=true` normal
pass through a dedicated `solveBiasedWideRange` method. Upstream keeps biased and relaxed solving in one
`b3SolveContacts_Convex` function and skips friction with a runtime branch. The Java method keeps
the same normal equations and float update order, but does not compute `totalNormalImpulse` or
`totalTwistLimit`: those locals are consumed only by rolling, twist, and tangent friction, all of
which upstream skips in the biased pass. An interleaved Linux x86-64 A/B reduced biased solve time
by 11.88% and complete tick time by 1.85%; full forced-SIMD unit/parity coverage retained identical
state. Preserve the specialization during a rebase unless a new JDK can prove the unified method is
equally fast.

Upstream leaves body integration as a scalar loop and relies on the native compiler to
auto-vectorize profitable portions. The Java provider instead owns optional body-integration hooks
when the complete Vector path is active. Blocks containing inactive bodies, motion locks, or
`allowFastRotation` fall back to the Java 11 scalar-SoA implementation so the common core remains
usable by Android, TeaVM, and non-HotSpot runtimes. This is a measured Java-specific divergence,
not an upstream algorithm change.

`box3d4j.simd.unsafeBodyAccess=true` (Gradle: `-PsimdUnsafeBodyAccess=true`) enables an experimental
HotSpot-only scalar gather/scatter path through `sun.misc.Unsafe`. It is disabled by default,
contributes about 3% on the measured M2 workload, and must not become a core compatibility
requirement because the API is terminally deprecated.

Do not replace manual scalar-to-contiguous-scratch gather/scatter with Vector API indexed access or
`withLane`/`lane` construction without re-benchmarking. Indexed gather was 82.39% slower in an Apple
sanity run and 48.48% slower in an interleaved Linux x86 Graal A/B, so AVX2 did not rescue the
four-lane Vector API lowering. A later native eight-lane AVX2 A/B/B/A repeated the experiment with
`FloatVector.fromArray` indexed loads in every wide solver phase: the candidate averaged
1,404.804 ms versus 100.833 ms retained (**13.93x slower**) and 82.236 ms for C SIMD, with identical
`8961f455be630cb7` hashes (Actions run `30367089815`). This path must remain rejected on the pinned
GraalVM 26 EA.13 runtime. Directly expanding every Unsafe access into separate specialized
gather/scatter methods was also rejected: a native AVX2 A/B/B/A averaged 108.735 ms specialized
versus 105.969 ms retained (**2.61% slower**), despite a positive short Apple screen (Actions run
`30370547497`). Splitting the fused normal/friction solve across persistent scratch also
regressed two clean runs to 26.438 and 26.503 ms, compared with 26.091-26.340 ms for the fused
kernel. A separate relaxed-kernel signature that removed the remaining constant-false bias
expressions was neutral on Apple (75.460 to 75.530 ms) and in an interleaved x86 A/B (110.952 ms
retained versus 111.103 ms rewritten), so it was rejected. Packing the 17 hottest read-only fields
into a native-style four-contact block regressed
26.829 ms to 33.748 ms on Apple even though preparation became slightly faster. A dedicated
interleaved x86 A/B later found only a 0.65% complete-tick improvement (158.062 to 157.030 ms),
despite a 3.01% relaxed-stage improvement; that is below hosted-runner noise and was rejected rather
than adding 17 duplicated persistent fields. Distributed per-block CAS
scheduling, aggressive Graal inlining limits, and the fully inlined separation calculation were
likewise neutral or slower. These are measured Java/JIT
adaptations, not changes to the Box3D equations. Keep reports explicit about
`B3SolverDiagnostics.backendMode()` so `simd` is not mistaken for proof that every phase executed
vector instructions.

Do not replace the retained body SoA with a duplicated AoS mirror or a four-body AoSoA without a
new long-run benchmark on a different JDK or architecture. The AoS mirror preserved parity but its
integration-boundary synchronization regressed the long Apple workload by 2.26%. A single
authoritative AoSoA removed those copies and allowed direct Vector loads for integration; even with
precomputed per-contact body offsets it regressed the same workload by 4.29%. Short multi-worker
smoke runs incorrectly favored both layouts. The retained field-major SoA is therefore a measured
choice, not an accidental remnant of the Java port.

Do not enable Graal's experimental `LSRAOptimization`, `LSRAOptSplitOnly`, or
`EarlyCodeEmissionOrder` options by default. The first was 0.81% slower in an interleaved Apple
whole-tick comparison, the split-only variant did not improve a sanity run, and early code-emission
ordering made the short benchmark exceed two minutes instead of its normal roughly ten seconds.
The retained provider must not depend on internal compiler debug flags for acceptable performance.

The same rule applies to HotSpot `CompileCommand=inline`. A measured-only Apple JFR showed that
Graal leaves the small Unsafe `bodyGet`/`bodyPut` helpers and several preparation matrix helpers
uninlined, but forcing those boundaries inline was unstable or slower in whole-tick A/B runs.
Source variants that duplicated every Unsafe access or passed a precomputed byte offset also failed
the warmed whole-tick gate. Preserve normal JVM launchability; compiler-command experiments are
diagnostics, not part of the solver contract.

A benchmark-only probe also removed the rolling-resistance block for the all-zero-rolling workload.
The endpoint-corrected complete tick changed by 1.00%, but relaxed solve itself changed only 0.28%
and most timing movement occurred in an untouched stage. Do not add a duplicated no-rolling kernel
from that result; it did not demonstrate that the dormant branch caused the measured spill gap.

A four-lane scalar biased-point loop over persistent SoA was tested as a possible SuperWord
alternative. Graal/AArch64 more than doubled impulse time (22.526 to 46.614 ms); Oracle C2/AArch64
also regressed impulse (42.496 to 44.799 ms) while leaving the already-slow complete tick neutral.
Keep the explicit Vector API kernel unless a future JDK demonstrates actual loop vectorization in
generated assembly and a matching hash/performance win.

Provider invariants:

- Scalar and SIMD final world hashes must match for every benchmark run.
- The scalar-SoA equations preserve the same grouping and wide min/max semantics as the scalar
  reference; algebraically equivalent reassociation can still change floats and is not acceptable.
- Prepared SoA buffers are recyclable provider-owned storage. They may grow, but must not be
  reallocated per tick at steady state.
- The core SPI contains no Java 26 types. A future wider species must not alter Java 11 core linkage.

The native comparison deliberately builds three modes. `C strict scalar` disables Box3D intrinsics
and compiler loop/SLP vectorization; `C scalar + compiler autovec` disables only the intrinsics; and
`C SIMD` retains upstream SSE2/NEON. This distinction is required because Clang turns most of the
four-lane scalar structs back into NEON otherwise. `benchmarkJavaExecutable` pins the exact JVM for
performance runs when Gradle sees multiple Java 26 installations with the same vendor identity.
The benchmark scheduler's one-worker path executes callbacks synchronously, matching the native
serial callback contract; multi-worker waiting retains caller task stealing.
`.github/workflows/simd-performance.yml` is the reproducible Linux x86-64 performance gate. It runs
Temurin 26 and the same checksum-pinned Oracle GraalVM 26 EA.13 used on Apple. It is manual because
shared hosted-runner timing is evidence for architecture/JIT direction, not a stable per-commit
pass/fail threshold; raw Java/C records and the runner CPU description are retained. Rosetta must
not be used as an x86 performance proxy: in the controlled preflight it made dynamically-generated
Java x86 code about 43x slower than the matching C/SSE2 executable despite identical world hashes.

The current evidence does not prove native-equivalent performance. On Apple M2 with one
worker, Java SIMD is 69.83% faster than Java scalar and 1.35x slower than native NEON. In Linux
x86-64 workflow run `29643118727`, Graal SIMD is 68.13% faster than Java scalar versus a 64.79%
native SSE2 gain over strict C scalar, but its complete tick is still 1.91x slower than C SIMD.
Temurin/C2 makes the forced Vector path 16.00% slower than Java scalar and must not be used as the
performance reference. The measured-only Graal JFR contains no solver deoptimization or Vector API
allocation samples; relaxed solve, biased solve, current separation, and warm start dominate.
An x86 level-4 JVMCI machine-code capture also verifies real 128-bit `xmm` lowering, but exposes
906 vector moves referencing the stack frame in the relaxed solve kernel, including 786 reloads,
versus 240 moves and 136 reloads in the biased kernel. The profiled 128-bit Java equations and width
match upstream; JIT register pressure and the Java array/object access shape, not a different solver, are
now the leading evidenced explanation for part of the remaining native gap. Treat reducing those
reloads as a performance experiment: earlier source-level splitting and inlining attempts regressed,
so assembly shape alone does not authorize an architectural rewrite.

The later same-run AVX2 width probe `30362127617` supersedes the four-lane x86 performance
headline, but not the assembly diagnosis. On one AMD EPYC 7763 runner with three independently
created scenes, Java 256 measured 105.717 ms, Java 128 measured 143.689 ms, and upstream C/SSE2
measured 83.348 ms. All three produced hash `12d53635d3b5ee60`. Eight lanes therefore improved the
complete Java tick by 26.43% and reduced the native gap from 1.72x to 1.27x. Preserve x86 automatic
widening across upstream rebases unless a same-host, hash-checked replacement wins. The remaining
gap is still real: Java solve is 1.22x slower and preparation is 4.14x slower than C in that run.

The performance runtime is deliberately pinned rather than inferred from a leftover HotSpot flag.
Oracle JDK 26.0.1 still accepts `UseGraalJIT`, but no longer contains a JVMCI Graal compiler and
fails with `JVMCI compiler 'graal' ... not found`; its tiny `jdk.graal.compiler` module is only a
stub. The official 2026-07-17 GraalVM developer build targets JDK 25. A benchmark-only release-25
compilation of the same source was correct but substantially slower under both that nightly's Graal
compiler and C2. Keep the SIMD artifact at Java 26 and the current reproducible baseline on the
checksum-pinned GraalVM 26 EA.13 until a measured Java 26-or-newer replacement wins.

Do not mechanically make the Java point loops constant-trip-count merely because upstream always
iterates `B3_MAX_MANIFOLD_POINTS`. Java's compact `maxPointCount` side array is a deliberate
adaptation: fixed four-point work improved the biased phase but not the complete tick. Likewise,
point-local inertia reloads, exact-zero rolling warm-start branches, and disabling Graal full
unrolling, partial unrolling, or loop peeling were measured and rejected. These retain exact
equations but do not overcome the current compiler's load/register-allocation cost.

Keep the retained scalar direct-preparation shape unless a new runtime wins an interleaved gate.
Four-contact Vector API preparation was about 4.4x slower in the measured phase and changed the
state hash; grouping graph contacts by point count was neutral; bypassing the flattened
`ContactConstraint` source fields made preparation about 8.9% slower; and removing the otherwise
write-only point-reference side array did not improve the complete tick. The wrapper fields and
scalar lane loop may look redundant compared with native structs, but they currently give Graal a
better access shape than deeper body/contact dereferences or a short-lived masked vector kernel.

Do not add `-XX:-UseCountedLoopSafepoints` to the benchmark or viewer defaults. Its first drifting
sequence looked positive, but an adjacent rerun was slower than the unmodified runtime. Likewise,
do not recompute friction accumulators from stored point impulses after the normal loop: shortening
two vector lifetimes added a second memory pass and regressed the Apple sanity workload by 16.99%.

Preparation also uses the batch `maxPointCount` as the clearing bound for recycled point SoA lanes.
Fields above that bound are unobservable in the current batch; if the bound grows later, each newly
visible field is written or cleared before its first read. This reduced Apple preparation by 6.52%
and the complete tick by 1.36% in an interleaved A/B while retaining identical hashes. Preserve this
lifetime rule during rebases. A conditional rolling-mass inverse for zero rolling resistance was
measured separately and rejected because it did not improve the complete tick.

Inside warm-start, biased solve, relaxed solve, and restitution, preserve the fixed `WIDTH` stride.
The prepared color computes the exact end of each consecutive wide range with `batchLaneCount`;
the only short batch is therefore its cleared final tail, and a width-sized increment safely exits
that local range without skipping a following scalar contact. Reloading the variable lane count in
the five hot backedges was 0.77% slower in the long Apple A/B and should not be restored merely to
make the inner and outer loops look symmetrical.

The end of each consecutive wide run is stored at its batch starts in the persistent `wideEnds`
array during `PreparedColor.begin`. Dispatcher calls clamp that stored end to their task range and
reuse it across warm start, biased/relaxed solve, restitution, and impulse storage rather than
rescanning the run on every substep. The array grows with the other prepared-color arrays and is
reused without steady-state allocation. This was 0.83% faster in an interleaved Apple whole-tick
gate with identical hashes and passed 317 forced-SIMD unit tests plus 138 native parity tests.
Preserve both the task-range clamp and the once-per-step invalidation when rebasing this storage.

Keep body velocity components in their existing separate primitive arrays unless a new runtime
produces a controlled win: a single field-major slab was slightly slower, and a synchronized
body-major velocity cache regressed the long workload despite matching hashes. `MemorySegment` did
not improve cached vector loads while per-load segment construction was catastrophic. Do not make
compressed-oop or non-tiered JVM flags part of the runtime contract; their longer comparisons were
neutral or worsened the native ratio. Recomputing the second tangent, batching worker completion
counters, and reducing dense-step work from four blocks to one block per worker were also rejected.
Do not implement upstream's quaternion-to-matrix separation TODO by algebraic expansion without a
new parity strategy: the measured Vector version changed the state hash through float reassociation.
A parity-preserving probe that only pre-doubled quaternion-vector components also failed: it
averaged 75.998 ms versus 75.953 ms for the baseline and slightly regressed every solver phase.
A Vector-normal/scalar-friction experiment likewise changed the resulting contacts/hash, so phase
splitting must retain the complete upstream impulse dependency chain rather than treating friction
as an independent post-pass.

## 8. Viewer-only divergence

The graphical viewer is a local jMonkeyEngine application, not a port of the upstream rendering
backend. It is isolated in `box3d-samples` and currently uses jMonkeyEngine `3.10.0-beta1`, including
the SDL3/ANGLE Metal path on macOS.

Deliberate viewer enhancements include:

- a scrollable sample browser and generated controls for actions, toggles, choices, and sliders;
- asynchronous fixed-step simulation on one physics-owner lane; the render thread polls completion,
  presents/interpolates two completed pose snapshots, and never joins an unfinished tick;
- a command queue for grabs, projectiles, sample controls, and worker changes, plus a lock-free
  render-thread handoff for debug-shape destruction;
- a viewer-owned resizable 1-8 worker scheduler, changed only at completed-step boundaries;
- left-button physics dragging through a temporary Box3D motor joint and middle-button CCD sphere
  projectiles with a bounded live population;
- opaque, back-face-culled Phong materials, outward normals/winding, state/material colors, two-light
  shading, and a procedural sky;
- shared meshes and `InstancedNode`/`InstancedGeometry` batches for dense scenes, with a capability
  fallback;
- a horizontal XZ reference grid raised above floor geometry, dynamic near/far camera planes, and
  camera fitting that avoids floor-driven loss of depth precision;
- floating render origins for far-coordinate worlds; physics remains in upstream global coordinates;
- renderer-neutral overlays and sample controls that never add debug-only physics bodies.

Viewer maintenance rules:

- All jMonkeyEngine scene graph mutations stay on the jMonkeyEngine update/render thread.
- Box3D world mutation stays on the physics-owner lane or crosses through its command queue.
- Do not block the render thread waiting for a physics tick.
- Materials stay in the opaque bucket with blending disabled unless a specific debug primitive is
  intentionally transparent.
- Generated hull/mesh winding and normals must be tested after coordinate or scale/reflection changes.
- Instancing is a renderer optimization only; culling, visibility, and physics pose capture must be
  correct without it.

## 9. Executable parity is the acceptance criterion

Native sample probes must construct the same inputs as Java before comparing exact world hashes.
Gear Lift's cylinder vertices and seeded debris rotations evaluate sine/cosine in double precision
and then round to float, matching the Java sample's `StrictMath` calls. The C fixture uses the same
evaluation sequence because host `sinf`/`cosf` implementations can differ by one float ULP. Native
physics calculations and the subsequent bitwise state comparisons retain their original precision.

Documentation and symbol counts are not sufficient. The current gates cover public symbols/types,
enabled upstream unit/sample inventories, translated JUnit behavior, focused C probes, native wire
formats, multithreaded determinism, the SIMD provider, viewer geometry/threading, and Java/C
benchmarks with state hashes.

At the current milestone the documented baseline is 317 scalar unit tests, 317 SIMD unit tests, 137
parity tests, and 34 debugger tests. Treat these counts as a historical floor, not a reason to ignore
new upstream tests. Inventory tests should fail when the submodule introduces new public or registered
surface.

## 10. Upstream update playbook

Use this order when moving `vendor/box3d` to a new commit:

1. Record the old and new upstream hashes. Update the submodule intentionally; do not replace it with
   an unpinned download.
2. Diff public headers, implementation files, tests, samples, recording structs/opcodes, solver state,
   and task stages. Let the executable inventories identify additions, but also review semantic
   changes to existing symbols.
3. Update Java public records and entry points while preserving C-shaped names. Update layout metadata
   and reflection inventories in the same change.
4. Port collision/world/scalar-solver behavior one-to-one. Run scalar unit and focused native parity
   tests until state/wire hashes match before touching SIMD arithmetic.
5. Reconcile task-stage changes with Java barriers and deterministic serial commits. Re-run worker
   count probes and whole-world hashes.
6. Reconcile `SolverBodyStore`: add/remove lanes, update begin/finish ownership, and tighten fast-path
   eligibility if support is incomplete. Never let AoS and SoA each believe they own the same body in
   one step.
7. Update recyclable constraint SoA and the scalar-SoA kernels. Then update the Vector kernel from the
   new scalar equations. Test forced `true`, forced `false`, and `auto` modes.
8. Port new/changed upstream unit and active sample registrations. Adapt viewer controls/overlays
   without moving rendering dependencies into the core.
9. Run `unitTest`, `simdUnitTest`, `parityTest`, `debuggerTest`, `assemble`, Java 11 bytecode/dependency
   checks, and 1/4-worker Java/C benchmarks. Reject mismatching final state hashes.
10. Update `README.md`, `PORTING_STATUS.md`, `FINAL_PARITY_REPORT.md`, `BENCHMARK_RESULTS.md`, and this
    document with the new hash, behavior changes, test counts, platform/JDK, backend mode, and measured
    results.

## 11. Quick file map for maintainers

- Solver SPI and selection: `box3d/src/main/java/org/box3d4j/B3SolverBackend.java`,
  `B3SolverBackends.java`, and `B3SolverDiagnostics.java`.
- Common world, task stages, persistent workspaces, and SoA body storage:
  `box3d/src/main/java/org/box3d4j/B3WorldPort.java`.
- Java 11 reference solver: `box3d-solver-scalar/src/main/java/org/box3d4j/B3ScalarSolver.java`.
- Java 26 provider: `box3d-solver-simd/src/main/java/org/box3d4j/B3SimdSolver.java`.
- Benchmark runner and matching C harness: `box3d-benchmarks/`.
- Viewer ownership/thread boundary: `ViewerPhysicsLoop`, `Box3D4JDebugger`,
  `DebugSceneRenderer`, `ViewerTaskScheduler`, `MouseDragController`, and `ProjectileShooter` under
  `box3d-samples/src/main/java/org/box3d4j/debugger/`.

When a future implementation must temporarily violate one of these rules, document the exception,
restrict eligibility so correctness falls back safely, and add an executable regression before
claiming the new upstream milestone complete.

## Growable mesh contact queries

Java worlds can opt into retaining every triangle returned by the mesh or height-field
spatial query using `b3WorldDef.enableDynamicMeshContacts = true` before world creation.
Native Box3D stops after `B3_MAX_MESH_CONTACT_TRIANGLES` (512) because its query uses a
fixed-size temporary buffer. That cutoff can discard support surfaces beneath wide
bodies on dense meshes, causing penetration and unstable impulses. Extended mode
removes the cutoff; the existing BVH and hull bounds still reject unrelated triangles.
Triangle order, manifold generation and solver behavior are unchanged for queries
below the native limit. The native fixture comparison covers the full capped query
and bounded extended queries; `DenseMeshSupportTest` covers complete-support behavior
beyond that limit. No mesh partition edges are introduced.

The default remains `false` to preserve the native 512-triangle query limit and
deterministic replay of native and older Java recordings. The mode is immutable
per world. Java snapshots record extended mode with world flag `0x20`; a clear
flag restores capped mode, leaving default snapshot bytes unchanged. Native and
older Java readers ignore the flag and cannot reproduce extended queries above
the native limit. Replay and keyframe restoration within this port retain either
mode. The option controls the mesh contact query, not all solver differences from
upstream.
