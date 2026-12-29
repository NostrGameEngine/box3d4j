# Java versus C solver benchmark

> These measurements describe earlier implementations. Rerun the
> [benchmark harness](README.md#build-and-test) on the current checkout.

## December 2026 solver comparison

Apple M2, macOS arm64, Temurin 26.0.1, Apple Clang 21 and the pinned
`f36d061` C source. The large pyramid had 5,051 bodies and 14,950 contacts.
Each process warmed up for 90 steps and measured 150 steps per round for
two rounds. All ten runs produced state hash `df01e67576191e6b`.

```bash
./gradlew solverBenchmarkAll -PbenchmarkArgs=1,90,150,2,large
./gradlew solverBenchmarkAll -PbenchmarkArgs=4,90,150,2,large
```

| Workers | Backend | Mean step | Mean solve |
| ---: | --- | ---: | ---: |
| 1 | Java scalar | 45.131 ms | 39.721 ms |
| 1 | Java SIMD | 24.046 ms | 19.177 ms |
| 1 | C strict scalar | 11.189 ms | 10.230 ms |
| 1 | C scalar + compiler autovec | 7.715 ms | 6.832 ms |
| 1 | C SIMD | 4.781 ms | 3.913 ms |
| 4 | Java scalar | 15.904 ms | 12.763 ms |
| 4 | Java SIMD | 13.316 ms | 10.004 ms |
| 4 | C strict scalar | 3.659 ms | 3.364 ms |
| 4 | C scalar + compiler autovec | 2.433 ms | 2.152 ms |
| 4 | C SIMD | 1.612 ms | 1.335 ms |

These results compare backends on the same workload. Background load
varied during separate alternating runs against the original Java baseline
`b027015`. Those runs did not establish a repeatable speedup over that
revision. Caching four additional vectors per scalar contact point increased
point storage by 48 bytes and failed to reduce step time in a follow-up
trial. The retained changes reuse point ranges, skip unused projections and
avoid redundant SIMD grouping work. Measure again on the target hardware.

## SIMD kernel repair: 2026-10-28

Reference: `f36d061ba26998c87cb7dc593a4065aaa03fb7eb`. The old and repaired
SIMD kernels run against the same current core, scheduler and scene code. The
comparison uses Temurin HotSpot C2 26.0.1+8 on macOS arm64 and 26.0.2.1+1 on
the Linux x86_64 Dev Box, with a 512 MiB heap. Large Pyramid has 5,051 bodies,
14,950 contacts and four substeps. Each process runs three fresh scenes with
120 warm-up and 120 measured steps each.

For each worker count, Java processes run old/new/new/old (A/B/B/A), with wide
SIMD and Unsafe body access forced equally on both versions. The table averages
the two process means per Java version. C follows with explicit native SIMD,
Clang Release `-O3 -DNDEBUG -ffp-contract=off` and validation disabled, using the
same scene and step counts. C rows are single process means over three scenes.
Native width probes confirm four NEON lanes on macOS and eight AVX2 lanes on
Linux; Java uses matching 128/256-bit species. The Mac exposes eight processors;
the VM exposes six. Every ordinary run retains hash `df01e67576191e6b`.

| Host | Total workers | Old Java SIMD | Repaired Java SIMD | Java speedup | C explicit SIMD | Java / C |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| macOS arm64 | 1 | 39.899 ms | 23.616 ms | 1.69x | 5.064 ms | 4.66x |
| macOS arm64 | 4 | 25.074 ms | 12.976 ms | 1.93x | 2.084 ms | 6.23x |
| Linux x86_64 VM | 1 | 65.557 ms | 41.768 ms | 1.57x | 7.120 ms | 5.87x |
| Linux x86_64 VM | 4 | 58.472 ms | 21.607 ms | 2.71x | 3.181 ms | 6.79x |

The old four-worker process means varied substantially: 29.290/20.858 ms on
macOS and 31.983/84.962 ms on Linux. Both are retained in the averages. Repaired
means were 12.721/13.230 ms and 22.221/20.993 ms respectively. These process
ranges matter when interpreting the speedup of a compiler-sensitive workload.

A separate follow-up uses the new defaults: `vectorWide=auto`, automatic species
and safe array access (`unsafeBodyAccess=false`). Each entry is one process with
three fresh scenes. Auto mode now enables the Vector path on both x86 and
AArch64/HotSpot C2; `false` retains the scalar-SoA fallback.

| Host | Default, 1 worker | Default, 4 workers | C compiler autovec only, 1 worker | C compiler autovec only, 4 workers |
| --- | ---: | ---: | ---: | ---: |
| macOS arm64 | 23.458 ms | 12.602 ms | 7.661 ms | 3.113 ms |
| Linux x86_64 VM | 43.108 ms | 21.092 ms | 17.982 ms | 6.306 ms |

The autovec controls disable explicit Box3D SIMD, keep Clang loop/SLP
vectorization, and also disable native validation. The earlier macOS autovec
control with validation enabled is retained under `direct-intermediate/`;
it is excluded from this table.

The repair removes project wrappers around Vector API loads and static boxed
vector constants, which let C2 eliminate materialized vectors. The large range
methods could also exceed C1's virtual-register allocation budget, leaving a
kernel in a generic allocating path. Bounded batch/phase methods now separate
biased solving, relaxed normals, rolling/twist friction and tangent friction.
Warm start loads velocity/inertia vectors after reducing manifold impulses.
Only three lane-wise sums cross phase boundaries, stored in `3 * WIDTH`
primitive floats per worker; each batch still gathers and scatters body state once. Per-lane float operation
order is retained and checked by the strict native parity suites.

JFR follow-ups use 600 warm-up and 120 measured steps and are excluded from the
A/B/B/A means. The initial direct-call-only implementation's worker-4 JIT
bailouts and allocating profiles are retained under `direct-intermediate/`;
those measurements are excluded from the repaired-kernel table. Final profiles
and compilation logs cover one/four workers and both safe/Unsafe access.
JFR allocation samples are diagnostic estimates, not proof of zero allocation
at every call site.

The final one-worker profiles measure 19.023 ms on macOS and 41.639 ms on Linux
(hash `8f8dbbc4fed461a2` after the longer warm-up). Linux four-worker profiles
measure 22.665 ms with Unsafe and 23.077 ms with safe access. Every final profile
records zero GC events and no sampled vector or vector-backed float-array
allocations. Both Linux four-worker compilation logs show all five hot arithmetic
kernels compiling successfully through C1 and C2, with zero virtual-register
failures. The safe profile samples a late contact-pool `b3Vec3` allocation;
this is not a claim of an allocation-free world step.

The native performance target is still open. Contact preparation, body
gather/scatter and common world processing remain material costs. The repaired
one-worker phase means below show where the remaining gap sits; they include
current multiple-manifold handling and strict native float ordering.

| Host/backend | Prepare | Warm start | Biased solve | Relaxation |
| --- | ---: | ---: | ---: | ---: |
| macOS Java SIMD | 6.579 ms | 1.618 ms | 2.515 ms | 3.440 ms |
| macOS C SIMD | 0.513 ms | 0.405 ms | 0.976 ms | 1.490 ms |
| Linux VM Java SIMD | 13.532 ms | 2.058 ms | 2.676 ms | 3.821 ms |
| Linux VM C SIMD | 0.998 ms | 0.676 ms | 0.941 ms | 1.113 ms |

These are workload/host measurements, not a universal speed guarantee. The VM
proves Linux functionality and supplies a controlled within-host comparison;
do not compare its absolute timing to the Mac or infer GPU performance. Sharing
the SIMD instruction family does not remove JVM compilation, data-layout,
indexing, preparation or synchronization costs.

Raw commands, process order, state hashes, jar/source hashes, native compiler
flags, host width probes and JFR files are retained under
`build/kernel-snapshot-20261028/` (`macos-benchmark-results.json`,
`linux-benchmark-results.json` and corresponding metadata). Full correctness
and artifact gates are in `FINAL_PARITY_REPORT.md`.

## Stable migration baseline before kernel repair: 2026-10-28

Reference: `f36d061ba26998c87cb7dc593a4065aaa03fb7eb`. These measurements use
Temurin HotSpot C2, not the GraalVM configuration in the historical July runs
below. They measure the renderer-free Large Pyramid with one total worker,
5,051 bodies, 14,950 contacts, four substeps, 120 warm-up and 120 measured steps
per scene, and three scenes per process. Java uses Temurin 26.0.1+8 on macOS and 26.0.2.1+1 on Linux, with a
512 MiB heap. SIMD forces
the wide persistent pipeline and Unsafe body access.

Java processes run in scalar/SIMD/SIMD/scalar order (A/B/B/A). Two native C runs
follow. Every process produces the same state hash, `df01e67576191e6b`.
C has explicit Box3D SIMD disabled and compiler auto-vectorization enabled;
it is not the strict-scalar or explicit-native-SIMD baseline. The values below
average each backend's two process means.

| Host/runtime | Java scalar tick | Java SIMD tick | C scalar/autovec tick | SIMD gain over Java scalar |
| --- | ---: | ---: | ---: | ---: |
| macOS arm64, HotSpot C2, SIMD 128 | 40.965 ms | 39.981 ms | 7.712 ms | 2.40% |
| Linux x86_64 VM, HotSpot C2, SIMD 256 | 88.885 ms | 67.473 ms | 18.262 ms | 24.09% |

The Java/native gap remains substantial in these HotSpot C2 runs. This update
establishes state equivalence and measures the current backends; it does not
establish near-native performance or a speedup over the previous physics
revision. The shared Dev Box is functional/performance sampling evidence for
this workload, not a hardware-GPU benchmark. Do not compare its absolute timing
to the Mac or mix these results with different JVMs, worker counts or substeps.

Raw result lines and process order are retained in
`build/upstream-update-20261027/performance/abba.json` (macOS) and
`current-abba-linux.json`, with matching logs. Native tests, Java scalar/core/
SIMD parity, and GUI correctness are separate gates in `FINAL_PARITY_REPORT.md`.

## Historical measurements

Measured on 2026-07-18 with:

- Apple M2 (`arm64`), 8 logical processors, 8 GiB RAM;
- Oracle GraalVM 26 EA (`26.ea.13-graal`) for Java;
- Apple Clang 21.0.0 with the pinned `vendor/box3d` source;
- Gradle 9.6.1;
- Large Pyramid: 5,051 bodies and 14,950 contacts;
- renderer disabled and four total physics workers, including the stepping thread;
- 60 warm-up and 120 measured steps in each of five independently-created scenes;
- native NEON enabled for C SIMD;
- `BOX3D_DISABLE_SIMD` plus `-fno-vectorize -fno-slp-vectorize` for strict C scalar;
- a separate `BOX3D_DISABLE_SIMD` build with normal Clang auto-vectorization retained.

Every comparison rejects mismatching final state hashes. The full Java wide path is forced with
`-PsimdVectorWide=true`; `simdVectorNormal` remains a legacy alias. The Java benchmark scheduler
uses `workerCount - 1` background threads and, like the native scheduler, lets the stepping thread
execute any pending task while it waits. This avoids accidentally measuring only three active
participants for a four-worker run.

## SIMD-heavy workload

`wide` uses the Large Pyramid topology but executes 32 substeps per 1/60-second world step. This
amortizes collision/contact preparation and makes repeated warm-start, biased normal,
relaxation/friction, and restitution phases dominate.

```bash
./gradlew solverBenchmarkAll \
  -PbenchmarkArgs=4,60,120,5,wide \
  -PsimdVectorWide=true \
  -PsimdUnsafeBodyAccess=true \
  -PbenchmarkJavaExecutable="$HOME/.sdkman/candidates/java/26.ea.13-graal/bin/java" \
  --no-daemon
```

| Backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java scalar | 69.652 ms | 67.026 ms | 1.478 ms | 13.844 ms | 19.359 ms | 23.859 ms |
| Java SIMD (`persistent-soa+vector-wide+vector-bodies+unsafe-body`) | 26.173 ms | 23.657 ms | 2.369 ms | 3.416 ms | 6.354 ms | 7.838 ms |
| C strict scalar | 32.088 ms | 31.823 ms | 0.378 ms | 6.292 ms | 10.560 ms | 12.855 ms |
| C scalar + Clang autovec | 16.912 ms | 16.647 ms | 0.362 ms | 2.897 ms | 4.886 ms | 6.779 ms |
| C SIMD/NEON | 16.443 ms | 16.185 ms | 0.355 ms | 2.892 ms | 4.859 ms | 6.373 ms |

All five implementations produced state hash `8961f455be630cb7`.

- Java SIMD improves complete tick time by **62.42%** and solver time by **64.71%** over Java
  scalar.
- C SIMD improves complete tick time by **48.76%** over strict C scalar. Clang's normal optimizer
  already recovers most of this through SLP/loop vectorization: the no-intrinsics autovec build is
  **47.30%** faster than strict scalar and only **2.85%** behind explicit NEON.
- Java SIMD remains **1.59x** slower than C SIMD for the complete tick, but is now **18.4% faster**
  than strict C scalar while retaining the same state hash.
- Relative to C SIMD, Java SIMD preparation is 6.67x slower, warm start 1.18x, biased impulse
  solving 1.31x, and relaxation/friction 1.23x.

The old report called `BOX3D_DISABLE_SIMD` alone “C scalar”. Disassembly proved that build still
contained 1,158 vector arithmetic instructions in `contact_solver.o`, versus 1,328 for explicit
NEON. The corrected strict build contains zero. Keeping all three C modes prevents compiler
auto-vectorization from hiding whether a workload is actually SIMD-sensitive.

A subsequent scheduler-parity pass replaced Java's per-enqueue `FutureTask`/linked-queue path with
the same persistent fixed-slot architecture used by upstream and made the benchmark use the
world-owned scheduler on both sides. A four-worker interleaved old/new/new/old comparison on the
`4,30,80,3,wide` workload moved the endpoint-corrected tick from 28.379 ms to 27.892 ms
(**1.72% faster**) with hash `4e6c99c6fdebce1f`. The retained scheduler performs no per-task
allocation. A co-located full `4,60,120,5,wide` follow-up measured Java SIMD at 26.717 ms and C/NEON
at 16.528 ms, both with hash `8961f455be630cb7`, leaving a **1.62x** complete-tick gap under that
machine load. The scheduler improvement is real but does not explain the single-core kernel gap.

The Java backend is therefore a substantial SIMD/layout speedup and is behaviorally equivalent for
this workload, but it has not reached native performance on Apple Silicon.

### 2026-07-28 retained-layout rerun

After the measured-only JFR and layout experiments below, the retained commit was rerun through
the complete five-backend workflow with four workers, 60 warm-up steps, 120 measured steps, and
three independently-created scenes:

| Backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java scalar | 70.991 ms | 68.330 ms | 1.523 ms | 13.803 ms | 19.900 ms | 24.629 ms |
| Java SIMD (`persistent-soa+vector-wide+vector-bodies+unsafe-body`) | 27.440 ms | 24.729 ms | 2.699 ms | 3.538 ms | 6.216 ms | 7.857 ms |
| C strict scalar | 32.041 ms | 31.782 ms | 0.377 ms | 6.223 ms | 10.533 ms | 12.867 ms |
| C scalar + Clang autovec | 17.341 ms | 17.076 ms | 0.370 ms | 2.780 ms | 5.083 ms | 7.045 ms |
| C SIMD/NEON | 16.835 ms | 16.577 ms | 0.363 ms | 2.724 ms | 5.062 ms | 6.641 ms |

All backends produced hash `8961f455be630cb7`. Java SIMD remains **1.63x** slower than NEON in
this run. Warm start is 1.30x native, biased impulse solving 1.23x, relaxation 1.18x, and
preparation 7.44x; the remaining complete-tick gap is therefore not one isolated Vector kernel.

Two body-layout probes were rejected on the same day:

- A persistent AoS mirror improved short, under-warmed runs but required SoA/AoS synchronization
  around integration. On the long interleaved workload the two retained endpoints averaged
  26.379 ms and the two mirror runs averaged 26.976 ms, so the mirror was **2.26% slower**.
- A 4-body AoSoA made the Vector integrators and contact gather share one authoritative layout,
  eliminating those synchronization passes. Its first long run was 28.201 ms. Precomputing every
  contact's A/B AoSoA offset reduced that to 27.509 ms, still **4.29% slower** than the same
  26.379 ms retained baseline.

Every probe preserved hash `8961f455be630cb7`, and both were removed. The contradictory
`4,20,40,1,wide` smoke results demonstrate that short multi-worker runs are screening tools only;
layout changes must pass the long interleaved workload before retention.

### Current single-worker Apple result

Commit `26f4a0d` was remeasured with one worker, 60 warm-up steps, 120 measured steps, and three
independently-created scenes. This is the closest local comparison with the single-core Linux
workflow and includes the dedicated biased-contact kernel described below.

| Backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java scalar | 250.088 ms | 245.762 ms | 3.044 ms | 50.990 ms | 76.025 ms | 93.838 ms |
| Java SIMD (`persistent-soa+vector-wide+vector-bodies+unsafe-body`) | 75.460 ms | 71.437 ms | 4.911 ms | 11.057 ms | 21.948 ms | 26.942 ms |
| C strict scalar | 110.372 ms | 109.552 ms | 1.338 ms | 20.263 ms | 36.470 ms | 45.178 ms |
| C scalar + Clang autovec | 57.358 ms | 56.559 ms | 1.240 ms | 7.832 ms | 17.234 ms | 24.083 ms |
| C SIMD/NEON | 55.812 ms | 55.003 ms | 1.240 ms | 7.494 ms | 17.275 ms | 22.817 ms |

All implementations produced hash `8961f455be630cb7`. Java SIMD is **69.83%** faster than Java
scalar and the complete tick is **1.35x** slower than native NEON.

## Current architecture

The provider implements the complete upstream convex-contact path at the selected native width:

- direct preparation from manifolds into recyclable constraint SoA;
- persistent primitive body state for eligible contact-only steps;
- vector force/damping, gyroscopic integration, speed clamping, position integration, and
  quaternion integration, with exact scalar fallback for incomplete or specially-flagged blocks;
- warm start;
- biased and relaxed normal solving;
- rolling resistance, twist friction, and two-axis tangent friction;
- restitution and impulse storage;
- ordinary-state gather/scatter for aligned wide batches in mixed graphs;
- scalar handling only for overflow, unsupported, incomplete, or disabled-wide work.

The hot wide methods loop across a complete contiguous range, like
`b3WarmStartContacts_Convex`, `b3SolveContacts_Convex`, and
`b3ApplyRestitution_Convex`, rather than making one Java call per four contacts. Body gather and
scatter occur once per wide constraint and solver phase. Current-separation calculation remains a
separate scratch-backed kernel: inlining it into the already large solve method increased register
pressure and was slower on GraalVM/AArch64.

`prepareContactRange` receives only the leading `directWide` prefix selected by the common
scheduler, so its hot lane loop now calls direct preparation without repeating the already-proven
per-contact dispatch. Two native-AVX2 A/B/B/A attempts in Actions run `30371676883` reduced the
complete tick from 110.237 to 106.762 ms (**3.15%**) and from 104.660 to 100.806 ms (**3.68%**).
The preparation phase moved from 12.258 to 11.043 ms in the first attempt and from 10.725 to
10.524 ms in the second. Every Java/C record produced hash `8961f455be630cb7`.

The biased normal pass has a dedicated Vector kernel even though upstream branches inside one
`b3SolveContacts_Convex` function. When `useBias` is true, upstream skips rolling, twist, and tangent
friction, so the Java specialization also omits the two per-manifold reductions used exclusively by
those relaxed-phase limits. It preserves normal-impulse update order and all externally observable
state. On one Linux x86-64 runner, an interleaved baseline/specialized/specialized/baseline A/B with
120 warm-up and 240 measured steps reduced the mean biased phase from 46.485 to 40.960 ms
(**11.88%**) and the complete tick from 144.731 to 142.060 ms (**1.85%**), with identical
`12d53635d3b5ee60` hashes.

Warm-start and restitution use a velocity-only gather because they never read delta position or
delta rotation. Upstream gathers the complete `b3BodyStateW` in every phase; splitting the Java
scratch load removed 14 unused body/scratch accesses per batch. In a controlled same-load A/B/A,
the complete gather measured 44.326 ms while the specialized path measured 43.531 and 43.471 ms;
warm-start itself fell from 7.536 ms to 6.177–6.317 ms. A subsequently discovered orphan benchmark
occupied one performance core throughout that experiment, so only the relative A/B result is used;
the clean headline baseline is measured separately.

The common Java 11 body store also caches the recovered local inertia at the mass-update
invalidation point. Upstream currently inverts the unchanged local inverse-inertia for every body
on every substep (`todo wasteful computation`); retaining the identical recovered float matrix
removes that repeated work without changing the equations or Java 11 compatibility.

The SIMD provider now also owns the body integration hooks when the complete Vector path is active.
The Java 11 SPI exposes only primitive-store arguments and retains the scalar implementation as its
default, so Android/TeaVM/non-HotSpot linkage is unchanged. Four fully active ordinary-body lanes
execute force, damping, the one-iteration gyroscopic Newton solve, speed caps, translation, and
quaternion integration together. Blocks containing inactive bodies, motion locks, or
`allowFastRotation` use the parity-proven scalar-SoA implementation. This reduced the SIMD-heavy
tick from 28.398 ms immediately before the change to 26.091-26.340 ms in repeated clean runs.

`-PsimdUnsafeBodyAccess=true` enables an experimental HotSpot-only scalar gather/scatter fast path.
It contributes about 3% on this machine but uses terminally-deprecated `sun.misc.Unsafe`; the default
remains false and ordinary indexed array access is the supported fallback.

## Apple Silicon findings

The fastest tested Java 26 runtime on this machine is the Oracle GraalVM 26 EA build. Temurin
26.0.1/C2 produced about 65.9 ms on the same forced wide path. There is no stable GraalVM
distribution based on JDK 26 at the time of this test,
so the exact Java executable is recorded instead of relying on Gradle's ambiguous Oracle-vendor
selection. `auto` enables Vector wide on Apple Silicon only when the runtime identifies itself as
GraalVM. Explicit `true` always forces it, and `false` retains the scalar-SoA fallback.

The latest measured-only JFR profile, recorded at commit `321ed6a` after 300 warm-up steps and
across 360 measured steps, attributes the largest sampled costs to:

| Area | Samples |
|---|---:|
| relaxed wide solve | 20.36% |
| biased wide solve | 14.16% |
| current separation | 11.52% |
| wide warm start | 10.84% |
| persistent body scatter | 10.11% |
| full persistent body gather | 7.96% |
| direct contact preparation | 3.32% |
| `FloatVector.intoArray` | 2.44% |
| secondary body scatter | 2.00% |
| impulse storage | 1.95% |
| velocity-only body gather | 1.86% |

The profiled tick was 73.620 ms with hash `49d881c0b8009307`. The one-worker synchronous scheduler
has removed worker waiting from the table; gather/scatter methods now account for 21.93% of
exclusive samples. The recording contains no garbage collection, no deoptimization, and no
Vector API allocation sample. Its only sampled allocation site was one `b3Transform` construction
outside the SIMD kernels. Allocation is therefore not the explanation for the remaining hot-kernel
gap on this runtime.

Unified JIT inlining logs add a more precise compiler constraint. `vector(float[], int)` is inlined,
but the 527-byte full gather and 763-byte separation kernel intentionally remain standalone.
Inside gather/scatter, the 28-byte `bodyGet` and 32-byte `bodyPut` helpers are not inlined because
Graal reports `callee uses too much stack`; preparation's 108-byte `quadratic`, 117-byte
`bilinear`, 184-byte `quadraticSum`, and 382-byte `invertMatrixSum` helpers are also not inlined.
These call boundaries are measured targets, but the experiments below show that mechanically
forcing them inline is not sufficient.

A later measured-only Apple recording exposed one sampled `b3Vec3` allocation in
`B3ConvexManifold.reduceManifoldPoints`, caused by nested `b3Sub`/`b3Cross` temporaries during point
reduction. Reusing four vectors from the existing per-thread face-contact scratch removed it. The
120-warm-up/240-measured-step verification recorded zero allocation samples, zero garbage
collections, zero deoptimizations, and hash `12d53635d3b5ee60`.

### Rosetta x86-64 preflight

The matching Oracle GraalVM 26 EA.13 macOS x64 distribution was also run under Rosetta, and the C
benchmark was rebuilt as an x86-64/SSE2 executable. On the shorter 40-warm-up/80-measured-step,
three-round workload, Java produced 836.424 ms while C/SSE2 produced 19.323 ms, with the same
`514027cce35f6aba` state hash. The C result remains close to native ARM while dynamically-generated
JVM code is roughly 43x slower, so Rosetta is not a valid proxy for x86 Vector API performance. This
measurement is retained only to rule out cross-ISA emulation; it must not be compared with native
Linux timing.

Measured experiments that must not be reintroduced without a new JDK/hardware benchmark:

- emulated 256-bit Vector API batches on Apple M2 regressed the same 40/80-step, three-round
  workload from 26.829 ms to 377.919 ms with an identical hash. A later native-AVX2 measurement
  won decisively, so the retained policy is architecture-adaptive: 128 bits on Apple/NEON and
  256 bits on native x86 AVX2;
- duplicating the 17 hottest read-only constraint fields into a native-style packed four-contact
  block reduced preparation from 2.324 to 2.266 ms but regressed the complete tick from 26.829 to
  33.748 ms in the original Apple experiment. A later x86-only interleaved
  baseline/packed/packed/baseline run reduced relaxed solve from an endpoint-corrected mean of
  56.979 to 55.265 ms (**3.01%**) but moved the complete tick only from 158.062 to 157.030 ms
  (**0.65%**); that is below runner noise and does not justify duplicating 17 persistent fields, so
  field-major arrays remain the common layout;
- Vector API indexed scatter was dramatically slower because NEON has no native gather/scatter;
- Vector API indexed body gather was also rejected on both architectures. A short Apple sanity run
  moved 84.428 to 153.987 ms (**82.39% slower**); the decisive Linux x86
  baseline/indexed/indexed/baseline run moved the endpoint-corrected mean from 167.021 to 247.989 ms
  (**48.48% slower**). Identical hashes prove correctness, but AVX2 availability does not make this
  four-lane Java lowering competitive with the retained scalar gather into contiguous scratch;
- the indexed-gather experiment was repeated after native eight-lane AVX2 support landed, using
  `FloatVector.fromArray` with the body-index map in every wide solver phase. GitHub Actions run
  `30367089815` used an A/B/B/A order on one AMD EPYC 7763 runner. The two indexed runs averaged
  1,404.804 ms, versus 100.833 ms for the retained scalar-to-scratch gather (**13.93x slower**);
  C SIMD measured 82.236 ms. Every record produced hash `8961f455be630cb7`. This rules out both
  four- and eight-lane indexed gather on the pinned GraalVM 26 EA.13 runtime;
- splitting the compact `bodyGet`/`bodyPut` wrappers into dedicated safe and direct-Unsafe
  gather/scatter methods improved a short Apple screen by 1.56%, but failed the decisive native
  AVX2 A/B/B/A. Actions run `30370547497` averaged 108.735 ms for the specialization and
  105.969 ms for the retained wrappers (**2.61% slower**); C SIMD measured 83.303 ms and every
  record produced hash `8961f455be630cb7`. The smaller retained methods compile better overall;
- explicit `withLane`/`lane` construction was also dramatically slower on this GraalVM build;
- manually unrolling the four-lane scalar gather/scatter regressed two consecutive A/B runs;
- inlining separation math into the fused solve kernel increased register pressure;
- splitting the fused normal/friction solve across persistent scratch reduced register pressure but
  regressed two clean runs to 26.438 and 26.503 ms versus 26.091-26.340 ms for the fused kernel;
- giving the already path-specialized relaxed branch its own signature and manually deleting the
  remaining `useBias=false` expressions was neutral: Apple moved from 75.460 to 75.530 ms, while an
  interleaved x86-64 A/B averaged 110.952 ms for the retained kernel and 111.103 ms for the rewrite;
  a 1.13% relaxed-stage change was below simultaneous noise in untouched stages, so the rewrite was
  rejected;
- deleting the rolling-resistance block in a benchmark-only probe, valid because every workload
  lane had zero rolling resistance, moved an Apple B/E/E/B endpoint-corrected tick from 76.247 to
  75.487 ms (**1.00%**) but relaxed solve only from 27.273 to 27.195 ms (**0.28%**). Most movement
  appeared in the untouched impulse phase, so the result is noise and does not justify a duplicated
  no-rolling kernel;
- per-block distributed CAS scheduling and larger Graal inlining limits were neutral or slower;
- Temurin/C2 forced-wide lowering was substantially slower than GraalVM on this M2.
- a scalar four-lane biased-point loop over the same persistent SoA did not trigger useful
  SuperWord vectorization. On Graal/AArch64 the short sanity tick moved from 84.428 to 107.386 ms
  and the impulse phase from 22.526 to 46.614 ms. Oracle C2/AArch64 was neutral on the complete tick
  (168.813 to 169.167 ms) but still regressed impulse from 42.496 to 44.799 ms. The explicit Vector
  kernel remains necessary; a scalar loop is not a substitute for it on either tested JIT.

Additional Apple/AArch64 probes on the one-worker `1,40,80,3,wide` sanity workload also failed the
whole-tick gate. Reloading the twelve inertia vectors at their point-of-use reduced the biased phase
slightly but moved the tick from 77.639 to 78.205 ms. A fixed four-point loop improved biased solve
by about 1.4%, but its extra empty-point work made the complete tick neutral; an explicit
`pointIndex < MAX_POINTS` upper bound was also neutral. Skipping the exact-zero rolling impulse in
warm start reduced that stage by less than 1%, but an endpoint-corrected A/B/A comparison left the
complete tick unchanged. Graal loop flags were similarly non-actionable: `FullUnroll=false`,
`PartialUnroll=false`, and `LoopPeeling=false` measured 78.386, 78.461, and 78.465 ms respectively
against nearby 78.512 ms baseline noise, while individual hot phases were neutral or slower.

Further layout/runtime probes did not clear the whole-tick gate. Disabling compressed oops changed a
long run by less than 1%; merging the six velocity arrays into one field-major slab regressed 78.382
to 78.682 ms. A second body-major velocity cache matched hashes and initially looked 1.8% faster, but
its long run was 27.605 ms versus 26.44-26.81 ms for the retained SoA because synchronization cost
outweighed gather locality. Cached heap/native `MemorySegment` loads were neutral in isolation, while
constructing a segment at each vector load regressed to 217.287 ms. Disabling tiered compilation left
the full Java-SIMD/native ratio slightly worse at 1.37x, recomputing `tangent2` from `tangent1` and the
normal regressed a five-round comparison, and batching worker completion counters moved 26.98 to
28.13 ms. Reducing dense-step scheduling from four blocks to one block per worker was likewise
0.46% slower in a baseline/candidate/candidate/baseline run. Precomputing quaternion rotation
matrices as suggested by upstream's separation TODO changed the short-run hash from
`37b81d8e8f8b58a9` to `8aa98d86ce641482`, so its float reassociation fails parity before timing.
A benchmark-only Vector-normal/scalar-friction split also changed the contact result/hash and is
invalid independently of its roughly 150 ms tick. None of these probes belongs in the retained path.

Graal's experimental linear-scan register-allocation switches did not reduce the remaining spill
cost. On the Apple one-worker `1,40,80,3,wide` workload, an interleaved
baseline/`LSRAOptimization`/`LSRAOptimization`/baseline run produced endpoint-corrected means of
77.735 ms and 78.368 ms respectively, so the optimization was 0.81% slower with the same
`514027cce35f6aba` hash. Adding `LSRAOptSplitOnly=true` was also slightly slower in the short sanity
run. `EarlyCodeEmissionOrder=true` failed a more basic usability gate: a run that normally completes
in about ten seconds had not completed after two minutes and was terminated. These are internal
Graal debug options, not application defaults, and none should be added to the benchmark or viewer
runtime.

The retained preparation pass now clears unused point lanes only through the current wide batch's
`maxPointCount`, instead of clearing all four possible manifold points for every contact. Every point
that can be read by the batch is still written or cleared before use, including when a later step
grows a recycled batch. In an interleaved candidate/baseline/candidate/baseline Apple comparison,
the candidate averaged 75.857 ms/tick versus 76.904 ms/tick for the baseline (**1.36% faster**),
while preparation fell from 5.293 to 4.948 ms (**6.52% faster**); all four runs produced hash
`514027cce35f6aba`. A longer `1,120,240,3,wide` verification measured Java SIMD at 75.590 ms and
C/NEON at 56.411 ms with hash `12d53635d3b5ee60`, leaving a **1.34x** complete-tick gap. By contrast,
the co-located four-worker `4,60,120,5,wide` comparison measured 26.104 ms versus 16.832 ms with
hash `8961f455be630cb7`, a **1.55x** gap. Skipping the rolling-mass inverse when rolling resistance
was zero did not survive the interleaved whole-tick gate and was reverted.

The retained hot wide loops now advance by the fixed selected SIMD width rather than reloading each
batch's lane count. The dispatcher still uses the exact count to delimit a consecutive wide range;
that range contains full batches followed by at most one partial tail whose unused lanes were
already cleared, so a final width-sized increment can only overshoot the local end. In the long
candidate/baseline/candidate Apple run, the two candidates averaged 76.018 ms versus 76.610 ms for
the central baseline (**0.77% faster**). Warm start improved by 1.64%, biased impulse solve by 0.85%,
and relaxed solve by 1.06%; all runs produced hash `12d53635d3b5ee60`. The forced-SIMD gate passed
317 unit tests and 138 native parity tests.

The co-located four-worker measurement after this change produced 26.626 ms for Java SIMD and
16.944 ms for C/NEON, both with hash `8961f455be630cb7`, leaving a **1.57x** gap. The absolute Java
number is noisier than the one-worker A/B and is not used as a regression claim; it confirms that
native-equivalent performance has still not been reached under multi-worker scheduling.

The prepared color now also records the end of every consecutive wide run in a reusable primitive
array. Warm start, biased/relaxed solve, restitution, and impulse storage consume that cached end
instead of rescanning all batch starts on every invocation and substep. In the short
candidate/baseline/candidate/baseline Apple comparison, the candidate averaged 76.099 ms/tick
versus 76.739 ms/tick for the baseline (**0.83% faster**). Solve improved by 0.90%, warm start by
1.55%, biased impulse solve by 0.96%, and relaxed solve by 0.70%; preparation itself was 0.21%
slower because the run map is built once per step. All four runs retained hash
`514027cce35f6aba`. The forced-SIMD gate then passed 317 unit tests and 138 native parity tests.

JVMCI compilation logging confirms that the 2,180-byte `prepareDirectLane` reaches Graal level 4
during warm-up. It recompiles once after an early null-check trap and is stable before the measured
window, so the 3.96x Apple preparation gap versus C SIMD is not an interpreter/C1 artifact.

The current official GraalVM developer stream is not a drop-in replacement for the Java 26 module:
the 2026-07-17 build is GraalVM `25.2.4-dev` on JDK 25. For compiler isolation only, the unchanged
SIMD source was compiled at release 25 in a detached temporary worktree. The nightly produced
228.871 ms/tick and its bundled C2 produced 166.829 ms/tick, both with hash `514027cce35f6aba`,
versus about 78 ms for the pinned GraalVM 26 EA.13. This is a compiler/JDK experiment, not a change
to the repository's Java 26 contract, and it rules out the current nightly as a performance upgrade.

The official OpenJDK 27 EA build 32 (2026-07-23) was also screened on Apple/AArch64 without
recompiling the Java 26 artifact. On `1,40,80,3,wide`, its C2 compiler produced 163.298 ms/tick with
hash `514027cce35f6aba`, versus roughly 76 ms for the pinned GraalVM 26 EA.13 baseline. It is more
than twice as slow and is not a performance upgrade for this solver.

Additional interleaved Apple probes after the lane-clearing checkpoint did not clear the
whole-tick gate:

- moving `totalNormalImpulse` and `totalTwistLimit` out of the normal point loop and reloading the
  just-written impulse arrays preserved hash `514027cce35f6aba`, but regressed the short workload
  from 78.604 to 91.958 ms (**16.99%**). The two shorter live ranges do not compensate for a second
  pass over every point;
- disabling counted-loop safepoints initially appeared 1.45% faster in a drifting B/E/E/B sequence,
  but the immediately adjacent repeat measured 77.149 ms with the flag versus 76.817 ms without it.
  `-XX:-UseCountedLoopSafepoints` is therefore not part of the benchmark or viewer launch contract;
- grouping independent contacts by manifold point count used persistent sort buffers and retained
  the exact hash, but averaged 77.175 ms versus 77.228 ms at the two baseline endpoints
  (**0.07%**, noise). The graph's upstream ordering remains unchanged;
- vectorizing the once-per-step derived preparation math changed the state hash and increased
  preparation from roughly 5.1-5.3 ms to 23.022 ms. Vector API setup/masks dominate when the work is
  executed once rather than across 32 substeps, so scalar lane preparation remains intentional;
- removing the write-only `PointSoa.refs` array moved 76.755 to 76.037 ms when the baseline was
  restored, and reading body/contact source objects directly instead of the flattened pooled
  wrapper moved 76.037 to 76.932 ms. The latter retained the exact hash but made preparation rise
  from 5.051 to 5.499 ms. Both apparent source simplifications were reverted because the existing
  flat preparation layout is measurably friendlier to this JIT;
- pre-doubling the six quaternion-vector components once per separation batch retained hash
  `514027cce35f6aba`, but averaged 75.998 ms versus 75.953 ms for the interleaved baseline and made
  every solver phase slightly slower. Graal already handles the multiply-by-two shape adequately;
- guarding the tangent-friction square root and division with `clampMask.anyTrue()` was likewise
  neutral: 76.230 ms candidate versus 76.213 ms baseline, with relaxed solve differing by less
  than 0.01%. The mask reduction merely replaces work that most batches need;
- forcing `bodyGet`/`bodyPut` inline through HotSpot compile commands was unstable and slower in the
  interleaved whole-tick average. Directly duplicating Unsafe accesses with one offset per lane and
  passing a precomputed offset into the helpers also failed the hot-regime whole-tick gate;
- forcing preparation's `quadratic` helper inline initially improved a cold preparation micro-gate,
  but the adjacent warmed endpoint measured 6.602 ms baseline versus 6.715 ms candidate. No
  internal compile command is part of the supported benchmark or viewer launch contract.

## Linux x86-64 findings

### Native AVX2 eight-lane checkpoint

Workflow run `30362127617` measured the retained field-major SoA kernel at 256 and 128 bits on the
same two-vCPU AMD EPYC 7763 runner, followed immediately by the pinned upstream C/SSE2 executable.
Each backend used one physics worker, 120 warm-up steps, 240 measured steps, and three independently
created `wide` scenes.

| Backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java SIMD 256 (`unsafe-body`) | 105.717 ms | 99.276 ms | 10.431 ms | 17.870 ms | 28.380 ms | 33.628 ms |
| Java SIMD 128 (`unsafe-body`) | 143.689 ms | 137.804 ms | 11.149 ms | 21.435 ms | 43.033 ms | 51.563 ms |
| C SIMD/SSE2 | 83.348 ms | 81.234 ms | 2.522 ms | 14.023 ms | 23.432 ms | 29.569 ms |

All three records produced hash `12d53635d3b5ee60`. Native AVX2 widening improves the complete
Java tick by **26.43%**, solve by **27.96%**, impulse by **34.05%**, and relax by **34.78%**. The
complete Java/C gap falls from **1.72x** at 128 bits to **1.27x** at 256 bits. This is a retained
architecture adaptation, not a change to the solver equations: independent contacts occupy eight
lanes instead of four, while every lane preserves the upstream operation and update order.

The result does not establish native-equivalent performance. At the winning width Java solve is
still **1.22x** slower than C, and Java preparation is **4.14x** slower. Preparation plus non-solve
step overhead now accounts for a larger fraction of the remaining complete-tick gap. Automatic
width selection therefore uses 256 bits only on x86 when the JVM reports a native AVX2-or-better
preferred species; Apple/AArch64 remains at 128 bits. An Apple correctness screen produced the same
hash at both widths, but emulated 256-bit execution measured 1553.405 ms versus 166.061 ms for 128
bits on the short `1,10,20,1,wide` workload and must never be selected automatically there.

Workflow run `29643118727` measured commit `26f4a0d` with one worker, 120 warm-up steps, 240
measured steps, and one scene. Both jobs used the same source and native compiler settings; only the
Java runtime differed.

| GraalVM 26 EA.13 backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java scalar | 565.821 ms | 557.883 ms | 5.971 ms | 135.020 ms | 163.843 ms | 206.148 ms |
| Java SIMD (`unsafe-body`) | 180.347 ms | 168.530 ms | 17.320 ms | 27.019 ms | 47.002 ms | 65.006 ms |
| C strict scalar | 267.620 ms | 263.800 ms | 4.991 ms | 51.565 ms | 85.079 ms | 109.485 ms |
| C scalar + Clang autovec | 192.272 ms | 188.548 ms | 4.622 ms | 17.667 ms | 69.898 ms | 83.934 ms |
| C SIMD/SSE2 | 94.231 ms | 90.812 ms | 3.828 ms | 15.982 ms | 25.907 ms | 32.814 ms |

Graal Java SIMD is **68.13%** faster than Java scalar; native SSE2 is **64.79%** faster than strict
C scalar. The relative SIMD gain therefore matches the native direction and magnitude, but the
complete Java SIMD tick remains **1.91x** slower than C SIMD.

| Temurin 26 backend | Mean tick | Mean solve | Prepare | Warm start | Impulse | Relax |
|---|---:|---:|---:|---:|---:|---:|
| Java scalar | 335.590 ms | 329.308 ms | 3.709 ms | 71.762 ms | 105.424 ms | 131.596 ms |
| Java SIMD (`unsafe-body`) | 389.301 ms | 383.751 ms | 6.518 ms | 38.993 ms | 39.068 ms | 92.844 ms |
| C strict scalar | 192.464 ms | 190.450 ms | 2.384 ms | 34.406 ms | 63.878 ms | 79.317 ms |
| C scalar + Clang autovec | 152.718 ms | 150.757 ms | 2.359 ms | 13.324 ms | 56.777 ms | 67.790 ms |
| C SIMD/SSE2 | 80.618 ms | 78.675 ms | 2.376 ms | 13.157 ms | 23.032 ms | 29.724 ms |

Temurin/C2 makes the forced Java Vector path **16.00% slower** than Java scalar, while the same C
job gains 58.11% from SSE2. This confirms that x86 alone does not make every JDK lowering suitable;
Graal remains the supported performance runtime for this workload.

Every record in both jobs produced hash `12d53635d3b5ee60`. Hosted-runner absolute timings are
noisy: the separate measured-only Graal JFR job reported 144.581 ms for the same SIMD commit and
arguments, while the full-comparison job reported 180.347 ms. Cross-job milliseconds must therefore
not be used as a regression threshold; hashes, intra-job ratios, and interleaved A/B tests are the
authoritative evidence.

The measured-only x86 JFR contains no solver deoptimization and no Vector API allocation sample.
Exclusive samples are dominated by relaxed wide solve (27.60%), biased wide solve (14.79%), current
separation (14.53%), warm start (12.81%), and full body gather (6.92%). The next optimization target
is consequently generated kernel/load quality, especially relaxed solving and separation, rather
than garbage collection. Native-equivalent performance has not yet been reached.

A level-4 JVMCI assembly capture on the same GraalVM build confirms that both hot solve methods are
compiled and that `FloatVector.SPECIES_128` is lowered to 128-bit `xmm` arithmetic, matching
upstream's four-wide SSE2 contract. The final non-OSR biased kernel contains 15,390 bytes of main
code; the relaxed kernel contains 17,696 bytes. The important remaining difference is register
allocation: the generated biased kernel has 240 vector moves that reference its stack frame (136
loads and 104 stores), while the relaxed kernel has 906 (786 loads and 120 stores). These counts
include compiler bookkeeping as well as true spills, so they are not a standalone timing metric,
but they prove that the native gap is not caused by scalar-only lowering and identify excessive
stack reload traffic in the relaxed kernel as a concrete code-generation target. Ubuntu's packaged
`hsdis` was not ABI-compatible with JDK 26; the raw HotSpot machine-code bytes were therefore
extracted from `PrintAssembly` and decoded with LLVM rather than retaining the temporary CI harness.
For scale, the matching Clang x86-64/SSE2 `b3SolveContacts_Convex` symbol contains 1,038 decoded
instructions and 258 vector moves referencing its stack frame (127 loads and 125 stores), versus
2,575 decoded instructions and 906 such moves in the Java relaxed kernel. This comparison uses the
macOS x86 native binary and the Linux Graal capture, so it is directional code-shape evidence rather
than a cycle-for-cycle platform comparison.
