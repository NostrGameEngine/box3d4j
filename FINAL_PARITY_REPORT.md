# Box3D4J parity report

> Historical notes for Box3D `f36d061`. For the current implementation,
> see [porting status](PORTING_STATUS.md) and [migration notes](UPSTREAM_REVIEW.md).

Verified on 2026-10-28 against stable Box3D
`f36d061ba26998c87cb7dc593a4065aaa03fb7eb` (`v0.1.0-41-gf36d061`).
The experimental `mover_02` branch is excluded. This supersedes the July report
for `d421e45`; historical performance figures remain dated in `BENCHMARK_RESULTS.md`.

## Scope and inventories

The core and scalar provider remain pure Java 11, dependency-free apart from the
scalar provider's dependency on the core. The optional SIMD provider uses Java 26.
The Java simulation has no JNI/native runtime dependency. jMonkeyEngine stays in
the samples/viewer module.

Executable audits cover 596 exported functions, 122 inline functions, 146 public
typedefs and the named/promoted fields of all 110 public C records. All 28 native
top-level unit registrations and 320 enabled subtests/measurements are inventoried:
310 map to declared JUnit methods or native corpus tests; ten private C
allocator/raw-array cases have an explicit Java typed-container policy.

All 184 active native sample registrations are present. Java retains seven
historical entries, for 191 catalog entries. The native textual registry has 186
registrations and 185 unique names; two registrations are disabled by `#if 0`
and the only disabled unique name is Ragdoll / Pose.

## Full verification matrix

Both hosts built all modules and ran the full split suite, without excluding an
inventory class. Each full run executed 1,856 tests, with two additional expected
skips. No tests failed or errored.

| Gate | macOS arm64 | Linux x86_64 Dev Box |
| --- | ---: | ---: |
| Java 11 scalar provider | 513 passed, 1 SIMD-only skip | 513 passed, 1 SIMD-only skip |
| Java 11 core-only fallback | 513 passed, 1 SIMD-only skip | 513 passed, 1 SIMD-only skip |
| Java 26 SIMD unit suite | 514 passed, wide 128-bit | 514 passed, wide 256-bit |
| Scalar C/Java parity | 141 passed | 141 passed |
| SIMD C/Java parity | 141 passed | 141 passed |
| Debugger/renderer unit suite | 34 passed | 34 passed |
| Native upstream suite | 320 subtests passed, SIMD disabled | 320 subtests passed, SIMD disabled and SIMD enabled |

The complete split runs took 11m27s on macOS and 18m57s on Linux. They used
`simdVectorWide=auto`, automatic native lane width and `simdUnsafeBodyAccess=false`.
After bounding the SIMD arithmetic kernels for both JIT tiers, the modified
provider's complete 514-unit/141-parity suites passed again on both hosts
(4m58s macOS, 7m52s Linux). Core, scalar and debugger artifacts were unchanged by
that provider-only follow-up. Linux additionally passed all 514 SIMD unit cases
at forced 128 bits with Unsafe enabled. Both final vector-disabled unit runs
passed 513 tests with one expected wide-storage skip.

The 219-scene snapshot corpus includes capsule, transformed-hull and mixed
compound children. All eight snapshot unit/parity methods passed in scalar/SIMD
modes on both hosts, and were included again in the final provider gates. Full
forced-wide/Unsafe gates had also passed on both hosts before the final sensor
ordering extension. All 34 debugger tests passed in the complete split runs.
Native parity probes compile the actual pinned source. A task-local object
cache reuses only matching native sources/headers/compiler flags; body, world and
contact-solver probe outputs were checked byte-for-byte against ordinary builds
on both hosts. No source substitution is used by the final gates.

## Behavioral evidence

The current migration includes focused regressions for compound child materials,
speculative contact recycling, encroaching casts, height-field back faces, body
inertia updates, support-destruction wakeup, sleep timers, graph remove-swap order,
wake coloring and island split-ID priority. Failing-before diagnostics and
passing-after results are retained in the local verification artifacts.

Representative strict native fixtures include:

| Corpus | Raw size | SHA-256 |
| --- | ---: | --- |
| Four release-size benchmarks, body traces at frames 0/1/10/60/180 | 9,623,080 bytes | `2deb8eb35f5f1f9d0fc9c2f5bef9c31df40410e519e6c0770a7ebb74b8ab29e3` |
| Contact-event pickup/shedding, two 360-frame scenes | 9,696 bytes | `b11d9d627b641314f28bd703cb8624c350298a508770441a08a1823a9eb39ddd` |
| SAT/GJK, nine hull pairings and 9,000 placements | 612,864 bytes | `f955d061eb26a3bcefd6e5aaf219468fb405efce4380f79811efbcdb1422821e` |
| Hull culling, 768 configurations | 680,960 bytes | `cb3dfb2f066666ea63cf524865f93f301e04549b048054fc56ade226256e9f2b` |

The 201 Edge Axis Wedge records match in search decisions, seeds, poses, axes,
separations and wedge geometry. Nine native macOS/Linux differences occur only
in the final displayed `acosf` angle; that display field allows 0.0001 degree.
No physics/solver comparison was relaxed for those differences.

Additional corpora cover paired trees, broad-phase mutations, hull/capsule/
triangle/mesh manifolds, grouped multiple-manifold solving, CCD, all fourteen
restitution measurements, stable mover metadata and material maps, full-width
hashes, 65 native recordings and all 232 current journal operations. Worker-count
and cross-width runs compare exact state hashes or native field/byte traces.

## Recording compatibility and limits

Recordings use 6.9 and snapshots use 11. Recognized incompatible versions,
including recording 4.3/snapshot 2, throw a clear detected/required-version error
before world allocation, as requested. Malformed compound registry entries fail
without leaking a world.

Current snapshot capture/restore supports all six geometry types and nine joint
kinds, sparse/free/reused slots, wrapped body/shape/joint generations, sleeping
and disabled sets, native packed membership and graph colors, mesh/compound
child caches and multiple manifolds, trees/pair sets and sensor histories.
The additional 219 native seed recordings exercise 512-cache dense contacts,
1,100 sleeping sets and sensor remove-swap order. Each seed runs forward with
one/four workers, captures actual player keyframes, seeks, continues and restarts.
Each Java recapture also continues in native C after body/shape pool reuse.
Canonical image validation remains enabled and restore performs no simulation
step. Player capture errors propagate instead of silently omitting keyframes.

The compatibility contract is the pinned 64-bit release-float ABI, snapshot 11 and
recording 6.9 with its geometry registry. Other ABI/layouts require migration;
the corpus does not prove every possible native world state.

## Artifacts and environment

The assembled core contains 310 classes with class-file version 55; the scalar
provider contains one class with version 55. The optional SIMD jar contains 17
classes with version 70. The core contains no viewer/sample/native binaries and
`jdeps` reports only `java.base`. Generated Maven metadata keeps the core free of
runtime dependencies and the scalar provider linked to `org.ngengine:box3d4j`.
Independent Java 11 consumers ran on both hosts, using the scalar jar and then
using the core-only fallback, and settled a falling sphere at the same height.

Linux graphical smoke uses Xvfb/Openbox and ANGLE over Vulkan llvmpipe. It proves
rendering, scene startup and orderly shutdown; it provides no hardware GPU
performance evidence. Missing/corrupt system XCB libraries were bypassed with
Ubuntu package files extracted under the task's `build/gui/runtime` and a scoped
`LD_LIBRARY_PATH`. No system packages were installed or replaced. Final smoke captures Hull Culling,
Edge Axis Wedge and SAT/GJK with visible geometry and scaled labels, plus the
Contact Event scene. Each run renders at least 120 frames and exits normally.
A failing-before renderer regression verifies that standalone overlay geometry
must disable instancing without changing the cached material used by body batches.

Renderer-free A/B/B/A measurements retain hash `df01e67576191e6b` for the old
and repaired Java SIMD kernels and native C on both hosts, with one/four workers.
The repair removes C2 vector boxing and bounds method size so C1 can compile
all phases without exhausting virtual registers. Native performance parity is
still open; contact preparation, data access and common world processing remain
material costs. Final one/four-worker profiles have no sampled vector
allocations or GC events; both Linux four-worker modes compile all hot kernels
through C1 and C2 without virtual-register failures. Exact runtimes, timings, profiles and limits are in
`BENCHMARK_RESULTS.md`.

## Fork and branch review

Origin and both forks were fetched/pruned again after implementation. Origin
master remained `857224dca519f0dfa004dafa42b3696a0708d193`.

| Fork branch, complete inventory | Tip | Assessment |
| --- | --- | --- |
| soxdev `archive/source-20261026/work/box3d-world-cap1679-20261010` | `02dee3198e0b7e13cd8949cca11bda1ebaafec1c` | Archived equivalent of registry patch already integrated |
| soxdev `work/world-registry-e6a7704-20261010` | `e6a77045b554eccb7e2b471939c4806cfa4b4e50` | Publication, registry retirement and worker disposal already integrated |
| staging `master` | `0df1cda60e9ddb46f8d3ad50a2092a65ceebb3e6` | Scalar publication already integrated |

All four distinct external commit objects were compared, including equivalent
patches that Git ancestry alone cannot recognize. No additional fork patch was
needed. Origin's four historical SIMD experiment branches were also assessed;
accepted dispatch work is already retained, while rejected gather/Unsafe
experiments remain excluded. Stable upstream review spans the 29 commits from
`d421e45` to `f36d061`. The ten experimental-only `mover_02` commits are excluded.

New work uses Toaster's identity, `Mr Robot <toaster@rblb.it>`, as both author and
committer. Existing published history was retained. Delivery is local on
`codex/upstream-main-parity`; no push, PR or remote CI run is claimed.

## Reproduction and evidence

With Java 11/26 toolchains and Clang available:

```sh
./gradlew assemble unitTest :box3d:coreUnitTest parityTest debuggerTest \
  simdUnitTest simdParityTest -PsimdVectorWide=true \
  -PsimdVectorBits=128 -PsimdUnsafeBodyAccess=true
# Use 256 bits for the x86_64 Dev Box wide run.
./gradlew simdUnitTest -PsimdVectorWide=false
```

Test fixtures and native generators are versioned under `box3d/src/test/resources`
and `tools/parity`. Machine-specific XML archives, logs, native source manifests,
compiler-cache validation, screenshot proof and benchmark runs are kept locally
under `build/upstream-update-20261027`. The full matrix is in
`current-final-gate-{macos,linux}.{json,zip,log}`. These final runs supersede the
older failed/interrupted diagnostic runs; those are not counted as passing gates.
