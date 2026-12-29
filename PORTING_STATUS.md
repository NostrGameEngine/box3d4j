# Porting Status

> This document covers the `f36d061` baseline. See the [upstream review](UPSTREAM_REVIEW.md)
> for backports, tests and remaining gaps through `804557e`.

Reference: Box3D `f36d061ba26998c87cb7dc593a4065aaa03fb7eb`
(`v0.1.0-41-gf36d061`) in `vendor/box3d`. The experimental `mover_02`
branch is excluded. Verification date: 2026-10-28. This replaces the previous milestone ledger;
its historical detail remains available in Git history.

## Runtime contract

The core and scalar provider are pure Java 11. The optional SIMD provider uses
Java 26 and `jdk.incubator.vector`. The core has no runtime dependencies;
jMonkeyEngine belongs to the samples/viewer artifact. Native C is used as a test
oracle and benchmark, never as a Java runtime dependency.

C-style `b3...` names, mutable records, floating-point operation order, opaque
handles and ownership remain explicit. World-owned workers are joined on
teardown. The registry grows to 65,535 world slots and permanently retires a slot
when its generation is exhausted. These are retained Java adaptations.

## Executable coverage

| Inventory | Current coverage |
| --- | --- |
| Exported functions | 596 of 596 |
| Public inline functions | 122 of 122 |
| Public typedefs | 146, including audited int enum representations |
| Public records | Named and promoted fields in all 110 C records |
| Native unit registry | All 28 top-level registrations and 320 enabled subtests/measurements |
| Applicable native unit cases | 310 linked to direct JUnit methods or native fixture corpora |
| C-only implementation policy | 10 private block-allocator/raw-array cases use Java allocator callbacks and typed collections |
| Sample registry | All 184 active native entries; Java retains 7 additional historical entries, total 191 |

`UpstreamUnitInventoryParityTest` resolves aliases to declared Java method names,
including restitution's `RUN_MEASUREMENT` entries. `SampleCatalogParityTest`
checks both textual and active C++ registrations. Two textual registrations are
inside upstream `#if 0`; the sole disabled unique name is Ragdoll / Pose.

## Current implementation

- Public body/world configuration includes safety factors, fast rotation,
  isotropic inertia tolerance, restitution iterations and propagation. Inertia
  classification and world-space inertia updates match current native behavior.
- Deterministic trigonometry and rapidHash V3 retain native integer/float results.
  Hash probes include full 64-bit values, threshold neighbors and large inputs.
- Hulls support the current 128-vertex/face and 256-half-edge limits. Geometry
  blobs use native full-width hashes and current offsets: hull header 152 bytes;
  mesh, height field and compound headers 96 bytes. Material maps are 16-bit.
- The paired dynamic tree retains persistent primitive arrays, pooled nodes,
  thread-local query scratch, concurrent move marks, refit/rebuild, closest
  queries and native save/load layout. Broad-phase ordering and deferred joined
  task ownership are compared to native runs.
- GJK, encroaching casts, TOI and CCD use current overlap and witness semantics.
  Mesh/hull/capsule/triangle manifolds, feature caches, winding, mirrored scale,
  back-face culling and compound-child materials have focused native corpora.
- Poisson restitution, overflow warm start, sleeping contact freezing, graph
  remove-swap order, wake recoloring and island-ID split ordering preserve native
  results. Body enable/disable and support destruction preserve sleep and wake
  transitions. Worker counts 1 through 5 are covered in deterministic scenes.
- Stable mover casts and collision planes cover mesh/height-field winding,
  material metadata, body/world remapping and negative scales. No experimental
  `mover_02` code is imported.
- Common per-world body/constraint workspaces remain persistent SoA storage.
  SIMD retains four/eight-lane batches, grouped multiple-manifold constraints,
  kinematic masks and explicit scalar fallback for overflow, unsupported or
  partial batches. Direct Vector API operations avoid the sampled C2 boxing
  hotspot. Bounded arithmetic phases avoid C1 virtual-register exhaustion, using
  `3 * WIDTH` persistent floats per worker between relaxation phases. Auto mode
  enables the wide path on x86 and AArch64, with safe array access by default. The core-only fallback remains separately tested.
- Public allocation callbacks use 32-byte rounded/aligned requests, sized frees
  and 64-bit cumulative byte accounting. Java typed arrays replace private C
  containers without introducing native memory into the simulation runtime.
- The current 12-body Human fixture and deterministic random rotations are used
  by ragdoll/rain scenes. Current physical samples include the new restitution,
  body, issue, determinism, event, query and manifold diagnostics. Release-size
  benchmark fixtures retain Mesh Drop 10,000, Spinner 1,500, Sleep 2,100 and
  Village 4,900 dynamic bodies. SAT versus GJK covers nine hull pairings.

## Recording and snapshot boundaries

Recordings use version 6.9 and snapshots version 11. Recognized older or newer
versions throw `IllegalArgumentException` with detected and required versions,
before allocating a replay world. In particular, recording 4.3 and snapshot 2
are rejected; there is no legacy-physics playback mode.

The 232 current journal operations, geometry registry, queries, full-width hashes
and new geometry mutators are compared against native streams. Tests replay 65
native recordings with one/four workers and exercise seek, rewind, geometry
collisions, debug-shape handles and malformed compound entries. Supported capture
streams are also validated by native C.

Current snapshot capture and restore cover every supported shape and joint kind,
including mesh/height-field and compound child caches, multiple manifolds,
sensor hit/overlap histories, sparse and reused slots, generation wrap, sleeping
and disabled sets, packed solver order, free POD images, trees and pair sets.
The 219 native seed recordings include dense 512-cache contacts, 1,100 sleeping
sets and sensor remove-swap order. Each is replayed with one/four workers,
captured into real player keyframes, sought, continued and restarted. Java
recaptures are also continued and validated by native C.

Restore does not simulate an extra step. A canonical reserialization check
rejects a malformed or inconsistent seed before accepting the replay world.
Keyframe capture errors propagate instead of silently skipping the keyframe.
Compatibility remains tied to the pinned 64-bit release-float native ABI and its
recording geometry registry; an upstream ABI/format change needs a migration.
This corpus establishes the documented cases, not every possible world state.

## Viewer adaptations

Samples expose renderer-neutral controls and overlays to jMonkeyEngine. Input,
camera, timing, colors and line/sphere rendering are host adaptations. Native
physics setups, deterministic generators and query results remain separately
checked. Hull Culling checks 768 configurations; Edge Axis Wedge checks 201
searches/poses. Only the latter's displayed `acos` angle permits a final rounding
difference up to 0.0001 degree; collision and solver comparisons stay strict.

The renderer consumes completed physics state through an asynchronous viewer
loop. Camera fitting, interpolation, instancing and mouse interaction remain
viewer-only concerns. See `UPSTREAM_DIVERGENCES.md` for maintenance invariants,
`FINAL_PARITY_REPORT.md` for the verification matrix and `BENCHMARK_RESULTS.md`
for measured timings and equal-state hashes.
