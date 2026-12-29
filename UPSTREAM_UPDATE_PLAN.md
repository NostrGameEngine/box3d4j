# Upstream update to f36d061

> Historical notes for Box3D `f36d061`. For the current implementation,
> see [porting status](PORTING_STATUS.md) and [migration notes](UPSTREAM_REVIEW.md).

## Scope and invariants

Update the Java port from native reference `d421e45c828f6f853a145f726f0b9425d31146eb`
to upstream `main` commit `f36d061ba26998c87cb7dc593a4065aaa03fb7eb`.
The experimental `mover_02` branch is excluded.

The core and scalar solver remain pure Java 11. Vector API types stay in the
Java 26 provider. Preserve opaque IDs, generation retirement, world-owned worker
disposal, deterministic serial commits, persistent solver storage and explicit
fallbacks for unsupported SIMD batches.

## Implementation sequence

1. Reproduce and correct recycling diagnostics, compound child materials,
   near-surface encroaching shape casts, and speculative/recycling/cache
   invariants against the existing reference. Use separate responsibility-based
   commits. New native behavior is checked against exact upstream patches in a
   recorded build copy, without silently changing the vendor source.
2. Update public API/records, final 64-bit hashing, geometry/tree layouts and
   recording/snapshot versions. Preserve old entry points with explicit adapters
   where practical. Versioned input must be interpreted by its own format;
   unsupported replay semantics must fail clearly.
   Legacy recording 4.3 and snapshot 2 input will be rejected explicitly when
   the new formats become active, as requested. No silent relabeling or legacy
   physics replay path is required.
3. Port the final narrow-phase, broad-phase and scalar solver equations and task
   ordering. Translate newly registered native tests, including restitution's
   `RUN_MEASUREMENT` cases, and affected sample setups.
4. Reconcile common body/constraint storage and the Vector kernels with the new
   scalar equations, preserving ownership and fallbacks.
5. Update the vendor pin and parity/divergence ledgers only when the new reference
   is implemented and the inventories, behavior and native wire probes agree.

## Acceptance

- Focused regressions must fail before each correction and pass afterwards.
- Run unit, native parity, debugger and SIMD verification on macOS arm64 and
  Linux x86_64, with 128/256-bit wide modes and scalar fallbacks where relevant.
- Compare worker counts, events, queries, contact ordering and whole-world hashes.
- Validate every supported recording version in both directions with native C.
- Verify Java 11 bytecode/dependencies and publication artifacts.
- Measure performance changes on the same host with equal state hashes; native
  timings alone do not establish a Java improvement.
- New commits use `Mr Robot <toaster@rblb.it>` (Toaster) as author. Existing history
  is retained.

## Status

The stable migration to `f36d061` is implemented and pinned. Full macOS arm64
and Linux x86_64 gates passed: scalar, core fallback and SIMD unit suites,
scalar/SIMD native parity, debugger tests and native upstream tests. The API,
unit and sample inventories now assert the current revision. Recording 4.3 and
snapshot 2 are explicitly rejected as requested. Current snapshot capture and
restore cover the geometry/lifecycle matrix described in `FINAL_PARITY_REPORT.md`;
player keyframes are captured and validated without silently omitting failures.

Forks were fetched and assessed across every published branch. Their meaningful
patches were already present in origin, so none were reapplied. New migration
commits use `Mr Robot <toaster@rblb.it>` for author and committer. The work is
local on `codex/upstream-main-parity`; no remote publication is claimed.
