# Porting status

Box3D4J follows the [Box3D source in vendor/box3d](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708).
The core and scalar provider target Java 11. The SIMD provider uses the
Java 26 Vector API. All three share world management, joints, geometry,
recording and replay. Native code is used for testing.

## Coverage

| Check | Scope |
| --- | --- |
| Public API | 651 exported and 126 inline C functions checked by name and arity, plus 759 public fields checked by name in mixed precision. |
| Upstream tests | Of 390 subtests and measurements across 30 suites, 380 have Java tests or comparison probes. The other 10 cover the private C allocator and container macros. |
| Samples | The [catalog test](box3d/src/test/java/org/box3d4j/SampleCatalogCoverageTest.java) matches all 215 active upstream registrations by category and name. The Java catalog also contains nine additional entries, for a total of 224. |
| Binary data | Recording 9.11 and snapshot 12 on 64-bit hosts. The snapshot layout and flags identify the world precision. |
| Solver | Core fallback, scalar and SIMD tests cover contact impulses, body states, events, queries and replay across selected worker counts. |

The [test inventory](box3d/src/test/java/org/box3d4j/UpstreamUnitInventoryParityTest.java)
identifies Java coverage by method name or by a named test for the same
behavior. Some tests exercise related cases together. Run the
[native comparisons](UPSTREAM_REVIEW.md) to check numerical behavior.
Some comparisons use raw bits or complete byte streams and others allow
floating-point tolerances. Inventory counts alone cannot establish
identical behavior for all inputs.

## Large worlds

The C single-precision build runs 389 of the 390 cases. Its mixed build
also runs `TestMotionLockJointFar` at 10,000,000 m. Java tests both anchor
configurations at that distance by default and at 4,096 m with
`-Pbox3dDoublePrecision=false`. Both use a 1 mm separation limit.

The mixed build regenerates precision-dependent unit test traces using
the [native fixture generator](tools/parity/mixed_fixtures.py). It also
runs the [large-world scenarios](box3d/src/test/java/org/box3d4j/LargeWorldParityTest.java)
at the origin and 10,000 km away against the C build with
`BOX3D_DOUBLE_PRECISION`. The mixed parity suite covers selected native
probes, including state hashes, recording, queries and buoyancy. The
complete set of legacy single-precision probes runs with the flag set to `false`.
Several diagnostic traces compare float projections of positions. The
determinism tests hash full-width world transforms and the recording
tests compare full-width position data.

Java uses object handles, garbage-collected storage and Java callbacks.
Thread timing, native stack layout, pointer identity and the native sample
renderer are outside the comparison. The samples use jMonkeyEngine for
interactive debugging.
