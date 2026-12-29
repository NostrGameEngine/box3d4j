# Porting status

Box3D4J follows the [Box3D source in vendor/box3d](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708).
The core and scalar provider target Java 11. The SIMD provider uses the
Java 26 Vector API. All three share world management, joints, geometry,
recording and replay. Native code is used for testing.

## Coverage

| Check | Scope |
| --- | --- |
| Public API | 651 exported and 126 inline C functions checked by name and arity, plus 746 public fields checked by name. |
| Upstream tests | 390 enabled subtests and measurements across 30 suites. The inventory maps 332 to Java tests or comparison probes, tracks 48 separate native scenarios and excludes 10 C allocator and container cases. |
| Samples | The Java catalog contains 192 scenes. It matches 183 of 215 active upstream registrations by category and name. The other 32 are listed in the [catalog test](box3d/src/test/java/org/box3d4j/SampleCatalogCoverageTest.java). |
| Binary data | Recording 9.11 and snapshot 12 with single-precision geometry on 64-bit hosts. |
| Solver | Core fallback, scalar and SIMD tests cover contact impulses, body states, events, queries and replay across selected worker counts. |

The [test inventory](box3d/src/test/java/org/box3d4j/UpstreamUnitInventoryParityTest.java)
identifies Java coverage by method name or by a named test for the same
behavior. Some tests exercise related cases together. Run the
[native comparisons](UPSTREAM_REVIEW.md) to check numerical behavior.
Some comparisons use raw bits or complete byte streams and others allow
floating-point tolerances. Inventory counts alone cannot establish
identical behavior for all inputs.

Java uses object handles, garbage-collected storage and Java callbacks.
Thread timing, native stack layout, pointer identity and the native sample
renderer are outside the comparison. The samples use jMonkeyEngine for
interactive debugging.
