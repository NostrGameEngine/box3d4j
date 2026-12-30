# Porting status

The reference is [Box3D `804557e`](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708)
in `vendor/box3d`. The core, scalar provider and SIMD provider share the
same geometry, joints, world state and replay code.

## Coverage

| Check | Scope |
| --- | --- |
| [Public API](tools/parity/audit_upstream.py) | 777 C functions checked by name and argument count, 759 public fields by name in mixed precision. |
| [Upstream tests](box3d/src/test/java/org/ngengine/box3d4j/UpstreamUnitInventoryParityTest.java) | 380 of 390 cases map to Java tests or comparisons. The other ten exercise private C allocation and container code. |
| [Samples](box3d/src/test/java/org/ngengine/box3d4j/SampleCatalogCoverageTest.java) | All 215 active Box3D examples matched by category and name, plus nine Java entries. |

Numerical tests compare raw bits, state hashes or values within a tolerance.
Some traces round positions to `float`. State hashes and recordings retain
the full coordinate precision.

## Compatibility

- **Upgrading.** Remove `useCurrentRevision` from world setup. Rebuild saved
  meshes, height fields and compounds from the original geometry. Calling
  `b3ConvertCompoundToBytes` invalidates the original tree.
- **Large worlds.** Use `B3.b3SubPos` for local displacements. At 10,000 km,
  rounding both positions to `float` first can erase a 12.5 cm difference.
  [Tests](box3d/src/test/java/org/ngengine/box3d4j/LargeWorldParityTest.java)
  compare stacks, fast-moving bodies and queries at the origin and 10,000 km away.
- **Wind and buoyancy.** Apply forces per shape before each step. Drag uses
  the previous step duration.
- **Recordings.** Use recording 9.11 and snapshot 12 with matching precision
  on 64-bit hosts. Recreate older captures. The [replay tests](box3d/src/test/java/org/ngengine/box3d4j/Recording911ParityTest.java)
  compare 68 Java and C recordings byte for byte after normalizing world IDs.
- **World IDs.** The Java registry grows to 65,535 slots. A slot retires
  when its generation counter runs out.

## Reproducing the checks

After [setting up the build](README.md#build-and-test), run the API audit
and the native comparisons for both solvers.

```bash
python3 tools/parity/audit_upstream.py --check-api
./gradlew parityTest simdParityTest -PsimdVectorWide=true
```

The default build regenerates [mixed-precision fixtures](tools/parity/mixed_fixtures.py)
from the submodule. Run the legacy single-precision comparisons separately.

```bash
python3 tools/parity/audit_upstream.py --check-fixture
./gradlew -Pbox3dDoublePrecision=false parityTest simdParityTest -PsimdVectorWide=true
```
