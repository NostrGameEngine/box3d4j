# Solver performance

Mean time per physics step in **Large Pyramid** with 5,051 bodies and
14,950 contacts. Lower is faster.

| Solver | 1 worker | 4 workers |
| --- | ---: | ---: |
| Java scalar | 38.724 ms | 15.649 ms |
| Java SIMD | 23.873 ms | 11.954 ms |
| C scalar | 10.951 ms | 3.858 ms |
| C scalar with compiler vectorization | 7.675 ms | 2.477 ms |
| C SIMD | 4.910 ms | 1.514 ms |

All ten runs reported the same final state hash, `6890cc61aa036023`.

Measured on Apple M2 with Temurin 26.0.1 and Apple Clang 21.0.0.
Both [box3d4j](https://github.com/NostrGameEngine/box3d4j/commit/c32fd53daa6d566b047aa1c55edf45a015a27f0f)
and [Box3D](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708)
used mixed precision and four substeps per 1/60 s step.

## Reproduce

Follow the [build instructions](README.md#build-and-test) and install CMake.
Each command runs two rounds of 90 warm-up steps and 150 measured steps.

```bash
./gradlew solverBenchmarkAll -PbenchmarkArgs=1,90,150,2,large
./gradlew solverBenchmarkAll -PbenchmarkArgs=4,90,150,2,large
```

For Java only, replace `solverBenchmarkAll` with `solverBenchmark`.
