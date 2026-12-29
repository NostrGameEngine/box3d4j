# box3d4j

An experimental Java 11 port of the
[Box3D 3D physics engine](https://github.com/erincatto/box3d/tree/f36d061ba26998c87cb7dc593a4065aaa03fb7eb).
The core uses no JNI. Most functions keep their original `b3...` names as
static methods on `org.box3d4j.B3`. An optional Java 26 solver uses the
Vector API for SIMD.

> [!WARNING]
> **box3d4j is an experimental, AI-assisted port with limited human review.**
> Validate it with your own scenes, recordings and target hardware before
> shipping. The compatibility baseline is Box3D `f36d061`. The
> [upstream review](UPSTREAM_REVIEW.md) lists the features backported from
> `804557e` and the remaining differences.

## Quick start

Build the core with `./gradlew :box3d:jar`. Add the runtime JAR from
`box3d/build/libs/` to your classpath and save this example as `HelloBox3D.java`.

```java
import org.box3d4j.B3;
import org.box3d4j.b3BodyDef;
import org.box3d4j.b3BodyId;
import org.box3d4j.b3Pos;
import org.box3d4j.b3WorldId;

public class HelloBox3D {
    public static void main(String[] args) {
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.type = B3.b3_dynamicBody;
            def.position = new b3Pos(0.0f, 4.0f, 0.0f);
            b3BodyId body = B3.b3CreateBody(world, def);
            B3.b3CreateHullShape(body, B3.b3DefaultShapeDef(), B3.b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);

            B3.b3World_Step(world, 1.0f / 60.0f, 4);
            System.out.println(B3.b3Body_GetPosition(body).y);
        } finally {
            B3.b3DestroyWorld(world);
        }
    }
}
```

See the [HelloWorld sample](box3d-samples/src/main/java/org/box3d4j/samples/HelloWorld.java)
for a falling box with a ground collider.

## Build and test

Run the Gradle wrapper with JDK 21. Gradle can provision the Java 11 and 26
toolchains. The native comparisons use the pinned submodule and require
`clang` and `clang++` on your path. On Windows, use `gradlew.bat`.

```bash
git submodule update --init --recursive
./gradlew assemble
./gradlew unitTest :box3d:coreUnitTest debuggerTest
./gradlew parityTest
./gradlew simdUnitTest simdParityTest -PsimdVectorWide=true
```

To compare both Java solvers with strict scalar, auto-vectorized and SIMD C,
install CMake and run `./gradlew solverBenchmarkAll -PbenchmarkArgs=1,90,150,2,large`.
The harness checks the final state hashes. See the
[benchmark results](BENCHMARK_RESULTS.md) for the workloads and hardware.

## Samples and debugger

```bash
./gradlew runSamples
./gradlew runDebugger
./gradlew runDebugger -Psolver=simd
```

The headless samples and the jMonkeyEngine debugger launch on Java 26.
The viewer defaults to scalar. Use the sidebar to select a scene, change
its parameters and adjust the worker count between steps.

| Control | Action |
| --- | --- |
| Right drag | Orbit the camera |
| Wheel | Zoom or scroll the sidebar |
| Left drag | Grab a dynamic body |
| Middle click | Launch a sphere with continuous collision detection |

## Engine integration

**Solvers.** The Java 11 core works on its own. The Gradle dependency
`org.ngengine:box3d4j-solver-scalar:0.1.0-SNAPSHOT` includes the core
transitively. For SIMD, build the core and both providers.

```bash
./gradlew :box3d:jar :box3d-solver-scalar:jar :box3d-solver-simd:jar
```

Put all three runtime JARs on the classpath. The SIMD provider uses the
scalar provider for fallback paths. Launch Java 26 with
`--add-modules jdk.incubator.vector -Dbox3d4j.solver=simd`.
Keep the SIMD JAR off the classpath when running Java 11.
The default selection uses four lanes on NEON and SSE2 and eight on AVX2.
For experiments, use `-PsimdVectorBits=128` or `-PsimdVectorBits=256` in Gradle.

**Task scheduling.** Use `b3WorldDef.workerCount` to enable world-owned workers
or install an application-owned scheduler with `setTaskScheduler` before
creating the world. Step each world from one thread. Keep worker indices
exclusive while tasks run and wait for every range before returning from
the finish callback. Static query callbacks may run during a step. Keep the
world alive and its static geometry unchanged until they finish.

Set `b3WorldDef.enableAdaptiveSolverWorkers` to `true` to cap the number of
solver tasks according to the number of awake bodies and constraints. The
configured worker count remains available to other stages. This option is
off by default. Measure it with your scene and scheduler before enabling it.

**Allocation.** Install a global allocator with `B3.b3SetAllocator` before
creating objects. Explicit buffers use 32-byte alignment. The JVM manages
ordinary objects and collections.

**Dense meshes.** Box3D considers up to 512 nearby triangles per query.
Wide bodies can lose support on denser surfaces. Set
`b3WorldDef.enableDynamicMeshContacts = true` before world creation to keep
all nearby triangles at the cost of more memory and collision work. This
option sets a Java-specific recording flag.

**Continuous collision.** Set `b3WorldDef.useFullTOIRadius = true` to stop
at the full combined radius, as in Box3D `804557e`. Use the same field on
`b3TOIInput` for direct time-of-impact queries. This world option sets a
Java-specific recording flag. The default retains the earlier contact target.

**Spherical motors.** Motor velocity uses world coordinates by default.
Set `b3SphericalJointDef.motorInFrameA = true` to follow the rotation of
joint frame A on each substep, as in Box3D `804557e`.

**Recordings.** Use recording format 6.9 and snapshot format 11. Native
snapshots assume the 64-bit release build with single-precision floats.
The new joint types, spherical motors in frame A and custom revolute
spring torque limits require a newer recording format and cannot be captured.
Recreate recordings from incompatible versions. The
[parity report](FINAL_PARITY_REPORT.md) describes the compatibility limits.

## Documentation

- [Porting status](PORTING_STATUS.md) covers the API, solvers and samples.
- [Upstream review](UPSTREAM_REVIEW.md) tracks changes since the pinned revision.
- [Parity report](FINAL_PARITY_REPORT.md) lists the executable checks.
- [Java adaptations](UPSTREAM_DIVERGENCES.md) explains the differences from C.
- [Performance](BENCHMARK_RESULTS.md) documents the solver comparisons.

## License

[MIT](LICENSE). Box3D is written by [Erin Catto](https://github.com/erincatto).
