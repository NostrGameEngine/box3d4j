# box3d4j

An experimental Java 11 port of the
[Box3D 3D physics engine](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708).
The core uses no JNI. Most functions keep their original `b3...` names as
static methods on `org.box3d4j.B3`. An optional Java 26 solver uses the
Vector API for SIMD.

> [!WARNING]
> **box3d4j is an experimental, AI-assisted port with limited human review.**
> Validate it with your own scenes, recordings and target hardware before
> shipping. The core, scalar and SIMD solvers target Box3D `804557e`.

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

## Buoyancy

In the [Single Buoyancy sample](box3d-samples/src/main/java/org/box3d4j/samples/SingleBuoyancy.java),
a box starts one unit below the surface. Its density is half the water
density, so it rises and settles with half its volume submerged. Run
`./gradlew runDebugger`, choose **Shapes / Single Buoyancy** and switch
between the box, sphere and capsule. The blue grid marks the water surface.

Apply buoyancy once per shape before each physics step. The first step
with a positive duration initializes the time scale used to limit drag.
Given a dynamic shape with density 1 and a world with downward gravity,
this loop uses still water with density 2 and a surface at Y = 0.

```java
b3Pos surface = new b3Pos(0, 0, 0);
b3Vec3 current = new b3Vec3();
for (int step = 0; step < 600; step++) {
    B3.b3Shape_ApplyBuoyancy(shape, B3.b3Vec3_axisY, surface, 2.0f, current, 1.0f, 1.0f, false);
    B3.b3World_Step(world, 1.0f / 60.0f, 4);
}
```

The force acts at the center of the displaced fluid. A tilted body can
rotate as it rises. For a boat, attach several convex hulls or capsules
to the same body and apply buoyancy to each one. The application supplies
the water plane and current. Box3D computes rigid-body motion without
simulating waves or moving the water surface.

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

## Mixed precision for large worlds

The default build uses `float` throughout. Enable the equivalent of Box3D's
`BOX3D_DOUBLE_PRECISION` at build time to keep small movements visible far
from the origin.

```bash
./gradlew -Pbox3dDoublePrecision=true assemble
./gradlew -Pbox3dDoublePrecision=true runDebugger -Psolver=simd
```

In this build, `b3Pos` stores three `double` coordinates. Body positions,
world centers, world translations and world hit points use this type.
Local geometry, rotations, velocities and both solvers still use `float`.
`B3.b3IsDoublePrecision()` reports the active build. To see the difference
in the debugger, select **World / Far Stack** and the **10000km** preset.

```java
b3Pos base = new b3Pos(10_000_000.0, 0.0, 0.0);
b3Pos point = B3.b3OffsetPos(base, new b3Vec3(0.125f, 0, 0));
b3Vec3 delta = B3.b3SubPos(point, base); // delta.x is 0.125f
```

Subtract positions before converting the result to a vector. At this
distance a `float` coordinate is spaced one meter from the next. Calling
`b3ToVec3` on both positions first would lose the entire displacement.

Use the same flag for every Gradle invocation that should use mixed
precision. Its JARs have a `-mixed` version suffix before any `-SNAPSHOT`
and live under each module's `build/mixed/libs/`. Recompile your application
with matching JARs. The field types differ, and `b3Pos` is independent of
`b3Vec3` in this build. Record and replay with the same precision.

The mixed test tasks use Python 3, Clang and Clang++ to regenerate native
reference data from the submodule. The runtime has no native dependency.

```bash
./gradlew -Pbox3dDoublePrecision=true unitTest :box3d:coreUnitTest debuggerTest parityTest
./gradlew -Pbox3dDoublePrecision=true simdUnitTest simdParityTest -PsimdVectorWide=true
```

## Samples and debugger

```bash
./gradlew runSamples
./gradlew runDebugger
./gradlew runDebugger -Psolver=simd
```

The headless samples and the jMonkeyEngine debugger launch on Java 26.
The viewer defaults to scalar. Use the sidebar to select a scene, change
its parameters and adjust the worker count between steps.

The catalog includes all 215 active Box3D examples. In **Shapes / Buoyancy**,
drop another group of objects and change the water density or current.
**Ragdoll / Buoyancy** uses 36 articulated bodies. **Benchmark / Buoyancy**
runs 4,000 bodies under a moving water plane.

To inspect contacts near mesh edges, open **Manifold / Ghost Oracle**.
Select a surface, scan 500 poses and toggle the filter to compare the
contact normals. **Ghost / Scenarios** lets you run a body across the
same profile as a triangle mesh or a height field.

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

**Motion constraints.** Set `b3BodyDef.fixedRotation` to prevent rotation.
Use a motion lock joint for individual translation axes. Spherical motor
velocities are relative to joint frame A. The mover and pogo joints control
planar motion and suspension. The tire joint models grip and braking.

**Task scheduling.** Use `b3WorldDef.workerCount` to enable world-owned workers
or install an application-owned scheduler with `setTaskScheduler` before
creating the world. Step each world from one thread. Keep worker indices
exclusive while tasks run and wait for every range before returning from
the finish callback. Static query callbacks may run during a step. Keep the
world alive and its static geometry unchanged until they finish.

For a pull scheduler, call `b3World_BeginStep` and dispatch each returned
task exactly once with `task.fcn.invoke(task.context)`. Wait for all
non-deferred tasks and the entries in `joinTasks` before calling
`b3World_ContinueStep`. Repeat until the batch is empty. A deferred task can
overlap later work until its join. For push scheduling, `enqueueTypedTask`
receives the task type and takes precedence over the string callback.

**Allocation.** Install a global allocator with `B3.b3SetAllocator` before
creating objects. Explicit buffers use 32-byte alignment. The JVM manages
ordinary objects and collections.

**Meshes.** Mesh and height-field contacts use dynamically sized triangle
queries. Cook meshes with `identifyEdges` enabled so neighboring triangles
can suppress contacts at internal edges. Use `b3CollideMeshAndHull` and
`b3CollideMeshAndSphere` for direct queries. Each returns up to eight
manifolds.

**Recordings.** Capture and playback use recording 9.11 and snapshot 12.
Regenerate older recordings and rebuild cooked meshes, height fields and
compounds from their source geometry. Use `toBytes()` on meshes and height
fields. For compounds, `b3ConvertCompoundToBytes` invalidates the original
tree. Native comparisons use 64-bit builds with matching world precision.
See the [migration notes](UPSTREAM_REVIEW.md).

## Documentation

- [Porting status](PORTING_STATUS.md) covers the API, solvers and samples.
- [Historical Java adaptations](UPSTREAM_DIVERGENCES.md) documents the earlier port.
- [Historical benchmarks](BENCHMARK_RESULTS.md) compare earlier solver builds.

## License

[MIT](LICENSE). Box3D is written by [Erin Catto](https://github.com/erincatto).
