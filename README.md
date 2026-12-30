# box3d4j

An experimental Java 11 port of [Box3D](https://github.com/erincatto/box3d/tree/804557eb957ae77454c33f09b34a23bd4ffb0708),
Erin Catto's 3D physics engine, for [Nostr Game Engine](https://ngengine.org/)
and [jMonkeyEngine](https://jmonkeyengine.org/). The core uses no JNI and keeps Box3D's
`b3...` names. Most functions are static methods on `org.ngengine.box3d4j.B3`.

> [!WARNING]
> **box3d4j is experimental.** This port was built with GPT-6.1 Sol and GPT-6.3 Astra
> and has had limited human review.
> For a more stable option, consider [the original Box3D](https://github.com/erincatto/box3d).

## Quick start

Run `./gradlew :box3d:jar` with JDK 21. Add the core JAR from
`box3d/build/mixed/libs/` to your classpath and save this example as
`HelloBox3D.java`.

```java
import org.ngengine.box3d4j.B3;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3WorldId;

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

See the [HelloWorld sample](box3d-samples/src/main/java/org/ngengine/box3d4j/samples/HelloWorld.java)
for a falling box with a ground collider.

## Build and test

Gradle can provision the Java 11 and 26 toolchains. Tests need the Box3D
submodule, Python 3, `clang` and `clang++`. On Windows, use `gradlew.bat`.

```bash
git submodule update --init --recursive
./gradlew assemble
./gradlew unitTest :box3d:coreUnitTest debuggerTest
./gradlew parityTest
./gradlew simdUnitTest simdParityTest -PsimdVectorWide=true
```

## Samples and debugger

Both run on Java 26.

```bash
./gradlew runSamples     # Run 224 samples without graphics (6 GiB heap limit)
./gradlew runDebugger    # Open the jMonkeyEngine viewer
```

In [Shapes / Single Buoyancy](box3d-samples/src/main/java/org/ngengine/box3d4j/samples/SingleBuoyancy.java),
the box floats half submerged because its density is half that of water.
Switch to a sphere or capsule. **World / Far Stack** compares stacks
at the origin and 10,000 km away.

| Control | Action |
| --- | --- |
| `P` / `N` | Play or pause / step once |
| `R` / `F` | Reset / fit the scene |
| Right drag / wheel | Orbit / zoom |
| Left drag | Grab a dynamic body |
| Middle click | Launch a sphere |

### [Web demo](https://ngengine.org/box3d4j/)

The examples run in WebAssembly. Browser timings do not predict native performance.
To build locally, install the [MokaVM snapshot](https://github.com/NostrGameEngine/mokavm/commit/e47cf1d7a866af3eae2fbf27a1bda3f89fad539a)
with JDK 25. The web build uses JDK 21 and downloads
[jMonkeyEngine PR #3132](https://github.com/jMonkeyEngine/jmonkeyengine/pull/3132).

```bash
bash box3d-samples/web/install-mokavm.sh ../mokavm
bash box3d-samples/web/build.sh
python3 -m http.server 8080 --bind 127.0.0.1 --directory box3d-samples/web/build/mixed/site
```

Open [localhost:8080](http://127.0.0.1:8080/) and select **Load examples**.

## Engine integration

**Precision.** World positions use `double` by default. Local vectors,
rotations and both solvers use `float`. For single precision throughout,
build with `-Pbox3dDoublePrecision=false`. Recompile your application when
switching precision and use matching JARs and recordings.

**Solvers.** The core and scalar solver run on Java 11. For SIMD, add the scalar
and SIMD provider JARs and launch Java 26 with
`--add-modules jdk.incubator.vector -Dbox3d4j.solver=simd`.
Try it in the viewer with `./gradlew runDebugger -Psolver=simd`.

**Workers.** Set `b3WorldDef.workerCount` or call `b3WorldDef.setTaskScheduler` before
creating the world. Step each world from one thread.

## Documentation

- [Porting status](PORTING_STATUS.md) covers compatibility and native comparisons.
- [Performance](BENCHMARK_RESULTS.md) compares Java and C solvers.

## License

box3d4j is a Java port of Erin Catto's Box3D, distributed under the
[MIT License](LICENSE).
