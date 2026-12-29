package org.box3d4j;

import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultFilter;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3GetMaxWorldCount;
import static org.box3d4j.B3.b3GetWorldCount;
import static org.box3d4j.B3.b3SetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3World_EnableContinuous;
import static org.box3d4j.B3.b3World_EnableSleeping;
import static org.box3d4j.B3.b3World_EnableWarmStarting;
import static org.box3d4j.B3.b3World_GetContactRecycleDistance;
import static org.box3d4j.B3.b3World_GetGravity;
import static org.box3d4j.B3.b3World_GetHitEventThreshold;
import static org.box3d4j.B3.b3World_GetMaximumLinearSpeed;
import static org.box3d4j.B3.b3World_GetRestitutionThreshold;
import static org.box3d4j.B3.b3World_GetWorkerCount;
import static org.box3d4j.B3.b3World_IsContinuousEnabled;
import static org.box3d4j.B3.b3World_IsSleepingEnabled;
import static org.box3d4j.B3.b3World_IsValid;
import static org.box3d4j.B3.b3World_IsWarmStartingEnabled;
import static org.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.box3d4j.B3.b3World_SetGravity;
import static org.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.box3d4j.B3.b3World_SetMaximumLinearSpeed;
import static org.box3d4j.B3.b3World_SetRestitutionThreshold;
import static org.box3d4j.B3.b3World_SetWorkerCount;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class WorldParityTest {
    @Test
    void defaultsWorldRegistryAndConfigurationMatchUpstream() throws Exception {
        float previousUnits = b3GetLengthUnitsPerMeter();
        List<String> lines = new ArrayList<>();
        try {
            b3SetLengthUnitsPerMeter(2.0f);
            b3WorldDef wd = b3DefaultWorldDef();
            lines.add(format("world %08x %08x %08x %08x %08x %08x %08x %d %d %d %d",
                    bits(wd.gravity.x), bits(wd.gravity.y), bits(wd.gravity.z),
                    bits(wd.restitutionThreshold), bits(wd.hitEventThreshold), bits(wd.contactHertz),
                    bits(wd.contactDampingRatio), bool(wd.enableSleep), bool(wd.enableContinuous),
                    wd.workerCount, wd.internalValue));
            lines.add(format("world2 %08x %08x %d %d %d %d %d", bits(wd.contactSpeed),
                    bits(wd.maximumLinearSpeed), wd.capacity.staticShapeCount, wd.capacity.dynamicShapeCount,
                    wd.capacity.staticBodyCount, wd.capacity.dynamicBodyCount, wd.capacity.contactCount));

            b3BodyDef bd = b3DefaultBodyDef();
            lines.add(format("body %d %08x %08x %08x %08x %08x %d %d %d %d %d %d %d",
                    bd.type, bits(bd.rotation.v.x), bits(bd.rotation.v.y), bits(bd.rotation.v.z),
                    bits(bd.rotation.s), bits(bd.sleepThreshold), bool(bd.enableSleep), bool(bd.isAwake),
                    bool(bd.isBullet), bool(bd.isEnabled), bool(bd.allowFastRotation),
                    bool(bd.enableContactRecycling), bd.internalValue));
            lines.add(format("body2 %08x %d%d%d%d%d%d %d %d", bits(bd.gravityScale),
                    bool(bd.motionLocks.linearX), bool(bd.motionLocks.linearY), bool(bd.motionLocks.linearZ),
                    bool(bd.motionLocks.angularX), bool(bd.motionLocks.angularY),
                    bool(bd.motionLocks.angularZ),
                    bool(bd.name == null), bool(bd.userData == null)));

            b3Filter filter = b3DefaultFilter();
            b3QueryFilter query = b3DefaultQueryFilter();
            b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
            b3ShapeDef sd = b3DefaultShapeDef();
            lines.add(format("filter %016x %016x %d query %016x %016x %d %d",
                    filter.categoryBits, filter.maskBits, filter.groupIndex, query.categoryBits,
                    query.maskBits, query.id, bool(query.name == null)));
            lines.add(format("material %08x %08x %08x %08x %08x %08x %d %08x",
                    bits(material.friction), bits(material.restitution), bits(material.rollingResistance),
                    bits(material.tangentVelocity.x), bits(material.tangentVelocity.y),
                    bits(material.tangentVelocity.z), material.userMaterialId, material.customColor));
            lines.add(format("shape %08x %08x %08x %08x %d %d %d %d %d %d %d %d %d",
                    bits(sd.density), bits(sd.explosionScale), bits(sd.baseMaterial.friction),
                    bits(sd.baseMaterial.restitution), bool(sd.enableCustomFiltering), bool(sd.isSensor),
                    bool(sd.enableSensorEvents), bool(sd.enableContactEvents), bool(sd.enableHitEvents),
                    bool(sd.enablePreSolveEvents), bool(sd.invokeContactCreation), bool(sd.updateBodyMass),
                    sd.internalValue));

            lines.add(format("registry0 %d %d", b3GetWorldCount(),
                    bool(b3GetMaxWorldCount() >= b3GetWorldCount())));
            b3WorldId first = b3CreateWorld(wd);
            int baseGeneration = first.generation;
            lines.add(format("created %d %d %d %d %d %d %d %08x %08x %08x %08x %d",
                    first.index1, (first.generation - baseGeneration) & 0xffff, b3GetWorldCount(),
                    bool(b3GetMaxWorldCount() >= b3GetWorldCount()),
                    bool(b3World_IsValid(first)), bool(b3World_IsSleepingEnabled(first)),
                    bool(b3World_IsContinuousEnabled(first)), bits(b3World_GetRestitutionThreshold(first)),
                    bits(b3World_GetHitEventThreshold(first)), bits(b3World_GetMaximumLinearSpeed(first)),
                    bits(b3World_GetContactRecycleDistance(first)), b3World_GetWorkerCount(first)));

            b3World_EnableSleeping(first, false);
            b3World_EnableContinuous(first, false);
            b3World_EnableWarmStarting(first, false);
            b3World_SetRestitutionThreshold(first, -2.0f);
            b3World_SetHitEventThreshold(first, -3.0f);
            b3World_SetContactRecycleDistance(first, -4.0f);
            b3World_SetMaximumLinearSpeed(first, 123.0f);
            b3World_SetGravity(first, new b3Vec3(1.0f, 2.0f, 3.0f));
            b3World_SetWorkerCount(first, 99);
            b3Vec3 gravity = b3World_GetGravity(first);
            lines.add(format("mutated %d %d %d %08x %08x %08x %08x %08x %08x %08x %d",
                    bool(b3World_IsSleepingEnabled(first)), bool(b3World_IsContinuousEnabled(first)),
                    bool(b3World_IsWarmStartingEnabled(first)), bits(b3World_GetRestitutionThreshold(first)),
                    bits(b3World_GetHitEventThreshold(first)), bits(b3World_GetContactRecycleDistance(first)),
                    bits(b3World_GetMaximumLinearSpeed(first)), bits(gravity.x), bits(gravity.y),
                    bits(gravity.z), b3World_GetWorkerCount(first)));

            b3DestroyWorld(first);
            lines.add(format("destroyed %d %d %d", bool(b3World_IsValid(first)),
                    b3GetWorldCount(), bool(b3GetMaxWorldCount() >= 1)));
            b3WorldId second = b3CreateWorld(wd);
            lines.add(format("reused %d %d %d %d %d", second.index1,
                    (second.generation - baseGeneration) & 0xffff,
                    b3GetWorldCount(), bool(b3GetMaxWorldCount() >= b3GetWorldCount()),
                    bool(b3World_IsValid(second))));
            b3DestroyWorld(second);

            assertEquals(runProbe(), String.join("\n", lines));
        } finally {
            b3SetLengthUnitsPerMeter(previousUnits);
        }
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static int bool(boolean value) {
        return value ? 1 : 0;
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDirectory = root.resolve("build/parity");
        Files.createDirectories(outputDirectory);
        Path probe = outputDirectory.resolve("box3d_world_probe");
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_world_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(probe.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
