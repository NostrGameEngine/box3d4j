package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3RecPlayer_Create;
import static org.box3d4j.B3.b3RecPlayer_Destroy;
import static org.box3d4j.B3.b3RecPlayer_GetBodyCount;
import static org.box3d4j.B3.b3RecPlayer_GetBodyId;
import static org.box3d4j.B3.b3RecPlayer_GetDivergeFrame;
import static org.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.box3d4j.B3.b3RecPlayer_GetFrameQuery;
import static org.box3d4j.B3.b3RecPlayer_GetFrameQueryCount;
import static org.box3d4j.B3.b3RecPlayer_GetFrameQueryHit;
import static org.box3d4j.B3.b3RecPlayer_GetInfo;
import static org.box3d4j.B3.b3RecPlayer_GetKeyframeBudget;
import static org.box3d4j.B3.b3RecPlayer_GetKeyframeBytes;
import static org.box3d4j.B3.b3RecPlayer_GetKeyframeInterval;
import static org.box3d4j.B3.b3RecPlayer_GetKeyframeMinInterval;
import static org.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.box3d4j.B3.b3RecPlayer_Restart;
import static org.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3World_CastRay;
import static org.box3d4j.B3.b3World_CastRayClosest;
import static org.box3d4j.B3.b3World_OverlapAABB;
import static org.box3d4j.B3.b3World_OverlapShape;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_recQueryOverlapAABB;
import static org.box3d4j.B3.b3_recQueryOverlapShape;
import static org.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class RecordingPlayerParityTest {
    @Test
    void incrementalFramesBodiesAndQueriesMatchNativePlayer() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Files.createDirectories(out);
        Path recordingFile = out.resolve("recording-player.b3r");
        Path executable = out.resolve("box3d_recording_player_probe");
        compile(root, executable);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            createSphere(world, b3_staticBody, 0.0f);
            createSphere(world, b3_dynamicBody, 4.0f);
            b3World_StartRecording(world, recording);

            b3QueryFilter filter = b3DefaultQueryFilter();
            filter.id = 7;
            filter.name = "overlap-frame";
            b3World_OverlapAABB(world,
                    new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(6, 2, 2)),
                    filter, (b3ShapeId shapeId, Object context) -> true, null);
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 1.25f);
            b3World_OverlapShape(world, new b3Pos(4, 0, 0), proxy, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, Object context) -> true, null);
            b3World_Step(world, 0.0f, 2);

            b3BodyId created = createSphere(world, b3_dynamicBody, 8.0f);
            filter = b3DefaultQueryFilter();
            b3World_CastRay(world, new b3Pos(-3, 0, 0), new b3Vec3(14, 0, 0), filter,
                    (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                            int triangle, int child, Object context) -> 1.0f,
                    null);
            b3World_Step(world, 0.0f, 2);

            b3DestroyBody(created);
            b3World_CastRayClosest(world, new b3Pos(-3, 0, 0), new b3Vec3(10, 0, 0), filter);
            b3World_Step(world, 0.0f, 2);
            b3World_StopRecording(world);
            assertTrue(b3SaveRecordingToFile(recording, recordingFile.toString()));
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }

        Process process = new ProcessBuilder(executable.toString(), recordingFile.toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        String nativeOutput = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8)
                .trim();
        assertEquals(0, process.waitFor(), nativeOutput);

        byte[] data = Files.readAllBytes(recordingFile);
        b3RecPlayer player = b3RecPlayer_Create(data, data.length, 1);
        assertNotNull(player);
        try {
            assertEquals(nativeOutput, describe(player));
        } finally {
            b3RecPlayer_Destroy(player);
        }
    }

    private static b3BodyId createSphere(b3WorldId world, int type, float x) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = type;
        bodyDef.position = new b3Pos(x, 0, 0);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));
        return body;
    }

    private static String describe(b3RecPlayer player) {
        StringBuilder text = new StringBuilder();
        b3WorldId initialWorld = b3RecPlayer_GetWorldId(player);
        b3RecPlayerInfo info = b3RecPlayer_GetInfo(player);
        text.append(String.format("I %d %d %08x %d %08x", info.frameCount, info.workerCount,
                bits(info.timeStep), info.subStepCount, bits(info.lengthScale)));
        vec(text, info.bounds.lowerBound);
        vec(text, info.bounds.upperBound);
        text.append('\n');
        while (b3RecPlayer_StepFrame(player)) {
            int bodyCount = b3RecPlayer_GetBodyCount(player);
            int queryCount = b3RecPlayer_GetFrameQueryCount(player);
            text.append(String.format("F %d %d %d %d %d", b3RecPlayer_GetFrame(player),
                    b3RecPlayer_IsAtEnd(player) ? 1 : 0, b3RecPlayer_HasDiverged(player) ? 1 : 0,
                    b3RecPlayer_GetDivergeFrame(player), bodyCount));
            for (int i = 0; i < bodyCount; ++i) {
                b3BodyId id = b3RecPlayer_GetBodyId(player, i);
                text.append(String.format(" %d %d", id.index1, id.generation));
            }
            text.append(' ').append(queryCount).append('\n');
            for (int i = 0; i < queryCount; ++i) {
                b3RecQueryInfo query = b3RecPlayer_GetFrameQuery(player, i);
                text.append(String.format("Q %d %d %016x %016x %d %016x %016x %s", i, query.type,
                        query.filter.categoryBits, query.filter.maskBits, query.hitCount, query.key, query.id,
                        query.name != null ? query.name : "-"));
                vec(text, query.aabb.lowerBound);
                vec(text, query.aabb.upperBound);
                pos(text, query.origin);
                vec(text, query.translation);
                text.append('\n');
                for (int j = 0; j < query.hitCount; ++j) {
                    b3RecQueryHit hit = b3RecPlayer_GetFrameQueryHit(player, i, j);
                    text.append(String.format("H %d %d %d %d", i, j, hit.shape.index1, hit.shape.generation));
                    if (query.type == b3_recQueryOverlapAABB || query.type == b3_recQueryOverlapShape) {
                        text.append('\n');
                        continue;
                    }
                    pos(text, hit.point);
                    vec(text, hit.normal);
                    text.append(String.format(" %08x%n", bits(hit.fraction)));
                }
            }
        }
        text.append(String.format("E %d %d %d %d", b3RecPlayer_GetFrame(player),
                b3RecPlayer_IsAtEnd(player) ? 1 : 0, b3RecPlayer_HasDiverged(player) ? 1 : 0,
                b3RecPlayer_GetDivergeFrame(player))).append('\n');
        b3RecPlayer_SetKeyframePolicy(player, 64L * 1024L * 1024L, 1);
        text.append(String.format("K %d %d %d %d%n", b3RecPlayer_GetKeyframeBudget(player),
                b3RecPlayer_GetKeyframeMinInterval(player), b3RecPlayer_GetKeyframeInterval(player),
                b3RecPlayer_GetKeyframeBytes(player) > 0 ? 1 : 0));
        b3RecPlayer_Restart(player);
        b3RecPlayer_SeekFrame(player, 2);
        playerState(text, "S", player, initialWorld);
        b3RecPlayer_SeekFrame(player, 1);
        playerState(text, "R", player, initialWorld);
        b3RecPlayer_SeekFrame(player, 3);
        playerState(text, "T", player, initialWorld);
        text.setLength(text.length() - 1);
        return text.toString();
    }

    private static void playerState(StringBuilder text, String label, b3RecPlayer player,
            b3WorldId initialWorld) {
        int bodyCount = b3RecPlayer_GetBodyCount(player);
        b3WorldId world = b3RecPlayer_GetWorldId(player);
        text.append(String.format("%s %d %d %d %d %d", label, b3RecPlayer_GetFrame(player),
                b3RecPlayer_IsAtEnd(player) ? 1 : 0, b3RecPlayer_HasDiverged(player) ? 1 : 0,
                b3RecPlayer_GetDivergeFrame(player), bodyCount));
        for (int i = 0; i < bodyCount; ++i) {
            b3BodyId id = b3RecPlayer_GetBodyId(player, i);
            text.append(String.format(" %d %d", id.index1, id.generation));
        }
        boolean stableWorld = world.index1 == initialWorld.index1
                && world.generation == initialWorld.generation;
        text.append(String.format(" %d %d %d%n", b3RecPlayer_GetFrameQueryCount(player),
                b3RecPlayer_GetKeyframeBytes(player) > 0 ? 1 : 0, stableWorld ? 1 : 0));
    }

    private static void vec(StringBuilder text, b3Vec3 value) {
        text.append(String.format(" %08x %08x %08x", bits(value.x), bits(value.y), bits(value.z)));
    }

    private static void pos(StringBuilder text, b3Pos value) {
        text.append(String.format(" %08x %08x %08x", bits(value.x), bits(value.y), bits(value.z)));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_recording_player_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), output);
    }
}
