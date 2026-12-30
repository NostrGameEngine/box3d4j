package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class WorldStateHashParityTest {
    @Test
    void recordingStateHashMatchesNativeAcrossLifecycleAndSleep() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0, -3, 0);
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef staticDef = b3DefaultBodyDef();
            staticDef.position = new b3Pos(-2, 1, 4);
            b3CreateBody(world, staticDef);
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(1, 2, 3);
            dynamicDef.rotation = b3MakeQuatFromAxisAngle(new b3Vec3(0, 0, 1), .25f);
            dynamicDef.linearVelocity = new b3Vec3(2, -1, .5f);
            dynamicDef.angularVelocity = new b3Vec3(.1f, .2f, .3f);
            b3BodyId body = b3CreateBody(world, dynamicDef);
            print(lines, "initial", world);
            b3World_Step(world, 1f / 60f, 2);
            print(lines, "step", world);
            b3Body_SetAwake(body, false);
            print(lines, "sleep", world);
            b3DestroyBody(body);
            print(lines, "destroy", world);
            b3BodyDef reuseDef = b3DefaultBodyDef();
            reuseDef.type = b3_dynamicBody;
            reuseDef.position = new b3Pos(9, 8, 7);
            reuseDef.isAwake = false;
            b3CreateBody(world, reuseDef);
            print(lines, "reuse", world);
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void print(List<String> lines, String label, b3WorldId world) {
        lines.add(String.format(Locale.ROOT, "%s %016x", label, B3WorldPort.getWorldStateHashForTest(world)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_world_state_hash_probe");
        Files.createDirectories(out);
        NativeProbe.compile(root, "box3d_world_state_hash_probe.c", exe);
        Process p = new ProcessBuilder(exe.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), text);
        return text;
    }
}
