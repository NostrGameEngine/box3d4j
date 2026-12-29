package org.box3d4j;

import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class SolverSetParityTest {
    @Test
    void sleepingSetAllocationMergeWakeAndReuseMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = sleepingBody(world, 0.0f);
            b3BodyId b = sleepingBody(world, 1.0f);
            print(lines, "initial", world, a, b, null);

            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = a;
            jointDef.base.bodyIdB = b;
            jointDef.length = 1.0f;
            b3JointId joint = b3CreateDistanceJoint(world, jointDef);
            print(lines, "merged", world, a, b, joint);

            b3Body_SetAwake(a, true);
            print(lines, "awake", world, a, b, joint);

            b3Body_SetAwake(b, false);
            print(lines, "sleep", world, a, b, joint);
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static b3BodyId sleepingBody(b3WorldId world, float x) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        def.position = new b3Pos(x, 0.0f, 0.0f);
        def.isAwake = false;
        return b3CreateBody(world, def);
    }

    private static void print(List<String> lines, String label, b3WorldId world,
            b3BodyId a, b3BodyId b, b3JointId joint) {
        int jointSet = joint == null ? -1 : B3WorldPort.getJointSolverSetForTest(joint);
        lines.add(String.format("%s %d %d %d %d", label,
                B3WorldPort.getBodySolverSetForTest(a),
                B3WorldPort.getBodySolverSetForTest(b), jointSet,
                B3WorldPort.getSolverSetCountForTest(world)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_solver_set_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList(
                "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_solver_set_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String outputText = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), outputText);

        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        outputText = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), outputText);
        return outputText;
    }
}
