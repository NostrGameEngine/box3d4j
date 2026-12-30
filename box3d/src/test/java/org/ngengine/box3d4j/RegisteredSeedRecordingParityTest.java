package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class RegisteredSeedRecordingParityTest {
    @Test
    void meshAndHeightFieldSeedsReplayInJavaAndNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_registered_seed_validator");
        Files.createDirectories(out);
        compile(root, exe);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3MeshData mesh = b3CreateBoxMesh(new b3Vec3(), new b3Vec3(1, 2, .5f), true);
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateMeshShape(body, b3DefaultShapeDef(), mesh, new b3Vec3(1.25f, .75f, 1.5f));
            recordAndValidate(root, exe, out.resolve("mesh-seed-java.b3r"), world);
        } finally {
            b3DestroyWorld(world);
            b3DestroyMesh(mesh);
        }
        world = b3CreateWorld(b3DefaultWorldDef());
        b3HeightFieldData heightField = b3CreateGrid(4, 5, new b3Vec3(1.25f, .75f, 1.5f), true);
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateHeightFieldShape(body, b3DefaultShapeDef(), heightField);
            recordAndValidate(root, exe, out.resolve("height-field-seed-java.b3r"), world);
        } finally {
            b3DestroyWorld(world);
            b3DestroyHeightField(heightField);
        }
        world = b3CreateWorld(b3DefaultWorldDef());
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(.5f, -.25f, .75f), 1.2f);
        sphere.material.friction = .29f;
        sphere.material.userMaterialId = 77;
        b3CompoundDef compoundDef = new b3CompoundDef();
        compoundDef.spheres = new b3CompoundSphereDef[] { sphere };
        compoundDef.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(compoundDef);
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateCompoundShape(body, b3DefaultShapeDef(), compound);
            recordAndValidate(root, exe, out.resolve("compound-seed-java.b3r"), world);
        } finally {
            b3DestroyWorld(world);
            b3DestroyCompound(compound);
        }
    }

    private static void recordAndValidate(Path root, Path exe, Path file, b3WorldId world) throws Exception {
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            b3World_Step(world, 1f / 60f, 2);
            b3World_StopRecording(world);
            byte[] bytes = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(bytes, bytes.length, 1));
            assertTrue(b3SaveRecordingToFile(recording, file.toString()));
            Process p = new ProcessBuilder(exe.toString(), "validate", file.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String result = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), result);
            assertEquals("1", result);
        } finally {
            b3DestroyRecording(recording);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        NativeProbe.compile(root, "box3d_hull_seed_recording_probe.c", exe);
    }
}
