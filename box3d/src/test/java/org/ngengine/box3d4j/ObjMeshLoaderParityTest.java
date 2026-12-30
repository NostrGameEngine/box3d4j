package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import org.ngengine.box3d4j.samples.ObjMeshLoader;
import org.junit.jupiter.api.Test;

final class ObjMeshLoaderParityTest {
    @Test
    void bundledObjMeshesMatchTinyObjLoaderEarcutOutput() throws Exception {
        String[] resources = {
                "meshes/building.obj",
                "meshes/collision_mesh_01.obj",
                "meshes/conveyor.obj",
                "meshes/single_triangle.obj",
                "meshes/stairs.obj",
                "meshes/test_map01.obj",
                "meshes/voxel_mesh_01.obj",
                "meshes/voxel_mesh_02.obj",
                "meshes/voxel_mesh_03.obj",
                "meshes/voxel_mesh_04.obj"
        };
        for (String resource : resources) {
            ObjMeshLoader.TempMesh mesh = ObjMeshLoader.load(resource, 1.0f, false);
            assertEquals(nativeLine(resource), javaLine(mesh), resource);
        }
    }

    private static String javaLine(ObjMeshLoader.TempMesh mesh) {
        long vertexHash = 1469598103934665603L;
        for (b3Vec3 vertex : mesh.vertices) {
            vertexHash = word(vertexHash, Float.floatToRawIntBits(vertex.x));
            vertexHash = word(vertexHash, Float.floatToRawIntBits(vertex.y));
            vertexHash = word(vertexHash, Float.floatToRawIntBits(vertex.z));
        }
        long indexHash = 1469598103934665603L;
        for (int index : mesh.indices) {
            indexHash = word(indexHash, index);
        }
        long materialHash = 1469598103934665603L;
        for (byte material : mesh.materialIndices) {
            materialHash = octet(materialHash, material);
        }
        return String.format(Locale.ROOT, "obj %d %d %016x %016x %016x",
                mesh.vertices.length, mesh.indices.length / 3, vertexHash, indexHash, materialHash);
    }

    private static long word(long hash, int value) {
        for (int i = 0; i < 4; ++i) {
            hash = octet(hash, value >>> (8 * i));
        }
        return hash;
    }

    private static long octet(long hash, int value) {
        return (hash ^ (value & 0xFFL)) * 1099511628211L;
    }

    private static String nativeLine(String resource) throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_obj_mesh_probe");
        Files.createDirectories(output);
        Process process = new ProcessBuilder("clang++", "-std=c++17", "-O2",
                "-ffp-contract=off",
                "-I" + root.resolve("vendor/box3d/samples"),
                root.resolve("tools/parity/box3d_obj_mesh_probe.cpp").toString(),
                "-o", executable.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
        process = new ProcessBuilder(executable.toString(),
                root.resolve("vendor/box3d/data").resolve(resource).toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }
}
