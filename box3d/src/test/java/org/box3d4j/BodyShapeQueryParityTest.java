package org.box3d4j;

import static org.box3d4j.B3.b3Body_CastRay;
import static org.box3d4j.B3.b3Body_CastShape;
import static org.box3d4j.B3.b3Body_CollideMover;
import static org.box3d4j.B3.b3Body_GetClosestPoint;
import static org.box3d4j.B3.b3Body_GetTransform;
import static org.box3d4j.B3.b3Body_OverlapShape;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Shape_GetAABB;
import static org.box3d4j.B3.b3Shape_GetClosestPoint;
import static org.box3d4j.B3.b3Shape_GetMesh;
import static org.box3d4j.B3.b3Shape_GetType;
import static org.box3d4j.B3.b3Shape_RayCast;
import static org.box3d4j.B3.b3Shape_SetHull;
import static org.box3d4j.B3.b3Shape_SetMesh;
import static org.box3d4j.B3.b3Vec3_axisZ;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class BodyShapeQueryParityTest {
    @Test
    void directBodyAndShapeQueriesAndGeometryReplacementMatchNative() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        b3MeshData mesh = null;
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(3.0f, -2.0f, 1.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.userMaterialId = 11;
            b3ShapeId sphereId = b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(new b3Vec3(-1.0f, 0.0f, 0.0f), 0.5f));
            shapeDef.baseMaterial.userMaterialId = 22;
            b3CreateCapsuleShape(body, shapeDef,
                    new b3Capsule(new b3Vec3(1.0f, -0.5f, 0.0f), new b3Vec3(1.0f, 0.5f, 0.0f), 0.25f));
            shapeDef.baseMaterial.userMaterialId = 33;
            b3BoxHull box = b3MakeBoxHull(0.4f, 0.3f, 0.2f);
            b3CreateHullShape(body, shapeDef, box.base);

            b3Vec3 closest = new b3Vec3();
            float distance = b3Body_GetClosestPoint(body, closest, new b3Vec3(6.0f, -2.0f, 1.0f));
            lines.add("body-closest " + hex(distance) + vec(closest));
            b3Pos rayOrigin = new b3Pos(-2.0f, -2.0f, 1.0f);
            b3Vec3 rayTranslation = new b3Vec3(10.0f, 0.0f, 0.0f);
            b3QueryFilter filter = b3DefaultQueryFilter();
            b3WorldTransform transform = b3Body_GetTransform(body);
            lines.add(cast("body-ray",
                    b3Body_CastRay(body, rayOrigin, rayTranslation, filter, 1.0f, transform)));
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.2f);
            lines.add(cast("body-shape", b3Body_CastShape(body, rayOrigin, proxy, rayTranslation,
                    filter, 1.0f, true, transform)));
            lines.add("body-overlap "
                    + (b3Body_OverlapShape(body, bodyDef.position, proxy, filter, transform) ? 1 : 0));
            b3Capsule mover = new b3Capsule(new b3Vec3(-1.0f, 0.0f, -0.25f),
                    new b3Vec3(-1.0f, 0.0f, 0.25f), 0.4f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[8];
            int planeCount = b3Body_CollideMover(body, planes, planes.length, bodyDef.position, mover, filter,
                    transform);
            StringBuilder planeLine = new StringBuilder("body-planes " + planeCount);
            for (int i = 0; i < planeCount; ++i) {
                planeLine.append(String.format(Locale.ROOT, " %d %d", planes[i].shapeId.index1,
                        planes[i].shapeId.generation));
                planeLine.append(vec(planes[i].result.plane.normal)).append(' ')
                        .append(hex(planes[i].result.plane.offset));
                planeLine.append(vec(planes[i].result.point));
            }
            lines.add(planeLine.toString());

            b3WorldCastOutput shapeRay = b3Shape_RayCast(sphereId, rayOrigin, rayTranslation);
            lines.add(String.format(Locale.ROOT, "shape-ray %d %s %d %d %d %d%s%s", shapeRay.hit ? 1 : 0,
                    hex(shapeRay.fraction), shapeRay.iterations, shapeRay.triangleIndex, shapeRay.childIndex,
                    shapeRay.materialIndex, vec(shapeRay.point), vec(shapeRay.normal)));
            lines.add(
                    "shape-closest" + vec(b3Shape_GetClosestPoint(sphereId, new b3Vec3(6.0f, -2.0f, 1.0f))));
            b3Shape_SetHull(sphereId, box.base);
            lines.add("set-hull " + b3Shape_GetType(sphereId) + aabb(b3Shape_GetAABB(sphereId)));
            mesh = b3CreateGridMesh(2, 2, 1.0f, 1, true);
            b3Shape_SetMesh(sphereId, mesh, new b3Vec3(2.0f, 1.0f, 0.5f));
            b3Mesh meshView = b3Shape_GetMesh(sphereId);
            lines.add("set-mesh " + b3Shape_GetType(sphereId) + " " + meshView.data.triangleCount
                    + vec(meshView.scale) + aabb(b3Shape_GetAABB(sphereId)));
        } finally {
            b3DestroyWorld(world);
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
        }
        assertEquals(probe(), String.join("\n", lines));
    }

    private static String cast(String label, b3BodyCastResult result) {
        return String.format(Locale.ROOT, "%s %d %d %d %s %d %d %d%s%s", label, result.shapeId.index1,
                result.shapeId.generation, result.hit ? 1 : 0, hex(result.fraction), result.triangleIndex,
                result.userMaterialId, result.iterations, vec(result.point), vec(result.normal));
    }

    private static String vec(b3Vec3 value) {
        return String.format(Locale.ROOT, " %s %s %s", hex(value.x), hex(value.y), hex(value.z));
    }

    private static String aabb(b3AABB value) {
        return vec(value.lowerBound) + vec(value.upperBound);
    }

    private static String hex(float value) {
        return String.format(Locale.ROOT, "%08x", Float.floatToRawIntBits(value));
    }

    private static String probe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path executable = out.resolve("box3d_body_shape_query_probe");
        Files.createDirectories(out);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_body_shape_query_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), output);
        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), output);
        return output;
    }
}
