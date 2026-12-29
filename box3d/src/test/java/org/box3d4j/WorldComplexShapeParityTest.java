package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCompound;
import static org.box3d4j.B3.b3CreateCompoundShape;
import static org.box3d4j.B3.b3CreateGrid;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHeightFieldShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyCompound;
import static org.box3d4j.B3.b3DestroyHeightField;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Shape_GetAABB;
import static org.box3d4j.B3.b3Shape_GetHeightField;
import static org.box3d4j.B3.b3Shape_GetMesh;
import static org.box3d4j.B3.b3Shape_GetMeshMaterialCount;
import static org.box3d4j.B3.b3Shape_GetMeshSurfaceMaterial;
import static org.box3d4j.B3.b3Shape_GetType;
import static org.box3d4j.B3.b3World_CastRayClosest;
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

final class WorldComplexShapeParityTest {
    @Test
    void meshHeightAndCompoundBindingsAndQueriesMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(wd);
        b3MeshData mesh = null;
        b3HeightFieldData height = null;
        b3CompoundData compound = null;
        try {
            b3SurfaceMaterial[] materials = { b3DefaultSurfaceMaterial(), b3DefaultSurfaceMaterial() };
            materials[0].userMaterialId = 101;
            materials[1].userMaterialId = 202;
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.materials = materials;
            sd.materialCount = 2;
            b3BodyDef bd = b3DefaultBodyDef();
            bd.position = new b3Pos(-10, 0, 0);
            b3BodyId body = b3CreateBody(world, bd);
            mesh = b3CreateGridMesh(2, 2, 2, 2, true);
            b3ShapeId meshShape = b3CreateMeshShape(body, sd, mesh, new b3Vec3(1.5f, 1, .5f));
            bd.position = new b3Pos();
            body = b3CreateBody(world, bd);
            sd = b3DefaultShapeDef();
            sd.baseMaterial.userMaterialId = 303;
            height = b3CreateGrid(3, 3, new b3Vec3(2, 1, 2), false);
            b3ShapeId heightShape = b3CreateHeightFieldShape(body, sd, height);
            b3SurfaceMaterial cm = b3DefaultSurfaceMaterial();
            cm.userMaterialId = 404;
            b3CompoundSphereDef sphere = new b3CompoundSphereDef();
            sphere.sphere = new b3Sphere(new b3Vec3(), 1);
            sphere.material = cm;
            b3CompoundDef cd = new b3CompoundDef();
            cd.spheres = new b3CompoundSphereDef[] { sphere };
            cd.sphereCount = 1;
            compound = b3CreateCompound(cd);
            bd.position = new b3Pos(10, 0, 0);
            body = b3CreateBody(world, bd);
            sd = b3DefaultShapeDef();
            b3ShapeId compoundShape = b3CreateCompoundShape(body, sd, compound);
            b3Mesh bound = b3Shape_GetMesh(meshShape);
            lines.add(f("ids %d %d %d types %d %d %d mats %d %d %d mesh %d %08x %08x %08x height %d",
                    meshShape.index1, heightShape.index1, compoundShape.index1, b3Shape_GetType(meshShape),
                    b3Shape_GetType(heightShape), b3Shape_GetType(compoundShape),
                    b3Shape_GetMeshMaterialCount(meshShape),
                    b3Shape_GetMeshSurfaceMaterial(meshShape, 0).userMaterialId,
                    b3Shape_GetMeshSurfaceMaterial(meshShape, 1).userMaterialId, bound.data == mesh ? 1 : 0,
                    b(bound.scale.x), b(bound.scale.y), b(bound.scale.z),
                    b3Shape_GetHeightField(heightShape) == height ? 1 : 0));
            a(lines, "mesh-aabb", b3Shape_GetAABB(meshShape));
            a(lines, "height-aabb", b3Shape_GetAABB(heightShape));
            a(lines, "compound-aabb", b3Shape_GetAABB(compoundShape));
            b3QueryFilter q = b3DefaultQueryFilter();
            r(lines, "mesh-ray",
                    b3World_CastRayClosest(world, new b3Pos(-10, 5, 0), new b3Vec3(0, -10, 0), q));
            r(lines, "height-ray",
                    b3World_CastRayClosest(world, new b3Pos(0, 5, 0), new b3Vec3(0, -10, 0), q));
            r(lines, "compound-ray",
                    b3World_CastRayClosest(world, new b3Pos(5, 0, 0), new b3Vec3(10, 0, 0), q));
            assertEquals(probe(), String.join("\n", lines));
        } finally {
            b3DestroyWorld(world);
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
            if (height != null) {
                b3DestroyHeightField(height);
            }
            if (compound != null) {
                b3DestroyCompound(compound);
            }
        }
    }

    private static int b(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static void a(List<String> l, String n, b3AABB a) {
        l.add(f("%s %08x %08x %08x %08x %08x %08x", n, b(a.lowerBound.x), b(a.lowerBound.y),
                b(a.lowerBound.z), b(a.upperBound.x), b(a.upperBound.y), b(a.upperBound.z)));
    }

    private static void r(List<String> l, String n, b3RayResult r) {
        l.add(f("%s %d %d %08x %08x %08x %08x %08x %08x %08x %d %d %d", n, r.hit ? 1 : 0, r.shapeId.index1,
                b(r.fraction), b(r.point.x), b(r.point.y), b(r.point.z), b(r.normal.x), b(r.normal.y),
                b(r.normal.z), r.userMaterialId, r.triangleIndex, r.childIndex));
    }

    private static String probe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_world_complex_shape_probe");
        Files.createDirectories(out);
        List<String> c = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(root.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(root.resolve("tools/parity/box3d_world_complex_shape_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(c).directory(root.toFile()).redirectErrorStream(true).start();
        String z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), z);
        p = new ProcessBuilder(exe.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), z);
        return z;
    }
}
