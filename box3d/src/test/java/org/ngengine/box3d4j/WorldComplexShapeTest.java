package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetShapeCount;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Shape_GetMesh;
import static org.ngengine.box3d4j.B3.b3Shape_GetMeshMaterialCount;
import static org.ngengine.box3d4j.B3.b3Shape_GetMeshSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3Shape_SetMeshMaterial;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class WorldComplexShapeTest {
    @Test
    void heightAndCompoundRequireStaticBodiesWhileMeshesMayBeKinematic() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3HeightFieldData height = b3CreateGrid(3, 3, new b3Vec3(1, 1, 1), false);
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(), 1);
        b3CompoundDef compoundDef = new b3CompoundDef();
        compoundDef.spheres = new b3CompoundSphereDef[] { sphere };
        compoundDef.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(compoundDef);
        b3MeshData mesh = b3CreateGridMesh(2, 2, 1, 1, true);
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, def);
            assertEquals(0, b3CreateHeightFieldShape(body, b3DefaultShapeDef(), height).index1);
            assertEquals(0, b3CreateCompoundShape(body, b3DefaultShapeDef(), compound).index1);
            assertTrue(b3CreateMeshShape(body, b3DefaultShapeDef(), mesh, new b3Vec3(1, 1, 1)).index1 > 0);
            assertEquals(1, b3Body_GetShapeCount(body));
        } finally {
            b3DestroyWorld(world);
            b3DestroyHeightField(height);
            b3DestroyCompound(compound);
            b3DestroyMesh(mesh);
        }
    }

    @Test
    void worldShapeOwnsMaterialArrayButBorrowsLargeGeometry() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3MeshData mesh = b3CreateGridMesh(2, 2, 1, 2, true);
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3SurfaceMaterial first = b3DefaultSurfaceMaterial();
            b3SurfaceMaterial second = b3DefaultSurfaceMaterial();
            first.userMaterialId = 10;
            second.userMaterialId = 20;
            b3ShapeDef def = b3DefaultShapeDef();
            def.materials = new b3SurfaceMaterial[] { first, second };
            def.materialCount = 2;
            b3ShapeId shape = b3CreateMeshShape(body, def, mesh, new b3Vec3(2, 1, .5f));
            first.userMaterialId = 99;
            def.materials[1].userMaterialId = 99;
            assertSame(mesh, b3Shape_GetMesh(shape).data);
            assertEquals(10, b3Shape_GetMeshSurfaceMaterial(shape, 0).userMaterialId);
            assertEquals(20, b3Shape_GetMeshSurfaceMaterial(shape, 1).userMaterialId);
            b3SurfaceMaterial replacement = b3DefaultSurfaceMaterial();
            replacement.userMaterialId = 77;
            b3Shape_SetMeshMaterial(shape, replacement, 1);
            assertEquals(77, b3Shape_GetMeshSurfaceMaterial(shape, 1).userMaterialId);
            assertEquals(2, b3Shape_GetMeshMaterialCount(shape));
        } finally {
            b3DestroyWorld(world);
            b3DestroyMesh(mesh);
        }
    }
}
