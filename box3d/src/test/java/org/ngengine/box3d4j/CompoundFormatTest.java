package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_COMPOUND_VERSION;
import static org.ngengine.box3d4j.B3.b3ConvertBytesToCompound;
import static org.ngengine.box3d4j.B3.b3ConvertCompoundToBytes;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetCompoundChild;
import static org.ngengine.box3d4j.B3.b3GetCompoundMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3QueryCompound;
import static org.ngengine.box3d4j.B3.b3Shape_GetCompound;
import static org.ngengine.box3d4j.B3.b3ValidateCompound;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

final class CompoundFormatTest {
    @Test
    void nativeBlobsMatchAllChildKindsSharedGeometryAnd256MaterialMaps() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("compound-format.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(24, fixture.getInt());
        for (int sample = 0; sample < 24; sample++) {
            assertEquals(sample, fixture.getInt());
            byte[] expected = new byte[fixture.getInt()];
            fixture.get(expected);
            b3CompoundData compound = create(sample);
            try {
                assertEquals(B3_COMPOUND_VERSION, compound.version);
                assertEquals(expected.length, compound.byteCount);
                assertArrayEquals(expected, B3CompoundPort.serialize(compound),
                        "default serializer sample=" + sample);
                assertArrayEquals(expected, B3CompoundFormat.write(compound), "sample=" + sample);
                assertArrayEquals(expected, B3CompoundFormat.write(compound), "repeated sample=" + sample);
                b3CompoundData validated = b3ValidateCompound(expected, expected.length);
                assertNotNull(validated, "validated native sample=" + sample);
                assertArrayEquals(expected, B3CompoundFormat.write(validated));
                if (sample == 0) {
                    b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
                    try {
                        b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
                        b3ShapeId shape = b3CreateBakedCompoundShape(body, b3DefaultShapeDef(), validated);
                        assertSame(validated, b3Shape_GetCompound(shape));
                    } finally {
                        b3DestroyWorld(world);
                    }
                }
                b3CompoundData restored = b3ConvertBytesToCompound(expected, expected.length);
                assertNotNull(restored, "native sample=" + sample);
                assertArrayEquals(expected, B3CompoundPort.serialize(restored));
                assertEquals(compound.nodeCount, restored.nodeCount);
                assertEquals(compound.treeHeight, restored.treeHeight);
                int[] visits = { 0 };
                b3QueryCompound(restored, restored.bounds,
                        (b3CompoundData shape, int index, Object context) -> {
                            assertEquals(restored, shape);
                            visits[0]++;
                            return true;
                        }, null);
                assertEquals(restored.capsuleCount + restored.hullCount + restored.meshCount
                        + restored.sphereCount, visits[0]);
                assertArrayEquals(expected, b3ConvertCompoundToBytes(restored));
                assertThrows(IllegalArgumentException.class, () -> B3CompoundPort.serialize(restored));
                if (sample == 3) {
                    assertEquals(256, compound.meshes[0].materialIndices.length);
                    assertEquals(255, compound.meshes[0].materialIndices[255]);
                    b3CompoundMesh mesh = b3GetCompoundMesh(compound, 0);
                    assertEquals(256, mesh.materialCount);
                    assertEquals(256, mesh.materialIndices.length);
                    b3ChildShape child = b3GetCompoundChild(compound, 0);
                    assertEquals(256, child.materialCount);
                    assertEquals(255, child.materialIndices[255]);
                    mesh.materialIndices[255] = child.materialIndices[255] = 0;
                    assertEquals(255, compound.meshes[0].materialIndices[255]);
                }
            } finally {
                b3DestroyCompound(compound);
            }
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void materialMapsRejectTruncationAndReferencesOutsideTheSharedTable() {
        b3CompoundData compound = create(3);
        try {
            int[] map = compound.meshes[0].materialIndices;
            compound.meshes[0].materialIndices = new int[255];
            assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.write(compound));
            compound.meshes[0].materialIndices = map;
            map[255] = compound.materialCount;
            assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.write(compound));
        } finally {
            b3DestroyCompound(compound);
        }
    }

    @Test
    void currentReaderRejectsInvalidCountsMapsSharedReferencesAndTreeTopology() {
        byte[] blob = B3CompoundFormat.write(create(3));
        assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.read(null));
        assertNull(b3ValidateCompound(null, 0));
        assertNull(b3ValidateCompound(blob, 32));
        assertNull(b3ValidateCompound(blob, blob.length + 1));
        assertThrows(IllegalArgumentException.class,
                () -> B3CompoundFormat.read(java.util.Arrays.copyOf(blob, 32)));
        assertInvalid(blob, 8, blob.length - 1);
        assertInvalid(blob, 44, Integer.MAX_VALUE);
        assertInvalid(blob, 52, 65536);
        assertInvalid(blob, 60, -1);
        ByteBuffer bytes = ByteBuffer.wrap(blob).order(ByteOrder.LITTLE_ENDIAN);
        int nodeOffset = bytes.getInt(40);
        int meshOffset = bytes.getInt(76);
        int mapOffset = bytes.getInt(meshOffset + 44);
        assertInvalid(blob, nodeOffset + 24, 0);
        assertInvalid(blob, meshOffset + 40, blob.length - 8);
        assertInvalid(blob, meshOffset + 44, -2);
        assertInvalid(blob, meshOffset + 48, 257);
        assertInvalid(blob, 84, 0);
        byte[] invalid = blob.clone();
        ByteBuffer.wrap(invalid).order(ByteOrder.LITTLE_ENDIAN).putShort(mapOffset, (short) 65535);
        assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.read(invalid));
        assertNull(b3ValidateCompound(invalid, invalid.length));
        assertNull(b3ConvertBytesToCompound(invalid, invalid.length));
        byte[] badVersion = blob.clone();
        badVersion[0] ^= 1;
        assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.read(badVersion));
    }

    @Test
    void currentReaderKeepsSharedGeometryIdentityAndOwnsTheInputBytes() {
        byte[] blob = B3CompoundFormat.write(create(5));
        byte[] expected = blob.clone();
        b3CompoundData compound = B3CompoundFormat.read(blob);
        assertSame(compound.hulls[0].hull, compound.hulls[2].hull);
        assertNotSame(compound.hulls[0].hull, compound.hulls[1].hull);
        assertSame(compound.meshes[0].meshData, compound.meshes[1].meshData);
        java.util.Arrays.fill(blob, (byte) 0);
        assertArrayEquals(expected, B3CompoundFormat.write(compound));
    }

    private static void assertInvalid(byte[] source, int offset, int value) {
        byte[] invalid = source.clone();
        ByteBuffer.wrap(invalid).order(ByteOrder.LITTLE_ENDIAN).putInt(offset, value);
        assertThrows(IllegalArgumentException.class, () -> B3CompoundFormat.read(invalid));
        assertNull(b3ValidateCompound(invalid, invalid.length));
    }

    private static b3SurfaceMaterial material(int id) {
        b3SurfaceMaterial material = new b3SurfaceMaterial();
        material.friction = .25f + .125f * (id % 5);
        material.restitution = .125f * (id % 3);
        material.rollingResistance = .0625f * (id % 7);
        material.tangentVelocity = new b3Vec3(.25f * (id % 3), 0, -.125f * (id % 5));
        material.userMaterialId = 0x0102030400000000L + id % 17;
        material.customColor = id % 11;
        return material;
    }

    private static b3CompoundData create(int sample) {
        int kind = sample % 6;
        b3CompoundDef definition = new b3CompoundDef();
        definition.capsuleCount = kind == 0 ? sample % 7 + 1 : kind >= 4 ? 2 : 0;
        definition.hullCount = kind == 2 ? sample % 5 + 1 : kind >= 4 ? 3 : 0;
        definition.meshCount = kind == 3 ? 1 : kind == 5 ? 2 : 0;
        definition.sphereCount = kind == 1 ? sample % 7 + 1 : kind >= 4 ? 3 : 0;
        definition.capsules = new b3CompoundCapsuleDef[definition.capsuleCount];
        definition.hulls = new b3CompoundHullDef[definition.hullCount];
        definition.meshes = new b3CompoundMeshDef[definition.meshCount];
        definition.spheres = new b3CompoundSphereDef[definition.sphereCount];
        b3BoxHull first = b3MakeBoxHull(1, .5f, .75f);
        b3BoxHull second = b3MakeBoxHull(.5f, 1, .5f);
        int materialCount = sample == 3 ? 256 : 5 + sample % 9;
        b3MeshDef meshDefinition = new b3MeshDef();
        meshDefinition.vertices = new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0),
                new b3Vec3(0, 0, 1), new b3Vec3(1, 0, 1) };
        meshDefinition.vertexCount = 4;
        meshDefinition.indices = new int[] { 0, 2, 1, 1, 2, 3 };
        meshDefinition.triangleCount = 2;
        meshDefinition.materialIndices = new byte[] { 0, (byte) (materialCount - 1) };
        meshDefinition.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(meshDefinition, null, 0);
        b3SurfaceMaterial[] materials = new b3SurfaceMaterial[materialCount];
        for (int i = 0; i < materialCount; i++) {
            materials[i] = material(i);
        }
        try {
            for (int i = 0; i < definition.capsuleCount; i++) {
                b3CompoundCapsuleDef capsule = new b3CompoundCapsuleDef();
                capsule.capsule = new b3Capsule(new b3Vec3(.75f * i, 0, 0),
                        new b3Vec3(.75f * i, 1 + .25f * (i % 2), 0), .2f);
                capsule.material = material(i % 3);
                definition.capsules[i] = capsule;
            }
            for (int i = 0; i < definition.hullCount; i++) {
                b3CompoundHullDef hull = new b3CompoundHullDef();
                hull.hull = (i & 1) != 0 ? second.base : first.base;
                hull.transform = new b3Transform(new b3Vec3(.25f * i, 0, .125f * sample),
                        b3MakeQuatFromAxisAngle(b3Vec3_axisY, .125f * i));
                hull.material = material(i % 3);
                definition.hulls[i] = hull;
            }
            for (int i = 0; i < definition.meshCount; i++) {
                b3CompoundMeshDef instance = new b3CompoundMeshDef();
                instance.meshData = mesh;
                instance.transform = new b3Transform(new b3Vec3(2f * i, .5f, -1),
                        b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .25f * i));
                instance.scale = (i & 1) != 0 ? new b3Vec3(-1, 1.5f, .5f) : new b3Vec3(1, 1, 1);
                instance.materials = materials;
                instance.materialCount = materialCount;
                definition.meshes[i] = instance;
            }
            for (int i = 0; i < definition.sphereCount; i++) {
                b3CompoundSphereDef sphere = new b3CompoundSphereDef();
                sphere.sphere = new b3Sphere(new b3Vec3(.5f * i, 2 + .125f * sample, 1), .25f + .0625f * i);
                sphere.material = material(i % 3);
                definition.spheres[i] = sphere;
            }
            return b3CreateCompound(definition);
        } finally {
            b3DestroyMesh(mesh);
        }
    }
}
