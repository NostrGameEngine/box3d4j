package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetShapeCount;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCone;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Hash64NonZero;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3SerializeHull;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;

/**
 * Geometry-family and voxel regressions translated from upstream test_hash.c.
 */
final class GeometryHashTest {
    @Test
    void HashBoxHulls() {
        Probe probe = new Probe();
        for (int i = 0; i < 16; i++) {
            for (int j = 0; j < 16; j++) {
                for (int k = 0; k < 16; k++) {
                    b3HullData hull = b3MakeBoxHull(.5f + .25f * i, .5f + .25f * j, .5f + .25f * k).base;
                    probe.add(hull.hash, b3SerializeHull(hull, false));
                }
            }
        }
        assertEquals(4096, probe.blobs.size());
    }

    @Test
    void HashTransformedBoxHulls() {
        Probe probe = new Probe();
        for (int i = 0; i < 12; i++) {
            for (int j = 0; j < 12; j++) {
                b3Vec3 axis = b3Normalize(new b3Vec3(1, .5f + .1f * j, .25f));
                b3Transform transform = new b3Transform(new b3Vec3(.125f * i, -.25f * j, .5f * (i + j)),
                        b3MakeQuatFromAxisAngle(axis, .05f * (i * 12 + j)));
                b3HullData hull = b3MakeTransformedBoxHull(1, 2, 3, transform).base;
                probe.add(hull.hash, b3SerializeHull(hull, false));
            }
        }
        assertEquals(144, probe.blobs.size());
    }

    @Test
    void HashProceduralHulls() {
        Probe probe = new Probe();
        for (int sides = 3; sides <= 18; sides++) {
            for (int r = 1; r <= 5; r++) {
                for (int h = 1; h <= 4; h++) {
                    b3HullData cylinder = b3CreateCylinder(.5f * h, .25f * r, 0, sides);
                    if (cylinder != null) {
                        probe.add(cylinder.hash, b3SerializeHull(cylinder, false));
                    }
                    if (sides >= 4) {
                        b3HullData cone = b3CreateCone(.5f * h, .25f * r, .1f * r, sides);
                        if (cone != null) {
                            probe.add(cone.hash, b3SerializeHull(cone, false));
                        }
                    }
                }
            }
        }
        assertTrue(probe.blobs.size() > 0);
    }

    @Test
    void HashHeightFields() {
        Probe probe = new Probe();
        for (int rows = 2; rows <= 14; rows++) {
            for (int cols = 2; cols <= 14; cols++) {
                b3HeightFieldData grid = b3CreateGrid(rows, cols, b3Vec3_one, false);
                probe.add(grid.hash, B3HeightFieldPort.serialize(grid, false));
                b3HeightFieldData wave = b3CreateWave(rows, cols, b3Vec3_one, .25f * rows, .125f * cols,
                        false);
                probe.add(wave.hash, B3HeightFieldPort.serialize(wave, false));
            }
        }
        assertTrue(probe.blobs.size() > 0);
    }

    @Test
    void HashMeshes() {
        Probe probe = new Probe();
        for (int x = 2; x <= 10; x++) {
            for (int z = 2; z <= 10; z++) {
                b3MeshData grid = b3CreateGridMesh(x, z, 1, 1, false);
                probe.add(grid.hash, B3MeshPort.serialize(grid, false));
            }
        }
        for (int radial = 3; radial <= 12; radial++) {
            for (int tubular = 3; tubular <= 12; tubular++) {
                b3MeshData torus = b3CreateTorusMesh(radial, tubular, 1, .25f);
                probe.add(torus.hash, B3MeshPort.serialize(torus, false));
            }
        }
        assertTrue(probe.blobs.size() > 0);
    }

    @Test
    void HashVoxelDispersion() {
        Set<Integer> lowBits = new HashSet<>();
        for (int i = 0; i < 3000; i++) {
            lowBits.add((int) (voxel(i).hash & 8191));
        }
        assertTrue(lowBits.size() > 1500, "regular grid offsets must reach the low hash bits");
    }

    @Test
    void HashVoxelHullDatabase() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shape = b3DefaultShapeDef();
            for (int i = 0; i < 3000; i++) {
                assertTrue(b3Shape_IsValid(b3CreateHullShape(body, shape, voxel(i))));
            }
            assertEquals(3000, B3WorldPort.getHullDatabaseSizeForTest(world));
            for (int i = 0; i < 3000; i++) {
                b3CreateHullShape(body, shape, voxel(i));
            }
            assertEquals(3000, B3WorldPort.getHullDatabaseSizeForTest(world));
            assertEquals(6000, b3Body_GetShapeCount(body));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void HashStability() {
        b3HullData a = b3MakeBoxHull(1, 2, 3).base;
        b3HullData b = b3MakeBoxHull(1, 2, 3).base;
        assertEquals(a.hash, b.hash);
        a = b3CreateCylinder(1, .5f, 0, 12);
        b = b3CreateCylinder(1, .5f, 0, 12);
        assertEquals(a.hash, b.hash);
        assertArrayEquals(b3SerializeHull(a, false), b3SerializeHull(b, false));
        assertEquals(1, b3Hash64NonZero(null, 0));
    }

    private static b3HullData voxel(int i) {
        float cell = .25f;
        return b3MakeOffsetBoxHull(.5f * cell, .5f * cell, .5f * cell,
                new b3Vec3((i % 15) * cell, ((i / 15) % 20) * cell, (i / 300) * cell)).base;
    }

    private static final class Probe {
        final Map<Long, byte[]> blobs = new HashMap<>();

        void add(long hash, byte[] bytes) {
            assertNotEquals(0, hash);
            byte[] previous = blobs.putIfAbsent(hash, bytes);
            if (previous != null) {
                assertTrue(Arrays.equals(previous, bytes), "distinct geometry content collided");
            }
        }
    }
}
