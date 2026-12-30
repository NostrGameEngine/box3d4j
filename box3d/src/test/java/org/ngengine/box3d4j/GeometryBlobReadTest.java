package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CloneHull;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Hash64NonZero;
import static org.ngengine.box3d4j.B3.b3HashHullData;
import static org.ngengine.box3d4j.B3.b3IsValidHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3SerializeHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import java.util.function.Function;
import org.junit.jupiter.api.Test;

final class GeometryBlobReadTest {
    @Test
    void currentHullsAreClonedSharedAndReleasedByTheWorld() {
        byte[] blob = B3HullFormat.write(b3MakeBoxHull(1, 2, 3).base, false);
        b3HullData source = B3HullFormat.read(blob);
        assertTrue(b3IsValidHull(source));
        assertArrayEquals(blob, b3SerializeHull(b3CloneHull(source), false));
        b3WorldId world = B3.b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3HullData rejected = new b3HullData(source);
            rejected.version = 0;
            assertThrows(IllegalArgumentException.class,
                    () -> b3CreateHullShape(body, b3DefaultShapeDef(), rejected));
            assertEquals(0, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3CreateHullShape(body, b3DefaultShapeDef(), source);
            b3CreateHullShape(body, b3DefaultShapeDef(), B3HullFormat.read(blob));
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3DestroyBody(body);
            assertEquals(0, B3WorldPort.getHullDatabaseSizeForTest(world));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void allNativeHullBlobsRoundTripWithFullWidthHashesAndDerivedData() throws Exception {
        ByteBuffer fixture = fixture("hull-format.bin");
        assertEquals(20, fixture.getInt());
        for (int i = 0; i < 20; i++) {
            fixture.getInt();
            fixture.position(fixture.position() + 4 + 4 * fixture.getInt(fixture.position()));
            byte[] source = blob(fixture);
            byte[] original = source.clone();
            b3HullData hull = B3HullFormat.read(source);
            assertEquals(little(source).getLong(8), hull.hash);
            assertEquals(hull.hash, b3HashHullData(hull));
            assertArrayEquals(original, B3HullFormat.write(hull, false));
            b3HullData copy = new b3HullData(hull);
            assertArrayEquals(original, B3HullFormat.write(copy, false));
            assertEquals(hull.soaVertexOffset, copy.soaVertexOffset);
            assertEquals(hull.soaNormalOffset, copy.soaNormalOffset);
            assertEquals(hull.edgeCosineOffset, copy.edgeCosineOffset);
            Arrays.fill(source, (byte) 0);
            assertArrayEquals(original, B3HullFormat.write(hull, false));
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void allNativeMeshBlobsRoundTripWithFullWidthHashesAndBvhTopology() throws Exception {
        ByteBuffer fixture = fixture("mesh-format.bin");
        assertEquals(32, fixture.getInt());
        for (int i = 0; i < 32; i++) {
            fixture.position(fixture.position() + 12);
            byte[] source = blob(fixture);
            b3MeshData mesh = B3MeshFormat.read(source);
            assertEquals(little(source).getLong(8), mesh.hash);
            assertArrayEquals(source, B3MeshFormat.write(mesh, false), "mesh=" + i);
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void allNativeHeightFieldsRoundTripIncludingHolesAndWinding() throws Exception {
        ByteBuffer fixture = fixture("height-field-format.bin");
        assertEquals(20, fixture.getInt());
        for (int i = 0; i < 20; i++) {
            fixture.getInt();
            fixture.position(fixture.position() + 4 + 4 * fixture.getInt(fixture.position()));
            byte[] source = blob(fixture);
            b3HeightFieldData field = B3HeightFieldFormat.read(source);
            assertEquals(little(source).getLong(8), field.hash);
            assertArrayEquals(source, B3HeightFieldFormat.write(field, false));
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void malformedHashesSizesOffsetsCountsAndTopologyFailBeforeAllocationOrTraversal() {
        byte[] hull = B3HullFormat.write(b3MakeBoxHull(1, 2, 3).base, false);
        byte[] mesh = B3MeshFormat.write(b3CreateGridMesh(3, 2, .5f, 2, true), false);
        byte[] field = B3HeightFieldFormat.write(b3CreateGrid(3, 4, b3Vec3_one, false), false);
        checkEnvelope(hull, B3HullFormat::read);
        checkEnvelope(mesh, B3MeshFormat::read);
        checkEnvelope(field, B3HeightFieldFormat::read);
        assertInvalid(hull, 100, Integer.MAX_VALUE, B3HullFormat::read);
        assertInvalid(hull, 108, Integer.MAX_VALUE, B3HullFormat::read);
        byte[] cycle = hull.clone();
        int edgeOffset = little(cycle).getInt(116);
        cycle[edgeOffset] = 0;
        rehash(cycle);
        assertThrows(IllegalArgumentException.class, () -> B3HullFormat.read(cycle));
        assertInvalid(mesh, 60, Integer.MAX_VALUE, B3MeshFormat::read);
        int nodeOffset = little(mesh).getInt(56);
        assertInvalid(mesh, nodeOffset + 12, 0x7ffffffe, B3MeshFormat::read);
        int triangleOffset = little(mesh).getInt(72);
        assertInvalid(mesh, triangleOffset, little(mesh).getInt(68), B3MeshFormat::read);
        assertInvalid(field, 72, Integer.MAX_VALUE, B3HeightFieldFormat::read);
        assertInvalid(field, 84, field.length - 1, B3HeightFieldFormat::read);
        assertInvalid(field, 88, 3, B3HeightFieldFormat::read);
    }

    private static void checkEnvelope(byte[] source, Function<byte[], ?> reader) {
        assertThrows(IllegalArgumentException.class, () -> reader.apply(null));
        assertThrows(IllegalArgumentException.class, () -> reader.apply(Arrays.copyOf(source, 32)));
        byte[] corrupted = source.clone();
        corrupted[corrupted.length - 1] ^= 1;
        assertThrows(IllegalArgumentException.class, () -> reader.apply(corrupted));
        byte[] version = source.clone();
        little(version).putLong(0, 0);
        assertThrows(IllegalArgumentException.class, () -> reader.apply(version));
        assertThrows(IllegalArgumentException.class,
                () -> reader.apply(Arrays.copyOf(source, source.length - 1)));
    }

    private static void assertInvalid(byte[] source, int offset, int value, Function<byte[], ?> reader) {
        byte[] invalid = source.clone();
        little(invalid).putInt(offset, value);
        rehash(invalid);
        assertThrows(IllegalArgumentException.class, () -> reader.apply(invalid));
    }

    private static void rehash(byte[] bytes) {
        little(bytes).putLong(8, 0);
        little(bytes).putLong(8, b3Hash64NonZero(bytes, bytes.length));
    }

    private static ByteBuffer fixture(String name) throws Exception {
        try (InputStream input = GeometryBlobReadTest.class.getResourceAsStream(name)) {
            assertNotNull(input);
            return little(input.readAllBytes());
        }
    }

    private static byte[] blob(ByteBuffer bytes) {
        byte[] data = new byte[bytes.getInt()];
        bytes.get(data);
        return data;
    }

    private static ByteBuffer little(byte[] bytes) {
        return ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
    }
}
