package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_COMPOUND_VERSION;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreatePlayer;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.ngengine.box3d4j.B3.b3GetWorldCount;
import static org.ngengine.box3d4j.B3.b3LoadRecordingFromFile;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

final class RecordingFormatVersionTest {
    @TempDir
    Path directory;

    @Test
    void publicCaptureUsesCurrentFormatsAndRejectsLegacyPhysicsBeforeAllocatingAWorld() throws Exception {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording rec = b3CreateRecording(64);
        byte[] data;
        try {
            b3World_StartRecording(world, rec);
            b3World_StopRecording(world);
            data = b3Recording_GetData(rec);
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(rec);
        }
        ByteBuffer bytes = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        assertEquals(9, bytes.getShort(4));
        assertEquals(11, bytes.getShort(6));
        assertEquals(12, bytes.getInt(52));
        assertTrue(b3ValidateReplay(data, data.length, 1));
        int worldCount = b3GetWorldCount();
        float scale = b3GetLengthUnitsPerMeter();
        for (int[] version : new int[][] { { 4, 3 }, { 6, 8 }, { 6, 9 }, { 7, 0 } }) {
            byte[] old = data.clone();
            ByteBuffer.wrap(old).order(ByteOrder.LITTLE_ENDIAN)
                    .putShort(4, (short) version[0]).putShort(6, (short) version[1]);
            String label = version[0] + "." + version[1];
            IllegalArgumentException invalid = assertThrows(IllegalArgumentException.class,
                    () -> b3ValidateReplay(old, old.length, 1));
            assertTrue(invalid.getMessage().contains(label));
            assertTrue(invalid.getMessage().contains("9.11"));
            assertThrows(IllegalArgumentException.class, () -> b3CreatePlayer(old, old.length, 1));
            Path file = directory.resolve("recording-" + label + ".b3rec");
            Files.write(file, old);
            assertThrows(IllegalArgumentException.class, () -> b3LoadRecordingFromFile(file.toString()));
            assertEquals(worldCount, b3GetWorldCount());
            assertEquals(scale, b3GetLengthUnitsPerMeter());
        }
        for (int version : new int[] { 2, 10, 11 }) {
            byte[] old = data.clone();
            ByteBuffer.wrap(old).order(ByteOrder.LITTLE_ENDIAN).putInt(52, version);
            IllegalArgumentException invalid = assertThrows(IllegalArgumentException.class,
                    () -> b3CreatePlayer(old, old.length, 1));
            assertTrue(invalid.getMessage().contains("snapshot format " + version));
            assertTrue(invalid.getMessage().contains("12"));
            assertThrows(IllegalArgumentException.class, () -> b3ValidateReplay(old, old.length, 1));
            Path file = directory.resolve("snapshot-" + version + ".b3rec");
            Files.write(file, old);
            assertThrows(IllegalArgumentException.class, () -> b3LoadRecordingFromFile(file.toString()));
            assertEquals(worldCount, b3GetWorldCount());
            assertEquals(scale, b3GetLengthUnitsPerMeter());
        }
        byte[] corrupt = data.clone();
        corrupt[0] = 0;
        assertFalse(b3ValidateReplay(corrupt, corrupt.length, 1));
        assertNull(b3CreatePlayer(corrupt, corrupt.length, 1));
    }

    @Test
    void corruptCompoundRegistryEntriesFailReplayWithoutLeakingWorlds() {
        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
        sphere.sphere = new b3Sphere(new b3Vec3(), 1.0f);
        sphere.material = b3DefaultSurfaceMaterial();
        b3CompoundDef definition = new b3CompoundDef();
        definition.spheres = new b3CompoundSphereDef[] { sphere };
        definition.sphereCount = 1;
        b3CompoundData compound = b3CreateCompound(definition);
        assertNotNull(compound);
        int compoundByteCount = compound.byteCount;
        b3Recording recording = b3CreateRecording(0);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        byte[] data;
        try {
            b3World_StartRecording(world, recording);
            b3BodyDef body = b3DefaultBodyDef();
            b3ShapeDef shape = b3DefaultShapeDef();
            b3CreateBakedCompoundShape(b3CreateBody(world, body), shape, compound);
            body.type = b3_dynamicBody;
            body.position = new b3Pos(0.0f, 3.0f, 0.0f);
            b3CreateSphereShape(b3CreateBody(world, body), shape,
                    new b3Sphere(new b3Vec3(), 0.5f));
            for (int step = 0; step < 10; step++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            b3World_StopRecording(world);
            data = b3Recording_GetData(recording);
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
            b3DestroyCompound(compound);
        }
        assertTrue(b3ValidateReplay(data, data.length, 1));
        ByteBuffer bytes = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        int blobOffset = -1;
        for (int offset = 5; offset + Long.BYTES <= data.length; offset++) {
            if (bytes.getLong(offset) == B3_COMPOUND_VERSION) {
                blobOffset = offset;
                break;
            }
        }
        assertTrue(blobOffset > 0);
        assertEquals(3, data[blobOffset - 5]); // Native b3_geometryCompound registry kind.
        assertEquals(compoundByteCount, bytes.getInt(blobOffset - 4));
        int worldCount = b3GetWorldCount();
        byte[] corrupt = data.clone();
        corrupt[blobOffset] ^= (byte) 0xff;
        assertFalse(b3ValidateReplay(corrupt, corrupt.length, 1));
        assertEquals(worldCount, b3GetWorldCount());
        for (int length : new int[] { 8, 0 }) {
            corrupt = data.clone();
            ByteBuffer.wrap(corrupt).order(ByteOrder.LITTLE_ENDIAN).putInt(blobOffset - 4, length);
            assertNull(b3CreatePlayer(corrupt, corrupt.length, 1));
            assertEquals(worldCount, b3GetWorldCount());
        }
        corrupt = data.clone();
        corrupt[blobOffset - 5] = 1; // Native b3_geometryMesh registry kind.
        assertFalse(b3ValidateReplay(corrupt, corrupt.length, 1));
        assertEquals(worldCount, b3GetWorldCount());
    }
}
