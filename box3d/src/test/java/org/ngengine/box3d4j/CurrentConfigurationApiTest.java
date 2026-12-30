package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_AllowFastRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetSafetyFactor;
import static org.ngengine.box3d4j.B3.b3Body_IsFastRotationAllowed;
import static org.ngengine.box3d4j.B3.b3Body_SetSafetyFactor;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetMaxManifoldPoints;
import static org.ngengine.box3d4j.B3.b3IsAVX2Available;
import static org.ngengine.box3d4j.B3.b3LoadBodyId;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Recording_GetSize;
import static org.ngengine.box3d4j.B3.b3StoreBodyId;
import static org.ngengine.box3d4j.B3.b3StoreWorldId;
import static org.ngengine.box3d4j.B3.b3World_EnableRestitutionPropagation;
import static org.ngengine.box3d4j.B3.b3World_EnableSSE2Fallback;
import static org.ngengine.box3d4j.B3.b3World_GetIsotropicInertiaTolerance;
import static org.ngengine.box3d4j.B3.b3World_GetRestitutionIterations;
import static org.ngengine.box3d4j.B3.b3World_IsRestitutionPropagationEnabled;
import static org.ngengine.box3d4j.B3.b3World_SetIsotropicInertiaTolerance;
import static org.ngengine.box3d4j.B3.b3World_SetRestitutionIterations;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

final class CurrentConfigurationApiTest {
    @Test
    void currentMutatorsFlagsAndJournalPayloadsMatchNative() throws Exception {
        ByteBuffer expected;
        try (InputStream input = getClass().getResourceAsStream("configuration-api.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        wd.enableSleep = false;
        b3WorldId world = b3CreateWorld(wd);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyId[] bodies = new b3BodyId[3];
            b3BodyDef bd = b3DefaultBodyDef();
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.filter.maskBits = 0;
            for (int i = 0; i < 3; i++) {
                bd.type = i;
                bodies[i] = b3CreateBody(world, bd);
                b3CreateHullShape(bodies[i], sd, b3MakeBoxHull(1, 1, 1).base);
            }
            b3World_StartRecording(world, recording);
            int start = b3Recording_GetSize(recording);
            int[] iterations = { -9, 0, 1, 63, 64, 7 };
            float[] tolerances = { -1, 0, .2f, .999f, 1, 2 };
            float[] factors = { 0, .1f, .5f, 1, 2, 100 };
            assertEquals(iterations.length, expected.getInt());
            for (int i = 0; i < iterations.length; i++) {
                b3World_SetRestitutionIterations(world, iterations[i]);
                b3World_SetRestitutionIterations(world, iterations[i]);
                b3World_EnableRestitutionPropagation(world, i % 3 == 0);
                b3World_EnableRestitutionPropagation(world, i % 3 == 0);
                b3World_SetIsotropicInertiaTolerance(world, tolerances[i]);
                assertEquals(expected.getInt(), b3World_GetRestitutionIterations(world));
                assertEquals(expected.getInt() != 0, b3World_IsRestitutionPropagationEnabled(world));
                assertEquals(expected.getInt(),
                        Float.floatToRawIntBits(b3World_GetIsotropicInertiaTolerance(world)));
                for (b3BodyId body : bodies) {
                    b3Body_AllowFastRotation(body, i % 2 != 0);
                    b3Body_AllowFastRotation(body, i % 2 != 0);
                    b3Body_SetSafetyFactor(body, factors[i]);
                    assertEquals(expected.getInt() != 0, b3Body_IsFastRotationAllowed(body));
                    assertEquals(expected.getInt(), Float.floatToRawIntBits(b3Body_GetSafetyFactor(body)));
                    int[] flags = B3WorldPort.getBodyFlagsForTest(body);
                    assertEquals(expected.getInt(), flags[0]);
                    assertEquals(expected.getInt(), flags[1]);
                }
            }
            byte[] journal = new byte[expected.getInt()];
            expected.get(journal);
            assertFalse(expected.hasRemaining());
            // Native captures start in a fresh process; remap only the journal's opaque handles.
            ByteBuffer ids = ByteBuffer.wrap(journal).order(ByteOrder.LITTLE_ENDIAN);
            while (ids.hasRemaining()) {
                int opcode = ids.get() & 255;
                int size = (ids.get() & 255) | ((ids.get() & 255) << 8) | ((ids.get() & 255) << 16);
                int offset = ids.position();
                if (opcode == 0x0E || opcode == 0x0F || opcode == 0x70) {
                    ids.putInt(offset, b3StoreWorldId(world));
                } else if (opcode == 0x3A || opcode == 0x3B) {
                    b3BodyId original = b3LoadBodyId(ids.getLong(offset));
                    ids.putLong(offset, b3StoreBodyId(bodies[original.index1 - 1]));
                } else {
                    fail("unexpected native configuration opcode=" + opcode);
                }
                ids.position(offset + size);
            }
            byte[] actual = b3Recording_GetData(recording);
            assertArrayEquals(journal, Arrays.copyOfRange(actual, start, actual.length));
            b3World_StopRecording(world);
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void scalarAndVectorDispatchAdaptersValidateHandlesWithoutChangingBackendPolicy() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            String mode = B3SolverDiagnostics.backendMode();
            b3World_EnableSSE2Fallback(world, true);
            b3World_EnableSSE2Fallback(world, false);
            assertEquals(mode, B3SolverDiagnostics.backendMode());
            assertFalse(b3IsAVX2Available());
            assertEquals(4, b3GetMaxManifoldPoints());
        } finally {
            b3DestroyWorld(world);
        }
        assertThrows(IllegalArgumentException.class, () -> b3World_EnableSSE2Fallback(world, true));
    }
}
