package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.ngengine.box3d4j.samples.FallingRagdolls;
import org.junit.jupiter.api.Test;

/**
 * Checks the boundary between world positions and local solver data in large worlds.
 */
final class MixedPrecisionTest {
    private static final double FAR = 10_000_000.0;

    @Test
    void worldCoordinatesKeepLocalDetailAndVectorsRemainFloats() throws ReflectiveOperationException {
        assertTrue(B3.b3IsDoublePrecision());
        assertEquals(double.class, b3Pos.class.getField("x").getType());
        assertEquals(float.class, b3Vec3.class.getField("x").getType());
        assertEquals(1.0e9f * B3.b3GetLengthUnitsPerMeter(), B3.B3_HUGE());
        b3Pos origin = new b3Pos(FAR + 0.125, -FAR - 0.25, FAR + 0.375);
        b3WorldTransform frame = new b3WorldTransform(origin, B3.b3Quat_identity);
        b3Vec3 local = new b3Vec3(0.03125f, -0.015625f, 0.0625f);
        b3Pos point = B3.b3TransformWorldPoint(frame, local);
        assertEquals(FAR + 0.15625, point.x);
        assertEquals(-FAR - 0.265625, point.y);
        assertEquals(FAR + 0.4375, point.z);
        b3Vec3 recovered = B3.b3InvTransformWorldPoint(frame, point);
        assertEquals(local.x, recovered.x);
        assertEquals(local.y, recovered.y);
        assertEquals(local.z, recovered.z);
        assertFalse(B3.b3IsValidPosition(new b3Pos(Double.NaN, 0, 0)));
        assertFalse(B3.b3IsValidPosition(new b3Pos(0, Double.POSITIVE_INFINITY, 0)));
    }

    @Test
    void boundsRoundOutwardAfterAddingTheSpeculativeMargin() {
        assertEquals((float) FAR, B3.b3RoundDownFloat(FAR + 0.125));
        assertEquals((float) FAR + 1, B3.b3RoundUpFloat(FAR + 0.125));
        assertEquals((float) -FAR - 1, B3.b3RoundDownFloat(-FAR - 0.125));
        assertEquals((float) -FAR, B3.b3RoundUpFloat(-FAR - 0.125));
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.position = new b3Pos(FAR, -FAR, FAR);
            b3BodyId body = B3.b3CreateBody(world, def);
            b3ShapeId hull = B3.b3CreateHullShape(body, B3.b3DefaultShapeDef(), B3.b3MakeCubeHull(1).base);
            b3ShapeId ball = B3.b3CreateSphereShape(body, B3.b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(), 1));
            for (b3ShapeId shape : new b3ShapeId[] { hull, ball }) {
                b3AABB box = B3.b3Shape_GetAABB(shape);
                assertEquals(FAR - 2, box.lowerBound.x);
                assertEquals(FAR + 2, box.upperBound.x);
                assertEquals(-FAR - 2, box.lowerBound.y);
                assertEquals(-FAR + 2, box.upperBound.y);
                assertEquals(FAR - 2, box.lowerBound.z);
                assertEquals(FAR + 2, box.upperBound.z);
            }
        } finally {
            B3.b3DestroyWorld(world);
        }
    }

    @Test
    void fractionalMotionSurvivesIntegrationAndChangesTheFullWidthStateHash() {
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.type = B3.b3_kinematicBody;
            def.position = new b3Pos(FAR + 0.125, -FAR, 0);
            def.linearVelocity = new b3Vec3(0.125f, -0.125f, 0);
            b3BodyId body = B3.b3CreateBody(world, def);
            long start = B3WorldPort.getWorldStateHashForTest(world);
            for (int step = 0; step < 64; ++step) {
                B3.b3World_Step(world, 1.0f / 64, 4);
            }
            b3Pos position = B3.b3Body_GetPosition(body);
            assertEquals(FAR + 0.25, position.x);
            assertEquals(-FAR - 0.125, position.y);
            assertNotEquals(start, B3WorldPort.getWorldStateHashForTest(world));
        } finally {
            B3.b3DestroyWorld(world);
        }
    }

    @Test
    void recordedRayPreservesOriginAndHitAndRejectsAnIncompatibleSnapshot() {
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        b3Recording recording = B3.b3CreateRecording(0);
        byte[] data;
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.position = new b3Pos(FAR + 0.125, 0, 0);
            b3BodyId body = B3.b3CreateBody(world, def);
            B3.b3CreateSphereShape(body, B3.b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.25f));
            B3.b3World_StartRecording(world, recording);
            b3RayResult ray = B3.b3World_CastRayClosest(world, new b3Pos(FAR - 3.125, 0, 0),
                    new b3Vec3(8, 0, 0), B3.b3DefaultQueryFilter());
            assertTrue(ray.hit);
            assertEquals(FAR - 0.125, ray.point.x);
            B3.b3World_Step(world, 1.0f / 60, 4);
            B3.b3World_StopRecording(world);
            data = B3.b3Recording_GetData(recording).clone();
        } finally {
            B3.b3DestroyRecording(recording);
            B3.b3DestroyWorld(world);
        }
        assertTrue(B3.b3ValidateReplay(data, data.length, 1));
        b3RecPlayer player = B3.b3CreatePlayer(data, data.length, 1);
        try {
            B3.b3RecPlayer_StepFrame(player);
            assertEquals(1, B3.b3RecPlayer_GetFrameQueryCount(player));
            assertEquals(FAR - 3.125, B3.b3RecPlayer_GetFrameQuery(player, 0).origin.x);
            assertEquals(FAR - 0.125, B3.b3RecPlayer_GetFrameQueryHit(player, 0, 0).point.x);
        } finally {
            B3.b3DestroyPlayer(player);
        }
        ByteBuffer bytes = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        int flags = B3RecordingPort.B3_REC_HEADER_SIZE + 12;
        assertEquals(2, bytes.getInt(flags));
        bytes.putInt(flags, 0);
        assertFalse(B3.b3ValidateReplay(data, data.length, 1));
    }

    @Test
    void fallingRagdollsMatchNativeDoublePrecisionHash() {
        FallingRagdolls.Result result = FallingRagdolls.runUntilSleep(1, 500);
        assertTrue(result.done);
        assertEquals(298, result.sleepStep);
        assertEquals(0x7acb1afa, result.hash);
    }
}
