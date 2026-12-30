// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPoint;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePlayer;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyPlayer;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHullPoints;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetKeyframeBudget;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SeekFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_SetKeyframePolicy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Recording_GetSize;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetCapsule;
import static org.ngengine.box3d4j.B3.b3Shape_GetHull;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetBrakeForce;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.samples.Wagon.CANTER;
import static org.ngengine.box3d4j.samples.Wagon.GALLOP;
import static org.ngengine.box3d4j.samples.Wagon.HALT;
import static org.ngengine.box3d4j.samples.Wagon.REAR_LEFT;
import static org.ngengine.box3d4j.samples.Wagon.TROT;
import static org.ngengine.box3d4j.samples.Wagon.WALK;
import static org.ngengine.box3d4j.samples.Wagon.WHEEL_COUNT;
import static org.ngengine.box3d4j.samples.Wagon.createWagon;
import static org.ngengine.box3d4j.samples.Wagon.getDefaultWagonDef;
import static org.ngengine.box3d4j.samples.Wagon.getWagonKingbolt;
import static org.ngengine.box3d4j.samples.Wagon.updateWagon;
import static org.ngengine.box3d4j.samples.Wagon.updateWagonResults;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3DistanceInput;
import org.ngengine.box3d4j.b3DistanceOutput;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RecPlayer;
import org.ngengine.box3d4j.b3Recording;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3SimplexCache;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;
import org.ngengine.box3d4j.samples.Wagon.WagonDef;
import org.ngengine.box3d4j.samples.Wagon.WagonInput;
import org.ngengine.box3d4j.samples.Wagon.WagonWheel;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * Wagon course, obstacle clearance, suspension load and worker determinism from test_vehicle.c.
 */
final class WagonTest {
    private b3WorldId world;
    @AfterEach
    void close() {
        if (world != null && b3World_IsValid(world)) {
            b3DestroyWorld(world);
        }
    }

    private static final float MAX_TREE_DEPTH = 0.05f;
    private static final class TreeRun {
        private int passStep;
        private float minHorseGap;
        private float minHullGap;
        private float maxHorseOffset;
        private float minUp;
        private int horseContactSteps;
        private int hullContactSteps;
        private boolean asleep;
    }

    private b3WorldId createVehicleWorld(int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workerCount;
        world = b3CreateWorld(worldDef);
        return world;
    }

    private b3BodyId createGround(b3WorldId worldId, float slope) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -(float) Math.atan(slope));
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeOffsetBoxHull(200.0f, 1.0f, 200.0f, new b3Vec3(0.0f, -1.0f, 0.0f));
        b3CreateHullShape(groundId, shapeDef, box.base);
        return groundId;
    }

    private Wagon createTestWagon(b3WorldId worldId, float slope) {
        WagonDef def = getDefaultWagonDef();
        def.position = new b3Pos(0.0f, 0.1f, 0.0f);
        def.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -(float) Math.atan(slope));
        return createWagon(worldId, def);
    }

    private void stepWagon(b3WorldId worldId, Wagon wagon, WagonInput input) {
        float timeStep = 1.0f / 60.0f;
        updateWagon(wagon, input, timeStep);
        b3World_Step(worldId, timeStep, 4);
        updateWagonResults(wagon, timeStep);
    }

    private void createTree(b3WorldId worldId, float x, float z, float radius) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(x, 0.0f, z);
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3HullData hull = b3CreateCylinder(8.0f, radius, 0.0f, 16);
        b3CreateHullShape(bodyId, shapeDef, hull);
        b3DestroyHull(hull);
    }

    private float capsuleTreeGap(b3ShapeId shapeId, float x, float z, float radius) {
        b3WorldTransform transform = b3Body_GetTransform(b3Shape_GetBody(shapeId));
        b3Capsule capsule = b3Shape_GetCapsule(shapeId);
        b3Pos p1 = b3TransformWorldPoint(transform, capsule.center1);
        b3Pos p2 = b3TransformWorldPoint(transform, capsule.center2);

        float ax = (float) p1.x - x;
        float az = (float) p1.z - z;
        float dx = (float) (p2.x - p1.x);
        float dz = (float) (p2.z - p1.z);
        float lengthSquared = dx * dx + dz * dz;
        float t =
                lengthSquared > 0.0f ? b3ClampFloat(-(ax * dx + az * dz) / lengthSquared, 0.0f, 1.0f) : 0.0f;
        float cx = ax + t * dx;
        float cz = az + t * dz;
        return (float) Math.sqrt(cx * cx + cz * cz) - capsule.radius - radius;
    }

    private float hullTreeGap(b3ShapeId shapeId, float x, float z, float radius) {
        float tolerance = 0.1f;
        b3HullData hull = b3Shape_GetHull(shapeId);
        b3WorldTransform transform = b3Body_GetTransform(b3Shape_GetBody(shapeId));
        b3Vec3[] axis = {new b3Vec3(0, -10, 0), new b3Vec3(0, 10, 0)};

        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(b3GetHullPoints(hull), hull.vertexCount, 0.0f);
        input.proxyB = new b3ShapeProxy(axis, 2, radius - tolerance);
        input.transform =
                b3InvMulWorldTransforms(transform, new b3WorldTransform(new b3Pos(x, 0, z), b3Quat_identity));
        input.useRadii = true;
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
        return output.distance - tolerance;
    }

    private TreeRun driveAtTree(float treeZ, float treeRadius, int gait, int driveSteps, int totalSteps) {
        b3WorldId worldId = createVehicleWorld(1);
        createGround(worldId, 0.0f);
        float treeX = 12.0f;
        createTree(worldId, treeX, treeZ, treeRadius);
        Wagon wagon = createTestWagon(worldId, 0.0f);

        TreeRun run = new TreeRun();
        run.passStep = -1;
        run.minHorseGap = Float.MAX_VALUE;
        run.minHullGap = Float.MAX_VALUE;
        run.minUp = 1;
        float touch = 0.5f * (4.0f * B3_LINEAR_SLOP());
        for (int i = 0; i < totalSteps; ++i) {
            WagonInput input = new WagonInput(gait, 0.0f, false);
            if (i >= driveSteps) {
                input = new WagonInput(HALT, 0.0f, true);
            }

            stepWagon(worldId, wagon, input);

            float horseGap = capsuleTreeGap(wagon.horseShapeId, treeX, treeZ, treeRadius);
            float hullGap = hullTreeGap(wagon.chassisShapeId, treeX, treeZ, treeRadius);
            run.minHorseGap = b3MinFloat(run.minHorseGap, horseGap);
            run.minHullGap = b3MinFloat(run.minHullGap, hullGap);
            run.horseContactSteps += horseGap < touch ? 1 : 0;
            run.hullContactSteps += hullGap < touch ? 1 : 0;
            // The wagon starts in the air and the weightless horse lags the drop
            if (i >= 60) {
                run.maxHorseOffset = b3MaxFloat(run.maxHorseOffset, wagon.horseOffset);
            }

            b3Vec3 up = b3RotateVector(b3Body_GetRotation(wagon.chassisId), b3Vec3_axisY);
            run.minUp = b3MinFloat(run.minUp, up.y);

            // The back of the wagon
            b3Pos back = b3Body_GetWorldPoint(wagon.chassisId, new b3Vec3(-1.6f, 0.0f, 0.0f));
            if (run.passStep < 0 && (float) back.x > treeX + treeRadius) {
                run.passStep = i;
            }
        }

        run.asleep = b3Body_IsAwake(wagon.chassisId) == false && b3Body_IsAwake(wagon.horseId) == false;

        b3DestroyWorld(worldId);
        return run;
    }

    private float legDrag(Wagon wagon) {
        b3Vec3 force = b3Joint_GetConstraintForce(wagon.legJointId);
        b3Quat q = b3Body_GetRotation(wagon.chassisId);
        float forward = b3Dot(force, b3RotateVector(q, b3Vec3_axisX));
        float lateral = b3Dot(force, b3RotateVector(q, b3Vec3_axisZ));
        return (float) Math.sqrt(forward * forward + lateral * lateral) / wagon.weight;
    }

    private void createLedge(b3WorldId worldId, float height) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-10.0f, 0.5f * height, 0.0f);
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(20.0f, 0.5f * height, 5.0f);
        b3CreateHullShape(bodyId, shapeDef, box.base);
    }

    private List<Number> runDeterminismScene(int workerCount) {
        b3WorldId worldId = createVehicleWorld(workerCount);
        createGround(worldId, 0.0f);

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(60.0f, 0.05f, -5.0f);
            b3BodyId curbId = b3CreateBody(worldId, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3BoxHull box = b3MakeBoxHull(50.0f, 0.05f, 5.0f);
            b3CreateHullShape(curbId, shapeDef, box.base);
        }

        for (int i = 0; i < 3; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(4.0f + 1.5f * (float) i, 0.08f, 0.725f);
            b3BodyId boxId = b3CreateBody(worldId, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 150.0f;
            b3BoxHull box = b3MakeBoxHull(0.3f, 0.08f, 0.3f);
            b3CreateHullShape(boxId, shapeDef, box.base);
        }

        createTree(worldId, 13.0f, -1.5f, 0.25f);

        Wagon wagon = createTestWagon(worldId, 0.0f);

        WagonInput input = new WagonInput(TROT, 0.0f, false);
        List<Number> trace = new ArrayList<>();
        int horseContactSteps = 0;
        for (int i = 0; i < 8 * 60; ++i) {
            input.steer = i < 240 ? 0.05f : -0.05f;
            stepWagon(worldId, wagon, input);

            b3WorldTransform transform = b3Body_GetTransform(wagon.chassisId);
            b3Vec3 v = b3Body_GetLinearVelocity(wagon.chassisId);
            b3Vec3 w = b3Body_GetAngularVelocity(wagon.chassisId);

            b3WorldTransform horse = b3Body_GetTransform(wagon.horseId);

            Collections.addAll(trace, transform.p.x, transform.p.y, transform.p.z, transform.q.v.x,
                    transform.q.v.y, transform.q.v.z, transform.q.s, v.x, v.y, v.z, w.x, w.y, w.z, horse.p.x,
                    horse.p.y, horse.p.z, horse.q.v.x, horse.q.v.y, horse.q.v.z, horse.q.s);
            horseContactSteps += wagon.horseContactCount > 0 ? 1 : 0;
        }

        b3DestroyWorld(worldId);
        assertTrue(horseContactSteps > 0);
        return trace;
    }

    @Test
    void settleFlat() {
        b3WorldId worldId = createVehicleWorld(1);
        createGround(worldId, 0.0f);
        Wagon wagon = createTestWagon(worldId, 0.0f);

        // The front wheels rest at full extension, so one reads no load now and then. Grounded means every
        // wheel carried load in the last few steps before sleep.
        WagonInput input = new WagonInput(HALT, 0.0f, true);
        boolean grounded = false;
        int[] lastLoaded = {-100, -100, -100, -100};
        int sleepStep = -1;
        for (int i = 0; i < 10 * 60 && sleepStep < 0; ++i) {
            stepWagon(worldId, wagon, input);
            if (b3Body_IsAwake(wagon.chassisId)) {
                grounded = true;
                for (int j = 0; j < WHEEL_COUNT; ++j) {
                    WagonWheel wheel = wagon.wheels[j];
                    lastLoaded[j] = wheel.grounded && wheel.normalForce > 0.0f ? i : lastLoaded[j];
                    grounded = grounded && wheel.grounded && i - lastLoaded[j] < 10;
                }
            } else {
                sleepStep = i;
            }
        }

        assertTrue(grounded);
        assertTrue(sleepStep >= 0);

        b3DestroyWorld(worldId);
    }

    @Test
    void slopeSleep() {
        b3WorldId worldId = createVehicleWorld(1);
        createGround(worldId, 0.1f);
        Wagon wagon = createTestWagon(worldId, 0.1f);

        WagonInput input = new WagonInput(HALT, 0.0f, true);
        int sleepStep = -1;
        for (int i = 0; i < 10 * 60 && sleepStep < 0; ++i) {
            stepWagon(worldId, wagon, input);
            if (b3Body_IsAwake(wagon.chassisId) == false) {
                sleepStep = i;
            }
        }

        assertTrue(sleepStep >= 0);

        b3DestroyWorld(worldId);
    }

    @Test
    void treeGlance() {
        TreeRun run = driveAtTree(0.5f, 0.2f, TROT, 15 * 60, 25 * 60);

        assertTrue(run.horseContactSteps > 0);
        assertTrue(run.passStep >= 0);
        assertTrue(run.minHorseGap > -MAX_TREE_DEPTH);
        assertTrue(run.minHullGap > -MAX_TREE_DEPTH);
        assertTrue(run.maxHorseOffset < 0.05f);
        assertTrue(run.minUp > 0.9f);
        assertTrue(run.asleep);
    }

    @Test
    void treeSideSwipe() {
        TreeRun run = driveAtTree(1.0f, 0.3f, TROT, 15 * 60, 15 * 60);

        assertTrue(run.horseContactSteps == 0);
        assertTrue(run.hullContactSteps > 0);
        assertTrue(run.passStep >= 0);
        assertTrue(run.minHullGap > -MAX_TREE_DEPTH);
        assertTrue(run.minUp > 0.9f);
    }

    @Test
    void treeCrash() {
        TreeRun run = driveAtTree(0.0f, 0.3f, GALLOP, 10 * 60, 20 * 60);

        assertTrue(run.horseContactSteps > 0);
        assertTrue(run.minUp > 0.9f);
        assertTrue(run.asleep);
    }

    @Test
    void treeHeadOn() {
        TreeRun run = driveAtTree(0.0f, 0.3f, WALK, 15 * 60, 25 * 60);

        assertTrue(run.horseContactSteps > 0);
        assertTrue(run.minHorseGap > -MAX_TREE_DEPTH);
        assertTrue(run.maxHorseOffset < 0.05f);
        assertTrue(run.minUp > 0.9f);
        assertTrue(run.asleep);
    }

    @Test
    void ledgeDrop() {
        float height = 1.5f;
        b3WorldId worldId = createVehicleWorld(1);
        createGround(worldId, 0.0f);
        createLedge(worldId, height);

        WagonDef def = getDefaultWagonDef();
        def.position = new b3Pos(-5.0f, height + 0.1f, 0.0f);
        Wagon wagon = createWagon(worldId, def);

        float minPitch = 0.0f;
        float maxPitch = 0.0f;
        float maxDrop = 0.0f;
        float deckDrag = 0.0f;
        float fallDrag = 0.0f;
        for (int i = 0; i < 6 * 60; ++i) {
            stepWagon(worldId, wagon, new WagonInput(CANTER, 0.0f, false));

            // The wagon starts in the air
            if (i < 60) {
                continue;
            }

            b3WorldTransform horse = b3Body_GetTransform(wagon.horseId);
            b3Vec3 forward = b3RotateVector(horse.q, b3Vec3_axisX);
            float pitch = (float) Math.asin(b3ClampFloat(forward.y, -1.0f, 1.0f));
            minPitch = b3MinFloat(minPitch, pitch);
            maxPitch = b3MaxFloat(maxPitch, pitch);

            b3Pos kingbolt = getWagonKingbolt(wagon);
            maxDrop = b3MaxFloat(maxDrop, (float) (kingbolt.y - horse.p.y));

            if (kingbolt.x < 9.5f) {
                deckDrag = b3MaxFloat(deckDrag, legDrag(wagon));
            } else {
                fallDrag = b3MaxFloat(fallDrag, legDrag(wagon));
            }
        }

        float dropLimit = wagon.tugHeight - wagon.tugDistance * (float) Math.sin(wagon.tuning.minShaftPitch);

        assertTrue(minPitch > wagon.tuning.minHorsePitch - 0.05f);
        assertTrue(maxPitch < wagon.tuning.maxHorsePitch + 0.05f);
        assertTrue(maxDrop < dropLimit + 0.05f);
        assertTrue(deckDrag < 1.0e-3f);

        b3DestroyWorld(worldId);
    }

    @Test
    void hillClimb() {
        float slope = -0.12f;
        b3WorldId worldId = createVehicleWorld(1);
        createGround(worldId, slope);
        Wagon wagon = createTestWagon(worldId, slope);

        float maxDrag = 0.0f;
        float maxShaftForce = 0.0f;
        float maxPitch = 0.0f;
        float speed = 0.0f;
        float maxAnchorGap = 0.0f;
        b3Pos startAnchor = b3Body_GetPosition(wagon.horseAnchorId);
        for (int i = 0; i < 10 * 60; ++i) {
            stepWagon(worldId, wagon, new WagonInput(CANTER, 0.0f, false));
            b3Vec3 anchorGap = b3SubPos(b3Body_GetPosition(wagon.horseAnchorId), wagon.horseTransform.p);
            maxAnchorGap = b3MaxFloat(maxAnchorGap, b3Length(anchorGap));
            if (i < 120) {
                continue;
            }

            maxDrag = b3MaxFloat(maxDrag, legDrag(wagon));
            maxShaftForce = b3MaxFloat(
                    maxShaftForce, b3Length(b3Joint_GetConstraintForce(wagon.shaftJointId)) / wagon.weight);
            b3Vec3 forward = b3RotateVector(b3Body_GetRotation(wagon.horseId), b3Vec3_axisX);
            maxPitch = b3MaxFloat(maxPitch, (float) Math.asin(b3ClampFloat(forward.y, -1.0f, 1.0f)));
            speed = wagon.speed;
        }

        float hill = (float) Math.atan(-slope);

        float anchorTravel = b3Length(b3SubPos(b3Body_GetPosition(wagon.horseAnchorId), startAnchor));

        assertTrue(speed > 0.5f * wagon.tuning.gaitSpeed[CANTER]);
        assertTrue(b3AbsFloat(maxPitch - hill) < 0.05f);
        assertTrue(maxDrag < 1.0e-3f);

        // The anchor follows the horse so the leg frame offset stays small
        assertTrue(anchorTravel > 10.0f);
        assertTrue(maxAnchorGap < 11.0f);

        b3DestroyWorld(worldId);
    }

    @Test
    void multithreadedDeterminism() {
        List<Number> reference = runDeterminismScene(1);
        for (int workers = 4; workers >= 1; workers--) {
            assertEquals(reference, runDeterminismScene(workers));
        }
    }

    @Test
    void tireJointReplay() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = 1;
        b3WorldId worldId = b3CreateWorld(worldDef);

        for (int i = 0; i < 2; ++i) {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.position = new b3Pos(i == 0 ? -45.0f : 55.0f, -1.0f, 0.0f);
            b3BodyId groundId = b3CreateBody(worldId, groundDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3BoxHull box = b3MakeBoxHull(50.0f, 1.0f, 50.0f);
            b3CreateHullShape(groundId, shapeDef, box.base);
        }

        WagonDef wagonDef = getDefaultWagonDef();
        wagonDef.position = new b3Pos(1.0f, 0.1f, 0.0f);
        Wagon wagon = createWagon(worldId, wagonDef);

        b3Recording rec = b3CreateRecording(0);
        assertTrue(rec != null);
        b3World_StartRecording(worldId, rec);

        float timeStep = 1.0f / 60.0f;
        int stepCount = 300;
        b3BodyId firstGround = b3_nullBodyId;
        boolean groundChanged = false;
        WagonInput input = new WagonInput(TROT, 0.0f, false);
        for (int i = 0; i < stepCount; ++i) {
            input.steer = i < 120 ? 0.1f : -0.1f;
            if (i >= 240) {
                input.gait = HALT;
                input.brake = true;
            }

            updateWagon(wagon, input, timeStep);
            b3World_Step(worldId, timeStep, 4);
            updateWagonResults(wagon, timeStep);

            b3BodyId groundId = wagon.wheels[REAR_LEFT].groundId;
            if (firstGround.index1 == 0) {
                firstGround = groundId;
            }
            groundChanged = groundChanged
                    || (groundId.index1 != 0
                            && (groundId.index1 == firstGround.index1
                                       && groundId.generation == firstGround.generation
                                       && groundId.world0 == firstGround.world0)
                                    == false);
        }

        assertTrue(firstGround.index1 != 0);
        assertTrue(groundChanged);
        assertTrue(b3TireJoint_GetBrakeForce(wagon.wheels[REAR_LEFT].jointId) > 0.0f);

        b3World_StopRecording(worldId);

        b3DestroyWorld(worldId);

        byte[] data = b3Recording_GetData(rec);
        int size = b3Recording_GetSize(rec);
        assertTrue(size > 0);

        assertTrue(b3ValidateReplay(data, size, 1));
        assertTrue(b3ValidateReplay(data, size, 4));

        // Keyframes hold the tire joints mid drive, so a seek restores them from the snapshot
        b3RecPlayer player = b3CreatePlayer(data, size, 1);
        assertTrue(player != null);
        b3RecPlayer_SetKeyframePolicy(player, b3RecPlayer_GetKeyframeBudget(player), 30);
        while (b3RecPlayer_StepFrame(player)) {
        }
        assertTrue(b3RecPlayer_GetFrame(player) == stepCount);
        assertTrue(b3RecPlayer_HasDiverged(player) == false);

        int[] seekTargets = {95, 200, 250};
        for (int k = 0; k < 3; ++k) {
            b3RecPlayer_SeekFrame(player, seekTargets[k]);
            assertTrue(b3RecPlayer_GetFrame(player) == seekTargets[k]);
            while (b3RecPlayer_StepFrame(player)) {
            }
            assertTrue(b3RecPlayer_HasDiverged(player) == false);
        }

        b3DestroyPlayer(player);
        b3DestroyRecording(rec);
    }
}
