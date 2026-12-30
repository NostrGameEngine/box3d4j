// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetGravityScale;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilter;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetTranslation;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetDensity;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3_colorBurlywood;
import static org.ngengine.box3d4j.B3.b3_colorCrimson;
import static org.ngengine.box3d4j.B3.b3_colorDarkOrange;
import static org.ngengine.box3d4j.B3.b3_colorDarkSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorFireBrick;
import static org.ngengine.box3d4j.B3.b3_colorGold;
import static org.ngengine.box3d4j.B3.b3_colorGoldenRod;
import static org.ngengine.box3d4j.B3.b3_colorLightSeaGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_colorMediumPurple;
import static org.ngengine.box3d4j.B3.b3_colorOliveDrab;
import static org.ngengine.box3d4j.B3.b3_colorOrangeRed;
import static org.ngengine.box3d4j.B3.b3_colorPeru;
import static org.ngengine.box3d4j.B3.b3_colorRebeccaPurple;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorTomato;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3ExplosionDef;
import org.ngengine.box3d4j.b3Filter;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3SensorBeginTouchEvent;
import org.ngengine.box3d4j.b3SensorEvents;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Dynamic character playground with a suspension bridge, moving platforms, collectibles and launcher.
 */
final class DynamicMoverSample extends LiveSample {
    private static final long STATIC_BIT = 1;
    private static final long MOVER_BIT = 2;
    private static final long GEM_BIT = 4;
    private static final long DYNAMIC_BIT = 16;
    private static final long PROJECTILE_BIT = 32;
    private static final long DEBRIS_BIT = 64;
    private static final long ALL_BITS = ~0L;
    private static final int BALL_CAPACITY = 50;
    private static final int PLATFORM_COUNT = 2;
    private static final int GEM_COUNT = 17;
    private static final int PILLAR_COUNT = 6;
    private static final long PLATFORM_MATERIAL = 7;
    private static final float PLATE_TRAVEL = 0.1f;
    private static final float LAUNCHER_FRONT = 0.55f;
    private static final float LAUNCHER_RADIUS = 0.03f;
    private static final float BALL_RADIUS = 0.1f;
    private static final b3Pos SWEEPER_CENTER = new b3Pos(0, 0, -16);
    private static final b3Pos PLATE_CENTER = new b3Pos(0, 0.05f, 26.5f);
    private final DynamicMover mover;
    private final b3BodyId[] platformIds = new b3BodyId[PLATFORM_COUNT];
    private final b3BodyId[] gemIds = new b3BodyId[GEM_COUNT];
    private final b3BodyId[] ballIds = new b3BodyId[BALL_CAPACITY];
    private b3JointId plateJointId;
    private boolean plateArmed;
    private boolean useBox;
    private int ballIndex;
    private int collected;
    private float ballSpeed = 50;
    private float time;
    private float throttle;
    private float strafe;
    private float heading;
    private float pitch;
    private int pace = 1;
    private boolean drawProbes = true;
    private boolean shootRequested;

    static SampleScene create(WorldDebugHooks hooks) {
        return new DynamicMoverSample(hooks).scene("dynamic-mover");
    }

    private static b3Filter filter(long category, long mask) {
        b3Filter filter = b3DefaultFilter();
        filter.categoryBits = category;
        filter.maskBits = mask;
        return filter;
    }

    private DynamicMoverSample(WorldDebugHooks hooks) {
        super(hooks);

        b3Pos startPosition = new b3Pos(0.0f, 1.5f, 0.0f);

        b3BodyId groundId = ground(80.0f);

        mover = new DynamicMover(
                world, startPosition, filter(MOVER_BIT, ALL_BITS & ~DEBRIS_BIT), PLATFORM_MATERIAL);
        focus(mover.moverId);

        // Stairs up to the bridge
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3BodyId stairsId = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorOliveDrab;

            for (int i = 0; i < 10; ++i) {
                float halfHeight = 0.1f * (i + 1);
                b3Transform transform =
                        new b3Transform(new b3Vec3(-6.0f, halfHeight, 3.3f + 0.6f * i), b3Quat_identity);
                b3BoxHull box = b3MakeTransformedBoxHull(1.5f, halfHeight, 0.3f, transform);
                b3CreateHullShape(stairsId, shapeDef, box.base);
            }
        }

        // Platforms next to the bridge
        b3BodyId[] towerIds = new b3BodyId[2];
        for (int i = 0; i < 2; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(i == 0 ? -6.0f : 6.0f, 1.0f, 11.0f);
            towerIds[i] = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorSlateGray;
            b3BoxHull box = b3MakeBoxHull(1.5f, 1.0f, 2.0f);
            b3CreateHullShape(towerIds[i], shapeDef, box.base);
        }

        // Suspension bridge
        {
            int plankCount = 18;
            float plankLength = 9.0f / plankCount;
            float xBase = -4.5f;
            float y = 1.95f;
            float z = 11.0f;

            b3ShapeDef plankShapeDef = b3DefaultShapeDef();
            plankShapeDef.density = 300.0f;
            plankShapeDef.baseMaterial.customColor = b3_colorBurlywood;
            b3BoxHull plank = b3MakeBoxHull(0.5f * plankLength - 0.01f, 0.05f, 0.75f);

            // The hinge is the local z-axis, across the bridge
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 50.0f;

            b3BodyId prevId = towerIds[0];
            for (int i = 0; i < plankCount; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(xBase + plankLength * (i + 0.5f), y, z);
                bodyDef.angularDamping = 0.5f;
                b3BodyId plankId = b3CreateBody(world, bodyDef);
                b3CreateHullShape(plankId, plankShapeDef, plank.base);

                b3Pos pivot = new b3Pos(xBase + plankLength * i, y, z);
                jointDef.base.bodyIdA = prevId;
                jointDef.base.bodyIdB = plankId;
                jointDef.base.localFrameA.p = b3Body_GetLocalPoint(prevId, pivot);
                jointDef.base.localFrameB.p = b3Body_GetLocalPoint(plankId, pivot);
                b3CreateRevoluteJoint(world, jointDef);

                prevId = plankId;
            }

            b3Pos pivot = new b3Pos(xBase + plankLength * plankCount, y, z);
            jointDef.base.bodyIdA = prevId;
            jointDef.base.bodyIdB = towerIds[1];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(prevId, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(towerIds[1], pivot);
            b3CreateRevoluteJoint(world, jointDef);
        }

        // Ramp to bridge.
        addRamp(new b3Vec3(6.0f, 2.0f, 9.0f), new b3Vec3(6.0f, 0.0f, 3.5f), 1.5f, b3_colorOliveDrab);

        // Wall
        addRamp(new b3Vec3(20.0f, 3.0f, -40.0f), new b3Vec3(20.0f, -0.5f, -40.0f), 5.0f,
                b3_colorLightSteelBlue);

        // Ramp
        addRamp(new b3Vec3(35.0f, 3.0f, -46.0f), new b3Vec3(35.0f, -0.5f, -39.5f), 5.0f,
                b3_colorLightSteelBlue);

        // Steep
        addRamp(new b3Vec3(50.0f, 3.0f, -42.5f), new b3Vec3(50.0f, -0.5f, -39.5f), 5.0f,
                b3_colorLightSteelBlue);

        // Curb
        addRamp(new b3Vec3(65.0f, 0.25f, -40.0f), new b3Vec3(65.0f, -0.5f, -40.0f), 5.0f,
                b3_colorLightSteelBlue);

        // Ledges
        for (int i = 0; i < 2; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(i == 0 ? 18.0f : 32.0f, 2.0f, 0.0f);
            b3BodyId ledgeId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorDarkSlateGray;
            b3BoxHull box = b3MakeBoxHull(2.0f, 2.0f, 2.0f);
            b3CreateHullShape(ledgeId, shapeDef, box.base);
        }

        // Moving platforms
        for (int i = 0; i < PLATFORM_COUNT; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.position = getPlatformPosition(i, 0.0f);
            platformIds[i] = b3CreateBody(world, bodyDef);

            b3ShapeDef platformShapeDef = b3DefaultShapeDef();
            platformShapeDef.filter.categoryBits = DYNAMIC_BIT;
            platformShapeDef.baseMaterial.userMaterialId = PLATFORM_MATERIAL;
            platformShapeDef.baseMaterial.customColor = b3_colorGoldenRod;
            b3BoxHull box = b3MakeBoxHull(1.5f, 0.1f, 1.5f);
            b3CreateHullShape(platformIds[i], platformShapeDef, box.base);
        }

        // Seesaw
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-14.0f, 0.4f, 0.0f);
            b3BodyId fulcrumId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorSlateGray;
            b3BoxHull fulcrum = b3MakeBoxHull(0.25f, 0.4f, 0.75f);
            b3CreateHullShape(fulcrumId, shapeDef, fulcrum.base);

            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-14.0f, 0.9f, 0.0f);
            b3BodyId plankId = b3CreateBody(world, bodyDef);

            b3ShapeDef plankShapeDef = b3DefaultShapeDef();
            plankShapeDef.filter.categoryBits = DYNAMIC_BIT;
            plankShapeDef.density = 200.0f;
            plankShapeDef.baseMaterial.customColor = b3_colorBurlywood;
            b3BoxHull plank = b3MakeBoxHull(3.5f, 0.1f, 0.8f);
            b3CreateHullShape(plankId, plankShapeDef, plank.base);

            b3Pos pivot = new b3Pos(-14.0f, 0.8f, 0.0f);
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = fulcrumId;
            jointDef.base.bodyIdB = plankId;
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(fulcrumId, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(plankId, pivot);
            jointDef.enableLimit = true;
            jointDef.lowerAngle = -0.3f;
            jointDef.upperAngle = 0.3f;
            b3CreateRevoluteJoint(world, jointDef);
        }

        // Large pyramid past the seesaw, standing in the yz plane
        {
            int baseCount = 100;

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;

            b3ShapeDef boxShapeDef = b3DefaultShapeDef();
            boxShapeDef.filter.categoryBits = DYNAMIC_BIT;
            boxShapeDef.density = 50.0f;

            float h = 0.25f;
            b3BoxHull box = b3MakeCubeHull(h);

            for (int i = 0; i < baseCount; ++i) {
                float y = (2.0f * i + 1.0f) * h;

                for (int j = i; j < baseCount; ++j) {
                    float z = (i + 1.0f) * h + 2.0f * (j - i) * h - h * baseCount;

                    bodyDef.position = new b3Pos(-50.0f, y, z);
                    b3BodyId bodyId = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(bodyId, boxShapeDef, box.base);
                }
            }
        }

        // Door
        {
            b3Pos doorPosition = new b3Pos(-10.0f, 1.6f, -8.0f);
            float doorHalfWidth = 0.75f;
            float doorHalfHeight = 1.5f;

            // The door fits the frame tightly. The joint keeps the two from colliding.
            b3BodyDef frameDef = b3DefaultBodyDef();
            frameDef.position = doorPosition;
            b3BodyId frameId = b3CreateBody(world, frameDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorSlateGray;

            float frameHalfWidth = 0.3f;
            float postBottom = (float) -doorPosition.y;
            float postHalfHeight = 0.5f * (doorHalfHeight - postBottom);
            float postOffset = doorHalfWidth + frameHalfWidth;

            for (float side : new float[] {-1.0f, 1.0f}) {
                b3Transform transform = new b3Transform(
                        new b3Vec3(side * postOffset, postBottom + postHalfHeight, 0.0f), b3Quat_identity);
                b3BoxHull post = b3MakeTransformedBoxHull(frameHalfWidth, postHalfHeight, 0.2f, transform);
                b3CreateHullShape(frameId, shapeDef, post.base);
            }

            b3Transform transform =
                    new b3Transform(new b3Vec3(0.0f, doorHalfHeight + frameHalfWidth, 0.0f), b3Quat_identity);
            b3BoxHull lintel =
                    b3MakeTransformedBoxHull(postOffset + frameHalfWidth, frameHalfWidth, 0.2f, transform);
            b3CreateHullShape(frameId, shapeDef, lintel.base);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = doorPosition;
            bodyDef.gravityScale = 2.0f;
            b3BodyId doorId = b3CreateBody(world, bodyDef);

            b3ShapeDef doorShapeDef = b3DefaultShapeDef();
            doorShapeDef.filter.categoryBits = DYNAMIC_BIT;
            doorShapeDef.density = 100.0f;
            doorShapeDef.baseMaterial.customColor = b3_colorPeru;
            b3BoxHull box = b3MakeBoxHull(doorHalfWidth, doorHalfHeight, 0.1f);
            b3CreateHullShape(doorId, doorShapeDef, box.base);

            b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
            b3Vec3 offset = new b3Vec3(-doorHalfWidth, 0.0f, 0.0f);

            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = frameId;
            jointDef.base.bodyIdB = doorId;
            jointDef.base.localFrameA = new b3Transform(offset, axisQuat);
            jointDef.base.localFrameB = new b3Transform(offset, axisQuat);
            jointDef.enableLimit = true;
            jointDef.lowerAngle = B3_DEG_TO_RAD * -90.0f;
            jointDef.upperAngle = B3_DEG_TO_RAD * 90.0f;
            jointDef.enableSpring = true;
            jointDef.hertz = 1.0f;
            jointDef.dampingRatio = 0.5f;
            jointDef.base.drawScale = 2.0f;
            b3CreateRevoluteJoint(world, jointDef);
        }

        // Ball pit
        {
            b3ShapeDef sphereShapeDef = b3DefaultShapeDef();
            sphereShapeDef.density = 100.0f;
            sphereShapeDef.baseMaterial.friction = 0.2f;
            sphereShapeDef.baseMaterial.customColor = b3_colorLightSeaGreen;
            sphereShapeDef.filter.categoryBits = DYNAMIC_BIT;
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.35f);

            b3WeldJointDef jointDef = b3DefaultWeldJointDef();
            jointDef.linearHertz = 0.5f;
            jointDef.linearDampingRatio = 0.2f;
            jointDef.base.bodyIdA = groundId;
            jointDef.base.collideConnected = true;

            int gridCount = 20;
            for (int i = 0; i < gridCount; ++i) {
                for (int j = 0; j < gridCount; ++j) {
                    b3Pos position = new b3Pos(-9.5f + 1.0f * i, 1.3f, 17.0f + 1.0f * j);

                    b3BodyDef bodyDef = b3DefaultBodyDef();
                    bodyDef.type = b3_dynamicBody;
                    bodyDef.position = position;
                    bodyDef.gravityScale = 0.0f;
                    b3BodyId sphereId = b3CreateBody(world, bodyDef);
                    b3CreateSphereShape(sphereId, sphereShapeDef, sphere);

                    jointDef.base.bodyIdB = sphereId;
                    jointDef.base.localFrameA.p = b3Body_GetLocalPoint(groundId, position);
                    jointDef.base.localFrameB.p = b3Vec3_zero;
                    b3CreateWeldJoint(world, jointDef);
                }
            }
        }

        // Pressure plate
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = PLATE_CENTER;
            b3BodyId plateId = b3CreateBody(world, bodyDef);

            b3ShapeDef plateShapeDef = b3DefaultShapeDef();
            plateShapeDef.density = 20.0f;
            plateShapeDef.baseMaterial.customColor = b3_colorFireBrick;
            // Only allow the mover to press this.
            plateShapeDef.filter = filter(DYNAMIC_BIT, MOVER_BIT);
            plateShapeDef.explosionScale = 0.0f;

            b3BoxHull plate = b3MakeBoxHull(1.5f, 0.1f, 1.5f);
            b3CreateHullShape(plateId, plateShapeDef, plate.base);

            // The motor force works like a preloaded spring. The plate holds its own weight but
            // sinks under the mover.
            float gravity = b3Length(b3World_GetGravity(world));
            float plateWeight = gravity * b3Body_GetMass(plateId);
            float moverWeight = mover.gravityScale * gravity * b3Body_GetMass(mover.moverId);

            // The prismatic axis is the local x-axis, so turn it upright
            b3Quat upright = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);

            b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = plateId;
            jointDef.base.localFrameA =
                    new b3Transform(b3Body_GetLocalPoint(groundId, PLATE_CENTER), upright);
            jointDef.base.localFrameB = new b3Transform(b3Vec3_zero, upright);
            jointDef.enableLimit = true;
            jointDef.lowerTranslation = -PLATE_TRAVEL;
            jointDef.upperTranslation = 0.0f;
            jointDef.enableMotor = true;
            jointDef.motorSpeed = 0.5f;
            jointDef.maxMotorForce = plateWeight + 0.5f * moverWeight;
            plateJointId = b3CreatePrismaticJoint(world, jointDef);
            plateArmed = true;
        }

        // Skittles

        {
            b3ShapeDef boxShapeDef = b3DefaultShapeDef();

            // The mover ignores debris.
            boxShapeDef.filter.categoryBits = DEBRIS_BIT;
            boxShapeDef.filter.maskBits = DEBRIS_BIT | PROJECTILE_BIT | DYNAMIC_BIT | STATIC_BIT;
            boxShapeDef.density = 100.0f;
            boxShapeDef.explosionScale = 0.05f;

            int[] colors = {b3_colorCrimson, b3_colorDarkOrange, b3_colorGold, b3_colorLimeGreen,
                    b3_colorRebeccaPurple};

            final int sides = 6;
            float radius = 0.1f;
            float halfHeight = 0.05f;
            float bulge = 1.3f;
            b3Vec3[] points = new b3Vec3[3 * sides];
            for (int i = 0; i < sides; ++i) {
                b3CosSin cs = b3ComputeCosSin(2.0f * B3_PI * i / sides);
                b3Vec3 rim = new b3Vec3(radius * cs.cosine, 0.0f, radius * cs.sine);
                points[3 * i + 0] = new b3Vec3(rim.x, -halfHeight, rim.z);
                points[3 * i + 1] = new b3Vec3(bulge * rim.x, 0.0f, bulge * rim.z);
                points[3 * i + 2] = new b3Vec3(rim.x, halfHeight, rim.z);
            }

            b3HullData skittle = b3CreateHull(points, 3 * sides, 3 * sides);

            int gridCount = 32;
            int layerCount = 3;
            float spacing = 0.5f;
            float offset = -0.5f * spacing * (gridCount - 1);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.isAwake = false;

            for (int layer = 0; layer < layerCount; ++layer) {
                for (int i = 0; i < gridCount; ++i) {
                    for (int j = 0; j < gridCount; ++j) {
                        bodyDef.position = new b3Pos(PLATE_CENTER.x + offset + spacing * i,
                                8.0f + spacing * layer, PLATE_CENTER.z + offset + spacing * j);
                        b3BodyId boxId = b3CreateBody(world, bodyDef);
                        boxShapeDef.baseMaterial.customColor = colors[(i + 3 * j) % 5];
                        b3CreateHullShape(boxId, boxShapeDef, skittle);
                    }
                }
            }

            b3DestroyHull(skittle);
        }

        // Big sphere
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(6.0f, 1.0f, -6.0f);
            b3BodyId ballId = b3CreateBody(world, bodyDef);

            b3ShapeDef ballShapeDef = b3DefaultShapeDef();
            ballShapeDef.filter.categoryBits = DYNAMIC_BIT;
            ballShapeDef.density = 30.0f;
            ballShapeDef.baseMaterial.rollingResistance = 0.05f;
            ballShapeDef.baseMaterial.customColor = b3_colorTomato;
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 1.0f);
            b3CreateSphereShape(ballId, ballShapeDef, sphere);
        }

        // Sweeper
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = SWEEPER_CENTER;
            b3BodyId sweeperId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.filter.categoryBits = DYNAMIC_BIT;
            shapeDef.baseMaterial.customColor = b3_colorCrimson;

            b3BoxHull post = b3MakeTransformedBoxHull(
                    0.3f, 0.6f, 0.3f, new b3Transform(new b3Vec3(0.0f, 0.6f, 0.0f), b3Quat_identity));
            b3CreateHullShape(sweeperId, shapeDef, post.base);

            b3BoxHull armX = b3MakeTransformedBoxHull(
                    5.0f, 0.25f, 0.1f, new b3Transform(new b3Vec3(0.0f, 1.0f, 0.0f), b3Quat_identity));
            b3CreateHullShape(sweeperId, shapeDef, armX.base);

            b3BoxHull armZ = b3MakeTransformedBoxHull(
                    0.1f, 0.25f, 5.0f, new b3Transform(new b3Vec3(0.0f, 1.0f, 0.0f), b3Quat_identity));
            b3CreateHullShape(sweeperId, shapeDef, armZ.base);

            b3Quat upright = b3MakeQuatFromAxisAngle(b3Vec3_axisX, -0.5f * B3_PI);

            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = sweeperId;
            jointDef.base.localFrameA =
                    new b3Transform(b3Body_GetLocalPoint(groundId, SWEEPER_CENTER), upright);
            jointDef.base.localFrameB = new b3Transform(b3Vec3_zero, upright);
            jointDef.enableMotor = true;
            jointDef.motorSpeed = 1.0f;
            jointDef.maxMotorTorque = 3000.0f;

            b3CreateRevoluteJoint(world, jointDef);
        }

        // Jump puzzle
        for (int i = 0; i < PILLAR_COUNT; ++i) {
            b3Pos top = getPillarTop(i);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(top.x, 0.0f, top.z);
            b3BodyId pillarId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorMediumPurple;
            b3HullData pillar = b3CreateCylinder((float) top.y, 0.75f, 0.0f, 12);
            b3CreateHullShape(pillarId, shapeDef, pillar);
            b3DestroyHull(pillar);
        }

        spawnGems();
        setupControls();
    }

    private void addRamp(b3Vec3 high, b3Vec3 low, float halfWidth, int color) {
        b3Vec3 axis = b3Sub(high, low);
        float length = b3Length(axis);
        axis = b3MulSV(1.0f / length, axis);

        b3Quat rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, axis);
        b3Vec3 normal = b3RotateVector(rotation, b3Vec3_axisY);

        float halfThickness = 0.1f;
        b3Vec3 center = b3MulAdd(b3Lerp(low, high, 0.5f), -halfThickness, normal);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId rampId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.customColor = color;
        b3BoxHull box = b3MakeTransformedBoxHull(
                halfWidth, halfThickness, 0.5f * length, new b3Transform(center, rotation));
        b3CreateHullShape(rampId, shapeDef, box.base);
    }

    private b3Pos getPlatformPosition(int index, float time) {
        if (index == 0) {
            // Vertical
            float y = 1.95f - 1.95f * (float) Math.cos(0.6f * time);
            return new b3Pos(14.0f, y, 0.0f);
        }

        // Horizontal
        float x = 25.0f - 3.5f * (float) Math.cos(0.5f * time);
        return new b3Pos(x, 3.9f, 0.0f);
    }

    private b3Pos getPillarTop(int index) {
        return new b3Pos(-20.0f, 0.5f + 0.6f * index, -3.0f - 5.0f * index);
    }

    private void spawnGems() {
        b3Pos[] positions = {
                new b3Pos(0.0f, 1.2f, 5.0f),
                new b3Pos(-6.0f, 2.2f, 6.0f),
                new b3Pos(-6.0f, 3.2f, 11.0f),
                new b3Pos(0.0f, 3.2f, 11.0f),
                new b3Pos(6.0f, 3.2f, 11.0f),
                new b3Pos(6.0f, 2.2f, 6.0f),
                new b3Pos(18.0f, 5.2f, 0.0f),
                new b3Pos(25.0f, 5.2f, 0.0f),
                new b3Pos(32.0f, 5.2f, 0.0f),
                new b3Pos(-17.0f, 2.2f, 0.0f),
                new b3Pos(-10.0f, 4.4f, -8.0f),
                new b3Pos(6.0f, 1.2f, -9.5f),
                new b3Pos(3.0f, 1.2f, -16.0f),
                new b3Pos(-3.0f, 1.2f, -16.0f),
                new b3Pos(0.0f, 1.2f, -19.0f),
                new b3Pos(0.0f, 1.2f, -13.0f),
                new b3Pos(-20.0f, 0.0f, 0.0f),
        };

        positions[GEM_COUNT - 1] = getPillarTop(PILLAR_COUNT - 1);
        positions[GEM_COUNT - 1].y += 1.2f;

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.isSensor = true;
        shapeDef.enableSensorEvents = true;
        shapeDef.filter = filter(GEM_BIT, MOVER_BIT);
        shapeDef.baseMaterial.customColor = b3_colorGold;

        b3Quat tilt = b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1.0f, 0.0f, -1.0f)), 0.9553f);
        b3BoxHull gem = b3MakeTransformedBoxHull(0.2f, 0.2f, 0.2f, new b3Transform(b3Vec3_zero, tilt));

        for (int i = 0; i < GEM_COUNT; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.position = positions[i];
            bodyDef.angularVelocity = new b3Vec3(0.0f, 2.0f, 0.0f);
            gemIds[i] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(gemIds[i], shapeDef, gem.base);
        }
    }

    private void updatePressurePlate() {
        float translation = b3PrismaticJoint_GetTranslation(plateJointId);

        if (plateArmed && translation < -PLATE_TRAVEL + 0.01f) {
            b3ExplosionDef def = b3DefaultExplosionDef();
            def.position = b3OffsetPos(PLATE_CENTER, new b3Vec3(0.0f, -0.1f, 0.0f));
            def.radius = 10.0f;
            def.falloff = 10.0f;
            def.impulsePerArea = 3000.0f;
            b3World_Explode(world, def);

            mover.launch();
            plateArmed = false;
        } else if (plateArmed == false && translation > -0.01f) {
            plateArmed = true;
        }
    }

    private void collectGems() {
        b3SensorEvents events = b3World_GetSensorEvents(world);
        for (int i = 0; i < events.beginCount; ++i) {
            b3SensorBeginTouchEvent event = events.beginEvents[i];
            if (b3Shape_IsValid(event.visitorShapeId) == false
                    || b3Shape_IsValid(event.sensorShapeId) == false) {
                continue;
            }

            b3BodyId visitorId = b3Shape_GetBody(event.visitorShapeId);
            if ((visitorId.index1 == mover.moverId.index1 && visitorId.generation == mover.moverId.generation
                        && visitorId.world0 == mover.moverId.world0)
                    == false) {
                continue;
            }

            b3BodyId gemId = b3Shape_GetBody(event.sensorShapeId);
            for (int j = 0; j < gemIds.length; j++) {
                b3BodyId id = gemIds[j];
                if ((id.index1 == gemId.index1 && id.generation == gemId.generation
                            && id.world0 == gemId.world0)) {
                    b3DestroyBody(id);
                    gemIds[j] = b3_nullBodyId;
                    collected++;
                    break;
                }
            }
        }
    }

    private void swapMoverShape() {
        b3BodyId bodyId = mover.moverId;

        b3ShapeId[] shapes = new b3ShapeId[1];
        b3Body_GetShapes(bodyId, shapes, 1);
        b3ShapeId shapeId = shapes[0];
        float density = b3Shape_GetDensity(shapeId);
        b3DestroyShape(shapeId, false);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.0f;
        shapeDef.baseMaterial.restitution = 0.0f;
        shapeDef.filter = filter(MOVER_BIT, ALL_BITS);
        shapeDef.enableSensorEvents = true;

        b3Capsule capsule = mover.capsule;
        if (useBox) {
            float r = capsule.radius;
            float hy = 0.5f * b3Length(b3Sub(capsule.center2, capsule.center1)) + r;
            b3Vec3 c = b3Lerp(capsule.center1, capsule.center2, 0.5f);
            b3BoxHull box = b3MakeOffsetBoxHull(r, hy, r, c);
            shapeDef.density = density;
            b3CreateHullShape(bodyId, shapeDef, box.base);
        } else {
            shapeDef.density = density;
            b3CreateCapsuleShape(bodyId, shapeDef, capsule);
        }
    }

    private void shootBall(b3Vec3 forward, b3Vec3 right, float leadTime) {
        b3Vec3 direction = b3Add(b3MulSV((float) Math.cos(pitch * B3_DEG_TO_RAD), forward),
                b3MulSV((float) Math.sin(pitch * B3_DEG_TO_RAD), b3Vec3_axisY));
        b3Capsule capsule = mover.capsule;
        b3Vec3 shoulder = b3MulAdd(capsule.center2, capsule.radius + LAUNCHER_RADIUS, right);
        b3Pos muzzle = b3OffsetPos(b3Body_GetPosition(mover.moverId),
                b3MulAdd(shoulder, LAUNCHER_FRONT + LAUNCHER_RADIUS, direction));
        b3BodyId ballId = ballIds[ballIndex];
        if (ballId != null && b3Body_IsValid(ballId)) {
            b3DestroyBody(ballId);
        }

        // Back up the spawn point so we see it drawn at the muzzle.
        float backDistance = b3MinFloat(ballSpeed * leadTime, LAUNCHER_FRONT + LAUNCHER_RADIUS);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = b3OffsetPos(muzzle, b3MulSV(-backDistance, direction));
        bodyDef.linearVelocity = b3MulSV(ballSpeed, direction);

        // This is good use case for the bullet setting because this is a fast projectile.
        bodyDef.isBullet = true;
        bodyDef.name = "ball";
        ballId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 4000.0f;
        shapeDef.baseMaterial.friction = 0.2f;
        shapeDef.baseMaterial.restitution = 0.5f;
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        shapeDef.baseMaterial.customColor = b3_colorOrangeRed;
        shapeDef.filter = filter(PROJECTILE_BIT, ALL_BITS & ~MOVER_BIT);
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, BALL_RADIUS);
        b3CreateSphereShape(ballId, shapeDef, sphere);

        ballIds[ballIndex] = ballId;
        ballIndex = (ballIndex + 1) % BALL_CAPACITY;
    }

    @Override
    void before(float dt) {
        if (dt <= 0) {
            return;
        }
        time += dt;
        for (int i = 0; i < PLATFORM_COUNT; i++) {
            b3WorldTransform target = new b3WorldTransform(getPlatformPosition(i, time), b3Quat_identity);
            b3Body_SetTargetTransform(platformIds[i], target, dt, true);
        }
        float angle = heading * B3_DEG_TO_RAD;
        b3Vec3 forward = new b3Vec3((float) Math.sin(angle), 0, (float) Math.cos(angle));
        b3Vec3 right = new b3Vec3(-forward.z, 0, forward.x);
        mover.update(dt, forward, right, new b3Vec2(throttle, strafe),
                pace == 0           ? 0.25f
                        : pace == 1 ? 1
                                    : 1.5f);
        if (shootRequested) {
            shootBall(forward, right, dt);
            shootRequested = false;
        }
    }

    @Override
    void after(float dt) {
        collectGems();
        updatePressurePlate();
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        if (drawProbes) {
            mover.draw(sink);
        }
        sink.text(b3OffsetPos(b3Body_GetPosition(mover.moverId), new b3Vec3(0, 1.3f, 0)),
                collected + " / " + GEM_COUNT + " gems", b3_colorGold);
    }

    private void setupControls() {
        controls.add(SampleControl.decimal(
                "throttle", "Forward", () -> throttle, (Float value) -> throttle = value, -1, 1, 0.25f, 2));
        controls.add(SampleControl.decimal(
                "strafe", "Strafe", () -> strafe, (Float value) -> strafe = value, -1, 1, 0.25f, 2));
        controls.add(SampleControl.decimal(
                "heading", "Heading", () -> heading, (Float value) -> heading = value, -180, 180, 5, 0));
        controls.add(SampleControl.choice("pace", "Pace", new String[] {"Walk", "Run", "Sprint"},
                () -> pace, (int value) -> pace = value));
        controls.add(SampleControl.action("jump", "Jump", () -> { mover.jump(); }));
        controls.add(SampleControl.decimal(
                "pitch", "Aim pitch", () -> pitch, (Float value) -> pitch = value, -85, 85, 5, 0));
        controls.add(SampleControl.action("shoot", "Shoot", () -> { shootRequested = true; }));
        controls.add(SampleControl.decimal("ballSpeed", "Ball speed",
                () -> ballSpeed, (Float value) -> ballSpeed = value, 10, 200, 5, 0));
        controls.add(SampleControl.toggle(
                "drawProbes", "Draw probes", () -> drawProbes, (Boolean value) -> drawProbes = value));
        controls.add(SampleControl.toggle("useBox", "Box mover", () -> useBox, (Boolean value) -> {
            useBox = value;
            swapMoverShape();
        }));
        controls.add(SampleControl.toggle("enableSkirtPogo", "Skirt pogo",
                () -> mover.enableSkirtPogo, (Boolean value) -> mover.enableSkirtPogo = value));
        controls.add(SampleControl.decimal("jumpSpeed", "Jump speed",
                () -> mover.jumpSpeed, (Float value) -> { mover.jumpSpeed = value; }, 0, 20, 0.5f, 2));
        controls.add(SampleControl.decimal("maxSpeed", "Max speed",
                () -> mover.maxSpeed, (Float value) -> mover.maxSpeed = value, 0, 20, 1, 2));
        controls.add(SampleControl.decimal("accelerate", "Accelerate",
                () -> mover.accelerate, (Float value) -> { mover.accelerate = value; }, 0, 100, 1, 2));
        controls.add(SampleControl.decimal("friction", "Friction",
                () -> mover.friction, (Float value) -> mover.friction = value, 0, 20, 0.5f, 2));
        controls.add(SampleControl.decimal("airSteer", "Air steer",
                () -> mover.airSteer, (Float value) -> mover.airSteer = value, 0, 1, 0.05f, 2));
        controls.add(SampleControl.decimal(
                "gravityScale", "Gravity scale", () -> mover.gravityScale, (Float value) -> {
                    mover.gravityScale = value;
                    b3Body_SetGravityScale(mover.moverId, value);
                }, 0, 4, 0.1f, 2));
        controls.add(SampleControl.decimal("pogoHertz", "Pogo hertz",
                () -> mover.pogoHertz, (Float value) -> mover.pogoHertz = value, 0, 30, 1, 2));
        controls.add(SampleControl.decimal(
                "pogoDampingRatio", "Pogo damping", () -> mover.pogoDampingRatio, (Float value) -> {
                    mover.pogoDampingRatio = value;
                }, 0, 4, 0.1f, 2));
        controls.add(SampleControl.decimal(
                "maxGroundForce", "Ground force", () -> mover.maxGroundForce, (Float value) -> {
                    mover.maxGroundForce = value;
                }, 0, 20000, 100, 2));
    }
}
