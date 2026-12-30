package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeDebugColor;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorDarkCyan;
import static org.ngengine.box3d4j.B3.b3_colorDarkGray;
import static org.ngengine.box3d4j.B3.b3_colorDarkSeaGreen;
import static org.ngengine.box3d4j.B3.b3_colorGainsboro;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorLightGray;
import static org.ngengine.box3d4j.B3.b3_colorLightSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorLightSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorSaddleBrown;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct articulated machine setup and controls port of Joints / Gear Lift.
 */
public final class GearLift {
    private static final float GEAR_RADIUS = 1.0f;
    private static final float GEAR_HALF_DEPTH = 0.125f;
    private static final float GEAR_Z = 1.5f;
    private static final float AXLE_RADIUS = 0.2f;
    private static final float TOOTH_HALF_WIDTH = 0.11f;
    private static final float TOOTH_HALF_HEIGHT = 0.09f;
    private static final float TOOTH_RADIUS = 0.03f;
    private static final float LINK_HALF_LENGTH = 0.07f;
    private static final float LINK_RADIUS = 0.05f;
    private static final int LINK_COUNT = 40;
    private static final float DOOR_HALF_HEIGHT = 1.5f;
    private static final float DOOR_HALF_DEPTH = 1.95f;
    private static final int GEAR_SIDES = 24;
    private static final int AXLE_SIDES = 12;
    private static final float ROCK_RADIUS = 0.3f;
    private static final float[][] SILHOUETTE = {
            { -11.3000f, -0.2167f }, { 9.3375f, -0.2167f }, { 9.3375f, 7.1917f }, { 8.8083f, 7.1917f },
            { 8.8083f, 0.3125f }, { 0.3417f, 0.3125f }, { 0.3417f, 0.8417f }, { -0.1875f, 0.8417f },
            { -0.1875f, 1.3708f }, { -0.7167f, 1.3708f }, { -0.7167f, 1.9000f }, { -1.2458f, 1.9000f },
            { -1.2458f, 2.4292f }, { -1.7750f, 2.4292f }, { -1.7750f, 2.9583f }, { -2.3042f, 2.9583f },
            { -2.3042f, 3.4875f }, { -2.8333f, 3.4875f }, { -2.8333f, 4.0167f }, { -3.3625f, 4.0167f },
            { -3.3625f, 4.5458f }, { -3.8917f, 4.5458f }, { -3.8917f, 5.0750f }, { -4.4208f, 5.0750f },
            { -4.4208f, 5.6042f }, { -4.9500f, 5.6042f }, { -4.9500f, 6.1333f }, { -5.4792f, 6.1333f },
            { -5.4792f, 6.6625f }, { -6.0083f, 6.6625f }, { -6.0083f, 7.1917f }, { -11.3000f, 7.1917f }
    };
    private static final int[] CAP = {
            30, 31, 0, 1, 2, 3, 5, 6, 7, 7, 8, 9, 9, 10, 11, 11, 12, 13, 13, 14, 15,
            15, 16, 17, 17, 18, 19, 19, 20, 21, 21, 22, 23, 23, 24, 25, 25, 26, 27,
            27, 28, 29, 29, 30, 0, 1, 3, 4, 5, 7, 9, 9, 11, 13, 15, 17, 19,
            21, 23, 25, 27, 29, 0, 0, 1, 4, 9, 13, 15, 15, 19, 21, 21, 25, 27,
            0, 4, 5, 9, 15, 21, 21, 27, 0, 0, 5, 9, 9, 21, 0
    };

    private GearLift() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        createMesh(world, ground);

        b3HullData diskNear = makeZCylinder(GEAR_RADIUS,
                -GEAR_Z - GEAR_HALF_DEPTH, -GEAR_Z + GEAR_HALF_DEPTH, GEAR_SIDES);
        b3HullData diskFar = makeZCylinder(GEAR_RADIUS,
                GEAR_Z - GEAR_HALF_DEPTH, GEAR_Z + GEAR_HALF_DEPTH, GEAR_SIDES);
        b3HullData axle = makeZCylinder(AXLE_RADIUS, -GEAR_Z, GEAR_Z, AXLE_SIDES);
        float[] motorTorque = { 30000.0f };
        float[] motorSpeed = { -0.3f };
        boolean[] enableMotor = { true };
        b3Pos gearPosition1 = new b3Pos(-4.25f, 9.75f, 0.0f);
        b3Pos gearPosition2 = new b3Pos(-2.25f, 10.75f, 0.0f);
        b3BodyId driver = buildGearBody(world, gearPosition1,
                GEAR_RADIUS + TOOTH_HALF_HEIGHT, diskNear, diskFar, axle);
        b3BodyId follower = buildGearBody(world, gearPosition2,
                GEAR_RADIUS + TOOTH_HALF_WIDTH, diskNear, diskFar, axle);
        b3DestroyHull(diskNear);
        b3DestroyHull(diskFar);
        b3DestroyHull(axle);

        b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
        revolute.base.bodyIdA = ground;
        revolute.base.bodyIdB = driver;
        revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, gearPosition1);
        revolute.base.localFrameB.p = new b3Vec3();
        revolute.enableMotor = enableMotor[0];
        revolute.maxMotorTorque = motorTorque[0];
        revolute.motorSpeed = motorSpeed[0];
        b3JointId driverJoint = b3CreateRevoluteJoint(world, revolute);

        revolute = b3DefaultRevoluteJointDef();
        revolute.base.bodyIdA = ground;
        revolute.base.bodyIdB = follower;
        revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, gearPosition2);
        revolute.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI);
        revolute.base.localFrameB.p = new b3Vec3();
        revolute.enableMotor = true;
        revolute.maxMotorTorque = 0.5f;
        revolute.lowerAngle = -0.3f * B3_PI;
        revolute.upperAngle = 0.8f * B3_PI;
        revolute.enableLimit = true;
        b3CreateRevoluteJoint(world, revolute);

        b3Pos linkAttach = new b3Pos(
                gearPosition2.x + GEAR_RADIUS + 2.0f * TOOTH_HALF_WIDTH + TOOTH_RADIUS,
                gearPosition2.y, 0.0f);
        b3Pos doorPosition = new b3Pos(linkAttach.x,
                linkAttach.y - (2.0f * LINK_COUNT * LINK_HALF_LENGTH + DOOR_HALF_HEIGHT), 0.0f);
        b3BodyId nearLink = createChain(world, follower,
                new b3Pos(linkAttach.x, linkAttach.y, -GEAR_Z));
        b3BodyId farLink = createChain(world, follower,
                new b3Pos(linkAttach.x, linkAttach.y, GEAR_Z));
        createDoor(world, ground, doorPosition, nearLink, farLink);
        createDebris(world, new SampleRandom());

        List<SampleControl> controls = List.of(
                SampleControl.toggle("motor", "Motor", () -> enableMotor[0], (Boolean value) -> {
                    enableMotor[0] = value;
                    b3RevoluteJoint_EnableMotor(driverJoint, value);
                    b3Joint_WakeBodies(driverJoint);
                }),
                SampleControl.decimal("motor-torque", "Max Torque", () -> motorTorque[0], (Float value) -> {
                    motorTorque[0] = value;
                    b3RevoluteJoint_SetMaxMotorTorque(driverJoint, value);
                    b3Joint_WakeBodies(driverJoint);
                }, 0.0f, 100000.0f, 5000.0f),
                SampleControl.decimal("motor-speed", "Speed", () -> motorSpeed[0], (Float value) -> {
                    motorSpeed[0] = value;
                    b3RevoluteJoint_SetMotorSpeed(driverJoint, value);
                    b3Joint_WakeBodies(driverJoint);
                }, -0.3f, 0.3f, 0.05f, 2));
        return new SampleScene("gear-lift", world, driver, null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void createMesh(b3WorldId world, b3BodyId ground) {
        b3Vec3[] vertices = new b3Vec3[64];
        for (int i = 0; i < 32; ++i) {
            vertices[2 * i] = new b3Vec3(SILHOUETTE[i][0], SILHOUETTE[i][1], -2.0f);
            vertices[2 * i + 1] = new b3Vec3(SILHOUETTE[i][0], SILHOUETTE[i][1], 2.0f);
        }
        int[] indices = new int[32 * 6 + CAP.length * 2];
        int cursor = 0;
        for (int i = 0; i < 32; ++i) {
            int j = (i + 1) % 32;
            int aLo = 2 * i;
            int aHi = aLo + 1;
            int bLo = 2 * j;
            int bHi = bLo + 1;
            indices[cursor++] = aLo;
            indices[cursor++] = bLo;
            indices[cursor++] = bHi;
            indices[cursor++] = aLo;
            indices[cursor++] = bHi;
            indices[cursor++] = aHi;
        }
        for (int k = 0; k < CAP.length; k += 3) {
            cursor = pushCap(indices, cursor, CAP[k], CAP[k + 1], CAP[k + 2], 1, true);
            cursor = pushCap(indices, cursor, CAP[k], CAP[k + 1], CAP[k + 2], 0, false);
        }
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(def, null, 0);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.customColor = b3_colorDarkSeaGreen;
        shapeDef.materials = new b3SurfaceMaterial[] { shapeDef.baseMaterial.copy() };
        shapeDef.materialCount = 1;
        b3CreateMeshShape(ground, shapeDef, mesh, b3Vec3_one);
        b3DestroyMesh(mesh);

        float lowerX = SILHOUETTE[0][0];
        float lowerY = SILHOUETTE[0][1];
        float upperX = lowerX;
        float upperY = lowerY;
        for (int i = 1; i < SILHOUETTE.length; ++i) {
            lowerX = Math.min(lowerX, SILHOUETTE[i][0]);
            lowerY = Math.min(lowerY, SILHOUETTE[i][1]);
            upperX = Math.max(upperX, SILHOUETTE[i][0]);
            upperY = Math.max(upperY, SILHOUETTE[i][1]);
        }
        float halfThick = 0.05f;
        b3Vec3 center = new b3Vec3(0.5f * (lowerX + upperX),
                0.5f * (lowerY + upperY), -2.0f - halfThick);
        b3CreateHullShape(ground, shapeDef, b3MakeOffsetBoxHull(
                0.5f * (upperX - lowerX), 0.5f * (upperY - lowerY), halfThick, center).base);
    }

    private static int pushCap(int[] indices, int cursor, int r0, int r1, int r2,
            int vertexOffset, boolean wantPositiveZ) {
        float cross = (SILHOUETTE[r1][0] - SILHOUETTE[r0][0]) *
                (SILHOUETTE[r2][1] - SILHOUETTE[r0][1]) -
                (SILHOUETTE[r1][1] - SILHOUETTE[r0][1]) *
                        (SILHOUETTE[r2][0] - SILHOUETTE[r0][0]);
        int v0 = 2 * r0 + vertexOffset;
        int v1 = 2 * r1 + vertexOffset;
        int v2 = 2 * r2 + vertexOffset;
        indices[cursor++] = v0;
        if ((cross > 0.0f) == wantPositiveZ) {
            indices[cursor++] = v1;
            indices[cursor++] = v2;
        } else {
            indices[cursor++] = v2;
            indices[cursor++] = v1;
        }
        return cursor;
    }

    private static b3HullData makeZCylinder(float radius, float zMin, float zMax, int sides) {
        b3Vec3[] points = new b3Vec3[2 * sides];
        for (int i = 0; i < sides; ++i) {
            float angle = 2.0f * B3_PI * i / sides;
            float c = (float) StrictMath.cos(angle);
            float s = (float) StrictMath.sin(angle);
            points[2 * i] = new b3Vec3(radius * c, radius * s, zMin);
            points[2 * i + 1] = new b3Vec3(radius * c, radius * s, zMax);
        }
        return b3CreateHull(points, points.length, points.length);
    }

    private static b3BodyId buildGearBody(b3WorldId world, b3Pos position, float toothCenterRadius,
            b3HullData diskNear, b3HullData diskFar, b3HullData axle) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(position);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.1f;
        shapeDef.baseMaterial.customColor = b3_colorSaddleBrown;
        b3CreateHullShape(body, shapeDef, diskNear);
        b3CreateHullShape(body, shapeDef, diskFar);
        shapeDef.baseMaterial.customColor = b3_colorSlateGray;
        b3CreateHullShape(body, shapeDef, axle);
        addTeeth(body, toothCenterRadius, -GEAR_Z);
        addTeeth(body, toothCenterRadius, GEAR_Z);
        return body;
    }

    private static void addTeeth(b3BodyId body, float centerRadius, float zCenter) {
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.1f;
        shapeDef.baseMaterial.customColor = b3_colorGray;
        float delta = 2.0f * B3_PI / 16.0f;
        float tipHalf = TOOTH_HALF_HEIGHT - TOOTH_RADIUS;
        b3Vec3[] local = {
                new b3Vec3(-TOOTH_HALF_WIDTH, -TOOTH_HALF_HEIGHT, -GEAR_HALF_DEPTH),
                new b3Vec3(-TOOTH_HALF_WIDTH, TOOTH_HALF_HEIGHT, -GEAR_HALF_DEPTH),
                new b3Vec3(-TOOTH_HALF_WIDTH, TOOTH_HALF_HEIGHT, GEAR_HALF_DEPTH),
                new b3Vec3(-TOOTH_HALF_WIDTH, -TOOTH_HALF_HEIGHT, GEAR_HALF_DEPTH),
                new b3Vec3(TOOTH_HALF_WIDTH, -tipHalf, -GEAR_HALF_DEPTH),
                new b3Vec3(TOOTH_HALF_WIDTH, tipHalf, -GEAR_HALF_DEPTH),
                new b3Vec3(TOOTH_HALF_WIDTH, tipHalf, GEAR_HALF_DEPTH),
                new b3Vec3(TOOTH_HALF_WIDTH, -tipHalf, GEAR_HALF_DEPTH)
        };
        for (int i = 0; i < 16; ++i) {
            b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, i * delta);
            b3Vec3 center = b3RotateVector(q, new b3Vec3(centerRadius, 0.0f, 0.0f));
            center.z = zCenter;
            b3Vec3[] points = new b3Vec3[8];
            for (int k = 0; k < 8; ++k) {
                points[k] = b3Add(center, b3RotateVector(q, local[k]));
            }
            b3HullData tooth = b3CreateHull(points, 8, 8);
            b3CreateHullShape(body, shapeDef, tooth);
            b3DestroyHull(tooth);
        }
    }

    private static b3BodyId createChain(b3WorldId world, b3BodyId top, b3Pos attach) {
        b3Capsule capsule = new b3Capsule(
                new b3Vec3(0.0f, -LINK_HALF_LENGTH, 0.0f),
                new b3Vec3(0.0f, LINK_HALF_LENGTH, 0.0f), LINK_RADIUS);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.customColor = b3_colorLightSteelBlue;
        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.maxMotorTorque = 0.05f;
        jointDef.enableMotor = true;
        jointDef.base.drawScale = 0.2f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3Pos position = new b3Pos(attach.x, attach.y - LINK_HALF_LENGTH, attach.z);
        b3BodyId previous = top;
        for (int i = 0; i < LINK_COUNT; ++i) {
            bodyDef.position = new b3Pos(position);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(body, shapeDef, capsule);
            b3Pos pivot = new b3Pos(position.x, position.y + LINK_HALF_LENGTH, attach.z);
            jointDef.base.bodyIdA = previous;
            jointDef.base.bodyIdB = body;
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(previous, pivot);
            jointDef.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
            b3CreateRevoluteJoint(world, jointDef);
            position.y -= 2.0f * LINK_HALF_LENGTH;
            previous = body;
        }
        return previous;
    }

    private static void createDoor(b3WorldId world, b3BodyId ground, b3Pos position,
            b3BodyId nearLink, b3BodyId farLink) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(position);
        b3BodyId door = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density *= 0.5f;
        shapeDef.baseMaterial.friction = 0.1f;
        shapeDef.baseMaterial.customColor = b3MakeDebugColor(b3_colorDarkCyan, b3_debugMaterialMetallic);
        b3CreateHullShape(door, shapeDef,
                b3MakeBoxHull(0.05f, DOOR_HALF_HEIGHT, DOOR_HALF_DEPTH).base);
        b3BodyId[] links = { nearLink, farLink };
        float[] depths = { -GEAR_Z, GEAR_Z };
        for (int i = 0; i < 2; ++i) {
            b3Pos pivot = new b3Pos(position.x, position.y + DOOR_HALF_HEIGHT, depths[i]);
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = links[i];
            jointDef.base.bodyIdB = door;
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(links[i], pivot);
            jointDef.base.localFrameB.p = new b3Vec3(0.0f, DOOR_HALF_HEIGHT, depths[i]);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 50.0f;
            b3CreateRevoluteJoint(world, jointDef);
        }
        b3Quat slideAxis = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
        b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = door;
        jointDef.base.localFrameA.p = b3Body_GetLocalPoint(ground, position);
        jointDef.base.localFrameA.q = slideAxis;
        jointDef.base.localFrameB.p = new b3Vec3();
        jointDef.base.localFrameB.q = slideAxis;
        jointDef.maxMotorForce = 200.0f;
        jointDef.enableMotor = true;
        jointDef.base.collideConnected = true;
        b3CreatePrismaticJoint(world, jointDef);
    }

    private static void createDebris(b3WorldId world, SampleRandom random) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.3f;
        int[] colors = { b3_colorGray, b3_colorGainsboro, b3_colorLightGray,
                b3_colorLightSlateGray, b3_colorDarkGray };
        b3HullData rock = b3CreateRock(ROCK_RADIUS);
        float x = -5.0f;
        for (int i = 0; i < 12; ++i) {
            float y = 6.5f - 0.25f * i;
            for (int j = 0; j < 10; ++j) {
                bodyDef.position = new b3Pos(x, y, random.range(-1.65f, 0.35f));
                bodyDef.rotation = random.quat();
                b3BodyId body = b3CreateBody(world, bodyDef);
                shapeDef.baseMaterial.customColor = colors[random.intRange(0, 4)];
                b3CreateHullShape(body, shapeDef, rock);
                y += 0.2f;
            }
            x += 0.3f;
        }
        b3DestroyHull(rock);
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static final class SampleRandom {
        private int seed = 12345;

        private int next() {
            int x = seed;
            x ^= x << 13;
            x ^= x >>> 17;
            x ^= x << 5;
            seed = x;
            return (int) (Integer.toUnsignedLong(x) % 32768L);
        }

        float range(float lower, float upper) {
            float r = (float) (next() & 32767) / 32767.0f;
            return (upper - lower) * r + lower;
        }

        int intRange(int lower, int upper) {
            return lower + next() % (upper - lower + 1);
        }

        b3Quat quat() {
            float u1 = range(0.0f, 1.0f);
            float u2 = range(0.0f, 2.0f * B3_PI);
            float u3 = range(0.0f, 2.0f * B3_PI);
            float a = (float) StrictMath.sqrt(1.0f - u1);
            float b = (float) StrictMath.sqrt(u1);
            return new b3Quat(new b3Vec3(
                    a * (float) StrictMath.sin(u2),
                    a * (float) StrictMath.cos(u2),
                    b * (float) StrictMath.sin(u3)),
                    b * (float) StrictMath.cos(u3));
        }
    }
}
