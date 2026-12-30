package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorFloralWhite;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_colorMediumVioletRed;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct renderer-neutral port of Character / Mover ({@code BasicMover}).
 */
public final class BasicMover {
    private BasicMover() {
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
        State state = new State(world);

        b3MeshData level = ObjMeshLoader.createMeshData("data/meshes/test_map01.obj",
                1.0f, false, false, true, true);
        b3BodyId levelBody = b3CreateBody(world, b3DefaultBodyDef());
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.materials = levelMaterials();
        shapeDef.materialCount = shapeDef.materials.length;
        b3CreateMeshShape(levelBody, shapeDef, level, b3Vec3_one);
        addLevelBox(levelBody, shapeDef, new b3Vec3(4.0f, 1.0f, 14.0f), 0.0f);
        addLevelBox(levelBody, shapeDef, new b3Vec3(4.0f, 1.0f, 13.95f), 0.0f);
        addLevelBox(levelBody, shapeDef, new b3Vec3(5.8f, 1.0f, 13.7f),
                0.1f * B3_PI);
        b3DestroyMesh(level);

        b3MeshData stairs = ObjMeshLoader.createMeshData("data/meshes/stairs.obj",
                1.0f, false, false, true, true);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-10.0f, 0.0f, 0.0f);
        b3BodyId stairsBody = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(stairsBody, b3DefaultShapeDef(), stairs,
                new b3Vec3(0.75f, 0.75f, -1.5f));
        b3DestroyMesh(stairs);

        b3MeshData torus = b3CreateTorusMesh(10, 12, 2.0f, 1.0f);
        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-10.0f, 1.0f, -8.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
        b3BodyId torusBody = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(torusBody, b3DefaultShapeDef(), torus,
                new b3Vec3(-0.75f, 1.5f, 0.5f));
        b3DestroyMesh(torus);

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(20.0f, 0.0f, 0.0f);
        b3BodyId heightBody = b3CreateBody(world, bodyDef);
        b3HeightFieldData heightField = b3CreateWave(50, 50, b3Vec3_one,
                0.02f, 0.04f, true);
        shapeDef = b3DefaultShapeDef();
        shapeDef.materials = levelMaterials();
        shapeDef.materialCount = shapeDef.materials.length;
        b3CreateHeightFieldShape(heightBody, shapeDef, heightField);
        b3DestroyHeightField(heightField);

        addMoverCapsule(world, new b3Pos(0.0f, 1.4f, 6.0f),
                new CharacterMover.ShapeUserData(1.0f, true), false,
                b3_colorMediumVioletRed);
        addMoverCapsule(world, new b3Pos(0.0f, 1.4f, 5.0f),
                new CharacterMover.ShapeUserData(0.01f, false), true,
                b3_colorLimeGreen);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(7.0f, 5.0f, 0.0f);
        b3BodyId focus = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(focus, b3DefaultShapeDef(),
                new b3Sphere(b3Vec3_zero, 0.5f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(7.0f, 2.0f, -3.0f);
        b3BodyId ignoreBody = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.customColor = b3_colorFloralWhite;
        state.ignoreShape = b3CreateHullShape(ignoreBody, shapeDef,
                b3MakeBoxHull(0.5f, 0.25f, 0.5f).base);

        addDoor(world);

        SampleScene.StepHook beforeStep = (float timeStep) -> state.beforeStep(timeStep);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("forward", "Move forward", () -> state.throttle.x,
                        (Float value) -> state.throttle.x = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.decimal("right", "Move right", () -> state.throttle.y,
                        (Float value) -> state.throttle.y = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.toggle("sprint", "Sprint", () -> state.sprint,
                        (Boolean value) -> state.sprint = value),
                SampleControl.toggle("clip-velocity", "Clip velocity",
                        () -> state.clipVelocity, (Boolean value) -> state.clipVelocity = value),
                SampleControl.action("jump", "Jump", () -> state.mover.jump(5.0f)));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> sink.capsule(state.mover.transform(),
                state.mover.capsule(), b3_colorGreen);
        return new SampleScene("basic-mover", world, focus, beforeStep, null,
                controls, true, null, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3SurfaceMaterial[] levelMaterials() {
        b3SurfaceMaterial[] materials = new b3SurfaceMaterial[3];
        materials[0] = b3DefaultSurfaceMaterial();
        materials[0].friction = 0.6f;
        materials[1] = b3DefaultSurfaceMaterial();
        materials[1].friction = 0.6f;
        materials[1].restitution = 1.0f;
        materials[1].rollingResistance = 1.0f;
        materials[2] = b3DefaultSurfaceMaterial();
        materials[2].friction = 0.1f;
        materials[2].rollingResistance = 2.0f;
        return materials;
    }

    private static void addLevelBox(b3BodyId body, b3ShapeDef shapeDef,
            b3Vec3 position, float angle) {
        b3Transform transform = new b3Transform(position,
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, angle));
        b3CreateHullShape(body, shapeDef,
                b3MakeTransformedBoxHull(1.0f, 1.0f, 1.0f, transform).base);
    }

    private static void addMoverCapsule(b3WorldId world, b3Pos position,
            CharacterMover.ShapeUserData userData,
            boolean friendly, int color) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = position;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        if (friendly) {
            shapeDef.filter.categoryBits = 2L;
        }
        shapeDef.userData = userData;
        shapeDef.baseMaterial.customColor = color;
        b3CreateCapsuleShape(body, shapeDef,
                new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
                        new b3Vec3(0.0f, 0.5f, 0.0f), 0.3f));
    }

    private static void addDoor(b3WorldId world) {
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-2.0f, 1.6f, 0.0f);
        bodyDef.gravityScale = 2.0f;
        b3BodyId door = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1000.0f;
        b3CreateHullShape(door, shapeDef,
                b3MakeBoxHull(0.75f, 1.5f, 0.1f).base);

        b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        b3Vec3 offset = new b3Vec3(-0.75f, 0.0f, 0.0f);
        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = door;
        jointDef.base.localFrameA.p = b3Add(b3ToVec3(bodyDef.position), offset);
        jointDef.base.localFrameA.q = axisQuat;
        jointDef.base.localFrameB.p = offset;
        jointDef.base.localFrameB.q = axisQuat;
        jointDef.enableLimit = true;
        jointDef.lowerAngle = -90.0f * B3_DEG_TO_RAD;
        jointDef.upperAngle = 90.0f * B3_DEG_TO_RAD;
        jointDef.enableSpring = true;
        jointDef.hertz = 1.0f;
        jointDef.dampingRatio = 0.5f;
        jointDef.enableMotor = false;
        jointDef.maxMotorTorque = 100.0f;
        jointDef.base.drawScale = 2.0f;
        b3CreateRevoluteJoint(world, jointDef);
    }

    private static final class State {
        final CharacterMover mover;
        final b3Vec2 throttle = new b3Vec2();
        b3ShapeId ignoreShape = new b3ShapeId();
        boolean sprint;
        boolean clipVelocity = true;

        State(b3WorldId world) {
            mover = new CharacterMover(world, new b3Pos(7.5f, 0.75f, 9.0f));
        }

        void beforeStep(float timeStep) {
            mover.setSprint(sprint);
            mover.solveMove(timeStep, new b3Vec3(0.0f, 0.0f, -1.0f),
                    b3Vec3_axisX, throttle, clipVelocity,
                    new b3ShapeId[] { ignoreShape });
        }
    }
}
