package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorCornflowerBlue;
import static org.ngengine.box3d4j.B3.b3_colorDarkSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorGold;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorIndianRed;
import static org.ngengine.box3d4j.B3.b3_colorOliveDrab;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorPurple;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Character / Rigid Body and its s&amp;box-style controller.
 */
public final class RigidBodyCharacter {
    private RigidBodyCharacter() {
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

        addMesh(world, "data/meshes/test_map01.obj", new b3Pos(), b3Vec3_one,
                levelMaterials());
        addMesh(world, "data/meshes/stairs.obj", new b3Pos(-10.0f, 0.0f, 0.0f),
                new b3Vec3(0.75f, 0.75f, -1.5f), null);
        addMesh(world, "data/meshes/building.obj", new b3Pos(-5.0f, 0.0f, -10.0f),
                b3Vec3_one, null);
        addMesh(world, "data/meshes/voxel_mesh_01.obj",
                new b3Pos(10.0f, 0.0f, -10.0f), b3Vec3_one, null);
        addMesh(world, "data/meshes/voxel_mesh_02.obj",
                new b3Pos(10.0f, 0.0f, 10.0f), b3Vec3_one, null);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(20.0f, 0.0f, 0.0f);
        b3BodyId heightBody = b3CreateBody(world, bodyDef);
        b3HeightFieldData heightField = b3CreateWave(50, 50, b3Vec3_one,
                0.02f, 0.04f, true);
        b3ShapeDef heightDef = b3DefaultShapeDef();
        heightDef.materials = levelMaterials();
        heightDef.materialCount = heightDef.materials.length;
        b3CreateHeightFieldShape(heightBody, heightDef, heightField);
        b3DestroyHeightField(heightField);

        b3ShapeDef hullDef = b3DefaultShapeDef();
        hullDef.baseMaterial.friction = 0.6f;
        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(6.0f, 1.0f, 4.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ,
                -20.0f * B3_DEG_TO_RAD);
        hullDef.baseMaterial.customColor = b3_colorOliveDrab;
        addHull(world, bodyDef, hullDef, 3.0f, 0.15f, 1.5f);

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(6.0f, 2.0f, -4.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ,
                -50.0f * B3_DEG_TO_RAD);
        hullDef.baseMaterial.customColor = b3_colorIndianRed;
        addHull(world, bodyDef, hullDef, 2.5f, 0.15f, 1.5f);

        hullDef.baseMaterial.customColor = b3_colorSlateGray;
        for (int i = 0; i < 3; ++i) {
            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-4.0f + 3.5f * i, 1.2f, -5.0f);
            addHull(world, bodyDef, hullDef, 1.2f, 0.15f, 1.2f);
        }

        hullDef.baseMaterial.customColor = b3_colorCornflowerBlue;
        for (int i = 0; i < 5; ++i) {
            float lipHeight = 0.05f + 0.08f * i;
            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-8.0f, lipHeight, -1.0f + 2.0f * i);
            addHull(world, bodyDef, hullDef, 1.0f, lipHeight, 0.6f);
        }

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 1.5f, 10.0f);
        hullDef.baseMaterial.customColor = b3_colorDarkSlateGray;
        addHull(world, bodyDef, hullDef, 4.0f, 1.5f, 0.2f);

        hullDef.baseMaterial.customColor = b3_colorGold;
        for (int i = 0; i < 3; ++i) {
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(3.0f + 1.5f * i, 0.5f, 0.0f);
            addHull(world, bodyDef, hullDef, 0.4f, 0.4f, 0.4f);
        }

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-3.0f, 1.0f, 0.0f);
        b3BodyId sphereBody = b3CreateBody(world, bodyDef);
        hullDef.baseMaterial.customColor = b3_colorOrange;
        b3CreateSphereShape(sphereBody, hullDef,
                new b3Sphere(b3Vec3_zero, 0.5f));

        SampleScene.StepHook beforeStep = state::beforeStep;
        SampleScene.StepHook afterStep = state::afterStep;
        List<SampleControl> controls = List.of(
                SampleControl.decimal("forward", "Move forward", () -> state.throttle.x,
                        (Float value) -> state.throttle.x = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.decimal("right", "Move right", () -> state.throttle.y,
                        (Float value) -> state.throttle.y = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.toggle("sprint", "Sprint", () -> state.sprint,
                        (Boolean value) -> state.sprint = value),
                SampleControl.toggle("debug", "Debug overlays", () -> state.debug,
                        (Boolean value) -> state.debug = value),
                SampleControl.action("jump", "Jump", state.controller::jump));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            if (!state.debug) {
                return;
            }
            b3Pos position = b3Body_GetPosition(state.controller.bodyId);
            b3Vec3 velocity = b3Body_GetLinearVelocity(state.controller.bodyId);
            sink.line(position, b3OffsetPos(position, velocity), b3_colorPurple);
            sink.line(position, b3OffsetPos(position,
                    state.controller.lastWishVelocity), b3_colorOrange);
            sink.point(state.controller.massCenterWorld, 8.0f, b3_colorYellow);
            if (state.controller.onGround) {
                b3Pos bottom = new b3Pos(position.x,
                        position.y - RigidBodyCharacterController.TOTAL_HEIGHT * 0.5f,
                        position.z);
                sink.line(bottom, b3OffsetPos(bottom,
                        b3MulSV(0.3f, state.controller.groundNormal)), b3_colorGreen);
            }
        };
        return new SampleScene("rigid-body-character", world,
                state.controller.bodyId, beforeStep, afterStep, controls, true, null,
                overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addMesh(b3WorldId world, String resource, b3Pos position,
            b3Vec3 scale, b3SurfaceMaterial[] materials) {
        b3MeshData mesh = ObjMeshLoader.createMeshData(resource, 1.0f, false,
                false, true, true);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = position;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        if (materials != null) {
            shapeDef.materials = materials;
            shapeDef.materialCount = materials.length;
        }
        b3CreateMeshShape(body, shapeDef, mesh, scale);
        b3DestroyMesh(mesh);
    }

    private static void addHull(b3WorldId world, b3BodyDef bodyDef,
            b3ShapeDef shapeDef, float x, float y, float z) {
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, b3MakeBoxHull(x, y, z).base);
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

    private static final class State {
        final RigidBodyCharacterController controller;
        final b3Vec2 throttle = new b3Vec2();
        boolean sprint;
        boolean debug = true;

        State(b3WorldId world) {
            controller = new RigidBodyCharacterController(world,
                    new b3Pos(7.5f, 2.0f, 9.0f));
        }

        void beforeStep(float timeStep) {
            controller.sprint = sprint && controller.onGround;
            controller.preStep(timeStep, new b3Vec3(0.0f, 0.0f, -1.0f),
                    b3Vec3_axisX, throttle);
        }

        void afterStep(float timeStep) {
            controller.postStep(timeStep);
        }
    }
}
