package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_SetMesh;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct live/headless port of Mesh / Reflection, including all twenty humans.
 */
public final class MeshReflection {
    private MeshReflection() {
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
        List<SampleControl> controls = List.of(
                signControl("sign-x", "Scale X", () -> state.scale.x,
                        (Float value) -> state.setScale(value, state.scale.y, state.scale.z)),
                signControl("sign-y", "Scale Y", () -> state.scale.y,
                        (Float value) -> state.setScale(state.scale.x, value, state.scale.z)),
                signControl("sign-z", "Scale Z", () -> state.scale.z,
                        (Float value) -> state.setScale(state.scale.x, state.scale.y, value)));
        return new SampleScene("mesh-reflection", world, state.focusBody, null,
                null, controls, true, state::close);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static SampleControl signControl(String id, String label,
            java.util.function.Supplier<Float> value,
            java.util.function.Consumer<Float> setter) {
        return SampleControl.choice(id, label, new String[] { "Negative", "Positive" },
                () -> value.get() < 0.0f ? 0 : 1, (int choice) -> setter.accept(choice == 0 ? -1.0f : 1.0f));
    }

    static final class State {
        final b3WorldId world;
        final b3MeshData gridMesh;
        final b3MeshData buildingMesh;
        final b3ShapeId reflectedShape;
        final b3BodyId focusBody;
        final b3Vec3 scale = new b3Vec3(-1.0f, 1.0f, 1.0f);
        final Human[] humans = new Human[20];

        State(b3WorldId world) {
            this.world = world;
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3ShapeDef shapeDef = b3DefaultShapeDef();

            b3BodyId gridBody = b3CreateBody(world, bodyDef);
            gridMesh = b3CreateGridMesh(20, 20, 2.0f, 2, true);
            b3CreateMeshShape(gridBody, shapeDef, gridMesh, b3Vec3_one);

            buildingMesh = ObjMeshLoader.createMeshData("data/meshes/building.obj",
                    1.0f, false, false, true, true);
            b3ShapeDef meshShapeDef = b3DefaultShapeDef();
            b3SurfaceMaterial material0 = b3DefaultSurfaceMaterial();
            material0.friction = 0.6f;
            b3SurfaceMaterial material1 = b3DefaultSurfaceMaterial();
            material1.friction = 0.0f;
            material1.restitution = 0.95f;
            material1.userMaterialId = 1;
            b3SurfaceMaterial material2 = b3DefaultSurfaceMaterial();
            material2.friction = 0.2f;
            material2.restitution = 0.2f;
            material2.userMaterialId = 2;
            meshShapeDef.materials = new b3SurfaceMaterial[] { material0, material1, material2 };
            meshShapeDef.materialCount = 3;

            bodyDef.position = new b3Pos(-10.0f, 0.0f, 0.0f);
            b3BodyId buildingBody = b3CreateBody(world, bodyDef);
            b3CreateMeshShape(buildingBody, meshShapeDef, buildingMesh, b3Vec3_one);
            bodyDef.position = new b3Pos(10.0f, 0.0f, 0.0f);
            b3BodyId reflectedBody = b3CreateBody(world, bodyDef);
            reflectedShape = b3CreateMeshShape(reflectedBody, meshShapeDef,
                    buildingMesh, scale);

            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(6.0f, 15.0f, 0.0f);
            b3BodyId sphereBody = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.rollingResistance = 0.2f;
            shapeDef.baseMaterial.userMaterialId = 42;
            b3CreateSphereShape(sphereBody, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));
            focusBody = sphereBody;

            bodyDef.position = new b3Pos(9.0f, 15.0f, 0.0f);
            b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.rollingResistance = 0.2f;
            shapeDef.baseMaterial.userMaterialId = 11;
            b3CreateCapsuleShape(capsuleBody, shapeDef, new b3Capsule(
                    new b3Vec3(-0.5f, 0.5f, 0.0f),
                    new b3Vec3(0.5f, 0.0f, 0.0f), 0.25f));

            bodyDef.position = new b3Pos(12.0f, 15.0f, 0.0f);
            b3BodyId hullBody = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.userMaterialId = 555;
            b3CreateHullShape(hullBody, shapeDef,
                    b3MakeBoxHull(0.25f, 0.5f, 0.75f).base);

            for (int i = 0; i < humans.length; ++i) {
                humans[i] = new Human();
                humans[i].create(world, new b3Pos(-14.0f + 1.5f * i, 8.0f, 0.0f),
                        5.0f, 1.0f, 0.7f, i, null, false);
            }
        }

        void setScale(float x, float y, float z) {
            scale.set(x, y, z);
            b3Shape_SetMesh(reflectedShape, buildingMesh, scale);
        }

        void close() {
            for (Human human : humans) {
                human.destroy();
            }
            b3DestroyMesh(gridMesh);
            b3DestroyMesh(buildingMesh);
        }
    }
}
