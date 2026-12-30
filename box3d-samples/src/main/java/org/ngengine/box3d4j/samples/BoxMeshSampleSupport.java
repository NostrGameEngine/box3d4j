package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_SetMesh;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared one-to-one setup for the upstream Mesh / Big Box and Mesh / Box samples.
 */
final class BoxMeshSampleSupport {
    enum Kind {
        BIG_BOX, BOX
    }

    private BoxMeshSampleSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(kind, world);
        List<SampleControl> controls = List.of(
                SampleControl.choice("shape", "Shape",
                        new String[] { "Sphere", "Capsule", "Box", "Cylinder" },
                        () -> state.shapeType, state::setShapeType),
                SampleControl.decimal("scale-x", "Scale X", () -> state.scale.x,
                        state::setScaleX, -2.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("scale-z", "Scale Z", () -> state.scale.z,
                        state::setScaleZ, -2.0f, 2.0f, 0.1f, 1));
        return new SampleScene(kind == Kind.BIG_BOX ? "big-box-mesh" : "box-mesh",
                world, state.focusBody, null, null, controls, true, state::close,
                SampleOverlaySupport.axes(
                        new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f));
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State {
        final Kind kind;
        final b3WorldId world;
        final b3BodyId focusBody = new b3BodyId();
        final b3Vec3 scale = b3Vec3_one.copy();
        final b3MeshData boxMesh;
        final b3HullData cylinderHull;
        final b3ShapeId meshShape;
        int shapeType;

        State(Kind kind, b3WorldId world) {
            this.kind = kind;
            this.world = world;
            b3ShapeDef meshShapeDef = b3DefaultShapeDef();
            b3BodyDef meshBodyDef = b3DefaultBodyDef();
            if (kind == Kind.BIG_BOX) {
                b3BodyId ground = b3CreateBody(world, meshBodyDef);
                boxMesh = b3CreateBoxMesh(new b3Vec3(0.0f, -1.0f, 0.0f),
                        new b3Vec3(50.0f, 1.0f, 50.0f), true);
                meshShapeDef.baseMaterial.friction = 0.5f;
                meshShape = b3CreateMeshShape(ground, meshShapeDef, boxMesh, scale);
                cylinderHull = b3CreateCylinder(0.3f, 0.15f, 0.0f, 32);
                shapeType = 3;
            } else {
                addGroundBox(world, 20.0f);
                meshBodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
                meshBodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                        0.25f * B3_PI);
                b3BodyId meshBody = b3CreateBody(world, meshBodyDef);
                boxMesh = b3CreateBoxMesh(new b3Vec3(0.0f, 1.0f, 0.0f),
                        new b3Vec3(1.0f, 1.0f, 1.0f), true);
                meshShape = b3CreateMeshShape(meshBody, meshShapeDef, boxMesh, scale);
                cylinderHull = b3CreateCylinder(1.0f, 0.75f, 0.0f, 8);
                shapeType = 2;
            }
            spawn();
        }

        void setShapeType(int value) {
            shapeType = Math.max(0, Math.min(3, value));
            spawn();
        }

        void setScaleX(float value) {
            scale.x = value;
            b3Shape_SetMesh(meshShape, boxMesh, scale);
        }

        void setScaleZ(float value) {
            scale.z = value;
            b3Shape_SetMesh(meshShape, boxMesh, scale);
        }

        private void spawn() {
            if (b3Body_IsValid(focusBody)) {
                b3DestroyBody(focusBody);
            }
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            if (kind == Kind.BIG_BOX) {
                bodyDef.position = new b3Pos(0.5f, 0.0f, 0.0f);
            } else {
                bodyDef.position = new b3Pos(0.0f,
                        shapeType == 3 ? 1.0f : 1.5f, 0.0f);
            }
            copyId(focusBody, b3CreateBody(world, bodyDef));

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            if (kind == Kind.BIG_BOX) {
                shapeDef.baseMaterial.rollingResistance = 0.05f;
            }
            switch (shapeType) {
                case 0:
                    b3CreateSphereShape(focusBody, shapeDef,
                            new b3Sphere(new b3Vec3(), 0.5f));
                    break;
                case 1:
                    if (kind == Kind.BIG_BOX) {
                        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
                        material.rollingResistance = 0.1f;
                        shapeDef.materials = new b3SurfaceMaterial[] { material };
                        shapeDef.materialCount = 1;
                        b3CreateCapsuleShape(focusBody, shapeDef, new b3Capsule(
                                new b3Vec3(0.0f, 0.0f, 1.276f),
                                new b3Vec3(0.0f, 0.0f, 0.476f), 0.15f));
                    } else {
                        b3CreateCapsuleShape(focusBody, shapeDef, new b3Capsule(
                                new b3Vec3(-0.5f, 0.0f, 0.0f),
                                new b3Vec3(0.5f, 0.0f, 0.0f), 0.1f));
                    }
                    break;
                case 2:
                    b3CreateHullShape(focusBody, shapeDef,
                            b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
                    break;
                case 3:
                    b3CreateHullShape(focusBody, shapeDef, cylinderHull);
                    break;
                default:
                    throw new AssertionError(shapeType);
            }
        }

        void close() {
            b3DestroyHull(cylinderHull);
            b3DestroyMesh(boxMesh);
        }
    }

    private static void addGroundBox(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
