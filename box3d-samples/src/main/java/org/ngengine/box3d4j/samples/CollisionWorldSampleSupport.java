package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_SetMesh;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRay;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_colorAliceBlue;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct live/headless implementations of the world-backed collision samples.
 */
final class CollisionWorldSampleSupport {
    enum Kind {
        MESH_SCALE, SHAPE_CAST, OVERLAP_WORLD, LONG_RAY_CAST, INITIAL_OVERLAP
    }

    private static final b3WorldTransform IDENTITY = new b3WorldTransform(b3Pos_zero, b3Quat_identity);

    private CollisionWorldSampleSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        switch (kind) {
            case MESH_SCALE:
                return createMeshScale(hooks);
            case SHAPE_CAST:
                return createShapeCast(hooks);
            case OVERLAP_WORLD:
                return createOverlapWorld(hooks);
            case LONG_RAY_CAST:
                return createLongRayCast(hooks);
            case INITIAL_OVERLAP:
                return createInitialOverlap(hooks);
            default:
                throw new IllegalArgumentException("unsupported collision world sample " + kind);
        }
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3WorldId createWorld(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        return b3CreateWorld(worldDef);
    }

    private static SampleScene createMeshScale(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3MeshData mesh = b3CreateBoxMesh(b3Vec3_zero,
                new b3Vec3(0.5f, 0.5f, 0.5f), true);
        b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
        MeshScaleState state = new MeshScaleState(world, mesh);
        state.shape = b3CreateMeshShape(body, b3DefaultShapeDef(), mesh, state.scale);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.decimal("scale-x", "Scale X", () -> state.scale.x,
                        (Float value) -> state.setScale(value, state.scale.y, state.scale.z),
                        -2.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("scale-y", "Scale Y", () -> state.scale.y,
                        (Float value) -> state.setScale(state.scale.x, value, state.scale.z),
                        -2.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("scale-z", "Scale Z", () -> state.scale.z,
                        (Float value) -> state.setScale(state.scale.x, state.scale.y, value),
                        -2.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("start-y", "Start Y", () -> (float) state.start.y,
                        (Float value) -> state.start.y = value, -2.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("start-z", "Start Z", () -> (float) state.start.z,
                        (Float value) -> state.start.z = value, -2.0f, 2.0f, 0.1f, 1),
                SampleControl.toggle("sphere-cast", "Sphere cast", () -> state.sphereCast,
                        (Boolean value) -> state.sphereCast = value));
        SampleOverlay overlay = state::draw;
        return new SampleScene("mesh-scale", world, body, null,
                (float timeStep) -> state.query(), controls, true, () -> b3DestroyMesh(mesh), overlay);
    }

    private static SampleScene createShapeCast(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3BoxHull box = b3MakeBoxHull(0.6f, 0.6f, 0.6f);
        b3MeshData mesh = b3CreateTorusMesh(10, 12, 0.65f, 0.35f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int index = 0; index < 3; ++index) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-6.0f, 3.0f + 2.0f * index, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI);
            b3BodyId sphereBody = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(sphereBody, shapeDef, new b3Sphere(b3Vec3_zero, 0.9f));

            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-2.0f, 3.0f + 2.0f * index, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI);
            b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(capsuleBody, shapeDef,
                    new b3Capsule(new b3Vec3(-0.5f, 0.0f, 0.0f),
                            new b3Vec3(0.5f, 0.0f, 0.0f), 0.7f));

            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(2.0f, 3.0f + 2.0f * index, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI);
            b3BodyId hullBody = b3CreateBody(world, bodyDef);
            b3CreateHullShape(hullBody, shapeDef, box.base);

            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(6.0f, 3.0f + 2.0f * index, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI);
            b3BodyId meshBody = b3CreateBody(world, bodyDef);
            b3CreateMeshShape(meshBody, shapeDef, mesh, b3Vec3_one);
            focus = meshBody;
        }
        ShapeCastState state = new ShapeCastState(world);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.toggle("initial-overlap", "Initial overlap",
                        () -> state.initialOverlap, (Boolean value) -> state.initialOverlap = value),
                SampleControl.decimal("cast-offset-y", "Cast offset Y", () -> state.offset.y,
                        (Float value) -> state.offset.y = value, -10.0f, 10.0f, 0.25f, 2),
                SampleControl.decimal("cast-offset-z", "Cast offset Z", () -> state.offset.z,
                        (Float value) -> state.offset.z = value, -10.0f, 10.0f, 0.25f, 2));
        return new SampleScene("shape-cast", world, focus, null,
                (float timeStep) -> state.query(), controls, true, () -> b3DestroyMesh(mesh), state::draw);
    }

    private static SampleScene createOverlapWorld(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3World_SetGravity(world, b3Vec3_zero);
        b3BoxHull box = b3MakeBoxHull(0.6f, 0.6f, 0.6f);
        b3MeshData mesh = b3CreateTorusMesh(10, 12, 0.65f, 0.35f);
        b3HeightFieldData heightField = b3CreateWave(10, 10,
                b3MulSV(0.2f, b3Vec3_one), 0.03f, 0.09f, false);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int index = 0; index < 3; ++index) {
            int type = index;
            b3BodyDef bodyDef = body(type, -6.0f, 3.0f + 2.0f * index, 0.0f,
                    b3Vec3_axisX, 0.5f * B3_PI);
            b3BodyId sphereBody = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(sphereBody, shapeDef, new b3Sphere(b3Vec3_zero, 0.8f));

            bodyDef = body(type, -3.0f, 3.0f + 2.0f * index, 0.0f,
                    b3Vec3_axisZ, 0.25f * B3_PI);
            b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(capsuleBody, shapeDef,
                    new b3Capsule(new b3Vec3(-0.5f, 0.0f, 0.0f),
                            new b3Vec3(0.5f, 0.0f, 0.0f), 0.5f));

            bodyDef = body(type, 0.0f, 3.0f + 2.0f * index, 0.0f,
                    b3Vec3_axisZ, 0.25f * B3_PI);
            b3BodyId hullBody = b3CreateBody(world, bodyDef);
            b3CreateHullShape(hullBody, shapeDef, box.base);

            bodyDef = body(type, 3.0f, 3.0f + 2.0f * index, 0.0f,
                    b3Vec3_axisX, 0.5f * B3_PI);
            b3BodyId meshBody = b3CreateBody(world, bodyDef);
            b3CreateMeshShape(meshBody, shapeDef, mesh,
                    new b3Vec3(-0.5f, 1.5f, -1.0f));

            bodyDef = body(b3_staticBody, 5.0f, 2.0f + 2.0f * index, 0.0f,
                    b3Vec3_axisX, -0.5f * B3_PI);
            b3BodyId heightBody = b3CreateBody(world, bodyDef);
            b3CreateHeightFieldShape(heightBody, shapeDef, heightField);
            focus = heightBody;
        }
        OverlapState state = new OverlapState(world);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.decimal("cast-offset", "Cast offset", () -> state.offset,
                        (Float value) -> state.offset = value, -10.0f, 20.0f, 0.25f, 2));
        return new SampleScene("overlap-world", world, focus, null,
                (float timeStep) -> state.query(), controls, true, () -> {
                    b3DestroyHeightField(heightField);
                    b3DestroyMesh(mesh);
                }, state::draw);
    }

    private static SampleScene createLongRayCast(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3World_SetGravity(world, b3Vec3_zero);
        b3HullData hull = b3CreateRock(1.0f);
        b3MeshData mesh = b3CreateWaveMesh(8, 8, 0.5f, 0.25f, 0.2f, 0.2f);
        int heightCount = 9;
        b3Vec3 heightScale = b3MulSV(0.5f, b3Vec3_one);
        b3HeightFieldData heightField = b3CreateWave(heightCount, heightCount,
                heightScale, 0.08f, 0.16f, false);
        LongRayState state = new LongRayState(world);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position.x = state.targets[0].x;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, shapeDef, new b3Sphere(b3Vec3_zero, 1.0f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.position.x = state.targets[1].x;
        body = b3CreateBody(world, bodyDef);
        b3CreateCapsuleShape(body, shapeDef,
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f),
                        new b3Vec3(1.0f, 0.0f, 0.0f), 0.7f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.position.x = state.targets[2].x;
        body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, hull);

        bodyDef = b3DefaultBodyDef();
        bodyDef.position.x = state.targets[3].x;
        body = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(body, shapeDef, mesh, b3Vec3_one);

        float extentX = heightScale.x * (heightCount - 1);
        float extentZ = heightScale.z * (heightCount - 1);
        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(state.targets[4].x - 0.5f * extentX,
                0.0f, -0.5f * extentZ);
        focus = b3CreateBody(world, bodyDef);
        b3CreateHeightFieldShape(focus, shapeDef, heightField);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.decimal("ray-length", "Ray length (km)",
                        () -> state.rayLengthKilometers,
                        (Float value) -> state.rayLengthKilometers = value,
                        1.0f, 10000.0f, 1.0f, 0),
                SampleControl.decimal("cone-angle", "Cone angle", () -> state.coneAngle,
                        (Float value) -> state.coneAngle = value, 0.0f, 12.0f, 0.1f, 1));
        return new SampleScene("long-ray-cast", world, focus, null,
                (float timeStep) -> state.query(), controls, true, () -> {
                    b3DestroyHull(hull);
                    b3DestroyMesh(mesh);
                    b3DestroyHeightField(heightField);
                }, state::draw);
    }

    private static SampleScene createInitialOverlap(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3Vec3[] vertices = {
                new b3Vec3(-0.5f, 0.5f, 0.5f), new b3Vec3(-0.5f, 0.5f, -0.5f),
                new b3Vec3(-0.5f, -0.5f, -0.5f), new b3Vec3(-0.5f, -0.5f, 0.5f)
        };
        b3MeshDef meshDef = new b3MeshDef();
        meshDef.triangleCount = 2;
        meshDef.indices = new int[] { 0, 1, 2, 2, 3, 0 };
        meshDef.vertexCount = 4;
        meshDef.vertices = vertices;
        meshDef.useMedianSplit = false;
        b3MeshData mesh = b3CreateMesh(meshDef, null, 0);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 10.0f * B3_DEG_TO_RAD);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(body, b3DefaultShapeDef(), mesh, b3MulSV(4.0f, b3Vec3_one));
        InitialOverlapState state = new InitialOverlapState(world);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.toggle("initial-overlap", "Initial overlap",
                        () -> state.initialOverlap, (Boolean value) -> state.initialOverlap = value));
        return new SampleScene("initial-overlap", world, body, null,
                (float timeStep) -> state.query(), controls, true, () -> b3DestroyMesh(mesh), state::draw);
    }

    private static final class MeshScaleState {
        final b3WorldId world;
        final b3MeshData mesh;
        final b3Vec3 scale = new b3Vec3(1.0f, 1.0f, 1.0f);
        final b3Pos start = new b3Pos(-2.0f, 0.0f, 0.0f);
        b3ShapeId shape;
        boolean sphereCast = true;
        CollisionCastSupport.Context cast = new CollisionCastSupport.Context();
        b3RayResult ray = new b3RayResult();

        MeshScaleState(b3WorldId world, b3MeshData mesh) {
            this.world = world;
            this.mesh = mesh;
        }

        void setScale(float x, float y, float z) {
            scale.x = x;
            scale.y = y;
            scale.z = z;
            b3Shape_SetMesh(shape, mesh, scale);
        }

        void query() {
            b3Vec3 translation = new b3Vec3(4.0f, 0.0f, 0.0f);
            if (sphereCast) {
                cast = new CollisionCastSupport.Context();
                b3World_CastShape(world, start,
                        new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, 0.25f),
                        translation, b3DefaultQueryFilter(), CollisionCastSupport::closest, cast);
            } else {
                ray = b3World_CastRayClosest(world, start, translation, b3DefaultQueryFilter());
            }
        }

        void draw(SampleOverlay.Sink sink) {
            b3Vec3 translation = new b3Vec3(4.0f, 0.0f, 0.0f);
            b3Pos end = b3OffsetPos(start, translation);
            sink.point(start, 8.0f, b3_colorGreen);
            sink.point(end, 8.0f, b3_colorRed);
            sink.line(start, end, b3_colorWhite);
            if (sphereCast) {
                b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.25f);
                float fraction = cast.count > 0 ? cast.fractions[0] : 1.0f;
                sink.sphere(new b3WorldTransform(
                        b3OffsetPos(start, b3MulSV(fraction, translation)), b3Quat_identity),
                        sphere, cast.count > 0 ? b3_colorYellow : b3_colorGray);
                if (cast.count > 0) {
                    drawHit(sink, cast, 0);
                }
            } else if (ray.hit) {
                sink.line(ray.point, b3OffsetPos(ray.point, b3MulSV(0.5f, ray.normal)),
                        b3_colorGreen);
                sink.point(ray.point, 5.0f, b3_colorYellow);
            }
        }
    }

    private static final class ShapeCastState {
        final b3WorldId world;
        final b3Vec3 offset = new b3Vec3();
        final CollisionCastSupport.Context[] spheres = contexts(4);
        final CollisionCastSupport.Context[] capsules = contexts(4);
        final CollisionCastSupport.Context[] hulls = contexts(4);
        boolean initialOverlap;

        ShapeCastState(b3WorldId world) {
            this.world = world;
        }

        void query() {
            for (int i = 0; i < 4; ++i) {
                spheres[i] = castSphere(i);
                capsules[i] = castCapsule(i);
                hulls[i] = castHull(i);
            }
        }

        private CollisionCastSupport.Context castSphere(int index) {
            b3Vec3 center = b3Add(new b3Vec3(-6.0f + 4.0f * index, 3.0f, -5.0f), offset);
            return cast(new b3ShapeProxy(new b3Vec3[] { center }, 1, 0.3f));
        }

        private CollisionCastSupport.Context castCapsule(int index) {
            b3Vec3 base = b3Add(new b3Vec3(-6.0f + 4.0f * index, 5.0f, -5.0f), offset);
            b3Vec3 a = b3Add(new b3Vec3(-0.2f, -0.2f, -0.2f), base);
            b3Vec3 b = b3Add(new b3Vec3(0.2f, 0.2f, 0.2f), base);
            return cast(new b3ShapeProxy(new b3Vec3[] { a, b }, 2, 0.2f));
        }

        private CollisionCastSupport.Context castHull(int index) {
            b3Vec3 base = b3Add(new b3Vec3(-6.0f + 4.0f * index, 7.0f, -5.0f), offset);
            b3Quat q = b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f * B3_PI),
                    b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.25f * B3_PI),
                            b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI)));
            b3BoxHull box = b3MakeTransformedBoxHull(0.3f, 0.3f, 0.3f,
                    new b3Transform(base, q));
            return cast(new b3ShapeProxy(box.boxPoints, box.base.vertexCount, 0.0f));
        }

        private CollisionCastSupport.Context cast(b3ShapeProxy proxy) {
            CollisionCastSupport.Context result = new CollisionCastSupport.Context();
            result.initialOverlap = initialOverlap;
            b3World_CastShape(world, b3Pos_zero, proxy,
                    new b3Vec3(0.0f, 0.0f, 10.0f), b3DefaultQueryFilter(),
                    CollisionCastSupport::closest, result);
            return result;
        }

        void draw(SampleOverlay.Sink sink) {
            b3Vec3 translation = new b3Vec3(0.0f, 0.0f, 10.0f);
            for (int i = 0; i < 4; ++i) {
                b3Vec3 sphereCenter = b3Add(
                        new b3Vec3(-6.0f + 4.0f * i, 3.0f, -5.0f), offset);
                b3Sphere sphere = new b3Sphere(sphereCenter, 0.3f);
                sink.sphere(IDENTITY, sphere, b3_colorGreen);
                drawCastSphere(sink, sphere, spheres[i], translation);

                b3Vec3 base = b3Add(new b3Vec3(-6.0f + 4.0f * i, 5.0f, -5.0f), offset);
                b3Capsule capsule = new b3Capsule(
                        b3Add(new b3Vec3(-0.2f, -0.2f, -0.2f), base),
                        b3Add(new b3Vec3(0.2f, 0.2f, 0.2f), base), 0.2f);
                sink.capsule(IDENTITY, capsule, b3_colorGreen);
                drawCastCapsule(sink, capsule, capsules[i], translation);

                b3Vec3 hullBase = b3Add(
                        new b3Vec3(-6.0f + 4.0f * i, 7.0f, -5.0f), offset);
                b3Quat q = b3MulQuat(
                        b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f * B3_PI),
                        b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.25f * B3_PI),
                                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI)));
                b3BoxHull box = b3MakeTransformedBoxHull(0.3f, 0.3f, 0.3f,
                        new b3Transform(hullBase, q));
                sink.hull(IDENTITY, box.base, b3_colorGreen);
                float fraction = hulls[i].count > 0 ? hulls[i].fractions[0] : 1.0f;
                sink.hull(new b3WorldTransform(new b3Pos(b3MulSV(fraction, translation)),
                        b3Quat_identity), box.base,
                        hulls[i].count > 0 ? b3_colorRed : b3_colorGray);
                if (hulls[i].count > 0) {
                    drawHit(sink, hulls[i], 0);
                }
            }
            drawAxes(sink, b3Pos_zero, 1.0f);
        }

        private void drawCastSphere(SampleOverlay.Sink sink, b3Sphere sphere,
                CollisionCastSupport.Context result,
                b3Vec3 translation) {
            float fraction = result.count > 0 ? result.fractions[0] : 1.0f;
            sink.sphere(new b3WorldTransform(new b3Pos(b3MulSV(fraction, translation)),
                    b3Quat_identity), sphere, result.count > 0 ? b3_colorRed : b3_colorGray);
            if (result.count > 0) {
                drawHit(sink, result, 0);
            }
        }

        private void drawCastCapsule(SampleOverlay.Sink sink, b3Capsule capsule,
                CollisionCastSupport.Context result,
                b3Vec3 translation) {
            float fraction = result.count > 0 ? result.fractions[0] : 1.0f;
            sink.capsule(new b3WorldTransform(new b3Pos(b3MulSV(fraction, translation)),
                    b3Quat_identity), capsule, result.count > 0 ? b3_colorRed : b3_colorGray);
            if (result.count > 0) {
                drawHit(sink, result, 0);
            }
        }
    }

    private static final class OverlapState {
        final b3WorldId world;
        final boolean[] sphereHits = new boolean[5];
        final boolean[] capsuleHits = new boolean[5];
        final boolean[] hullHits = new boolean[5];
        float offset;

        OverlapState(b3WorldId world) {
            this.world = world;
        }

        void query() {
            for (int i = 0; i < 5; ++i) {
                b3Vec3 center = new b3Vec3(-6.0f + 3.0f * i, 3.0f, -5.0f + offset);
                sphereHits[i] = overlap(new b3ShapeProxy(new b3Vec3[] { center }, 1, 0.3f));
                b3Vec3 base = new b3Vec3(-6.0f + 3.0f * i, 5.0f, -5.0f + offset);
                b3Vec3 a = b3Add(new b3Vec3(-0.2f, -0.2f, -0.2f), base);
                b3Vec3 b = b3Add(new b3Vec3(0.2f, 0.2f, 0.2f), base);
                capsuleHits[i] = overlap(new b3ShapeProxy(new b3Vec3[] { a, b }, 2, 0.2f));
                b3BoxHull box = b3MakeTransformedBoxHull(0.3f, 0.3f, 0.3f,
                        new b3Transform(new b3Vec3(-6.0f + 3.0f * i, 7.0f,
                                -5.0f + offset), b3Quat_identity));
                hullHits[i] = overlap(new b3ShapeProxy(box.boxPoints,
                        box.base.vertexCount, 0.0f));
            }
        }

        boolean overlap(b3ShapeProxy proxy) {
            boolean[] hit = { false };
            b3World_OverlapShape(world, b3Pos_zero, proxy, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, Object context) -> {
                        hit[0] = true;
                        return false;
                    }, null);
            return hit[0];
        }

        void draw(SampleOverlay.Sink sink) {
            for (int i = 0; i < 5; ++i) {
                b3Vec3 center = new b3Vec3(-6.0f + 3.0f * i, 3.0f, -5.0f + offset);
                sink.sphere(IDENTITY, new b3Sphere(center, 0.3f),
                        sphereHits[i] ? b3_colorRed : b3_colorGreen);
                b3Vec3 base = new b3Vec3(-6.0f + 3.0f * i, 5.0f, -5.0f + offset);
                sink.capsule(IDENTITY, new b3Capsule(
                        b3Add(new b3Vec3(-0.2f, -0.2f, -0.2f), base),
                        b3Add(new b3Vec3(0.2f, 0.2f, 0.2f), base), 0.2f),
                        capsuleHits[i] ? b3_colorRed : b3_colorGreen);
                b3BoxHull box = b3MakeTransformedBoxHull(0.3f, 0.3f, 0.3f,
                        new b3Transform(new b3Vec3(-6.0f + 3.0f * i, 7.0f,
                                -5.0f + offset), b3Quat_identity));
                sink.hull(IDENTITY, box.base, hullHits[i] ? b3_colorRed : b3_colorGreen);
            }
            drawAxes(sink, b3Pos_zero, 0.4f);
        }
    }

    private static final class LongRayState {
        static final int SHAPE_COUNT = 5;
        static final int TRAIL_COUNT = 180;
        final b3WorldId world;
        final b3Pos[] targets = new b3Pos[SHAPE_COUNT];
        final b3Pos[][] trail = new b3Pos[SHAPE_COUNT][TRAIL_COUNT];
        final int[] trailNext = new int[SHAPE_COUNT];
        final int[] trailCount = new int[SHAPE_COUNT];
        final float[] failRate = new float[SHAPE_COUNT];
        final CastHit[] casts = new CastHit[SHAPE_COUNT];
        final CastHit[] truths = new CastHit[SHAPE_COUNT];
        float rayLengthKilometers = 1.0f;
        float coneAngle = 5.0f;
        float phase;
        b3Vec3 coneDirection = b3Vec3_axisY.copy();

        LongRayState(b3WorldId world) {
            this.world = world;
            for (int i = 0; i < SHAPE_COUNT; ++i) {
                targets[i] = new b3Pos((i - 2) * 5.0f, 2.5f, 0.0f);
                for (int j = 0; j < TRAIL_COUNT; ++j) {
                    trail[i][j] = new b3Pos();
                }
                casts[i] = new CastHit();
                truths[i] = new CastHit();
            }
        }

        void query() {
            phase += 2.0f * B3_PI / TRAIL_COUNT;
            if (phase > 2.0f * B3_PI) {
                phase -= 2.0f * B3_PI;
            }
            float angle = coneAngle * B3_DEG_TO_RAD;
            b3Vec3 tilted = b3RotateVector(
                    b3MakeQuatFromAxisAngle(b3Vec3_axisX, angle), b3Vec3_axisY);
            coneDirection = b3RotateVector(
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, phase), tilted);
            float farDistance = 1000.0f * rayLengthKilometers;
            for (int i = 0; i < SHAPE_COUNT; ++i) {
                truths[i] = castAlong(targets[i], coneDirection, 50.0f, 5.0f);
                casts[i] = castAlong(targets[i], coneDirection, farDistance, 5.0f);
                float fail = 0.0f;
                if (casts[i].hit) {
                    trail[i][trailNext[i]] = new b3Pos(casts[i].point);
                    trailNext[i] = (trailNext[i] + 1) % TRAIL_COUNT;
                    trailCount[i] = Math.min(TRAIL_COUNT, trailCount[i] + 1);
                } else if (truths[i].hit) {
                    fail = 1.0f;
                }
                failRate[i] = 0.95f * failRate[i] + 0.05f * fail;
            }
        }

        CastHit castAlong(b3Pos aim, b3Vec3 direction, float distance, float reach) {
            b3Pos origin = b3OffsetPos(aim, b3MulSV(distance, direction));
            b3Vec3 translation = b3MulSV(-(distance + reach), direction);
            CollisionCastSupport.Context context = new CollisionCastSupport.Context();
            b3World_CastRay(world, origin, translation, b3DefaultQueryFilter(),
                    CollisionCastSupport::closest, context);
            CastHit output = new CastHit();
            output.hit = context.count > 0;
            if (output.hit) {
                output.point = context.points[0];
                output.normal = context.normals[0];
            }
            return output;
        }

        void draw(SampleOverlay.Sink sink) {
            for (int i = 0; i < SHAPE_COUNT; ++i) {
                CastHit cast = casts[i];
                CastHit truth = truths[i];
                if (cast.hit) {
                    float error = truth.hit ? b3Length(b3SubPos(cast.point, truth.point)) : 0.0f;
                    sink.line(b3OffsetPos(cast.point, b3MulSV(3.0f, coneDirection)),
                            cast.point, b3_colorAqua);
                    sink.line(cast.point,
                            b3OffsetPos(cast.point, b3MulSV(1.5f, cast.normal)), b3_colorYellow);
                    sink.point(cast.point, 8.0f,
                            error < 0.05f ? b3_colorGreen : b3_colorOrange);
                } else if (truth.hit) {
                    sink.point(truth.point, 14.0f, b3_colorRed);
                    sink.line(b3OffsetPos(truth.point, b3MulSV(2.0f, coneDirection)),
                            b3OffsetPos(truth.point, b3MulSV(-2.0f, coneDirection)), b3_colorRed);
                } else {
                    sink.line(b3OffsetPos(targets[i], b3MulSV(2.0f, coneDirection)),
                            b3OffsetPos(targets[i], b3MulSV(-4.0f, coneDirection)), b3_colorGray);
                }
                int start = (trailNext[i] - trailCount[i] + TRAIL_COUNT) % TRAIL_COUNT;
                for (int j = 0; j < trailCount[i]; ++j) {
                    sink.point(trail[i][(start + j) % TRAIL_COUNT], 4.0f, b3_colorGreen);
                }
            }
        }
    }

    private static final class CastHit {
        b3Pos point = new b3Pos();
        b3Vec3 normal = new b3Vec3();
        boolean hit;
    }

    private static final class InitialOverlapState {
        final b3WorldId world;
        final b3Capsule capsule = new b3Capsule(
                new b3Vec3(-2.1f, -0.8f, 0.95f),
                new b3Vec3(-2.1f, 0.2f, 0.95f), 0.25f);
        boolean initialOverlap = true;
        CollisionCastSupport.Context cast = new CollisionCastSupport.Context();

        InitialOverlapState(b3WorldId world) {
            this.world = world;
        }

        void query() {
            cast = new CollisionCastSupport.Context();
            cast.initialOverlap = initialOverlap;
            b3World_CastShape(world, b3Pos_zero,
                    new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 },
                            2, capsule.radius),
                    b3Vec3_zero, b3DefaultQueryFilter(),
                    CollisionCastSupport::closest, cast);
        }

        void draw(SampleOverlay.Sink sink) {
            sink.capsule(IDENTITY, capsule,
                    cast.count > 0 ? b3_colorRed : b3_colorGreen);
            if (cast.count > 0) {
                sink.line(cast.points[0], b3OffsetPos(cast.points[0],
                        b3MulSV(0.5f, cast.normals[0])), b3_colorAliceBlue);
                sink.point(cast.points[0], 8.0f, b3_colorAliceBlue);
            }
            drawAxes(sink, b3Pos_zero, 1.0f);
        }
    }

    private static b3BodyDef body(int type, float x, float y, float z,
            b3Vec3 axis, float angle) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = type;
        bodyDef.position = new b3Pos(x, y, z);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(axis, angle);
        return bodyDef;
    }

    private static CollisionCastSupport.Context[] contexts(int count) {
        CollisionCastSupport.Context[] contexts = new CollisionCastSupport.Context[count];
        for (int i = 0; i < count; ++i) {
            contexts[i] = new CollisionCastSupport.Context();
        }
        return contexts;
    }

    private static void drawHit(SampleOverlay.Sink sink,
            CollisionCastSupport.Context context, int index) {
        sink.point(context.points[index], 5.0f, b3_colorYellow);
        sink.line(context.points[index], b3OffsetPos(context.points[index],
                b3MulSV(0.5f, context.normals[index])), b3_colorGreen);
    }

    private static void drawAxes(SampleOverlay.Sink sink, b3Pos origin, float length) {
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(length, 0.0f, 0.0f)), b3_colorRed);
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(0.0f, length, 0.0f)), b3_colorGreen);
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(0.0f, 0.0f, length)), b3_colorBlue);
    }
}
