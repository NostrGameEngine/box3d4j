package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_ComputeAABB;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRay;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3_capsuleShape;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_heightShape;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_meshShape;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CastResultFcn;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct renderer-neutral port of Collision / Cast World.
 */
public final class CastWorld {
    private CastWorld() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(world);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.choice("cast-type", "Cast type",
                        new String[] { "Ray", "Sphere", "Capsule", "Box" },
                        () -> state.castType, (int value) -> state.castType = value),
                SampleControl.decimal("radius", "Radius", () -> state.castRadius,
                        (Float value) -> state.castRadius = value, 0.1f, 2.0f, 0.1f, 1),
                SampleControl.choice("mode", "Mode",
                        new String[] { "Any", "Closest", "Multiple", "Sorted" },
                        () -> state.mode, (int value) -> state.mode = value),
                SampleControl.toggle("initial-overlap", "Initial overlap",
                        () -> state.initialOverlap, (Boolean value) -> state.initialOverlap = value),
                SampleControl.action("spheres", "Spheres", () -> state.createShapes(b3_sphereShape, 10)),
                SampleControl.action("capsules", "Capsules", () -> state.createShapes(b3_capsuleShape, 10)),
                SampleControl.action("hulls", "Hulls", () -> state.createShapes(b3_hullShape, 10)),
                SampleControl.action("meshes", "Meshes", () -> state.createShapes(b3_meshShape, 1)),
                SampleControl.action("height-field", "Height field",
                        () -> state.createShapes(b3_heightShape, 1)),
                SampleControl.action("destroy-shape", "Destroy shape", state::destroyBody),
                SampleControl.decimal("origin-x", "Origin X", () -> (float) state.origin.x,
                        (Float value) -> state.origin.x = value, -100.0f, 100.0f, 1.0f, 1),
                SampleControl.decimal("origin-y", "Origin Y", () -> (float) state.origin.y,
                        (Float value) -> state.origin.y = value, -100.0f, 100.0f, 1.0f, 1),
                SampleControl.decimal("origin-z", "Origin Z", () -> (float) state.origin.z,
                        (Float value) -> state.origin.z = value, -100.0f, 100.0f, 1.0f, 1),
                SampleControl.decimal("translation-x", "Translation X", () -> state.translation.x,
                        (Float value) -> state.translation.x = value, -100.0f, 100.0f, 1.0f, 1),
                SampleControl.decimal("translation-y", "Translation Y", () -> state.translation.y,
                        (Float value) -> state.translation.y = value, -100.0f, 100.0f, 1.0f, 1),
                SampleControl.decimal("translation-z", "Translation Z", () -> state.translation.z,
                        (Float value) -> state.translation.z = value, -100.0f, 100.0f, 1.0f, 1));
        return new SampleScene("cast-world", world, new b3BodyId(), null,
                (float timeStep) -> state.query(), controls, true, state::close, state::draw);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        private static final int MAX_COUNT = 64;
        private static final int IGNORE_BASE = 7;
        final b3WorldId world;
        final b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.9f);
        final b3Capsule capsule = new b3Capsule(new b3Vec3(-0.5f, 0.0f, 0.0f),
                new b3Vec3(0.5f, 0.0f, 0.0f), 0.8f);
        final b3BoxHull box = b3MakeBoxHull(0.6f, 0.6f, 0.6f);
        final b3MeshData mesh = b3CreateTorusMesh(10, 12, 0.65f, 0.35f);
        final b3HeightFieldData heightField = b3CreateWave(10, 10,
                b3MulSV(0.5f, b3Vec3_one), 0.03f, 0.09f, false);
        final b3BodyId[] bodies = new b3BodyId[MAX_COUNT];
        final SampleRandom random = new SampleRandom(12345);
        final b3Pos origin = new b3Pos(-20.0f, 10.0f, 0.0f);
        final b3Vec3 translation = new b3Vec3(20.0f, 10.0f, 0.0f);
        int bodyIndex;
        int mode = 1;
        int castType;
        float castRadius = 0.5f;
        boolean initialOverlap;
        CollisionCastSupport.Context cast = new CollisionCastSupport.Context();
        b3HullData castBox;

        State(b3WorldId world) {
            this.world = world;
            for (int i = 0; i < bodies.length; ++i) {
                bodies[i] = new b3BodyId();
            }
        }

        void createShapes(int shapeType, int count) {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            for (int i = 0; i < count; ++i) {
                if (b3Body_IsValid(bodies[bodyIndex])) {
                    b3DestroyBody(bodies[bodyIndex]);
                }
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.gravityScale = 0.0f;
                if (bodyIndex % 3 == 0) {
                    bodyDef.type = b3_kinematicBody;
                } else if (bodyIndex % 2 == 0) {
                    bodyDef.type = b3_dynamicBody;
                } else {
                    bodyDef.type = b3_staticBody;
                }
                if (shapeType == b3_heightShape) {
                    bodyDef.type = b3_staticBody;
                }
                b3Vec3 p = random.uniform(-20.0f, 20.0f);
                bodyDef.position = new b3Pos(p);
                b3Vec3 axis = b3Normalize(random.uniform(-1.0f, 1.0f));
                bodyDef.rotation = b3MakeQuatFromAxisAngle(axis,
                        random.range(-B3_PI, B3_PI));
                b3BodyId body = b3CreateBody(world, bodyDef);
                shapeDef.userData = (bodyIndex & IGNORE_BASE) == IGNORE_BASE ? 1 : 0;
                switch (shapeType) {
                    case b3_sphereShape:
                        shapeDef.baseMaterial.userMaterialId = 11;
                        b3CreateSphereShape(body, shapeDef, sphere);
                        break;
                    case b3_capsuleShape:
                        shapeDef.baseMaterial.userMaterialId = 22;
                        b3CreateCapsuleShape(body, shapeDef, capsule);
                        break;
                    case b3_hullShape:
                        shapeDef.baseMaterial.userMaterialId = 33;
                        b3CreateHullShape(body, shapeDef, box.base);
                        break;
                    case b3_meshShape:
                        shapeDef.baseMaterial.userMaterialId = 44;
                        b3CreateMeshShape(body, shapeDef, mesh,
                                new b3Vec3(4.0f, 3.0f, -2.0f));
                        break;
                    case b3_heightShape:
                        shapeDef.baseMaterial.userMaterialId = 55;
                        shapeDef.materials = materials(111, 222, 333);
                        shapeDef.materialCount = 3;
                        b3CreateHeightFieldShape(body, shapeDef, heightField);
                        break;
                    default:
                        throw new IllegalArgumentException("invalid cast-world shape " + shapeType);
                }
                bodies[bodyIndex] = body;
                bodyIndex = (bodyIndex + 1) % MAX_COUNT;
            }
            query();
        }

        void destroyBody() {
            for (int i = 0; i < bodies.length; ++i) {
                if (b3Body_IsValid(bodies[i])) {
                    b3DestroyBody(bodies[i]);
                    bodies[i] = new b3BodyId();
                    query();
                    return;
                }
            }
        }

        void query() {
            cast = new CollisionCastSupport.Context();
            cast.initialOverlap = initialOverlap;
            b3CastResultFcn callback;
            switch (mode) {
                case 0:
                    callback = CollisionCastSupport::any;
                    break;
                case 1:
                    callback = CollisionCastSupport::closest;
                    break;
                case 2:
                    callback = CollisionCastSupport::multiple;
                    break;
                case 3:
                    callback = CollisionCastSupport::sorted;
                    break;
                default:
                    throw new IllegalStateException("invalid cast mode " + mode);
            }
            if (castType == 0) {
                b3World_CastRay(world, origin, translation, b3DefaultQueryFilter(), callback, cast);
                castBox = null;
                return;
            }
            b3ShapeProxy proxy;
            if (castType == 1) {
                proxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, castRadius);
                castBox = null;
            } else if (castType == 2) {
                proxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero,
                        new b3Vec3(0.0f, 1.0f, 0.0f) }, 2, castRadius);
                castBox = null;
            } else if (castType == 3) {
                b3Vec3 extent = new b3Vec3(castRadius, 0.5f * castRadius,
                        0.25f * castRadius);
                b3BoxHull castHull = b3MakeBoxHull(extent.x, extent.y, extent.z);
                castBox = castHull.base;
                proxy = new b3ShapeProxy(castHull.boxPoints,
                        castHull.base.vertexCount, 0.0f);
            } else {
                throw new IllegalStateException("invalid cast type " + castType);
            }
            b3World_CastShape(world, origin, proxy, translation, b3DefaultQueryFilter(),
                    callback, cast);
        }

        void draw(SampleOverlay.Sink sink) {
            b3Pos end = b3OffsetPos(origin, translation);
            sink.line(origin, end, b3_colorAqua);
            sink.point(origin, 10.0f, b3_colorGreen);
            if (cast.count > 0) {
                int[] colors = { b3_colorRed, b3_colorGreen, b3_colorBlue };
                for (int i = 0; i < cast.count; ++i) {
                    int color = colors[i];
                    sink.point(cast.points[i], 10.0f, color);
                    sink.line(cast.points[i], b3OffsetPos(cast.points[i],
                            b3MulSV(0.5f, cast.normals[i])),
                            castType == 0 ? color : b3_colorOrange);
                    drawCastShape(sink, cast.fractions[i], color);
                }
            } else {
                drawCastShape(sink, 1.0f, b3_colorGray);
            }
            for (int i = 0; i < bodies.length; ++i) {
                if ((i & IGNORE_BASE) == IGNORE_BASE && b3Body_IsValid(bodies[i])) {
                    drawBounds(sink, b3Body_ComputeAABB(bodies[i]), b3_colorYellow);
                }
            }
        }

        void drawCastShape(SampleOverlay.Sink sink, float fraction, int color) {
            if (castType == 0) {
                return;
            }
            b3WorldTransform transform = new b3WorldTransform(
                    b3OffsetPos(origin, b3MulSV(fraction, translation)), b3Quat_identity);
            if (castType == 1) {
                sink.sphere(transform, new b3Sphere(b3Vec3_zero, castRadius), color);
            } else if (castType == 2) {
                sink.capsule(transform, new b3Capsule(b3Vec3_zero,
                        new b3Vec3(0.0f, 1.0f, 0.0f), castRadius), color);
            } else if (castType == 3 && castBox != null) {
                sink.hull(transform, castBox, color);
            }
        }

        void close() {
            b3DestroyMesh(mesh);
            b3DestroyHeightField(heightField);
        }
    }

    private static b3SurfaceMaterial[] materials(long a, long b, long c) {
        b3SurfaceMaterial[] materials = { new b3SurfaceMaterial(),
                new b3SurfaceMaterial(), new b3SurfaceMaterial() };
        materials[0].userMaterialId = a;
        materials[1].userMaterialId = b;
        materials[2].userMaterialId = c;
        return materials;
    }

    private static void drawBounds(SampleOverlay.Sink sink, b3AABB aabb, int color) {
        float x0 = aabb.lowerBound.x;
        float y0 = aabb.lowerBound.y;
        float z0 = aabb.lowerBound.z;
        float x1 = aabb.upperBound.x;
        float y1 = aabb.upperBound.y;
        float z1 = aabb.upperBound.z;
        b3Pos[] p = {
                new b3Pos(x0, y0, z0), new b3Pos(x1, y0, z0),
                new b3Pos(x1, y1, z0), new b3Pos(x0, y1, z0),
                new b3Pos(x0, y0, z1), new b3Pos(x1, y0, z1),
                new b3Pos(x1, y1, z1), new b3Pos(x0, y1, z1)
        };
        int[][] edges = { { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 }, { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
                { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
        for (int[] edge : edges) {
            sink.line(p[edge[0]], p[edge[1]], color);
        }
    }
}
