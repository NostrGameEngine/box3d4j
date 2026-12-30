package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CloneAndTransformHull;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3ExplosionDef;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct implementations of the Explosion, Height Field, and Hull benchmarks.
 */
final class BenchmarkQuerySupport {
    enum Kind {
        EXPLOSION, HEIGHT_FIELD, HULL
    }

    private static final b3WorldTransform IDENTITY = new b3WorldTransform(b3Pos_zero, b3Quat_identity);

    private BenchmarkQuerySupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        switch (kind) {
            case EXPLOSION:
                return explosion(hooks);
            case HEIGHT_FIELD:
                return heightField(hooks);
            case HULL:
                return hull(hooks);
            default:
                throw new IllegalArgumentException("unsupported benchmark " + kind);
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

    private static SampleScene explosion(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3MeshData grid = b3CreateGridMesh(40, 40, 1.0f, 0, true);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3CreateMeshShape(ground, shapeDef, grid, b3Vec3_one);
        float halfHeight = 1.0f;
        b3Transform transform = new b3Transform(new b3Vec3(0.0f, halfHeight, -20.0f),
                b3Quat_identity);
        b3CreateHullShape(ground, shapeDef,
                b3MakeTransformedBoxHull(20.0f, halfHeight, 0.1f, transform).base);
        transform.p = new b3Vec3(0.0f, halfHeight, 20.0f);
        b3CreateHullShape(ground, shapeDef,
                b3MakeTransformedBoxHull(20.0f, halfHeight, 0.1f, transform).base);
        transform.p = new b3Vec3(-20.0f, halfHeight, 0.0f);
        b3CreateHullShape(ground, shapeDef,
                b3MakeTransformedBoxHull(0.1f, halfHeight, 20.0f, transform).base);
        transform.p = new b3Vec3(20.0f, halfHeight, 0.0f);
        b3CreateHullShape(ground, shapeDef,
                b3MakeTransformedBoxHull(0.1f, halfHeight, 20.0f, transform).base);

        b3HullData cylinder = b3CreateCylinder(0.5f, 0.2f, 0.0f, 15);
        int n = 16;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        shapeDef = b3DefaultShapeDef();
        shapeDef.explosionScale = 2.0f;
        b3BodyId focus = new b3BodyId();
        for (int i = -n; i <= n; ++i) {
            for (int k = -n; k <= n; ++k) {
                bodyDef.position = new b3Pos((float) i, 0.0f, (float) k);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, cylinder);
                focus = body;
            }
        }
        ExplosionState state = new ExplosionState(world);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("magnitude", "Magnitude", () -> state.impulse,
                        (Float value) -> state.impulse = value, 0.0f, 2000.0f, 50.0f, 0),
                SampleControl.action("explode", "Explode", state::explode));
        return new SampleScene("benchmark-explosion", world, focus, null, null,
                controls, true, () -> {
                    b3DestroyHull(cylinder);
                    b3DestroyMesh(grid);
                });
    }

    private static SampleScene heightField(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        int columns = 50;
        int rows = 50;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-0.5f * columns, 0.0f, -0.5f * rows);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3HeightFieldData heightField = b3CreateWave(rows, columns, b3Vec3_one,
                0.02f, 0.04f, true);
        b3CreateHeightFieldShape(body, b3DefaultShapeDef(), heightField);
        HeightFieldState state = new HeightFieldState(world, columns, rows);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("radius", "Radius", () -> state.radius,
                        (Float value) -> state.radius = value, 0.0f, 1.0f, 0.1f, 1));
        return new SampleScene("benchmark-height-field", world, body,
                (float timeStep) -> state.castAll(), null, controls, true,
                () -> b3DestroyHeightField(heightField), BenchmarkQuerySupport::drawAxes);
    }

    private static SampleScene hull(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        SampleRandom random = new SampleRandom(42);
        b3Vec3[] points = new b3Vec3[64];
        b3Vec3 lower = new b3Vec3(-1.0f, -1.0f, -1.0f);
        b3Vec3 upper = new b3Vec3(1.0f, 1.0f, 1.0f);
        for (int i = 0; i < points.length; ++i) {
            points[i] = random.vector(lower, upper);
        }
        b3HullData original = b3CreateHull(points, points.length, points.length);
        b3Vec3 scale = new b3Vec3(-1.0f, 1.0f, 1.0f);
        b3HullData transformed = b3CloneAndTransformHull(original,
                b3Transform_identity, scale);
        HullState state = new HullState(points, original, scale);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.hull(new b3WorldTransform(new b3Pos(-2.0f, 0.0f, 0.0f),
                    b3Quat_identity), original, b3_colorGreen);
            sink.hull(new b3WorldTransform(new b3Pos(2.0f, 0.0f, 0.0f),
                    b3Quat_identity), transformed, b3_colorYellow);
        };
        return new SampleScene("benchmark-hull", world, new b3BodyId(),
                (float timeStep) -> state.runTrials(), null, List.of(), true, () -> {
                    b3DestroyHull(original);
                    b3DestroyHull(transformed);
                }, overlay);
    }

    private static final class ExplosionState {
        final b3WorldId world;
        float impulse = 1000.0f;

        ExplosionState(b3WorldId world) {
            this.world = world;
        }

        void explode() {
            b3ExplosionDef def = b3DefaultExplosionDef();
            def.radius = 16.0f;
            def.position = new b3Pos(0.0f, -4.0f, 0.0f);
            def.impulsePerArea = impulse;
            b3World_Explode(world, def);
        }
    }

    private static final class HeightFieldState {
        final b3WorldId world;
        final int columns;
        final int rows;
        float radius = 0.1f;
        int castCount;
        int hitCount;

        HeightFieldState(b3WorldId world, int columns, int rows) {
            this.world = world;
            this.columns = columns;
            this.rows = rows;
        }

        void castAll() {
            float delta = 0.4f;
            float spanX = 0.94f * 0.5f * columns;
            float spanZ = 0.96f * 0.5f * rows;
            b3Vec3 translation = new b3Vec3(80000.0f, -80000.0f, 8.0f);
            castCount = 0;
            hitCount = 0;
            for (float x = -spanX; x <= spanX; x += delta) {
                for (float z = -spanZ; z <= spanZ; z += delta) {
                    b3Pos origin = new b3Pos(x, 2.0f, z);
                    boolean hit;
                    if (radius == 0.0f) {
                        hit = b3World_CastRayClosest(world, origin, translation,
                                b3DefaultQueryFilter()).hit;
                    } else {
                        boolean[] found = { false };
                        b3World_CastShape(world, origin,
                                new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, radius),
                                translation, b3DefaultQueryFilter(),
                                (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
                                        long materialId, int triangleIndex, int childIndex,
                                        Object context) -> {
                                    found[0] = true;
                                    return fraction;
                                }, null);
                        hit = found[0];
                    }
                    ++castCount;
                    if (hit) {
                        ++hitCount;
                    }
                }
            }
        }
    }

    private static final class HullState {
        final b3Vec3[] points;
        final b3HullData original;
        final b3Vec3 scale;
        float averageCreatedArea;
        float averageClonedArea;

        HullState(b3Vec3[] points, b3HullData original, b3Vec3 scale) {
            this.points = points;
            this.original = original;
            this.scale = scale;
        }

        void runTrials() {
            int trials = 2000;
            float createdArea = 0.0f;
            for (int i = 0; i < trials; ++i) {
                b3HullData hull = b3CreateHull(points, points.length, points.length);
                createdArea += hull.surfaceArea;
                b3DestroyHull(hull);
            }
            float clonedArea = 0.0f;
            for (int i = 0; i < trials; ++i) {
                b3HullData hull = b3CloneAndTransformHull(original,
                        b3Transform_identity, scale);
                clonedArea += hull.surfaceArea;
                b3DestroyHull(hull);
            }
            averageCreatedArea = createdArea / trials;
            averageClonedArea = clonedArea / trials;
        }
    }

    private static void drawAxes(SampleOverlay.Sink sink) {
        sink.line(b3Pos_zero, new b3Pos(0.4f, 0.0f, 0.0f), b3_colorRed);
        sink.line(b3Pos_zero, new b3Pos(0.0f, 0.4f, 0.0f), b3_colorGreen);
        sink.line(b3Pos_zero, new b3Pos(0.0f, 0.0f, 0.4f), b3_colorBlue);
    }
}
