package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_CastRay;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3GetSweepTransform;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeWorldTransform;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeCast;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TimeOfImpact;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3_colorBisque;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorDimGray;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightBlue;
import static org.ngengine.box3d4j.B3.b3_colorLightCoral;
import static org.ngengine.box3d4j.B3.b3_colorLightCyan;
import static org.ngengine.box3d4j.B3.b3_colorLightGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_toiStateFailed;
import static org.ngengine.box3d4j.B3.b3_toiStateHit;

import java.util.List;
import org.ngengine.box3d4j.b3BodyCastResult;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CastOutput;
import org.ngengine.box3d4j.b3DistanceInput;
import org.ngengine.box3d4j.b3DistanceOutput;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeCastPairInput;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Simplex;
import org.ngengine.box3d4j.b3SimplexCache;
import org.ngengine.box3d4j.b3SimplexVertex;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Sweep;
import org.ngengine.box3d4j.b3TOIInput;
import org.ngengine.box3d4j.b3TOIOutput;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Triangle;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared renderer-neutral implementation of the query-only collision samples.
 */
final class CollisionQuerySampleSupport {
    enum Kind {
        SHAPE_CAST_DEBUG,
        DISTANCE_DEBUG,
        SHAPE_DISTANCE,
        TIME_OF_IMPACT,
        CAPSULE_CAST_RAY
    }

    private static final b3WorldTransform IDENTITY = new b3WorldTransform(b3Pos_zero, b3Quat_identity);

    private CollisionQuerySampleSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        switch (kind) {
            case SHAPE_CAST_DEBUG:
                return createShapeCastDebug(hooks);
            case DISTANCE_DEBUG:
                return createDistanceDebug(hooks);
            case SHAPE_DISTANCE:
                return createShapeDistance(hooks);
            case TIME_OF_IMPACT:
                return createTimeOfImpact(hooks);
            case CAPSULE_CAST_RAY:
                return createCapsuleCastRay(hooks);
            default:
                throw new IllegalArgumentException("unsupported collision query sample " + kind);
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

    private static SampleScene createShapeCastDebug(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        float scale = 0.01f;
        b3Vec3[] triangle = {
                scaled(scale, 0.0f, 0.0f, 0.0f),
                scaled(scale, 0.0f, -6400.0f, 0.0f),
                scaled(scale, 6400.0f, 0.0f, 22.609375f)
        };
        b3Vec3 origin = triangle[0].copy();
        for (int i = 0; i < triangle.length; ++i) {
            triangle[i] = b3Sub(triangle[i], origin);
        }

        b3Vec3[] points = scaledPoints(scale, new float[][] {
                { 200.305283f, 200.460999f, 9.53760529f },
                { -200.305283f, 200.460999f, 9.53760529f },
                { -200.305283f, -200.460999f, 9.53760529f },
                { 200.305283f, -200.460999f, 9.53760529f },
                { 200.305283f, 200.460999f, -9.53760529f },
                { -200.305283f, 200.460999f, -9.53760529f },
                { -200.305283f, -200.460999f, -9.53760529f },
                { 200.305283f, -200.460999f, -9.53760529f }
        });
        b3Capsule capsule = new b3Capsule(
                scaled(scale, 43616.2109375f, -100213.0f, 132631.8125f),
                scaled(scale, 342231.96875f, 359711.6875f, 132631.8125f),
                scale);
        b3Transform transform = new b3Transform(
                b3Sub(scaled(scale, -115200.0f, -19200.0f, -202755.0f), origin),
                b3Quat_identity);
        b3Vec3 translation = scaled(scale, 0.008614914f, 0.0f, 72267.1171875f);
        b3HullData box = b3CreateHull(points, points.length, points.length);
        ShapeCastState state = new ShapeCastState(triangle, capsule, transform, translation);
        state.query();

        b3Triangle triangleShape = triangle(triangle);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.triangle(IDENTITY, triangleShape, b3_colorCyan);
            sink.capsule(worldTransform(transform.p, transform.q), capsule, b3_colorGreen);
            if (state.output.hit) {
                b3Vec3 hitPosition = b3Add(transform.p,
                        b3MulSV(state.output.fraction, translation));
                sink.capsule(worldTransform(hitPosition, transform.q), capsule, b3_colorRed);
            }
            sink.capsule(worldTransform(b3Add(transform.p, translation), transform.q),
                    capsule, b3_colorGray);
        };
        return new SampleScene("shape-cast-debug", world, new b3BodyId(),
                (float timeStep) -> state.query(), null, List.of(), false,
                () -> {
                    if (box != null) {
                        b3DestroyHull(box);
                    }
                }, overlay);
    }

    private static SampleScene createDistanceDebug(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3BoxHull boxA = b3MakeBoxHull(40.0f, 1.0f, 40.0f);
        b3BoxHull boxB = b3MakeTransformedBoxHull(0.5f, 10.0f, 0.5f,
                new b3Transform(new b3Vec3(0.0f, 10.0f, 0.0f), b3Quat_identity));
        b3WorldTransform transformA = IDENTITY.copy();
        b3WorldTransform transformB = new b3WorldTransform(
                new b3Pos(-1.64657831e-6f, 1.00989532471f, 0.0f),
                new b3Quat(0.0f, 0.0f, 0.004947796f, 0.999987781f));
        DistanceState state = new DistanceState(boxA, boxB, transformA, transformB);
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.decimal("simplex-index", "Simplex index",
                        () -> (float) state.simplexIndex,
                        (Float value) -> state.simplexIndex = clamp(Math.round(value), 0,
                                Math.max(0, state.output.simplexCount - 1)),
                        0.0f, 31.0f, 1.0f));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.hull(transformA, boxA.base, b3_colorGreen);
            sink.hull(transformB, boxB.base, b3_colorCyan);
            b3Pos pA = b3TransformWorldPoint(transformA, state.output.pointA);
            b3Pos pB = b3TransformWorldPoint(transformA, state.output.pointB);
            sink.point(pA, 5.0f, b3_colorWhite);
            sink.point(pB, 5.0f, b3_colorWhite);
            b3Vec3 normal = b3RotateVector(transformA.q, state.output.normal);
            sink.line(pA, b3OffsetPos(pA, normal), b3_colorWhite);
            if (state.output.simplexCount > 0) {
                int index = clamp(state.simplexIndex, 0, state.output.simplexCount - 1);
                b3Simplex simplex = state.simplexes[index];
                if (simplex != null && simplex.count > 0) {
                    b3Vec3[] witness = witness(simplex);
                    sink.point(b3TransformWorldPoint(transformA, witness[0]), 10.0f,
                            b3_colorGreen);
                    sink.point(b3TransformWorldPoint(transformA, witness[1]), 10.0f,
                            b3_colorGreen);
                    for (int i = 0; i < simplex.count; ++i) {
                        sink.point(b3TransformWorldPoint(transformA, simplex.vertices[i].wA),
                                5.0f, b3_colorRed);
                        sink.point(b3TransformWorldPoint(transformA, simplex.vertices[i].wB),
                                5.0f, b3_colorRed);
                    }
                }
            }
        };
        return new SampleScene("distance-debug", world, new b3BodyId(),
                (float timeStep) -> state.query(), null, controls, false, null, overlay);
    }

    private static SampleScene createShapeDistance(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        ShapeDistanceState state = new ShapeDistanceState();
        state.query();
        String[] shapeTypes = { "Point", "Segment", "Triangle", "Box" };
        List<SampleControl> controls = List.of(
                SampleControl.choice("shape-a", "Shape A", shapeTypes,
                        () -> state.typeA, (int value) -> {
                            state.typeA = value;
                            state.resetCache();
                        }),
                SampleControl.decimal("radius-a", "Radius A", () -> state.radiusA,
                        (Float value) -> {
                            state.radiusA = value;
                            state.resetCache();
                        },
                        0.0f, 0.5f, 0.01f, 2),
                SampleControl.choice("shape-b", "Shape B", shapeTypes,
                        () -> state.typeB, (int value) -> {
                            state.typeB = value;
                            state.resetCache();
                        }),
                SampleControl.decimal("radius-b", "Radius B", () -> state.radiusB,
                        (Float value) -> {
                            state.radiusB = value;
                            state.resetCache();
                        },
                        0.0f, 0.5f, 0.01f, 2),
                SampleControl.toggle("show-indices", "Show indices", () -> state.showIndices,
                        (Boolean value) -> state.showIndices = value),
                SampleControl.toggle("use-cache", "Use cache", () -> state.useCache,
                        (Boolean value) -> {
                            state.useCache = value;
                            state.resetCache();
                        }),
                SampleControl.toggle("draw-simplex", "Draw simplex", () -> state.drawSimplex,
                        (Boolean value) -> {
                            state.drawSimplex = value;
                            state.simplexIndex = 0;
                        }),
                SampleControl.decimal("simplex-index", "Simplex index",
                        () -> (float) state.simplexIndex,
                        (Float value) -> state.simplexIndex = clamp(Math.round(value), 0,
                                Math.max(0, state.output.simplexCount - 1)),
                        0.0f, 19.0f, 1.0f),
                SampleControl.decimal("shape-b-x", "Shape B X", () -> (float) state.transformB.p.x,
                        (Float value) -> state.transformB.p.x = value, -4.0f, 4.0f, 0.1f, 1),
                SampleControl.decimal("shape-b-y", "Shape B Y", () -> (float) state.transformB.p.y,
                        (Float value) -> state.transformB.p.y = value, -4.0f, 4.0f, 0.1f, 1),
                SampleControl.decimal("shape-b-z", "Shape B Z", () -> (float) state.transformB.p.z,
                        (Float value) -> state.transformB.p.z = value, -4.0f, 4.0f, 0.1f, 1));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> state.draw(sink);
        return new SampleScene("shape-distance", world, new b3BodyId(),
                (float timeStep) -> state.query(), null, controls, false, null, overlay);
    }

    private static SampleScene createTimeOfImpact(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        TimeOfImpactState state = new TimeOfImpactState();
        state.query();
        String[] shapeTypes = { "Box", "Capsule", "Triangle" };
        List<SampleControl> controls = List.of(
                SampleControl.choice("shape-a", "Shape A", shapeTypes,
                        () -> state.typeA, (int value) -> state.typeA = value),
                SampleControl.choice("shape-b", "Shape B", shapeTypes,
                        () -> state.typeB, (int value) -> state.typeB = value));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> state.draw(sink);
        return new SampleScene("time-of-impact", world, new b3BodyId(),
                (float timeStep) -> state.query(), null, controls, false, null, overlay);
    }

    private static SampleScene createCapsuleCastRay(WorldDebugHooks hooks) {
        b3WorldId world = createWorld(hooks);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_kinematicBody;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3Capsule capsule = new b3Capsule(new b3Vec3(), new b3Vec3(0.0f, 1.0f, 0.0f), 0.5f);
        b3CreateCapsuleShape(body, b3DefaultShapeDef(), capsule);
        CapsuleRayState state = new CapsuleRayState(body);
        state.query();
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            b3Pos end = b3OffsetPos(state.origin, state.translation);
            sink.line(state.origin, end, b3_colorGray);
            sink.point(state.origin, 4.0f, b3_colorGreen);
            sink.point(end, 4.0f, b3_colorRed);
            if (state.result.hit) {
                sink.point(state.result.point, 4.0f, b3_colorOrange);
            }
            drawAxes(sink, b3Pos_zero, 0.4f);
        };
        return new SampleScene("capsule-cast-ray", world, body, null,
                (float timeStep) -> state.query(), List.of(), true, null, overlay);
    }

    private static final class ShapeCastState {
        final b3ShapeCastPairInput input = new b3ShapeCastPairInput();
        b3CastOutput output = new b3CastOutput();

        ShapeCastState(b3Vec3[] triangle, b3Capsule capsule, b3Transform transform,
                b3Vec3 translation) {
            input.proxyA = new b3ShapeProxy(triangle, 3, 0.0f);
            input.proxyB = new b3ShapeProxy(
                    new b3Vec3[] { capsule.center1, capsule.center2 }, 2, capsule.radius);
            input.transform = transform;
            input.translationB = translation;
            input.maxFraction = 0.970617533f;
            input.canEncroach = false;
        }

        void query() {
            output = b3ShapeCast(input);
        }
    }

    private static final class DistanceState {
        final b3DistanceInput input = new b3DistanceInput();
        final b3Simplex[] simplexes = new b3Simplex[32];
        b3DistanceOutput output = new b3DistanceOutput();
        int simplexIndex;

        DistanceState(b3BoxHull boxA, b3BoxHull boxB, b3WorldTransform transformA,
                b3WorldTransform transformB) {
            input.proxyA = new b3ShapeProxy(boxA.boxPoints, boxA.base.vertexCount, 0.0f);
            input.proxyB = new b3ShapeProxy(boxB.boxPoints, boxB.base.vertexCount, 0.0f);
            input.transform = b3InvMulWorldTransforms(transformA, transformB);
            input.useRadii = false;
        }

        void query() {
            output = b3ShapeDistance(input, new b3SimplexCache(), simplexes, simplexes.length);
            simplexIndex = clamp(simplexIndex, 0, Math.max(0, output.simplexCount - 1));
        }
    }

    private static final class ShapeDistanceState {
        final b3Vec3 point = new b3Vec3();
        final b3Vec3[] segment = { new b3Vec3(-0.5f, 0.0f, 0.0f),
                new b3Vec3(0.5f, 0.0f, 0.0f) };
        final b3Vec3[] triangle = { new b3Vec3(-1.5f, 0.0f, 0.0f),
                new b3Vec3(1.5f, 0.0f, 0.0f), new b3Vec3(0.0f, 0.0f, 2.0f) };
        final b3BoxHull box = b3MakeBoxHull(0.125f, 0.25f, 0.5f);
        final b3WorldTransform transformA = IDENTITY.copy();
        final b3WorldTransform transformB = new b3WorldTransform(
                new b3Pos(0.0f, 1.0f, 0.0f), b3Quat_identity);
        final b3SimplexCache cache = new b3SimplexCache();
        final b3Simplex[] simplexes = new b3Simplex[20];
        b3DistanceOutput output = new b3DistanceOutput();
        int typeA = 2;
        int typeB = 3;
        float radiusA;
        float radiusB;
        int simplexIndex;
        boolean showIndices;
        boolean useCache;
        boolean drawSimplex;

        void resetCache() {
            cache.count = 0;
        }

        b3ShapeProxy proxy(int type, float radius) {
            switch (type) {
                case 0:
                    return new b3ShapeProxy(new b3Vec3[] { point }, 1, radius);
                case 1:
                    return new b3ShapeProxy(segment, 2, radius);
                case 2:
                    return new b3ShapeProxy(triangle, 3, radius);
                case 3:
                    return new b3ShapeProxy(box.boxPoints, box.base.vertexCount, radius);
                default:
                    throw new IllegalArgumentException("invalid shape type " + type);
            }
        }

        void query() {
            if (!useCache) {
                cache.count = 0;
            }
            b3DistanceInput input = new b3DistanceInput();
            input.proxyA = proxy(typeA, radiusA);
            input.proxyB = proxy(typeB, radiusB);
            input.transform = b3InvMulWorldTransforms(transformA, transformB);
            input.useRadii = radiusA > 0.0f || radiusB > 0.0f;
            output = b3ShapeDistance(input, cache, simplexes, simplexes.length);
            simplexIndex = clamp(simplexIndex, 0, Math.max(0, output.simplexCount - 1));
        }

        void draw(SampleOverlay.Sink sink) {
            drawShape(sink, typeA, transformA, radiusA, b3_colorCyan);
            drawShape(sink, typeB, transformB, radiusB, b3_colorBisque);
            if (drawSimplex && output.simplexCount > 0) {
                b3Simplex simplex = simplexes[clamp(simplexIndex, 0, output.simplexCount - 1)];
                if (simplex != null) {
                    if (simplexIndex > 0) {
                        b3Vec3[] pair = witness(simplex);
                        b3Pos pA = b3TransformWorldPoint(transformA, pair[0]);
                        b3Pos pB = b3TransformWorldPoint(transformA, pair[1]);
                        sink.line(pA, pB, b3_colorWhite);
                        sink.point(pA, 10.0f, b3_colorLightGreen);
                        sink.point(pB, 10.0f, b3_colorLightBlue);
                    }
                    int[] colors = { b3_colorRed, b3_colorGreen, b3_colorBlue, b3_colorYellow };
                    for (int i = 0; i < simplex.count; ++i) {
                        sink.point(b3TransformWorldPoint(transformA, simplex.vertices[i].wA),
                                10.0f, colors[i]);
                        sink.point(b3TransformWorldPoint(transformA, simplex.vertices[i].wB),
                                10.0f, colors[i]);
                    }
                }
            } else {
                b3Pos pA = b3TransformWorldPoint(transformA, output.pointA);
                b3Pos pB = b3TransformWorldPoint(transformA, output.pointB);
                sink.line(pA, pB, b3_colorDimGray);
                sink.point(pA, 10.0f, b3_colorLightGreen);
                sink.point(pB, 10.0f, b3_colorLightBlue);
                b3Vec3 normal = b3RotateVector(transformA.q, output.normal);
                sink.line(pA, b3OffsetPos(pA, b3MulSV(0.5f, normal)), b3_colorYellow);
            }
            if (showIndices) {
                for (b3Vec3 p : proxy(typeA, radiusA).points) {
                    sink.point(b3TransformWorldPoint(transformA, p), 4.0f, b3_colorWhite);
                }
                for (b3Vec3 p : proxy(typeB, radiusB).points) {
                    sink.point(b3TransformWorldPoint(transformB, p), 4.0f, b3_colorWhite);
                }
            }
            drawAxes(sink, b3Pos_zero, 0.5f);
        }

        void drawShape(SampleOverlay.Sink sink, int type, b3WorldTransform transform,
                float radius, int color) {
            switch (type) {
                case 0:
                    if (radius > 0.0f) {
                        sink.sphere(transform, new b3Sphere(point, radius), color);
                    } else {
                        sink.point(b3TransformWorldPoint(transform, point), 5.0f, color);
                    }
                    break;
                case 1:
                    if (radius > 0.0f) {
                        sink.capsule(transform, new b3Capsule(segment[0], segment[1], radius), color);
                    } else {
                        sink.line(b3TransformWorldPoint(transform, segment[0]),
                                b3TransformWorldPoint(transform, segment[1]), color);
                    }
                    break;
                case 2:
                    sink.triangle(transform, triangle(triangle), color);
                    break;
                case 3:
                    sink.hull(transform, box.base, color);
                    break;
                default:
                    throw new IllegalArgumentException("invalid shape type " + type);
            }
        }
    }

    private static final class TimeOfImpactState {
        final b3BoxHull box = b3MakeBoxHull(0.02f, 0.2f, 0.04f);
        final b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -0.2f, 0.0f),
                new b3Vec3(0.0f, 0.2f, 0.0f), 0.02f);
        final b3Vec3[] triangle = { new b3Vec3(-4.0f, 0.0f, -4.0f),
                new b3Vec3(-4.0f, 0.0f, -8.0f), new b3Vec3(-8.0f, 0.0f, -8.0f) };
        final b3Sweep sweepA = new b3Sweep();
        final b3Sweep sweepB = new b3Sweep();
        b3TOIOutput output = new b3TOIOutput();
        int typeA = 2;
        int typeB = 1;

        TimeOfImpactState() {
            sweepA.q1.s = 1.0f;
            sweepA.q2.s = 1.0f;
            sweepB.c1 = new b3Vec3(-4.06512070f, 0.101333618f, -7.87591267f);
            sweepB.c2 = new b3Vec3(-4.15895557f, 0.0356027633f, -7.69682646f);
            sweepB.q1 = new b3Quat(-0.860495985f, -0.272824734f, 0.0724888667f,
                    0.424097389f);
            sweepB.q2 = new b3Quat(-0.604184389f, -0.424355596f, 0.0457959622f,
                    0.672894001f);
        }

        b3ShapeProxy proxy(int type) {
            switch (type) {
                case 0:
                    return new b3ShapeProxy(box.boxPoints, box.base.vertexCount, 0.0f);
                case 1:
                    return new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 },
                            2, capsule.radius);
                case 2:
                    return new b3ShapeProxy(triangle, 3, 0.0f);
                default:
                    throw new IllegalArgumentException("invalid TOI shape type " + type);
            }
        }

        void query() {
            b3TOIInput input = new b3TOIInput();
            input.proxyA = proxy(typeA);
            input.proxyB = proxy(typeB);
            input.sweepA = sweepA;
            input.sweepB = sweepB;
            input.maxFraction = 1.0f;
            output = b3TimeOfImpact(input);
        }

        void draw(SampleOverlay.Sink sink) {
            drawShape(sink, typeA, IDENTITY, b3_colorCyan);
            b3WorldTransform start = b3MakeWorldTransform(b3GetSweepTransform(sweepB, 0.0f));
            b3WorldTransform end = b3MakeWorldTransform(b3GetSweepTransform(sweepB, 1.0f));
            drawShape(sink, typeB, start, b3_colorLightGreen);
            drawShape(sink, typeB, end, b3_colorLightCoral);
            if (output.fraction < 1.0f) {
                drawShape(sink, typeB,
                        b3MakeWorldTransform(b3GetSweepTransform(sweepB, output.fraction)),
                        b3_colorLightCyan);
            }
            if (output.state == b3_toiStateHit || output.state == b3_toiStateFailed) {
                b3Pos p = new b3Pos(output.point);
                sink.line(p, b3OffsetPos(p, b3MulSV(0.5f, output.normal)), b3_colorDimGray);
                sink.point(p, 10.0f, b3_colorLightGreen);
            }
            drawAxes(sink, b3Pos_zero, 0.5f);
        }

        void drawShape(SampleOverlay.Sink sink, int type, b3WorldTransform transform,
                int color) {
            switch (type) {
                case 0:
                    sink.hull(transform, box.base, color);
                    break;
                case 1:
                    sink.capsule(transform, capsule, color);
                    break;
                case 2:
                    sink.triangle(transform, triangle(triangle), color);
                    break;
                default:
                    throw new IllegalArgumentException("invalid TOI shape type " + type);
            }
        }
    }

    private static final class CapsuleRayState {
        final b3BodyId body;
        final b3Pos origin = new b3Pos(-1.0f, 0.5f, 0.0f);
        final b3Vec3 translation = new b3Vec3(2.0f, 0.0f, 0.0f);
        b3BodyCastResult result = new b3BodyCastResult();

        CapsuleRayState(b3BodyId body) {
            this.body = body;
        }

        void query() {
            result = b3Body_CastRay(body, origin, translation, b3DefaultQueryFilter(),
                    1.0f, IDENTITY);
        }
    }

    private static b3Vec3 scaled(float scale, float x, float y, float z) {
        return new b3Vec3(scale * x, scale * y, scale * z);
    }

    private static b3Vec3[] scaledPoints(float scale, float[][] values) {
        b3Vec3[] points = new b3Vec3[values.length];
        for (int i = 0; i < values.length; ++i) {
            points[i] = scaled(scale, values[i][0], values[i][1], values[i][2]);
        }
        return points;
    }

    private static b3Triangle triangle(b3Vec3[] points) {
        b3Triangle triangle = new b3Triangle();
        for (int i = 0; i < 3; ++i) {
            triangle.vertices[i] = points[i].copy();
        }
        return triangle;
    }

    private static b3WorldTransform worldTransform(b3Vec3 p, b3Quat q) {
        return new b3WorldTransform(new b3Pos(p), q);
    }

    private static b3Vec3[] witness(b3Simplex simplex) {
        b3SimplexVertex[] v = simplex.vertices;
        switch (simplex.count) {
            case 1:
                return new b3Vec3[] { v[0].wA.copy(), v[0].wB.copy() };
            case 2:
                return new b3Vec3[] {
                        b3Add(b3MulSV(v[0].a, v[0].wA), b3MulSV(v[1].a, v[1].wA)),
                        b3Add(b3MulSV(v[0].a, v[0].wB), b3MulSV(v[1].a, v[1].wB))
                };
            case 3:
                return new b3Vec3[] {
                        blend3(v[0].a, v[0].wA, v[1].a, v[1].wA, v[2].a, v[2].wA),
                        blend3(v[0].a, v[0].wB, v[1].a, v[1].wB, v[2].a, v[2].wB)
                };
            case 4:
                b3Vec3 p = b3Add(
                        b3Add(b3MulSV(v[0].a, v[0].wA), b3MulSV(v[1].a, v[1].wA)),
                        b3Add(b3MulSV(v[2].a, v[2].wA), b3MulSV(v[3].a, v[3].wA)));
                return new b3Vec3[] { p, p.copy() };
            default:
                throw new IllegalStateException("invalid simplex count " + simplex.count);
        }
    }

    private static b3Vec3 blend3(float a, b3Vec3 x, float b, b3Vec3 y,
            float c, b3Vec3 z) {
        return b3Add(b3Add(b3MulSV(a, x), b3MulSV(b, y)), b3MulSV(c, z));
    }

    private static void drawAxes(SampleOverlay.Sink sink, b3Pos origin, float length) {
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(length, 0.0f, 0.0f)), b3_colorRed);
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(0.0f, length, 0.0f)), b3_colorGreen);
        sink.line(origin, b3OffsetPos(origin, new b3Vec3(0.0f, 0.0f, length)), b3_colorBlue);
    }

    private static int clamp(int value, int lower, int upper) {
        return Math.max(lower, Math.min(upper, value));
    }
}
