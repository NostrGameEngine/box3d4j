package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CollideCapsuleAndSphere;
import static org.ngengine.box3d4j.B3.b3CollideCapsules;
import static org.ngengine.box3d4j.B3.b3CollideHullAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideHullAndSphere;
import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3CollideSpheres;
import static org.ngengine.box3d4j.B3.b3CollideTriangleAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideTriangleAndHull;
import static org.ngengine.box3d4j.B3.b3CollideTriangleAndSphere;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3NormalizeQuat;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorMediumPurple;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_manualEdgePairAxis;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisA;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisB;

import java.util.Arrays;
import java.util.List;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3LocalManifold;
import org.ngengine.box3d4j.b3LocalManifoldPoint;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3SATCache;
import org.ngengine.box3d4j.b3SimplexCache;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Triangle;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared renderer-neutral port of the upstream Manifold and TriangleManifold bases.
 */
final class ManifoldSampleSupport {
    enum Kind {
        SPHERE_SPHERE("sphere-vs-sphere", false),
        CAPSULE_SPHERE("capsule-vs-sphere", false),
        HULL_SPHERE("hull-vs-sphere", false),
        TRIANGLE_SPHERE("triangle-vs-sphere", true),
        CAPSULE_CAPSULE("capsule-vs-capsule", false),
        CAPSULE_HULL("capsule-vs-hull", false),
        TRIANGLE_CAPSULE("triangle-vs-capsule", true),
        HULL_HULL("hull-vs-hull", false),
        TRIANGLE_HULL("triangle-vs-hull", true);

        final String slug;
        final boolean triangleFrame;

        Kind(String slug, boolean triangleFrame) {
            this.slug = slug;
            this.triangleFrame = triangleFrame;
        }
    }

    private ManifoldSampleSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(kind);
        List<SampleControl> controls = List.of(
                SampleControl.toggle("use-cache", "Use cache", () -> state.useCache,
                        state::setUseCache),
                SampleControl.choice("feature", "Feature",
                        new String[] { "auto", "faceA", "faceB", "edgePair" },
                        () -> state.manualFeature, state::setManualFeature),
                slider("bx", "Shape B X", () -> (float) state.transformB.p.x,
                        (Float value) -> state.setPosition(
                                value, (float) state.transformB.p.y, (float) state.transformB.p.z),
                        -6.0f, 6.0f, 0.1f),
                slider("by", "Shape B Y", () -> (float) state.transformB.p.y,
                        (Float value) -> state.setPosition(
                                (float) state.transformB.p.x, value, (float) state.transformB.p.z),
                        -3.0f, 6.0f, 0.1f),
                slider("bz", "Shape B Z", () -> (float) state.transformB.p.z,
                        (Float value) -> state.setPosition(
                                (float) state.transformB.p.x, (float) state.transformB.p.y, value),
                        -6.0f, 6.0f, 0.1f),
                slider("rx", "Shape B rotation X", () -> state.rotation.x,
                        (Float value) -> state.setRotation(value, state.rotation.y, state.rotation.z),
                        -180.0f, 180.0f, 5.0f),
                slider("ry", "Shape B rotation Y", () -> state.rotation.y,
                        (Float value) -> state.setRotation(state.rotation.x, value, state.rotation.z),
                        -180.0f, 180.0f, 5.0f),
                slider("rz", "Shape B rotation Z", () -> state.rotation.z,
                        (Float value) -> state.setRotation(state.rotation.x, state.rotation.y, value),
                        -180.0f, 180.0f, 5.0f),
                SampleControl.action("reset", "Reset transform", state::reset));
        SampleOverlay overlay = state::draw;
        return new SampleScene(kind.slug, world, new b3BodyId(),
                (float timeStep) -> state.compute(), null, controls, false, state::close, overlay);
    }

    static ManifoldResult run(Kind kind, int steps) {
        State state = new State(kind);
        try {
            for (int i = 0; i < Math.max(1, steps); ++i) {
                state.compute();
            }
            float separation = state.manifold.pointCount == 0 ? 0.0f
                    : state.manifold.points[0].separation;
            return new ManifoldResult(kind.slug, state.manifold.pointCount,
                    state.manifold.normal.copy(), separation, state.manifold.feature,
                    state.satCache.type, state.satCache.hit);
        } finally {
            state.close();
        }
    }

    private static SampleControl slider(String id, String label,
            java.util.function.Supplier<Float> value,
            java.util.function.Consumer<Float> setter,
            float minimum, float maximum, float step) {
        return SampleControl.decimal(id, label, value, setter, minimum, maximum,
                step, 2);
    }

    static final class State {
        final Kind kind;
        final b3LocalManifold manifold;
        final b3SimplexCache simplexCache = new b3SimplexCache();
        final b3SATCache satCache = new b3SATCache();
        final b3Vec3 rotation = new b3Vec3();
        final b3Vec3[] triangle = b3Vec3.array(3);
        b3WorldTransform transformA;
        b3WorldTransform transformB;
        b3WorldTransform initialTransformB;
        b3Quat baseRotation;
        b3Sphere sphere;
        b3Capsule capsule;
        b3BoxHull boxA;
        b3BoxHull boxB;
        b3HullData hullA;
        b3HullData hullB;
        b3HullData cylinder;
        int flags;
        int manualFeature;
        boolean useCache;

        State(Kind kind) {
            this.kind = kind;
            manifold = new b3LocalManifold(kind.triangleFrame ? 8 : 64);
            transformA = new b3WorldTransform(new b3Pos(3.5f, 0.5f, 0.0f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI));
            transformB = new b3WorldTransform(new b3Pos(0.0f, 1.5f, 3.5f),
                    b3Quat_identity);
            initializeGeometry();
            initialTransformB = transformB.copy();
            baseRotation = transformB.q.copy();
            compute();
        }

        private void initializeGeometry() {
            switch (kind) {
                case SPHERE_SPHERE:
                    sphere = new b3Sphere(new b3Vec3(0.5f, 0.0f, -0.25f), 2.0f);
                    break;
                case CAPSULE_SPHERE:
                    capsule = new b3Capsule(new b3Vec3(-2.0f, 0.0f, 0.0f),
                            new b3Vec3(2.0f, 0.0f, 0.0f), 1.0f);
                    sphere = new b3Sphere(new b3Vec3(), 2.0f);
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(new b3Pos(-4.0f, 0.0f, 0.0f),
                            b3Quat_identity);
                    break;
                case HULL_SPHERE:
                    sphere = new b3Sphere(new b3Vec3(), 1.0f);
                    boxA = b3MakeBoxHull(2.0f, 0.5f, 0.5f);
                    hullA = boxA.base;
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(new b3Pos(1.5f, 0.0f, 0.0f),
                            b3Quat_identity);
                    break;
                case TRIANGLE_SPHERE:
                    sphere = new b3Sphere(new b3Vec3(), 0.25f);
                    setTriangle(new b3Vec3(0.0f, 0.0f, 0.0f),
                            new b3Vec3(4.0f, 0.0f, 4.0f),
                            new b3Vec3(4.0f, 0.0f, 0.0f));
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(new b3Pos(2.0f, 0.5f, 1.0f),
                            b3Quat_identity);
                    break;
                case CAPSULE_CAPSULE:
                    capsule = new b3Capsule(new b3Vec3(-2.0f, 0.0f, 0.0f),
                            new b3Vec3(2.0f, 0.0f, 0.0f), 1.0f);
                    transformA = new b3WorldTransform(new b3Pos(1.0f, 1.0f, 0.0f),
                            b3Quat_identity);
                    transformB = new b3WorldTransform(new b3Pos(-4.0f, 1.0f, 0.0f),
                            b3Quat_identity);
                    break;
                case CAPSULE_HULL:
                    capsule = new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f),
                            new b3Vec3(1.0f, 0.0f, 0.0f), 0.5f);
                    boxA = b3MakeBoxHull(1.0f, 0.5f, 0.5f);
                    hullA = boxA.base;
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(
                            new b3Pos(1.58523774f, 0.729615569f, 0.451690674f),
                            new b3Quat(new b3Vec3(-0.00256555085f, -0.0201825816f,
                                    0.126076236f), 0.991811991f));
                    break;
                case TRIANGLE_CAPSULE:
                    capsule = new b3Capsule(new b3Vec3(0.0f, -0.2f, 0.0f),
                            new b3Vec3(0.0f, 0.2f, 0.0f), 0.05f);
                    setTriangle(new b3Vec3(-4.0f, 0.0f, -4.0f),
                            new b3Vec3(-4.0f, 0.0f, 0.0f), new b3Vec3());
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(
                            new b3Pos(-0.5f, 0.123778239f, -0.5f),
                            new b3Quat(new b3Vec3(-0.157559350f, 0.294042289f,
                                    0.821513653f), -0.462417006f));
                    break;
                case HULL_HULL:
                    boxA = b3MakeTransformedBoxHull(0.5f, 1.0f, 1.0f,
                            new b3Transform(new b3Vec3(1.0f, 0.5f, 0.0f),
                                    b3Quat_identity));
                    boxB = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
                    hullA = boxA.base;
                    hullB = boxB.base;
                    transformA = b3WorldTransform_identity.copy();
                    transformB = b3WorldTransform_identity.copy();
                    break;
                case TRIANGLE_HULL:
                    setTriangle(new b3Vec3(1.0f, 0.0f, 1.0f),
                            new b3Vec3(1.0f, 0.0f, 0.0f), new b3Vec3());
                    boxA = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
                    cylinder = b3CreateCylinder(0.4f, 0.05f, 0.0f, 6);
                    hullB = boxA.base;
                    transformA = b3WorldTransform_identity.copy();
                    transformB = new b3WorldTransform(new b3Pos(0.0f, 0.45f, 0.1f),
                            b3Quat_identity);
                    flags = 0;
                    break;
                default:
                    throw new AssertionError(kind);
            }
        }

        private void setTriangle(b3Vec3 a, b3Vec3 b, b3Vec3 c) {
            triangle[0] = a;
            triangle[1] = b;
            triangle[2] = c;
        }

        void setUseCache(boolean value) {
            useCache = value;
            compute();
        }

        void setManualFeature(int value) {
            manualFeature = Math.max(0, Math.min(3, value));
            compute();
        }

        void setPosition(float x, float y, float z) {
            transformB.p.set(x, y, z);
            compute();
        }

        void setRotation(float x, float y, float z) {
            rotation.set(x, y, z);
            b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX, x * B3_DEG_TO_RAD);
            b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY, y * B3_DEG_TO_RAD);
            b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, z * B3_DEG_TO_RAD);
            transformB.q = b3NormalizeQuat(b3MulQuat(baseRotation,
                    b3MulQuat(qz, b3MulQuat(qy, qx))));
            compute();
        }

        void reset() {
            transformB = initialTransformB.copy();
            baseRotation = transformB.q.copy();
            rotation.set(0.0f, 0.0f, 0.0f);
            manualFeature = 0;
            useCache = false;
            clearSimplex();
            satCache.clear();
            compute();
        }

        void compute() {
            b3Transform bToA;
            switch (kind) {
                case SPHERE_SPHERE:
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideSpheres(manifold, manifold.points.length, sphere, sphere, bToA);
                    break;
                case CAPSULE_SPHERE:
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideCapsuleAndSphere(manifold, manifold.points.length,
                            capsule, sphere, bToA);
                    break;
                case HULL_SPHERE:
                    if (!useCache) {
                        clearSimplex();
                    }
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideHullAndSphere(manifold, manifold.points.length,
                            hullA, sphere, bToA, simplexCache);
                    break;
                case TRIANGLE_SPHERE:
                    b3Transform triangleToShape = b3InvMulWorldTransforms(transformB,
                            transformA);
                    b3CollideTriangleAndSphere(manifold, manifold.points.length,
                            transformedTriangle(triangleToShape), sphere);
                    break;
                case CAPSULE_CAPSULE:
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideCapsules(manifold, manifold.points.length, capsule,
                            capsule, bToA);
                    break;
                case CAPSULE_HULL:
                    if (!useCache) {
                        clearSimplex();
                    }
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideHullAndCapsule(manifold, manifold.points.length,
                            hullA, capsule, bToA, simplexCache);
                    break;
                case TRIANGLE_CAPSULE:
                    if (!useCache) {
                        clearSimplex();
                    }
                    triangleToShape = b3InvMulWorldTransforms(transformB, transformA);
                    b3CollideTriangleAndCapsule(manifold, manifold.points.length,
                            transformedTriangle(triangleToShape), capsule, simplexCache);
                    break;
                case HULL_HULL:
                    prepareSat();
                    bToA = b3InvMulWorldTransforms(transformA, transformB);
                    b3CollideHulls(manifold, manifold.points.length, hullA, hullB,
                            bToA, satCache);
                    break;
                case TRIANGLE_HULL:
                    prepareSat();
                    triangleToShape = b3InvMulWorldTransforms(transformB, transformA);
                    b3Vec3[] local = transformedTriangle(triangleToShape);
                    b3CollideTriangleAndHull(manifold, manifold.points.length, local[0], local[1], local[2],
                            hullB, satCache, true);
                    break;
                default:
                    throw new AssertionError(kind);
            }
        }

        private b3Vec3[] transformedTriangle(b3Transform transform) {
            return new b3Vec3[] { b3TransformPoint(transform, triangle[0]),
                    b3TransformPoint(transform, triangle[1]),
                    b3TransformPoint(transform, triangle[2]) };
        }

        private void prepareSat() {
            if (!useCache) {
                satCache.clear();
            } else if (manualFeature == 1) {
                satCache.type = b3_manualFaceAxisA;
            } else if (manualFeature == 2) {
                satCache.type = b3_manualFaceAxisB;
            } else if (manualFeature == 3) {
                satCache.type = b3_manualEdgePairAxis;
            }
        }

        private void clearSimplex() {
            simplexCache.metric = 0.0f;
            simplexCache.count = 0;
            Arrays.fill(simplexCache.indexA, 0);
            Arrays.fill(simplexCache.indexB, 0);
        }

        void draw(SampleOverlay.Sink sink) {
            drawShapes(sink);
            BoxHullSample.axes(sink);
            if (kind.triangleFrame) {
                drawTriangleNormal(sink);
            }
            if (manifold.pointCount == 0) {
                return;
            }
            b3WorldTransform frame = kind.triangleFrame ? transformB : transformA;
            b3Vec3 normal = b3RotateVector(frame.q, manifold.normal);
            float length = 0.5f * b3GetLengthUnitsPerMeter();
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3LocalManifoldPoint contact = manifold.points[i];
                b3Pos point = b3TransformWorldPoint(frame, contact.point);
                sink.line(point, b3OffsetPos(point, b3MulSV(length, normal)),
                        b3_colorWhite);
                sink.point(point, 10.0f, contact.separation > 0.0f
                        ? b3_colorWhite
                        : b3_colorYellow);
            }
        }

        private void drawShapes(SampleOverlay.Sink sink) {
            switch (kind) {
                case SPHERE_SPHERE:
                    sink.sphere(transformA, sphere, b3_colorGreen);
                    sink.sphere(transformB, sphere, b3_colorCyan);
                    break;
                case CAPSULE_SPHERE:
                    sink.capsule(transformA, capsule, b3_colorCyan);
                    sink.sphere(transformB, sphere, b3_colorGreen);
                    break;
                case HULL_SPHERE:
                    sink.hull(transformA, hullA, b3_colorCyan);
                    sink.sphere(transformB, sphere, b3_colorGreen);
                    break;
                case TRIANGLE_SPHERE:
                    sink.triangle(transformA, triangleShape(), b3_colorCyan);
                    sink.sphere(transformB, sphere, b3_colorGreen);
                    break;
                case CAPSULE_CAPSULE:
                    sink.capsule(transformA, capsule, b3_colorGreen);
                    sink.capsule(transformB, capsule, b3_colorCyan);
                    break;
                case CAPSULE_HULL:
                    sink.hull(transformA, hullA, b3_colorCyan);
                    sink.capsule(transformB, capsule, b3_colorGreen);
                    break;
                case TRIANGLE_CAPSULE:
                    sink.triangle(transformA, triangleShape(), b3_colorCyan);
                    sink.capsule(transformB, capsule, b3_colorGreen);
                    break;
                case HULL_HULL:
                    sink.hull(transformA, hullA, b3_colorGreen);
                    sink.hull(transformB, hullB, b3_colorCyan);
                    break;
                case TRIANGLE_HULL:
                    sink.triangle(transformA, triangleShape(), b3_colorCyan);
                    sink.hull(transformB, hullB, b3_colorGreen);
                    break;
                default:
                    throw new AssertionError(kind);
            }
        }

        private b3Triangle triangleShape() {
            b3Triangle shape = new b3Triangle();
            for (int i = 0; i < 3; ++i) {
                shape.vertices[i] = triangle[i].copy();
            }
            return shape;
        }

        private void drawTriangleNormal(SampleOverlay.Sink sink) {
            b3Pos p1 = b3TransformWorldPoint(transformA, triangle[0]);
            b3Pos p2 = b3TransformWorldPoint(transformA, triangle[1]);
            b3Pos p3 = b3TransformWorldPoint(transformA, triangle[2]);
            b3Vec3 e1 = b3SubPos(p2, p1);
            b3Vec3 e2 = b3SubPos(p3, p1);
            b3Vec3 normal = b3Normalize(b3Cross(e1, e2));
            b3Pos center = b3OffsetPos(p1, b3MulSV(1.0f / 3.0f,
                    b3Add(e1, e2)));
            sink.line(center, b3OffsetPos(center, b3MulSV(0.5f, normal)),
                    b3_colorMediumPurple);
        }

        void close() {
            if (cylinder != null) {
                b3DestroyHull(cylinder);
            }
        }
    }
}
