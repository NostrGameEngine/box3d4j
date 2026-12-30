package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_CastRay;
import static org.ngengine.box3d4j.B3.b3Body_CastShape;
import static org.ngengine.box3d4j.B3.b3Body_CollideMover;
import static org.ngengine.box3d4j.B3.b3Body_OverlapShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorPurple;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyCastResult;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BodyPlaneResult;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3PlaneResult;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct query-only port of Bodies / Cast.
 */
public final class BodyCast {
    private BodyCast() {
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
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_kinematicBody;
        bodyDef.position = new b3Pos(5.0f, 5.0f, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(0.1f, -0.1f, 0.1f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3HullData cylinder = b3CreateCylinder(2.0f, 0.5f, 0.0f, 16);
        b3CreateHullShape(body, b3DefaultShapeDef(), cylinder);
        b3Vec3 axis = b3Normalize(new b3Vec3(1.0f, -2.0f, 3.0f));
        b3WorldTransform queryTransform = new b3WorldTransform(
                new b3Pos(-10.0f, 2.0f, 0.0f), b3MakeQuatFromAxisAngle(axis, 0.75f * B3_PI));

        QueryResult[] result = { query(body, queryTransform) };
        SampleScene.StepHook queryStep = (float timeStep) -> result[0] = query(body, queryTransform);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("query-x", "Query X", () -> (float) queryTransform.p.x,
                        (Float value) -> queryTransform.p.x = value, -20.0f, 20.0f, 0.5f, 1),
                SampleControl.decimal("query-y", "Query Y", () -> (float) queryTransform.p.y,
                        (Float value) -> queryTransform.p.y = value, -5.0f, 20.0f, 0.5f, 1),
                SampleControl.decimal("query-z", "Query Z", () -> (float) queryTransform.p.z,
                        (Float value) -> queryTransform.p.z = value, -20.0f, 20.0f, 0.5f, 1));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> drawOverlay(sink, cylinder, queryTransform,
                result[0]);
        SampleScene.BoundsHook viewBounds = () -> new b3AABB(
                new b3Vec3(-16.0f, -1.0f, -5.0f), new b3Vec3(8.0f, 8.0f, 5.0f));
        return new SampleScene("body-cast", world, body, queryStep, null, controls, false,
                () -> b3DestroyHull(cylinder), overlay, viewBounds);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    public static QueryResult query(b3BodyId body) {
        b3Vec3 axis = b3Normalize(new b3Vec3(1.0f, -2.0f, 3.0f));
        return query(body, new b3WorldTransform(new b3Pos(-10.0f, 2.0f, 0.0f),
                b3MakeQuatFromAxisAngle(axis, 0.75f * B3_PI)));
    }

    private static QueryResult query(b3BodyId body, b3WorldTransform transform) {
        b3QueryFilter filter = b3DefaultQueryFilter();
        b3BodyCastResult ray = b3Body_CastRay(body, new b3Pos(-9.75f, 3.0f, -4.0f),
                new b3Vec3(0.0f, 0.0f, 8.0f), filter, 1.0f, transform);
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.2f);
        b3ShapeProxy sphereProxy = new b3ShapeProxy(new b3Vec3[] { sphere.center }, 1, sphere.radius);
        b3BodyCastResult shape = b3Body_CastShape(body, new b3Pos(-14.5f, 2.5f, 0.5f), sphereProxy,
                new b3Vec3(8.0f, 0.0f, 0.0f), filter, 1.0f, true, transform);
        b3Capsule overlap = new b3Capsule(new b3Vec3(-0.5f, 1.0f, 0.0f),
                new b3Vec3(0.5f, 0.0f, 0.0f), 0.5f);
        b3ShapeProxy overlapProxy = new b3ShapeProxy(
                new b3Vec3[] { overlap.center1, overlap.center2 }, 2, overlap.radius);
        boolean overlaps = b3Body_OverlapShape(body, new b3Pos(-10.0f, 1.0f, 0.5f), overlapProxy, filter,
                transform);
        b3Capsule mover = new b3Capsule(new b3Vec3(-0.25f, 0.0f, 0.0f),
                new b3Vec3(0.25f, 1.0f, 0.0f), 0.3f);
        b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];
        int planeCount = b3Body_CollideMover(body, planes, planes.length,
                new b3Pos(-10.0f, 2.0f, -0.75f), mover, filter, transform);
        return new QueryResult(ray, shape, overlaps, planeCount, planes);
    }

    private static void drawOverlay(SampleOverlay.Sink sink, b3HullData cylinder,
            b3WorldTransform queryTransform, QueryResult result) {
        b3Pos axes = new b3Pos(0.0f, 0.1f, 0.0f);
        sink.line(axes, b3OffsetPos(axes, new b3Vec3(4.0f, 0.0f, 0.0f)), b3_colorRed);
        sink.line(axes, b3OffsetPos(axes, new b3Vec3(0.0f, 4.0f, 0.0f)), b3_colorGreen);
        sink.line(axes, b3OffsetPos(axes, new b3Vec3(0.0f, 0.0f, 4.0f)), b3_colorBlue);
        sink.hull(queryTransform, cylinder, b3_colorBlue);

        b3Pos rayOrigin = new b3Pos(-9.75f, 3.0f, -4.0f);
        b3Vec3 rayTranslation = new b3Vec3(0.0f, 0.0f, 8.0f);
        sink.line(rayOrigin, b3OffsetPos(rayOrigin, rayTranslation), b3_colorCyan);
        sink.point(rayOrigin, 10.0f, b3_colorGreen);
        sink.point(b3OffsetPos(rayOrigin, rayTranslation), 10.0f, b3_colorRed);
        if (result.ray.hit) {
            sink.line(result.ray.point, b3OffsetPos(result.ray.point,
                    b3MulSV(0.2f, result.ray.normal)), b3_colorYellow);
            sink.point(result.ray.point, 10.0f, b3_colorYellow);
        }

        b3Pos sphereOrigin = new b3Pos(-14.5f, 2.5f, 0.5f);
        b3Vec3 sphereTranslation = new b3Vec3(8.0f, 0.0f, 0.0f);
        float fraction = result.shape.hit ? result.shape.fraction : 1.0f;
        b3Pos spherePosition = b3OffsetPos(sphereOrigin, b3MulSV(fraction, sphereTranslation));
        sink.sphere(new b3WorldTransform(spherePosition, b3Quat_identity),
                new b3Sphere(new b3Vec3(), 0.2f), result.shape.hit ? b3_colorGreen : b3_colorWhite);
        sink.line(sphereOrigin, b3OffsetPos(sphereOrigin, sphereTranslation), b3_colorWhite);
        sink.point(sphereOrigin, 10.0f, b3_colorGreen);
        sink.point(b3OffsetPos(sphereOrigin, sphereTranslation), 10.0f, b3_colorRed);
        if (result.shape.hit) {
            sink.line(result.shape.point, b3OffsetPos(result.shape.point,
                    b3MulSV(0.2f, result.shape.normal)), b3_colorYellow);
        }

        b3Pos overlapOrigin = new b3Pos(-10.0f, 1.0f, 0.5f);
        b3Capsule overlap = new b3Capsule(new b3Vec3(-0.5f, 1.0f, 0.0f),
                new b3Vec3(0.5f, 0.0f, 0.0f), 0.5f);
        sink.capsule(new b3WorldTransform(overlapOrigin, b3Quat_identity), overlap,
                result.overlaps ? b3_colorGreen : b3_colorGray);

        b3Pos collideOrigin = new b3Pos(-10.0f, 2.0f, -0.75f);
        b3Capsule mover = new b3Capsule(new b3Vec3(-0.25f, 0.0f, 0.0f),
                new b3Vec3(0.25f, 1.0f, 0.0f), 0.3f);
        sink.capsule(new b3WorldTransform(collideOrigin, b3Quat_identity), mover, b3_colorPurple);
        for (int i = 0; i < result.planeCount; ++i) {
            b3PlaneResult plane = result.planes[i].result;
            sink.plane(plane.plane.normal, new b3Pos(plane.point), b3_colorOrange);
        }
    }

    public static final class QueryResult {
        public final b3BodyCastResult ray;
        public final b3BodyCastResult shape;
        public final boolean overlaps;
        public final int planeCount;
        public final b3BodyPlaneResult[] planes;

        QueryResult(b3BodyCastResult ray, b3BodyCastResult shape, boolean overlaps, int planeCount,
                b3BodyPlaneResult[] planes) {
            this.ray = ray;
            this.shape = shape;
            this.overlaps = overlaps;
            this.planeCount = planeCount;
            this.planes = planes;
        }
    }
}
