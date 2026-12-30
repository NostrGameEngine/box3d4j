package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_Draw;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

final class DebugDrawTest {
    @Test
    void defaultDebugDrawHasNativeBoundsScalesAndSafeCallbacks() {
        b3DebugDraw draw = b3DefaultDebugDraw();
        assertNotNull(draw.DrawShapeFcn);
        assertNotNull(draw.DrawSegmentFcn);
        assertNotNull(draw.DrawTransformFcn);
        assertNotNull(draw.DrawPointFcn);
        assertNotNull(draw.DrawSphereFcn);
        assertNotNull(draw.DrawCapsuleFcn);
        assertNotNull(draw.DrawBoundsFcn);
        assertNotNull(draw.DrawBoxFcn);
        assertNotNull(draw.DrawStringFcn);
        assertEquals(-100.0f, draw.drawingBounds.lowerBound.x);
        assertEquals(100.0f, draw.drawingBounds.upperBound.z);
        assertEquals(1.0f, draw.forceScale);
        assertEquals(1.0f, draw.jointScale);
    }

    @Test
    void debugShapeRendererHandlesAreLazyReusedFilteredAndDestroyed() {
        AtomicInteger creates = new AtomicInteger();
        AtomicInteger destroys = new AtomicInteger();
        Object rendererHandle = new Object();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.createDebugShape = (b3DebugShape shape, Object context) -> {
            assertEquals(b3_sphereShape, shape.type);
            assertNotNull(shape.shape);
            creates.incrementAndGet();
            return rendererHandle;
        };
        worldDef.destroyDebugShape = (Object shape, Object context) -> {
            assertEquals(rendererHandle, shape);
            destroys.incrementAndGet();
        };
        b3WorldId world = b3CreateWorld(worldDef);
        b3ShapeId shape;
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            shape = b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));
            AtomicInteger draws = new AtomicInteger();
            AtomicInteger bounds = new AtomicInteger();
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            draw.drawBounds = true;
            draw.DrawShapeFcn = (Object handle, b3WorldTransform transform, int color, Object context) -> {
                assertEquals(rendererHandle, handle);
                draws.incrementAndGet();
                // The current native callback returns void; drawing does not depend on
                // this value.
                return false;
            };
            draw.DrawBoundsFcn = (b3AABB aabb, int color, Object context) -> bounds.incrementAndGet();

            b3World_Draw(world, draw, -1L);
            b3World_Draw(world, draw, -1L);
            b3World_Draw(world, draw, 0L);
            assertEquals(1, creates.get());
            assertEquals(2, draws.get());
            assertEquals(2, bounds.get());

            b3DestroyShape(shape, false);
            assertEquals(1, destroys.get());
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(1, destroys.get());
    }

    @Test
    void everyJointFamilyHasAnExecutableDebugDrawPath() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.createDebugShape = (b3DebugShape shape, Object context) -> new Object();
        worldDef.destroyDebugShape = (Object shape, Object context) -> {
        };
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = dynamicSphere(world, 0.0f);
            b3BodyId b = dynamicSphere(world, 2.0f);

            b3DistanceJointDef distance = b3DefaultDistanceJointDef();
            bodies(distance.base, a, b);
            distance.length = 2.0f;
            b3CreateDistanceJoint(world, distance);
            b3FilterJointDef filter = b3DefaultFilterJointDef();
            bodies(filter.base, a, b);
            b3CreateFilterJoint(world, filter);
            b3MotorJointDef motor = b3DefaultMotorJointDef();
            bodies(motor.base, a, b);
            b3CreateMotorJoint(world, motor);
            b3ParallelJointDef parallel = b3DefaultParallelJointDef();
            bodies(parallel.base, a, b);
            b3CreateParallelJoint(world, parallel);
            b3WeldJointDef weld = b3DefaultWeldJointDef();
            bodies(weld.base, a, b);
            b3CreateWeldJoint(world, weld);
            b3SphericalJointDef spherical = b3DefaultSphericalJointDef();
            bodies(spherical.base, a, b);
            spherical.enableConeLimit = true;
            spherical.coneAngle = 0.5f;
            spherical.enableTwistLimit = true;
            spherical.lowerTwistAngle = -0.25f;
            spherical.upperTwistAngle = 0.25f;
            b3CreateSphericalJoint(world, spherical);
            b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
            bodies(revolute.base, a, b);
            revolute.enableLimit = true;
            revolute.lowerAngle = -0.25f;
            revolute.upperAngle = 0.25f;
            b3CreateRevoluteJoint(world, revolute);
            b3PrismaticJointDef prismatic = b3DefaultPrismaticJointDef();
            bodies(prismatic.base, a, b);
            prismatic.enableLimit = true;
            prismatic.lowerTranslation = -1.0f;
            prismatic.upperTranslation = 1.0f;
            b3CreatePrismaticJoint(world, prismatic);
            b3WheelJointDef wheel = b3DefaultWheelJointDef();
            bodies(wheel.base, a, b);
            wheel.enableSuspensionLimit = true;
            wheel.lowerSuspensionLimit = -1.0f;
            wheel.upperSuspensionLimit = 1.0f;
            wheel.enableSteering = true;
            wheel.enableSteeringLimit = true;
            wheel.lowerSteeringLimit = -0.2f;
            wheel.upperSteeringLimit = 0.2f;
            b3CreateWheelJoint(world, wheel);

            AtomicInteger segments = new AtomicInteger();
            AtomicInteger points = new AtomicInteger();
            AtomicInteger boxes = new AtomicInteger();
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            draw.drawJoints = true;
            draw.DrawSegmentFcn = (b3Pos p1, b3Pos p2, int color, Object context) -> segments
                    .incrementAndGet();
            draw.DrawPointFcn = (b3Pos point, float size, int color, Object context) -> points
                    .incrementAndGet();
            draw.DrawBoxFcn = (b3Vec3 extents, b3WorldTransform transform, int color, Object context) -> boxes
                    .incrementAndGet();
            b3World_Draw(world, draw, -1L);
            assertTrue(segments.get() > 80);
            assertTrue(points.get() >= 8);
            assertEquals(2, boxes.get());
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void bodies(b3JointDef def, b3BodyId a, b3BodyId b) {
        def.bodyIdA = a;
        def.bodyIdB = b;
    }

    private static b3BodyId dynamicSphere(b3WorldId world, float x) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        def.position = new b3Pos(x, 0.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, def);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.25f));
        return body;
    }
}
