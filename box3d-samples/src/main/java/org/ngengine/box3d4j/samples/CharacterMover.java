package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetInverseMass;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3ClipVector;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetLengthAndNormalize;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetUserData;
import static org.ngengine.box3d4j.B3.b3SolvePlanes;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3World_CastMover;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CollisionPlane;
import org.ngengine.box3d4j.b3Matrix3;
import org.ngengine.box3d4j.b3PlaneResult;
import org.ngengine.box3d4j.b3PlaneSolverResult;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Renderer-neutral one-to-one port of the shared upstream {@code CharacterMover}.
 */
public final class CharacterMover {
    private static final int PLANE_CAPACITY = 8;
    private static final float MAX_SPEED = 6.0f;
    private static final float MIN_SPEED = 0.01f;
    private static final float STOP_SPEED = 1.0f;
    private static final float ACCELERATE = 30.0f;
    private static final float FRICTION = 4.0f;
    private static final float GRAVITY = 15.0f;

    private final b3WorldId world;
    private final b3WorldTransform transform;
    private final b3Capsule capsule;
    private final b3CollisionPlane[] planes = new b3CollisionPlane[PLANE_CAPACITY];
    private final PlaneExtra[] planeExtras = new PlaneExtra[PLANE_CAPACITY];
    private b3Vec3 velocity = new b3Vec3();
    private int planeCount;
    private int totalIterations;
    private float pogoVelocity;
    private boolean onGround;
    private boolean sprint;
    private b3ShapeId[] ignoreShapes = new b3ShapeId[0];

    public CharacterMover(b3WorldId world, b3Pos position) {
        this.world = world;
        transform = new b3WorldTransform(position.copy(), b3Quat_identity.copy());
        capsule = new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
                new b3Vec3(0.0f, 0.5f, 0.0f), 0.3f);
        for (int i = 0; i < PLANE_CAPACITY; ++i) {
            planes[i] = new b3CollisionPlane();
            planeExtras[i] = new PlaneExtra();
        }
    }

    public void solveMove(float timeStep, b3Vec3 forward, b3Vec3 right,
            b3Vec2 throttle, boolean clipVelocity) {
        solveMove(timeStep, forward, right, throttle, clipVelocity, null);
    }

    public void solveMove(float timeStep, b3Vec3 forward, b3Vec3 right,
            b3Vec2 throttle, boolean clipVelocity,
            b3ShapeId[] ignoredShapes) {
        ignoreShapes = ignoredShapes == null ? new b3ShapeId[0] : ignoredShapes;
        float speed = b3Length(velocity);
        if (speed < MIN_SPEED) {
            velocity.x = 0.0f;
            velocity.y = 0.0f;
        } else {
            float control = speed < STOP_SPEED ? STOP_SPEED : speed;
            float drop = control * FRICTION * timeStep;
            float newSpeed = b3MaxFloat(0.0f, speed - drop);
            velocity = b3MulSV(newSpeed / speed, velocity);
        }

        float maxSpeed = sprint ? 1.5f * MAX_SPEED : MAX_SPEED;
        b3Vec3 desiredVelocity = b3Add(b3MulSV(maxSpeed * throttle.x, forward),
                b3MulSV(maxSpeed * throttle.y, right));
        float[] desiredSpeed = new float[1];
        b3Vec3 desiredDirection = b3GetLengthAndNormalize(desiredSpeed, desiredVelocity);
        if (desiredSpeed[0] > maxSpeed) {
            desiredVelocity = b3MulSV(maxSpeed / desiredSpeed[0], desiredVelocity);
            desiredSpeed[0] = maxSpeed;
        }

        if (onGround) {
            velocity.y = 0.0f;
        }
        float currentSpeed = b3Dot(velocity, desiredDirection);
        float addSpeed = desiredSpeed[0] - currentSpeed;
        if (addSpeed > 0.0f) {
            float accelerationSpeed = ACCELERATE * maxSpeed * timeStep;
            if (accelerationSpeed > addSpeed) {
                accelerationSpeed = addSpeed;
            }
            velocity = b3MulAdd(velocity, accelerationSpeed, desiredDirection);
        }
        velocity.y -= GRAVITY * timeStep;

        float pogoRestLength = 3.0f * capsule.radius;
        float rayLength = pogoRestLength + capsule.radius;
        b3Pos rayOrigin = b3TransformWorldPoint(transform, capsule.center1);
        b3Vec3 rayTranslation = b3MulSV(-rayLength, b3Vec3_axisY);
        b3QueryFilter pogoFilter = new b3QueryFilter();
        pogoFilter.categoryBits = 1L;
        pogoFilter.maskBits = 0xFFFF_FFFDL;
        pogoFilter.name = "pogo";
        b3RayResult rayResult = b3World_CastRayClosest(world, rayOrigin, rayTranslation,
                pogoFilter);
        if (!rayResult.hit) {
            onGround = false;
            pogoVelocity = 0.0f;
        } else {
            onGround = true;
            float pogoCurrentLength = rayResult.fraction * rayLength;
            float zeta = 0.7f;
            float hertz = 4.0f;
            float omega = 2.0f * B3_PI * hertz;
            float omegaH = omega * timeStep;
            pogoVelocity = (pogoVelocity - omega * omegaH
                    * (pogoCurrentLength - pogoRestLength))
                    / (1.0f + 2.0f * zeta * omegaH + omegaH * omegaH);
        }

        b3Pos startPosition = transform.p.copy();
        b3Vec3 displacement = b3Add(b3MulSV(timeStep, velocity),
                b3MulSV(timeStep * pogoVelocity, b3Vec3_axisY));
        b3Pos target = b3OffsetPos(transform.p, displacement);

        b3QueryFilter moverFilter = filter(1L, 0xFFFF_FFFFL, 1L, "mover_collide");
        b3QueryFilter castFilter = filter(1L, 0xFFFF_FFFDL, 1L, "mover_cast");
        totalIterations = 0;
        float tolerance = 0.01f;
        for (int iteration = 0; iteration < 5; ++iteration) {
            planeCount = 0;
            b3World_CollideMover(world, transform.p, capsule, moverFilter,
                    this::collectPlanes, null);
            b3Vec3 targetDelta = b3SubPos(target, transform.p);
            b3PlaneSolverResult result = b3SolvePlanes(targetDelta, planes, planeCount);
            totalIterations += result.iterationCount;
            b3Vec3 delta = result.delta;
            float fraction = b3World_CastMover(world, transform.p, capsule, delta,
                    castFilter, (b3ShapeId shapeId, Object context) -> !isIgnored(shapeId), null);
            delta = b3MulSV(fraction, delta);
            transform.p = b3OffsetPos(transform.p, delta);
            if (b3LengthSquared(delta) < tolerance * tolerance) {
                break;
            }
        }

        applyBodyImpulses();
        if (clipVelocity) {
            velocity = b3ClipVector(velocity, planes, planeCount);
        } else if (timeStep > 0.0f) {
            velocity = b3MulSV(1.0f / timeStep, b3SubPos(transform.p, startPosition));
        }
    }

    private boolean collectPlanes(b3ShapeId shapeId, b3PlaneResult[] results,
            int count, Object context) {
        if (isIgnored(shapeId)) {
            return true;
        }
        float maxPush = Float.MAX_VALUE;
        boolean clipVelocity = true;
        Object userData = b3Shape_GetUserData(shapeId);
        if (userData instanceof ShapeUserData) {
            ShapeUserData moverData = (ShapeUserData) userData;
            maxPush = moverData.maxPush;
            clipVelocity = moverData.clipVelocity;
        }
        for (int i = 0; i < count && planeCount < PLANE_CAPACITY; ++i) {
            planes[planeCount] = new b3CollisionPlane(results[i].plane, maxPush,
                    clipVelocity);
            planeExtras[planeCount].point = b3OffsetPos(transform.p, results[i].point);
            planeExtras[planeCount].shapeId = shapeId;
            planeCount++;
        }
        return true;
    }

    private boolean isIgnored(b3ShapeId shapeId) {
        for (b3ShapeId ignored : ignoreShapes) {
            if (ignored != null && ignored.index1 == shapeId.index1
                    && ignored.world0 == shapeId.world0
                    && ignored.generation == shapeId.generation) {
                return true;
            }
        }
        return false;
    }

    private void applyBodyImpulses() {
        for (int i = 0; i < planeCount; ++i) {
            b3BodyId body = b3Shape_GetBody(planeExtras[i].shapeId);
            if (b3Body_GetType(body) != b3_dynamicBody) {
                continue;
            }
            b3Pos point = planeExtras[i].point;
            b3Vec3 normal = b3Neg(planes[i].plane.normal);
            float inverseMass = b3Body_GetInverseMass(body);
            b3Matrix3 inverseInertia = b3Body_GetWorldInverseRotationalInertia(body);
            b3Vec3 r = b3SubPos(point, b3Body_GetWorldCenterOfMass(body));
            b3Vec3 rn = b3Cross(r, normal);
            float kNormal = inverseMass + b3Dot(rn, b3MulMV(inverseInertia, rn));
            float normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;
            b3Vec3 bodyVelocity = b3Add(b3Body_GetLinearVelocity(body),
                    b3Cross(b3Body_GetAngularVelocity(body), r));
            float normalVelocity = b3Dot(b3Sub(bodyVelocity, velocity), normal);
            float impulse = b3MaxFloat(-normalMass * normalVelocity, 0.0f);
            b3Body_ApplyLinearImpulse(body, b3MulSV(impulse, normal), point, true);
        }
    }

    private static b3QueryFilter filter(long category, long mask, long id, String name) {
        b3QueryFilter filter = new b3QueryFilter();
        filter.categoryBits = category;
        filter.maskBits = mask;
        filter.id = id;
        filter.name = name;
        return filter;
    }

    public b3Pos position() {
        return transform.p.copy();
    }

    public b3WorldTransform transform() {
        return new b3WorldTransform(transform.p.copy(), transform.q.copy());
    }

    public b3Capsule capsule() {
        return new b3Capsule(capsule.center1.copy(), capsule.center2.copy(),
                capsule.radius);
    }

    public b3Vec3 velocity() {
        return velocity.copy();
    }

    public int planeCount() {
        return planeCount;
    }

    public int totalIterations() {
        return totalIterations;
    }

    public boolean isOnGround() {
        return onGround;
    }

    public void jump(float speed) {
        if (onGround) {
            velocity.y = speed;
            onGround = false;
        }
    }

    public void setSprint(boolean value) {
        sprint = value;
    }

    public static final class ShapeUserData {
        public final float maxPush;
        public final boolean clipVelocity;

        public ShapeUserData(float maxPush, boolean clipVelocity) {
            this.maxPush = maxPush;
            this.clipVelocity = clipVelocity;
        }
    }

    private static final class PlaneExtra {
        b3Pos point = new b3Pos();
        b3ShapeId shapeId = new b3ShapeId();
    }
}
