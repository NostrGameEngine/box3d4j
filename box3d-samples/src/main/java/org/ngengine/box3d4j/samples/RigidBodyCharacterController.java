package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_SetGravityScale;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearDamping;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_SetFriction;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3_colorCornflowerBlue;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * One-to-one renderer-neutral port of upstream {@code RigidbodyCharacter}.
 */
final class RigidBodyCharacterController {
    static final float SRC = 0.0254f;
    static final float WALK_SPEED = 230.0f * SRC;
    static final float RUN_SPEED = 350.0f * SRC;
    static final float JUMP_SPEED = 300.0f * SRC;
    static final float MAX_SLOPE_ANGLE = 45.0f;
    static final float CHARACTER_GRAVITY = 15.0f;
    static final float CHARACTER_MASS = 500.0f;
    static final float JUMP_COOLDOWN_TIME = 0.2f;
    static final float STEP_UP_HEIGHT = 18.0f * SRC;
    static final float STEP_DOWN_HEIGHT = 18.0f * SRC;
    static final float SKIN = 0.095f * SRC;
    static final float BRAKE_POWER = 0.2f;
    static final float SURFACE_FRICTION = 0.6f;
    static final float AIR_FRICTION = 0.1f;
    static final float BODY_RADIUS = 16.0f * SRC;
    static final float TOTAL_HEIGHT = 72.0f * SRC;
    static final float FEET_HEIGHT = TOTAL_HEIGHT * 0.5f;

    private final b3WorldId world;
    final b3BodyId bodyId;
    final b3ShapeId bodyCapsuleId;
    final b3ShapeId feetBoxId;
    private final b3ShapeId[] ownShapes = new b3ShapeId[4];
    private final int ownShapeCount;
    b3Vec3 groundNormal = b3Vec3_axisY.copy();
    b3Vec3 groundVelocity = new b3Vec3();
    float jumpCooldown;
    boolean onGround;
    boolean sprint;
    boolean didStep;
    b3Pos stepPosition = new b3Pos();
    b3Vec3 lastWishVelocity = new b3Vec3();
    b3Pos massCenterWorld;

    RigidBodyCharacterController(b3WorldId world, b3Pos position) {
        this.world = world;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = position;
        bodyDef.fixedRotation = true;
        bodyDef.enableSleep = false;
        bodyDef.enableContactRecycling = false;
        bodyDef.name = "character";
        bodyDef.gravityScale = CHARACTER_GRAVITY / 10.0f;
        bodyId = b3CreateBody(world, bodyDef);

        float halfX = BODY_RADIUS * 0.5f;
        float halfY = FEET_HEIGHT * 0.5f;
        float halfZ = BODY_RADIUS * 0.5f;
        b3ShapeDef feetDef = b3DefaultShapeDef();
        feetDef.baseMaterial.friction = 0.0f;
        feetDef.baseMaterial.restitution = 0.0f;
        feetDef.baseMaterial.customColor = b3_colorLimeGreen;
        float feetVolume = 8.0f * halfX * halfY * halfZ;
        feetDef.density = (CHARACTER_MASS * 0.4f) / feetVolume;
        b3Transform feetTransform = new b3Transform(new b3Vec3(0.0f,
                -TOTAL_HEIGHT * 0.5f + halfY, 0.0f), b3Quat_identity);
        feetBoxId = b3CreateHullShape(bodyId, feetDef,
                b3MakeTransformedBoxHull(halfX, halfY, halfZ, feetTransform).base);

        float capsuleRadius = BODY_RADIUS * 0.707f;
        float capsuleBottom = -TOTAL_HEIGHT * 0.5f + FEET_HEIGHT * 0.5f
                + capsuleRadius;
        float capsuleTop = TOTAL_HEIGHT * 0.5f - capsuleRadius;
        if (capsuleTop > capsuleBottom) {
            b3ShapeDef capsuleDef = b3DefaultShapeDef();
            capsuleDef.baseMaterial.friction = 0.0f;
            capsuleDef.baseMaterial.restitution = 0.0f;
            capsuleDef.baseMaterial.customColor = b3_colorCornflowerBlue;
            float height = capsuleTop - capsuleBottom;
            float radius = capsuleRadius;
            float volume = B3_PI * radius * radius
                    * (height + 4.0f * radius / 3.0f);
            capsuleDef.density = (CHARACTER_MASS * 0.6f) / volume;
            bodyCapsuleId = b3CreateCapsuleShape(bodyId, capsuleDef,
                    new b3Capsule(new b3Vec3(0.0f, capsuleBottom, 0.0f),
                            new b3Vec3(0.0f, capsuleTop, 0.0f), capsuleRadius));
        } else {
            bodyCapsuleId = new b3ShapeId();
        }
        ownShapeCount = b3Body_GetShapes(bodyId, ownShapes, ownShapes.length);
        massCenterWorld = position.copy();
        updateMassCenter(0.0f);
    }

    TraceResult traceBody(b3Pos from, b3Pos to) {
        return traceBody(from, to, 1.0f, 1.0f);
    }

    TraceResult traceBody(b3Pos from, b3Pos to, float radiusScale,
            float heightScale) {
        TraceResult result = new TraceResult();
        result.endPosition = to.copy();
        result.normal = b3Vec3_axisY.copy();
        result.hitPoint = to.copy();
        result.fraction = 1.0f;
        b3Vec3 translation = b3SubPos(to, from);
        if (b3Length(translation) < 1.0e-6f) {
            return result;
        }

        float halfWidth = BODY_RADIUS * 0.5f * radiusScale;
        float halfHeight = TOTAL_HEIGHT * heightScale * 0.5f;
        float halfDepth = BODY_RADIUS * 0.5f * radiusScale;
        float boxCenterY = TOTAL_HEIGHT * heightScale * 0.5f;
        b3Vec3[] points = new b3Vec3[8];
        for (int i = 0; i < points.length; ++i) {
            float x = (i & 1) != 0 ? halfWidth : -halfWidth;
            float y = (i & 2) != 0 ? halfHeight : -halfHeight;
            float z = (i & 4) != 0 ? halfDepth : -halfDepth;
            points[i] = new b3Vec3(x, boxCenterY + y, z);
        }
        ClosestContext closest = new ClosestContext();
        b3World_CastShape(world, from, new b3ShapeProxy(points, points.length, 0.0f),
                translation, b3DefaultQueryFilter(),
                (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long userMaterialId,
                        int triangleIndex, int childIndex, Object context) -> {
                    if (isOwnShape(shapeId)) {
                        return -1.0f;
                    }
                    if (fraction == 0.0f) {
                        closest.startedSolid = true;
                        return -1.0f;
                    }
                    if (fraction < closest.fraction) {
                        closest.fraction = fraction;
                        closest.normal = normal.copy();
                        closest.point = point.copy();
                        closest.hit = true;
                    }
                    return closest.fraction;
                }, null);
        result.startedSolid = closest.startedSolid;
        if (closest.hit) {
            result.hit = true;
            result.fraction = closest.fraction;
            result.normal = closest.normal;
            result.hitPoint = closest.point;
            result.endPosition = b3OffsetPos(from,
                    b3MulSV(closest.fraction, translation));
        }
        return result;
    }

    private boolean isOwnShape(b3ShapeId shape) {
        for (int i = 0; i < ownShapeCount; ++i) {
            b3ShapeId own = ownShapes[i];
            if (own.index1 == shape.index1 && own.world0 == shape.world0
                    && own.generation == shape.generation) {
                return true;
            }
        }
        return false;
    }

    boolean isStandableSurface(b3Vec3 normal) {
        float maximumSlopeCosine = (float) StrictMath.cos(
                MAX_SLOPE_ANGLE * B3_PI / 180.0f);
        return b3Dot(normal, b3Vec3_axisY) >= maximumSlopeCosine;
    }

    b3Pos feetPosition() {
        b3Pos position = b3Body_GetPosition(bodyId);
        return new b3Pos(position.x, position.y - TOTAL_HEIGHT * 0.5f, position.z);
    }

    void categorizeGround() {
        b3Pos feet = feetPosition();
        b3Pos from = new b3Pos(feet.x, feet.y + 4.0f * SRC, feet.z);
        b3Pos to = new b3Pos(feet.x, feet.y - 2.0f * SRC, feet.z);
        float radiusScale = 1.0f;
        TraceResult trace = traceBody(from, to, radiusScale, 0.5f);
        while (trace.startedSolid || (trace.hit && !isStandableSurface(trace.normal))) {
            radiusScale -= 0.1f;
            if (radiusScale < 0.7f) {
                updateGround(false, b3Vec3_axisY);
                return;
            }
            trace = traceBody(from, to, radiusScale, 0.5f);
        }
        if (!trace.startedSolid && trace.hit && isStandableSurface(trace.normal)
                && jumpCooldown <= 0.0f) {
            updateGround(true, trace.normal);
        } else {
            updateGround(false, b3Vec3_axisY);
        }
    }

    private void updateGround(boolean value, b3Vec3 normal) {
        onGround = value;
        groundNormal = normal.copy();
        if (!value) {
            groundVelocity = new b3Vec3();
        }
    }

    void reground(float stepSize) {
        if (!onGround) {
            return;
        }
        b3Pos position = b3Body_GetPosition(bodyId);
        b3Pos from = new b3Pos(position.x, position.y + 0.05f, position.z);
        b3Pos to = new b3Pos(position.x, position.y - stepSize, position.z);
        float radiusScale = 1.0f;
        TraceResult trace = traceBody(from, to, radiusScale, 0.5f);
        while (trace.startedSolid) {
            radiusScale -= 0.1f;
            if (radiusScale < 0.7f) {
                return;
            }
            trace = traceBody(from, to, radiusScale, 0.5f);
        }
        if (trace.hit) {
            b3Pos target = new b3Pos(trace.endPosition.x,
                    trace.endPosition.y + 0.01f, trace.endPosition.z);
            float deltaY = (float) (target.y - position.y);
            b3Body_SetTransform(bodyId, target, b3Body_GetRotation(bodyId));
            if (deltaY > 0.01f) {
                b3Vec3 velocity = b3Body_GetLinearVelocity(bodyId);
                velocity.y = 0.0f;
                b3Body_SetLinearVelocity(bodyId, velocity);
            }
        }
    }

    boolean tryStep(float maximumStepHeight) {
        b3Pos position = b3Body_GetPosition(bodyId);
        b3Vec3 velocity = b3Body_GetLinearVelocity(bodyId);
        if (!onGround) {
            return false;
        }
        b3Vec3 horizontal = new b3Vec3(velocity.x, 0.0f, velocity.z);
        float speed = b3Length(horizontal);
        if (speed < 0.01f) {
            return false;
        }
        b3Vec3 direction = b3MulSV(1.0f / speed, horizontal);
        float forwardDistance = speed * (1.0f / 60.0f) + BODY_RADIUS;
        b3Pos forwardFrom = b3OffsetPos(position, b3MulSV(-SKIN, direction));
        b3Pos forwardTo = b3OffsetPos(position, b3MulSV(forwardDistance, direction));
        float radiusScale = 1.0f;
        TraceResult forward = traceBody(forwardFrom, forwardTo, radiusScale, 1.0f);
        while (forward.startedSolid) {
            radiusScale -= 0.1f;
            if (radiusScale < 0.6f) {
                return false;
            }
            forward = traceBody(forwardFrom, forwardTo, radiusScale, 1.0f);
        }
        if (!forward.hit) {
            return false;
        }

        b3Pos hitPosition = forward.endPosition;
        b3Pos upTo = new b3Pos(hitPosition.x, hitPosition.y + maximumStepHeight,
                hitPosition.z);
        TraceResult up = traceBody(hitPosition, upTo, radiusScale, 1.0f);
        if (up.startedSolid) {
            return false;
        }
        b3Pos topPosition = up.hit ? up.endPosition : upTo;
        if (topPosition.y - hitPosition.y < 0.005f) {
            return false;
        }

        float acrossDistance = forwardDistance * (1.0f - forward.fraction)
                + BODY_RADIUS * 0.5f;
        b3Pos acrossTo = b3OffsetPos(topPosition,
                b3MulSV(acrossDistance, direction));
        TraceResult across = traceBody(topPosition, acrossTo, radiusScale, 1.0f);
        if (across.startedSolid) {
            return false;
        }
        b3Pos acrossPosition = across.hit ? across.endPosition : acrossTo;

        b3Pos downTo = new b3Pos(acrossPosition.x,
                acrossPosition.y - maximumStepHeight, acrossPosition.z);
        TraceResult down = traceBody(acrossPosition, downTo, radiusScale, 1.0f);
        if (!down.hit || !isStandableSurface(down.normal)) {
            return false;
        }
        if (down.endPosition.y - position.y < 0.01f) {
            return false;
        }

        b3Pos stepped = new b3Pos(down.endPosition.x,
                down.endPosition.y + 0.01f, down.endPosition.z);
        b3Body_SetTransform(bodyId, stepped, b3Body_GetRotation(bodyId));
        b3Vec3 newVelocity = b3Body_GetLinearVelocity(bodyId);
        newVelocity.x *= 0.9f;
        newVelocity.y = 0.0f;
        newVelocity.z *= 0.9f;
        b3Body_SetLinearVelocity(bodyId, newVelocity);
        stepPosition = stepped;
        return true;
    }

    private void restoreStep() {
        if (!didStep) {
            return;
        }
        b3Body_SetTransform(bodyId, stepPosition, b3Body_GetRotation(bodyId));
        didStep = false;
    }

    static b3Vec3 addClamped(b3Vec3 current, b3Vec3 addition,
            float maximumAdditionLength) {
        float length = b3Length(addition);
        if (length > maximumAdditionLength && length > 0.0f) {
            addition = b3MulSV(maximumAdditionLength / length, addition);
        }
        return b3Add(current, addition);
    }

    void updateMassCenter(float wishSpeed) {
        b3MassData massData = b3Body_GetMassData(bodyId);
        float halfHeight = TOTAL_HEIGHT * 0.5f;
        if (onGround) {
            float offset = b3ClampFloat(wishSpeed, 0.0f, halfHeight);
            massData.center = new b3Vec3(0.0f, offset - halfHeight, 0.0f);
        } else {
            massData.center = new b3Vec3();
        }
        b3Body_SetMassData(bodyId, massData);
    }

    void updateBody(b3Vec3 wishVelocity) {
        float wishLength = b3Length(wishVelocity);
        b3Vec3 velocity = b3Body_GetLinearVelocity(bodyId);
        float velocityLength = b3Length(velocity);
        float feetFriction = 0.0f;
        if (onGround) {
            boolean wantsBrakes = wishLength < 5.0f * SRC
                    || wishLength < velocityLength * 0.9f;
            if (wantsBrakes) {
                feetFriction = 1.0f + 100.0f * BRAKE_POWER * SURFACE_FRICTION;
            }
        }
        b3Shape_SetFriction(feetBoxId, feetFriction);
        updateMassCenter(wishLength);
        boolean wantsGravity = !onGround || velocityLength > SRC
                || b3Length(groundVelocity) > SRC;
        b3Body_SetGravityScale(bodyId,
                wantsGravity ? CHARACTER_GRAVITY / 10.0f : 0.0f);
        boolean wantsDamping = onGround && wishLength < SRC
                && b3Length(groundVelocity) < SRC;
        b3Body_SetLinearDamping(bodyId,
                wantsDamping ? 10.0f * BRAKE_POWER : AIR_FRICTION);
    }

    void addVelocity(b3Vec3 wishVelocity) {
        b3Vec3 wish = new b3Vec3(wishVelocity.x, 0.0f, wishVelocity.z);
        float wishLength = b3Length(wish);
        if (wishLength < 0.001f) {
            return;
        }
        float frictionFactor = 0.25f + SURFACE_FRICTION * 10.0f;
        b3Vec3 bodyVelocity = b3Body_GetLinearVelocity(bodyId);
        float savedY = bodyVelocity.y;
        b3Vec3 velocity = b3Sub(bodyVelocity, groundVelocity);
        float speed = b3Length(velocity);
        float maximumSpeed = b3MaxFloat(wishLength, speed);
        if (onGround) {
            float amount = frictionFactor;
            velocity = addClamped(velocity, b3MulSV(amount, wish),
                    wishLength * amount);
        } else {
            velocity = addClamped(velocity, b3MulSV(0.05f, wish), wishLength);
        }
        float newSpeed = b3Length(velocity);
        if (newSpeed > maximumSpeed && newSpeed > 0.0f) {
            velocity = b3MulSV(maximumSpeed / newSpeed, velocity);
        }
        velocity = b3Add(velocity, groundVelocity);
        if (onGround) {
            velocity.y = savedY;
        }
        b3Body_SetLinearVelocity(bodyId, velocity);
    }

    void preStep(float timeStep, b3Vec3 forward, b3Vec3 right, b3Vec2 throttle) {
        if (jumpCooldown > 0.0f) {
            jumpCooldown -= timeStep;
        }
        float maximumSpeed = sprint ? RUN_SPEED : WALK_SPEED;
        b3Vec3 wishVelocity = b3Add(b3MulSV(maximumSpeed * throttle.x, forward),
                b3MulSV(maximumSpeed * throttle.y, right));
        float wishSpeed = b3Length(wishVelocity);
        if (wishSpeed > maximumSpeed) {
            wishVelocity = b3MulSV(maximumSpeed / wishSpeed, wishVelocity);
        }
        lastWishVelocity = wishVelocity;
        updateBody(wishVelocity);
        addVelocity(wishVelocity);
        didStep = tryStep(STEP_UP_HEIGHT);
        massCenterWorld = b3Body_GetWorldCenterOfMass(bodyId);
    }

    void postStep(float timeStep) {
        restoreStep();
        reground(STEP_DOWN_HEIGHT);
        categorizeGround();
    }

    void jump() {
        if (onGround && jumpCooldown <= 0.0f) {
            b3Vec3 velocity = b3Body_GetLinearVelocity(bodyId);
            velocity.y = JUMP_SPEED;
            b3Body_SetLinearVelocity(bodyId, velocity);
            onGround = false;
            jumpCooldown = JUMP_COOLDOWN_TIME;
        }
    }

    static final class TraceResult {
        b3Pos endPosition;
        b3Vec3 normal;
        b3Pos hitPoint;
        float fraction;
        boolean hit;
        boolean startedSolid;
    }

    private static final class ClosestContext {
        float fraction = 1.0f;
        b3Vec3 normal = new b3Vec3();
        b3Pos point = new b3Pos();
        boolean hit;
        boolean startedSolid;
    }
}
