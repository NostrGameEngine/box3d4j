// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPointVelocity;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateMoverJoint;
import static org.ngengine.box3d4j.B3.b3CreatePogoJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMoverJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPogoJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyA;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetCurrentSpeed;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetImpulse;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetMaxCompressionForce;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetMaxTensionForce;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetNormal;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_IsSensor;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRay;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_nullJointId;

import java.util.Arrays;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3Filter;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MoverJointDef;
import org.ngengine.box3d4j.b3PogoJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * The dynamic capsule uses a velocity joint and a spring joint anchored to the selected ground probe.
 */
final class DynamicMover {
    private static final class Hit {
        b3Pos origin;
        b3Pos point;
        b3Vec3 translation;
        b3Vec3 normal;
        b3BodyId bodyId;
        long userMaterialId;
        float fraction;
        boolean hit;
    }

    private final b3WorldId world;

    private final b3QueryFilter queryFilter = b3DefaultQueryFilter();
    private final long platformMaterialId;
    private final b3BodyId groundId;
    final b3BodyId moverId;
    final b3Capsule capsule = new b3Capsule(new b3Vec3(0, -0.5f, 0), new b3Vec3(0, 0.5f, 0), 0.3f);
    private b3BodyId surfaceBodyId = b3_nullBodyId;
    private b3JointId moverJointId;
    private b3JointId pogoJointId = b3_nullJointId;
    private Hit castResult;
    private b3Vec3 velocity = new b3Vec3();
    private static final int SKIRT_COUNT = 8;
    private final Hit[] probes = new Hit[SKIRT_COUNT + 1];
    private int selectedProbe;
    private int probeCount;
    private int jumpTicks;
    private boolean jumping;
    private boolean onGround;
    private boolean walkable;
    private float timeSliding;
    private float pogoImpulse;
    private float pogoVelocity;
    private float pogoLength;
    private static final float SLIDE_DURATION = 0.2f;
    private static final float MIN_GROUND_NORMAL_Y = 0.7f;
    boolean enableSkirtPogo = true;
    float jumpSpeed = 7;
    float maxSpeed = 6;
    float accelerate = 20;
    float airSteer = 0.25f;
    float friction = 8;
    float gravityScale = 1.5f;
    float maxGroundForce = 6000;
    float pogoHertz = 3;
    float pogoDampingRatio = 0.8f;
    private static final float MIN_SPEED = 0.1f;
    private static final float STOP_SPEED = 3;
    private static final float MAX_AIR_FORCE = 1500;
    private static final float POGO_REST_LENGTH = 0.9f;
    private static final float POGO_COMPRESSION_SCALE = 100;
    private static final float POGO_TENSION_SCALE = 100;

    DynamicMover(b3WorldId world, b3Pos position, b3Filter filter, long platformMaterialId) {
        this.world = world;
        this.platformMaterialId = platformMaterialId;
        queryFilter.categoryBits = filter.categoryBits;
        queryFilter.maskBits = filter.maskBits;
        queryFilter.name = "dynamic_mover_pogo";
        Arrays.setAll(probes, (int i) -> new Hit());
        b3BodyDef bodyDef = b3DefaultBodyDef();
        groundId = b3CreateBody(world, bodyDef);

        // Position is the center of the capsule.
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = position;
        bodyDef.gravityScale = gravityScale;
        bodyDef.fixedRotation = true;
        bodyDef.enableSleep = false;
        bodyDef.name = "mover";

        moverId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 200;

        // The mover joint and the pogo joint handle all the movement, surface friction would fight
        // them.
        shapeDef.baseMaterial.friction = 0.0f;
        shapeDef.baseMaterial.restitution = 0.0f;
        shapeDef.baseMaterial.customColor = b3_colorDodgerBlue;
        shapeDef.filter = filter;
        shapeDef.enablePreSolveEvents = false;
        shapeDef.enableSensorEvents = true;

        b3CreateCapsuleShape(moverId, shapeDef, capsule);

        createMoverJoint(groundId);
    }

    private void createMoverJoint(b3BodyId baseId) {
        b3MoverJointDef moverDef = b3DefaultMoverJointDef();
        moverDef.linearVelocity = velocity;
        moverDef.maxForce = maxGroundForce;
        moverDef.base.bodyIdA = baseId;
        moverDef.base.bodyIdB = moverId;
        moverDef.base.collideConnected = true;

        moverJointId = b3CreateMoverJoint(world, moverDef);
    }

    boolean jump() {
        if (onGround == false || walkable == false) {
            return false;
        }

        float surfaceVelocity = 0.0f;
        if (b3Body_IsValid(castResult.bodyId)) {
            b3Vec3 v = b3Body_GetWorldPointVelocity(castResult.bodyId, castResult.point);
            surfaceVelocity = v.y;
        }

        float mass = b3Body_GetMass(moverId);
        float vy = b3Body_GetLinearVelocity(moverId).y;

        // Remove the pogo constraint velocity but add the surface velocity.
        float dv = b3MaxFloat(0.0f, jumpSpeed - vy) + surfaceVelocity;
        b3Body_ApplyLinearImpulseToCenter(moverId, new b3Vec3(0.0f, mass * dv, 0.0f), true);

        launch();
        return true;
    }

    void launch() {
        // This removes the pogo step down on the next update.
        onGround = false;
        walkable = false;
        jumping = true;
        jumpTicks = 0;
    }

    void update(float timeStep, b3Vec3 forward, b3Vec3 right, b3Vec2 throttle, float speedScale) {
        // Reach further while grounded so the spring can find the ground over a step
        float stepDownLength = POGO_REST_LENGTH;
        float rayLength = onGround ? POGO_REST_LENGTH + stepDownLength : POGO_REST_LENGTH;
        b3Vec3 translation = new b3Vec3(0.0f, -rayLength, 0.0f);

        b3Pos position = b3Body_GetPosition(moverId);
        b3Pos origin = b3OffsetPos(position, capsule.center1);

        castResult = cast(0, origin, translation);
        probeCount = 1;
        selectedProbe = 0;

        b3Vec3 pogoOffset = b3Vec3_zero;

        boolean centerWalkable = castResult.hit && castResult.normal.y >= MIN_GROUND_NORMAL_Y;
        if (centerWalkable == false && enableSkirtPogo) {
            // The skirt turns with the direction of travel so ties go to the leading probe
            b3Vec3 moverVelocity = b3Body_GetLinearVelocity(moverId);
            b3Vec3 heading = new b3Vec3(moverVelocity.x, 0.0f, moverVelocity.z);
            if (b3LengthSquared(heading) < Math.ulp(1f)) {
                heading = b3Vec3_axisX;
            }

            heading = b3Normalize(heading);
            b3Vec3 side = new b3Vec3(-heading.z, 0.0f, heading.x);

            float bestDisplacement = Float.MAX_VALUE;
            for (int i = 0; i < SKIRT_COUNT; ++i) {
                b3CosSin cs = b3ComputeCosSin(2.0f * B3_PI * i / SKIRT_COUNT);
                b3Vec3 offset =
                        b3MulSV(capsule.radius, b3Add(b3MulSV(cs.cosine, heading), b3MulSV(cs.sine, side)));

                b3Pos skirtOrigin = b3OffsetPos(origin, offset);
                Hit result = cast(probeCount, skirtOrigin, translation);

                // Use the walkable result that causes the least movement. With none the mover keeps
                // the central hit and slides off the steep surface.
                if (result.hit && result.normal.y >= MIN_GROUND_NORMAL_Y) {
                    float displacement = b3AbsFloat(result.fraction * rayLength - POGO_REST_LENGTH);
                    if (displacement < bestDisplacement) {
                        bestDisplacement = displacement;
                        castResult = result;
                        selectedProbe = probeCount;
                        pogoOffset = offset;
                    }
                }

                probeCount += 1;
            }
        }

        // Should jumping end?
        if (jumping) {
            jumpTicks += 1;

            // Jump ticks allow time for the jump to leave the ground. Otherwise jumping ends
            // when the character approaches the current ground.
            if (jumpTicks > 2 && castResult.hit && b3Dot(velocity, castResult.normal) <= 0.0f) {
                jumping = false;
            }
        }

        if (castResult.hit) {
            // Is the ground too steep to walk?
            walkable = castResult.normal.y >= MIN_GROUND_NORMAL_Y;

            // The cast can still hit while jumping.
            onGround = jumping == false;

            if (onGround) {
                if (walkable) {
                    timeSliding = b3MaxFloat(timeSliding - timeStep, 0.0f);
                } else {
                    timeSliding = b3MinFloat(timeSliding + timeStep, SLIDE_DURATION);
                }
            }
        } else {
            onGround = false;
            walkable = false;
            timeSliding = b3MaxFloat(timeSliding - timeStep, 0.0f);
        }

        // Connect the mover joint to platform. Acts like friction.
        b3BodyId baseId = groundId;
        if (castResult.hit && platformMaterialId != 0 && castResult.userMaterialId == platformMaterialId
                && b3Body_GetType(castResult.bodyId) == b3_kinematicBody) {
            baseId = castResult.bodyId;
        }

        // The mover joint can be destroyed if attached to a platform that gets destroyed.
        boolean moverJointValid = b3Joint_IsValid(moverJointId);

        if (moverJointValid == false || b3Joint_GetBodyA(moverJointId).index1 != baseId.index1) {
            if (moverJointValid) {
                b3DestroyJoint(moverJointId, false);
            }

            createMoverJoint(baseId);
        }

        velocity = b3Sub(b3Body_GetLinearVelocity(moverId), b3Body_GetLinearVelocity(baseId));

        // Friction acts in the horizontal plane. The pogo owns the vertical motion.
        if (onGround) {
            float speed = (float) Math.sqrt(velocity.x * velocity.x + velocity.z * velocity.z);
            if (speed < MIN_SPEED) {
                velocity.x = 0.0f;
                velocity.z = 0.0f;
            } else {
                // Linear damping above STOP_SPEED and fixed reduction below STOP_SPEED
                float control = speed < STOP_SPEED ? STOP_SPEED : speed;

                // friction has units of 1/time
                float drop = control * friction * timeStep;
                float newSpeed = b3MaxFloat(0.0f, speed - drop);
                float ratio = newSpeed / speed;
                velocity.x *= ratio;
                velocity.z *= ratio;
            }
        }

        // Mover force
        float maxForce;
        if (onGround) {
            if (SLIDE_DURATION > 0.0f) {
                float scale = b3ClampFloat(1.0f - timeSliding / SLIDE_DURATION, 0.0f, 1.0f);
                maxForce = scale * maxGroundForce;
            } else {
                maxForce = walkable ? maxGroundForce : 0.0f;
            }
        } else {
            maxForce = MAX_AIR_FORCE;
        }

        b3MoverJoint_SetMaxVelocityForce(moverJointId, maxForce);

        float maxSpeed = speedScale * this.maxSpeed;
        b3Vec3 desiredVelocity =
                b3Add(b3MulSV(maxSpeed * throttle.x, forward), b3MulSV(maxSpeed * throttle.y, right));
        desiredVelocity.y = 0.0f;

        float desiredSpeed = b3Length(desiredVelocity);
        b3Vec3 desiredDirection = b3Normalize(desiredVelocity);

        if (desiredSpeed > maxSpeed) {
            desiredSpeed = maxSpeed;
        }

        // Accelerate
        float currentSpeed = b3Dot(velocity, desiredDirection);
        float addSpeed = desiredSpeed - currentSpeed;
        if (addSpeed > 0.0f) {
            float steer = walkable ? 1.0f : airSteer;
            float accelSpeed = steer * accelerate * maxSpeed * timeStep;
            if (accelSpeed > addSpeed) {
                accelSpeed = addSpeed;
            }

            velocity.x += accelSpeed * desiredDirection.x;
            velocity.z += accelSpeed * desiredDirection.z;
        }

        if (castResult.hit == true && b3IsNormalized(castResult.normal)) {
            pogoLength = castResult.fraction * rayLength;

            float moverMass = b3Body_GetMass(moverId);
            float gravity = b3Length(b3World_GetGravity(world));
            float moverWeight = gravityScale * gravity * moverMass;

            boolean pogoJointValid = b3Joint_IsValid(pogoJointId);

            // Create or recreate the pogo joint as needed.
            if ((castResult.bodyId.index1 == surfaceBodyId.index1
                        && castResult.bodyId.generation == surfaceBodyId.generation
                        && castResult.bodyId.world0 == surfaceBodyId.world0)
                            == false
                    || pogoJointValid == false) {
                if (pogoJointValid) {
                    pogoImpulse = b3PogoJoint_GetImpulse(pogoJointId);
                    pogoVelocity = b3PogoJoint_GetCurrentSpeed(pogoJointId);

                    b3DestroyJoint(pogoJointId, false);
                    pogoJointId = b3_nullJointId;
                }

                surfaceBodyId = castResult.bodyId;

                b3PogoJointDef pogoDef = b3DefaultPogoJointDef();
                pogoDef.base.localFrameA.p = b3Body_GetLocalPoint(surfaceBodyId, castResult.point);
                pogoDef.base.localFrameB.p = b3Add(capsule.center1, pogoOffset);
                pogoDef.normal = castResult.normal;
                pogoDef.base.bodyIdA = surfaceBodyId;
                pogoDef.base.bodyIdB = moverId;
                pogoDef.base.collideConnected = true;
                pogoDef.restLength = POGO_REST_LENGTH;
                pogoDef.hertz = pogoHertz;
                pogoDef.dampingRatio = pogoDampingRatio;
                pogoDef.maxCompressionForce = POGO_COMPRESSION_SCALE * moverWeight;

                // Warm start from the joint that was just destroyed
                pogoDef.impulse = pogoImpulse;
                pogoDef.velocity = pogoVelocity;

                if (jumping) {
                    // Don't allow the pogo to pull down
                    pogoDef.maxTensionForce = 0.0f;
                } else {
                    // The pogo can pull down at a multiple of the gravity force.
                    pogoDef.maxTensionForce = POGO_TENSION_SCALE * moverWeight;
                }

                pogoJointId = b3CreatePogoJoint(world, pogoDef);
            } else {
                // Preserve the joint, improving performance.

                b3Transform localFrameA = new b3Transform();
                localFrameA.p = b3Body_GetLocalPoint(surfaceBodyId, castResult.point);
                localFrameA.q = b3Quat_identity;
                b3Joint_SetLocalFrameA(pogoJointId, localFrameA);

                b3Transform localFrameB = new b3Transform();
                localFrameB.p = b3Add(capsule.center1, pogoOffset);
                localFrameB.q = b3Quat_identity;
                b3Joint_SetLocalFrameB(pogoJointId, localFrameB);

                b3PogoJoint_SetNormal(pogoJointId, castResult.normal);

                if (jumping) {
                    // Don't allow the pogo to pull down
                    b3PogoJoint_SetMaxTensionForce(pogoJointId, 0.0f);
                } else {
                    // The pogo can pull down at a multiple of the gravity force.
                    b3PogoJoint_SetMaxTensionForce(pogoJointId, POGO_TENSION_SCALE * moverWeight);
                }

                b3PogoJoint_SetMaxCompressionForce(pogoJointId, POGO_COMPRESSION_SCALE * moverWeight);

                b3PogoJoint_SetSpringHertz(pogoJointId, pogoHertz);
                b3PogoJoint_SetSpringDampingRatio(pogoJointId, pogoDampingRatio);
            }
        } else {
            if (b3Joint_IsValid(pogoJointId)) {
                b3DestroyJoint(pogoJointId, false);
                pogoJointId = b3_nullJointId;
            }

            surfaceBodyId = b3_nullBodyId;
            pogoImpulse = 0.0f;
            pogoVelocity = 0.0f;
            pogoLength = 0.0f;
        }

        b3MoverJoint_SetLinearVelocity(moverJointId, velocity);
    }

    private Hit cast(int index, b3Pos origin, b3Vec3 translation) {
        Hit result = probes[index];
        result.hit = false;
        result.fraction = 1;
        result.origin = origin;
        result.translation = translation;
        b3World_CastRay(world, origin, translation, queryFilter, this::hit, result);
        return result;
    }

    private float hit(b3ShapeId shape, b3Pos point, b3Vec3 normal, float fraction, long material,
            int triangle, int child, Object context) {
        b3BodyId id = b3Shape_GetBody(shape);
        if (id.index1 == moverId.index1 || b3Shape_IsSensor(shape)) {
            return -1;
        }
        Hit result = (Hit) context;
        result.hit = true;
        result.fraction = fraction;
        result.point = point;
        result.normal = normal;
        result.bodyId = id;
        result.userMaterialId = material;
        return fraction;
    }

    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < probeCount; i++) {
            Hit p = probes[i];
            b3Pos end = b3OffsetPos(p.origin, b3MulSV(p.fraction, p.translation));
            int color = i == selectedProbe ? b3_colorGreen : b3_colorOrange;
            sink.line(p.origin, end, color);
            if (p.hit) {
                sink.point(end, 4, color);
            }
        }
        sink.text(b3OffsetPos(b3Body_GetPosition(moverId), b3Vec3_axisY),
                (onGround ? (walkable ? "Walking" : "Sliding") : "Airborne") + "  pogo " + pogoLength + " m",
                b3_colorWhite);
    }
}
