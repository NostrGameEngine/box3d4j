// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyForce;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPointVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3UnwindAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Raycast Vehicle sample from Box3D.
 */
final class RaycastVehicle extends LiveSample {
    private static final int WHEEL_COUNT = 4;
    private static final long VEHICLE_BIT = 0x2;
    private b3BodyId chassisId;
    private Wheel[] wheels = new Wheel[WHEEL_COUNT];
    private b3HullData wheelHull;
    private float suspensionHertz;
    private float suspensionDampingRatio;
    private float friction;
    private float wheelRadius;
    private float suspensionTravel;
    private float engineAcceleration;
    private float brakeDeceleration;
    private float maxSteeringAngle;
    private float steeringAngle;
    private float throttle;
    private float steer;
    private boolean brake;
    private static final class Wheel {
        private final b3Vec3 localMount;
        private final boolean steered;
        private float suspensionLength;
        private boolean grounded;
        private float spinAngle;
        private float spinSpeed;
        private Wheel(b3Vec3 mount, boolean steered, float travel) {
            localMount = mount;
            this.steered = steered;
            suspensionLength = travel;
        }
    }

    static SampleScene create(WorldDebugHooks hooks) {
        return new RaycastVehicle(hooks).scene("raycast-vehicle");
    }

    private RaycastVehicle(WorldDebugHooks hooks) {
        super(hooks);

        suspensionHertz = 1.5f;
        suspensionDampingRatio = 0.45f;
        friction = 1.0f;
        wheelRadius = 0.35f;
        suspensionTravel = 0.3f;
        engineAcceleration = 5.0f;
        brakeDeceleration = 8.0f;
        maxSteeringAngle = 0.15f * B3_PI;
        steeringAngle = 0.0f;

        ground(100.0f);

        // A ramp to show the suspension working
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(15.0f, -0.5f, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.1f);
            b3BodyId bodyId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3BoxHull box = b3MakeBoxHull(6.0f, 0.5f, 4.0f);
            b3CreateHullShape(bodyId, shapeDef, box.base);
        }

        // The chassis is the only body. Its shape has its own category so the wheel rays can skip
        // it.
        float halfLength = 2.2f;
        float halfHeight = 0.7f;
        float halfWidth = 0.9f;
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 1.2f, 0.0f);
            chassisId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 130.0f;
            shapeDef.filter.categoryBits = VEHICLE_BIT;
            b3BoxHull box = b3MakeBoxHull(halfLength, halfHeight, halfWidth);
            b3CreateHullShape(chassisId, shapeDef, box.base);

            // A car tips over when its lateral acceleration exceeds half the track width divided by
            // the height of its center of mass. At the middle of this box the center of mass would
            // be about as high as the half track, and the car would roll before its tyres slide.
            // Lower it to near the floor, where the heavy parts of a car are.
            b3MassData massData = b3Body_GetMassData(chassisId);
            massData.center = new b3Vec3(0.0f, -0.45f, 0.0f);
            b3Body_SetMassData(chassisId, massData);
        }

        // The mounts are the top of each wheel's travel, inside the chassis at the sides. +x is
        // forward.
        float axle = 0.75f * halfLength;
        float mountHeight = -0.3f;
        wheels[0] = new Wheel(new b3Vec3(axle, mountHeight, halfWidth), true, suspensionTravel);
        wheels[1] = new Wheel(new b3Vec3(axle, mountHeight, -halfWidth), true, suspensionTravel);
        wheels[2] = new Wheel(new b3Vec3(-axle, mountHeight, halfWidth), false, suspensionTravel);
        wheels[3] = new Wheel(new b3Vec3(-axle, mountHeight, -halfWidth), false, suspensionTravel);

        // A cylinder along its y axis, centered, for drawing the wheels
        float wheelWidth = 0.25f;
        wheelHull = b3CreateCylinder(wheelWidth, wheelRadius, -0.5f * wheelWidth, 12);
        focus(chassisId);
        controls.add(SampleControl.decimal(
                "throttle", "Throttle", () -> throttle, (Float value) -> throttle = value, -1, 1, 0.1f, 2));
        controls.add(SampleControl.decimal(
                "steer", "Steering", () -> steer, (Float value) -> steer = value, -1, 1, 0.1f, 2));
        controls.add(SampleControl.toggle("brake", "Brake", () -> brake, (Boolean value) -> brake = value));
    }

    private void updateWheels(float timeStep, float throttle, float brake, float steer) {
        b3WorldTransform transform = b3Body_GetTransform(chassisId);
        b3Vec3 forward = b3RotateVector(transform.q, b3Vec3_axisX);

        // The acceleration the driver asks for along the chassis' nose. The brake opposes the
        // chassis' motion and is capped at what stops it this step, so it never drives it
        // backwards.
        float speed = b3Dot(b3Body_GetLinearVelocity(chassisId), forward);
        float acceleration = engineAcceleration * throttle;
        float stopping = b3MinFloat(brakeDeceleration * brake, b3AbsFloat(speed) / timeStep);
        acceleration -= speed > 0.0f ? stopping : -stopping;

        for (int i = 0; i < WHEEL_COUNT; ++i) {
            updateWheel(wheels[i], transform, timeStep, acceleration, steer);
        }
    }

    private void updateWheel(
            Wheel wheel, b3WorldTransform transform, float timeStep, float acceleration, float steer) {
        b3Vec3 up = b3RotateVector(transform.q, b3Vec3_axisY);
        b3Vec3 forward = b3RotateVector(transform.q, b3Vec3_axisX);

        // The ray reaches from the mount down through the spring's travel and the wheel's radius
        float reach = suspensionTravel + wheelRadius;
        b3Vec3 translation = b3MulSV(-reach, up);

        b3QueryFilter filter = b3DefaultQueryFilter();
        filter.categoryBits = VEHICLE_BIT;
        filter.maskBits = ~VEHICLE_BIT;

        b3Pos mount = b3TransformWorldPoint(transform, wheel.localMount);
        b3RayResult hit = b3World_CastRayClosest(world, mount, translation, filter);
        wheel.grounded = hit.hit;
        float fraction = hit.hit ? hit.fraction : 1.0f;
        wheel.suspensionLength = fraction * reach - wheelRadius;

        // A wheel turns at the speed of the ground under it, and keeps that speed in the air
        wheel.spinAngle = b3UnwindAngle(wheel.spinAngle + wheel.spinSpeed * timeStep);

        if (hit.hit == false) {
            return;
        }

        // Each wheel carries an equal share of the mass. The spring rate gives that share the
        // requested natural frequency.
        float share = b3Body_GetMass(chassisId) / WHEEL_COUNT;
        float omega = 2.0f * B3_PI * suspensionHertz;
        float stiffness = share * omega * omega;
        float damping = 2.0f * suspensionDampingRatio * share * omega;

        // Suspension. A spring only pushes: a negative load would pull the chassis onto the
        // ground and hold it there through a jump.
        float compression = (1.0f - hit.fraction) * reach;
        float compressionSpeed = -b3Dot(b3Body_GetWorldPointVelocity(chassisId, mount), up);
        float load = b3MaxFloat(stiffness * compression + damping * compressionSpeed, 0.0f);
        b3Body_ApplyForce(chassisId, b3MulSV(load, hit.normal), hit.point, true);

        // The wheel's rolling direction in the contact plane, and the direction across it
        b3Vec3 heading = forward;
        if (wheel.steered) {
            heading = b3RotateVector(b3MakeQuatFromAxisAngle(up, steer), forward);
        }
        b3Vec3 rolling = b3Normalize(b3MulAdd(heading, -b3Dot(heading, hit.normal), hit.normal));
        b3Vec3 lateral = b3Cross(hit.normal, rolling);

        // The lateral force cancels the contact point's sideways sliding in one step. The rolling
        // force gives this wheel's share of the mass the requested acceleration, resolved onto the
        // wheel, so a steered wheel puts less of it into the nose direction.
        b3Vec3 contactVelocity = b3Body_GetWorldPointVelocity(chassisId, hit.point);
        float lateralForce = -share * b3Dot(contactVelocity, lateral) / timeStep;
        float rollingForce = share * acceleration * b3Dot(forward, rolling);

        // Rolling forward along +x turns the wheel backwards about its axle, the chassis' +z
        wheel.spinSpeed = -b3Dot(contactVelocity, rolling) / wheelRadius;

        // Friction circle: the tyre cannot give more than friction times the load on it
        float maxForce = friction * load;
        float magnitude = (float) Math.sqrt(lateralForce * lateralForce + rollingForce * rollingForce);
        if (magnitude > maxForce) {
            lateralForce *= maxForce / magnitude;
            rollingForce *= maxForce / magnitude;
        }

        b3Vec3 tyreForce = b3Add(b3MulSV(rollingForce, rolling), b3MulSV(lateralForce, lateral));
        b3Body_ApplyForce(chassisId, tyreForce, hit.point, true);
    }

    @Override
    void before(float dt) {
        if (dt > 0) {
            steeringAngle = maxSteeringAngle * steer;
            updateWheels(dt, throttle, brake ? 1 : 0, steeringAngle);
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        b3WorldTransform transform = b3Body_GetTransform(chassisId);
        b3Vec3 down = b3RotateVector(transform.q, b3Neg(b3Vec3_axisY));

        // The wheel cylinder is along y. This turns it onto the axle, the chassis' z.
        b3Quat cylinderToAxle = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI);

        for (int i = 0; i < WHEEL_COUNT; ++i) {
            Wheel wheel = wheels[i];
            b3Pos mount = b3TransformWorldPoint(transform, wheel.localMount);
            b3Pos center = b3OffsetPos(mount, b3MulSV(wheel.suspensionLength, down));

            float steer = wheel.steered ? steeringAngle : 0.0f;
            b3Quat q = b3MulQuat(transform.q, b3MakeQuatFromAxisAngle(b3Vec3_axisY, steer));
            q = b3MulQuat(q, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, wheel.spinAngle));
            q = b3MulQuat(q, cylinderToAxle);

            int color = wheel.grounded ? b3_colorGreen : b3_colorRed;
            sink.line(mount, center, color);
            sink.hull(new b3WorldTransform(center, q), wheelHull, b3_colorGray);
        }
    }
}
