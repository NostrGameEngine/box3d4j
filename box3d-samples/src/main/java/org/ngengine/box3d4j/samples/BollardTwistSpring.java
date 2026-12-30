// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3ClampInt;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Bollard Twist Spring sample from Box3D.
 */
final class BollardTwistSpring extends LiveSample {
    private b3BodyId bodyId;
    private b3JointId jointId;
    private float hertz = 1.5f;
    private float damping = 0.3f;

    static SampleScene create(WorldDebugHooks hooks) {
        return new BollardTwistSpring(hooks).scene("bollard-twist-spring");
    }

    private BollardTwistSpring(WorldDebugHooks hooks) {
        super(hooks);

        int count = b3ClampInt(19, 2, 40);
        float firstX = -0.5f * 1.8f * (count - 1);

        b3BodyDef anchorDef = b3DefaultBodyDef();
        b3BodyId anchorId = b3CreateBody(world, anchorDef);

        b3Quat frameQ = b3MakeQuatFromAxisAngle(b3Vec3_axisX, -0.5f * B3_PI);

        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 0.0f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.9f), 0.15f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.5f;

        {
            b3Pos pivot = new b3Pos(firstX, 0.15f, 0.0f);

            float twist = 180.0f * (1.0f - (float) 10 / (float) (count - 1));
            float twistDegrees = b3MinFloat(twist, 176.0f);

            b3Quat twistQ = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, B3_DEG_TO_RAD * twistDegrees);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.name = "bollard";
            bodyDef.position = pivot;
            bodyDef.rotation = b3MulQuat(frameQ, twistQ);
            bodyId = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(bodyId, shapeDef, capsule);

            b3Vec3 p = new b3Vec3((float) pivot.x, (float) pivot.y, (float) pivot.z);

            b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
            jointDef.base.bodyIdA = anchorId;
            jointDef.base.bodyIdB = bodyId;
            jointDef.base.localFrameA.p = p;
            jointDef.base.localFrameA.q = frameQ;
            jointDef.base.drawScale = 0.3f;
            jointDef.enableSpring = true;
            jointDef.hertz = hertz;
            jointDef.dampingRatio = damping;
            jointDef.targetRotation = b3Quat_identity;
            jointDef.enableTwistLimit = true;

            jointDef.lowerTwistAngle = -B3_DEG_TO_RAD * (twistDegrees);

            jointId = b3CreateSphericalJoint(world, jointDef);
        }

        focus(bodyId);
        controls.add(SampleControl.decimal("hertz", "Hertz", () -> hertz, (Float value) -> {
            hertz = value;
            b3SphericalJoint_SetSpringHertz(jointId, value);
            b3Joint_WakeBodies(jointId);
        }, 0, 15, 0.5f, 2));
        controls.add(SampleControl.decimal("damping", "Damping", () -> damping, (Float value) -> {
            damping = value;
            b3SphericalJoint_SetSpringDampingRatio(jointId, value);
            b3Joint_WakeBodies(jointId);
        }, 0, 2, 0.1f, 2));
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        sink.text(b3Body_GetPosition(bodyId), "Torque " + b3Length(b3Joint_GetConstraintTorque(jointId)),
                b3_colorWhite);
    }
}
