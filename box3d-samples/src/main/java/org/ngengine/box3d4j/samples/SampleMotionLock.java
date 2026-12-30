package org.ngengine.box3d4j.samples;

import org.ngengine.box3d4j.B3;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotionLockJointDef;
import org.ngengine.box3d4j.b3Quat;

final class SampleMotionLock {
    private SampleMotionLock() {
    }

    /**
     * Constrains the center of mass. With angular locking the joint can spin about frame Z.
     */
    static b3JointId create(b3BodyId ground, b3BodyId body, boolean x, boolean y, boolean z,
            boolean spinZ, b3Quat frame) {
        b3MotionLockJointDef def = B3.b3DefaultMotionLockJointDef();
        def.base.bodyIdA = ground;
        def.base.bodyIdB = body;
        def.base.localFrameA.q = B3.b3InvMulQuat(B3.b3Body_GetRotation(ground), frame);
        def.base.localFrameA.p = B3.b3Body_GetLocalPoint(ground, B3.b3Body_GetWorldCenter(body));
        def.base.localFrameB.q = B3.b3InvMulQuat(B3.b3Body_GetRotation(body), frame);
        def.base.localFrameB.p = B3.b3Body_GetLocalCenter(body);
        def.lockLinearX = x;
        def.lockLinearY = y;
        def.lockLinearZ = z;
        def.lockAngularXY = spinZ;
        return B3.b3CreateMotionLockJoint(B3.b3Body_GetWorld(body), def);
    }

    static b3JointId spinY(b3BodyId ground, b3BodyId body, boolean lockY) {
        b3Quat frame = B3.b3MakeQuatFromAxisAngle(B3.b3Vec3_axisX, -0.5f * B3.B3_PI);
        return create(ground, body, false, false, lockY, true, frame);
    }
}
