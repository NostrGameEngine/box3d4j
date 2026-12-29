#pragma once

#include "box3d/box3d.h"

static void SampleLock(b3BodyId ground, b3BodyId body, bool x, bool y, bool z, bool spinZ, b3Quat frame)
{
    b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
    def.base.bodyIdA = ground;
    def.base.bodyIdB = body;
    def.base.localFrameA.q = b3InvMulQuat(b3Body_GetRotation(ground), frame);
    def.base.localFrameA.p = b3Body_GetLocalPoint(ground, b3Body_GetWorldCenter(body));
    def.base.localFrameB.q = b3InvMulQuat(b3Body_GetRotation(body), frame);
    def.base.localFrameB.p = b3Body_GetLocalCenter(body);
    def.lockLinearX = x;
    def.lockLinearY = y;
    def.lockLinearZ = z;
    def.lockAngularXY = spinZ;
    b3CreateMotionLockJoint(b3Body_GetWorld(body), &def);
}
