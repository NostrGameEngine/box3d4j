package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotorJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Physics-backed mouse grabber for the 3D debugger.
 */
final class MouseDragController {
    private b3BodyId anchorBody;
    private b3BodyId grabbedBody;
    private b3JointId joint;
    private b3Pos planePoint;
    private b3Vec3 planeNormal;

    boolean begin(b3WorldId worldId, b3Pos rayOrigin, b3Vec3 rayTranslation, b3Vec3 viewDirection) {
        end();
        b3QueryFilter filter = b3DefaultQueryFilter();
        b3RayResult result = b3World_CastRayClosest(worldId, rayOrigin, rayTranslation, filter);
        if (!result.hit) {
            return false;
        }

        b3BodyId body = b3Shape_GetBody(result.shapeId);
        if (!b3Body_IsValid(body) || b3Body_GetType(body) != b3_dynamicBody) {
            return false;
        }

        b3BodyDef anchorDef = b3DefaultBodyDef();
        anchorDef.type = b3_kinematicBody;
        anchorDef.position = new b3Pos(result.point);
        anchorBody = b3CreateBody(worldId, anchorDef);

        b3MotorJointDef jointDef = b3DefaultMotorJointDef();
        jointDef.base.bodyIdA = anchorBody;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameB.p = b3Body_GetLocalPoint(body, result.point);
        jointDef.linearHertz = 12.0f;
        jointDef.linearDampingRatio = 1.0f;
        jointDef.maxSpringForce = 100000.0f;
        jointDef.angularHertz = 0.0f;
        jointDef.maxSpringTorque = 0.0f;
        joint = b3CreateMotorJoint(worldId, jointDef);
        grabbedBody = body;
        planePoint = new b3Pos(result.point);
        planeNormal = b3Normalize(viewDirection);
        b3Body_SetAwake(body, true);
        return true;
    }

    void updateRay(b3Pos rayOrigin, b3Vec3 rayTranslation) {
        if (!isDragging()) {
            return;
        }
        float denominator = b3Dot(planeNormal, rayTranslation);
        if (Math.abs(denominator) < 1.0e-6f) {
            return;
        }
        float fraction = b3Dot(planeNormal, b3SubPos(planePoint, rayOrigin)) / denominator;
        if (fraction <= 0.0f) {
            return;
        }
        b3Pos target = b3OffsetPos(rayOrigin, b3MulSV(fraction, rayTranslation));
        b3Body_SetTransform(anchorBody, target, b3Quat_identity);
        if (b3Body_IsValid(grabbedBody)) {
            b3Body_SetAwake(grabbedBody, true);
        }
    }

    boolean isDragging() {
        return anchorBody != null && b3Body_IsValid(anchorBody);
    }

    b3BodyId grabbedBody() {
        return grabbedBody;
    }

    void end() {
        if (joint != null && b3Joint_IsValid(joint)) {
            b3DestroyJoint(joint, true);
        }
        if (anchorBody != null && b3Body_IsValid(anchorBody)) {
            b3DestroyBody(anchorBody);
        }
        joint = null;
        anchorBody = null;
        grabbedBody = null;
        planePoint = null;
        planeNormal = null;
    }
}
