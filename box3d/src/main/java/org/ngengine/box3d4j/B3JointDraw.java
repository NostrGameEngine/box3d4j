package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Blend2;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3Cos;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LerpFloat;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Perp;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sin;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorDeepSkyBlue;
import static org.ngengine.box3d4j.B3.b3_colorDimGray;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorLightGray;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorViolet;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.Locale;
import org.ngengine.box3d4j.B3WorldPort.BodySlot;

/**
 * Diagnostic geometry for motion lock, mover, pogo and tire joints.
 */
final class B3JointDraw {
    private B3JointDraw() {
    }

    // C %g strips insignificant zeros in the mantissa. Java Formatter retains them.
    static String magnitude(b3Vec3 vector) {
        String text = String.format(Locale.ROOT, "%g", b3Length(vector));
        int dot = text.indexOf('.');
        if (dot < 0) {
            return text;
        }
        int exponent = text.indexOf('e');
        int end = exponent < 0 ? text.length() : exponent;
        int pos = end;
        while (pos > dot + 1 && text.charAt(pos - 1) == '0') {
            --pos;
        }
        return text.substring(0, pos == dot + 1 ? dot : pos) + text.substring(end);
    }

    private static void line(b3DebugDraw draw, b3Pos start, b3Pos end, int color) {
        draw.DrawSegmentFcn.invoke(start, end, color, draw.context);
    }

    private static b3Pos along(b3Pos start, float length, b3Vec3 direction) {
        return b3OffsetPos(start, b3MulSV(length, direction));
    }

    private static float planarLength(b3Vec3 velocity, b3Matrix3 axes) {
        float x = b3Dot(velocity, axes.cx);
        float z = b3Dot(velocity, axes.cz);
        return (float) Math.sqrt(x * x + z * z);
    }

    static void mover(b3DebugDraw draw, B3MoverJoint joint, BodySlot a, BodySlot b,
            b3WorldTransform frame, float invH) {
        b3Matrix3 axes = b3MakeMatrixFromQuat(frame.q);
        float targetSpeed = planarLength(joint.linearVelocity, axes);
        int color = b3_colorWhite;
        if (targetSpeed > 0) {
            b3Vec3 va = a.awake ? a.linearVelocity : new b3Vec3();
            b3Vec3 vb = b.awake ? b.linearVelocity : new b3Vec3();
            b3Vec3 error = b3Sub(b3Sub(vb, va), joint.linearVelocity);
            float ratio = b3ClampFloat(planarLength(error, axes) / targetSpeed, 0, 1);
            int channel = (int) (b3LerpFloat(255, 0, ratio) + 0.5f);
            color = (channel << 16) | (channel << 8) | 255;
        }
        float radius = draw.jointScale;
        b3Vec3 rx = b3MulSV(radius, axes.cx);
        b3Vec3 rz = b3MulSV(radius, axes.cz);
        b3CosSin cs = b3ComputeCosSin(2 * B3_PI / 32);
        float x = 1;
        float z = 0;
        b3Pos start = b3OffsetPos(frame.p, rx);
        for (int i = 0; i < 32; ++i) {
            float nextX = cs.cosine * x - cs.sine * z;
            z = cs.sine * x + cs.cosine * z;
            x = nextX;
            b3Pos end = b3OffsetPos(frame.p, b3Blend2(x, rx, z, rz));
            line(draw, start, end, color);
            start = end;
        }
        if (joint.maxForce > 0) {
            b3Vec3 force = b3Blend2(joint.impulseX, rx, joint.impulseZ, rz);
            b3Pos origin = along(frame.p, -radius, b3Normalize(force));
            b3Pos tip = along(origin, invH / joint.maxForce, force);
            arrow(draw, origin, tip, axes.cy, 0.1f * radius);
        }
    }

    private static void arrow(b3DebugDraw draw, b3Pos start, b3Pos end, b3Vec3 normal, float size) {
        line(draw, start, end, b3_colorWhite);
        b3Vec3 shaft = b3SubPos(end, start);
        float length = b3Length(shaft);
        if (length < 1e-6f) {
            return;
        }
        b3Vec3 direction = new b3Vec3(shaft.x / length, shaft.y / length, shaft.z / length);
        b3Vec3 back = b3MulSV(-size, direction);
        b3Vec3 side = b3MulSV(0.5f * size, b3Normalize(b3Cross(normal, direction)));
        line(draw, end, b3OffsetPos(end, b3Add(back, side)), b3_colorWhite);
        line(draw, end, b3OffsetPos(end, b3Sub(back, side)), b3_colorWhite);
    }

    static void pogo(b3DebugDraw draw, B3PogoJoint joint, b3Pos anchor, b3WorldTransform frame,
            float scale, float invH) {
        b3Vec3 axis = b3RotateVector(frame.q, b3Vec3_axisY);
        b3Vec3 u = b3Perp(axis);
        b3Vec3 v = b3Cross(axis, u);
        float length = b3Dot(b3SubPos(frame.p, anchor), axis);
        b3Pos foot = along(frame.p, -length, axis);
        float force = invH * joint.impulse;
        int color;
        if (joint.hertz == 0) {
            color = b3_colorGray;
        } else if ((force > 0 && force >= 0.99f * joint.maxCompressionForce)
                || (force < 0 && -force >= 0.99f * joint.maxTensionForce)) {
            color = b3_colorRed;
        } else {
            color = force > 0 ? b3_colorLimeGreen : force < 0 ? b3_colorDeepSkyBlue : b3_colorLightGray;
        }
        float width = 0.1f * scale;
        b3Pos start = frame.p;
        for (int i = 1; i <= 12; ++i) {
            float side = i == 12 ? 0 : (i & 1) == 1 ? width : -width;
            b3Vec3 offset = b3MulAdd(b3MulSV(-(i / 12.0f) * length, axis), side, v);
            b3Pos end = b3OffsetPos(frame.p, offset);
            line(draw, start, end, color);
            start = end;
        }
        b3Pos rest = along(frame.p, -joint.restLength, axis);
        float tick = 1.5f * width;
        line(draw, along(rest, -tick, u), along(rest, tick, u), b3_colorWhite);
        line(draw, along(rest, -tick, v), along(rest, tick, v), b3_colorWhite);
        if (b3Length(b3SubPos(anchor, foot)) > B3_LINEAR_SLOP()) {
            line(draw, foot, anchor, b3_colorDimGray);
        }
        draw.DrawPointFcn.invoke(anchor, 6, color, draw.context);
        line(draw, anchor, along(anchor, 0.5f * scale, joint.normal), b3_colorOrange);
        if (draw.drawJointExtras) {
            String text = String.format(Locale.ROOT, "length = %.3f, rest = %.3f, f = %.1f, v = %.3f",
                    length, joint.restLength, force, joint.velocity);
            draw.DrawStringFcn.invoke(frame.p, text, color, draw.context);
        }
    }

    static void tire(b3DebugDraw draw, B3TireJoint joint, b3Pos anchor, b3WorldTransform frame,
            float invH) {
        b3Vec3 axis = b3RotateVector(frame.q, b3Vec3_axisX);
        b3Vec3 axle = b3RotateVector(frame.q, b3Vec3_axisZ);
        float length = joint.length();
        b3Pos hub = along(frame.p, -b3ClampFloat(length, 0, joint.maxSuspensionLength), axis);
        float force = invH * (joint.suspensionImpulse + joint.stopImpulse);
        int color = force == 0 ? b3_colorGray : joint.saturated ? b3_colorRed
                : joint.stopImpulse > 0 ? b3_colorOrange : b3_colorLimeGreen;
        line(draw, frame.p, hub, b3_colorWhite);
        draw.DrawPointFcn.invoke(frame.p, 5, b3_colorWhite, draw.context);
        b3Vec3 u = b3Normalize(b3Cross(axle, axis));
        b3Vec3 v = b3Cross(axle, u);
        float radius = joint.radius;
        b3Pos start = along(hub, radius, u);
        for (int i = 1; i <= 16; ++i) {
            b3CosSin cs = b3ComputeCosSin(2 * B3_PI * i / 16);
            b3Pos end = b3OffsetPos(hub, b3MulAdd(b3MulSV(radius * cs.cosine, u), radius * cs.sine, v));
            line(draw, start, end, color);
            start = end;
        }
        draw.DrawPointFcn.invoke(anchor, 6, color, draw.context);
        line(draw, anchor, along(anchor, 0.25f * radius, joint.normal()), b3_colorOrange);
        if (draw.drawJointExtras) {
            String text = String.format(Locale.ROOT, "L = %.3f, N = %.0f, lat = %.0f, roll = %.0f",
                    length, force, invH * joint.lateralImpulse, invH * joint.rollingImpulse);
            draw.DrawStringFcn.invoke(hub, text, color, draw.context);
        }
    }

    static void motionLock(b3DebugDraw draw, B3MotionLockJoint joint, b3WorldTransform a,
            b3WorldTransform b, float scale) {
        b3Matrix3 rotation = b3MakeMatrixFromQuat(a.q);
        b3Vec3[] axes = { rotation.cx, rotation.cy, rotation.cz };
        b3Vec3[] free = new b3Vec3[3];
        float[] lower = new float[3];
        float[] upper = new float[3];
        b3Vec3 delta = b3SubPos(b.p, a.p);
        b3Vec3 freeDelta = new b3Vec3();
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            if (!joint.locked[i]) {
                float distance = b3Dot(delta, axes[i]);
                free[count] = axes[i];
                lower[count] = b3MinFloat(distance, 0) - 0.25f * scale;
                upper[count] = b3MaxFloat(distance, 0) + 0.25f * scale;
                freeDelta = b3MulAdd(freeDelta, distance, axes[i]);
                ++count;
            }
        }
        if (count == 1) {
            line(draw, along(a.p, lower[0], free[0]), along(a.p, upper[0], free[0]), b3_colorOrange);
        } else if (count == 2) {
            b3Pos[] corners = new b3Pos[4];
            for (int i = 0; i < 4; ++i) {
                float x = i == 1 || i == 2 ? upper[0] : lower[0];
                float y = i >= 2 ? upper[1] : lower[1];
                corners[i] = b3OffsetPos(a.p, b3Blend2(x, free[0], y, free[1]));
            }
            for (int i = 0; i < 4; ++i) {
                line(draw, corners[i], corners[(i + 1) % 4], b3_colorOrange);
            }
        }
        if (count < 3) {
            draw.DrawPointFcn.invoke(a.p, 6, b3_colorOrange, draw.context);
            line(draw, b3OffsetPos(a.p, freeDelta), b.p, b3_colorRed);
        }
        if (joint.lockAngular) {
            float length = 0.2f * scale;
            float radius = 0.5f * length;
            line(draw, a.p, along(a.p, length, axes[2]), b3_colorYellow);
            b3Pos start = b3TransformWorldPoint(a, new b3Vec3(radius, 0, 0));
            for (int i = 1; i <= 16; ++i) {
                float angle = 2 * B3_PI * i / 16;
                b3Vec3 offset = new b3Vec3(radius * b3Cos(angle), radius * b3Sin(angle), 0);
                b3Pos end = b3TransformWorldPoint(a, offset);
                line(draw, start, end, b3_colorYellow);
                start = end;
            }
            line(draw, b.p, along(b.p, length, b3RotateVector(b.q, b3Vec3_axisZ)), b3_colorViolet);
        }
        draw.DrawPointFcn.invoke(b.p, 8, b3_colorViolet, draw.context);
    }
}
