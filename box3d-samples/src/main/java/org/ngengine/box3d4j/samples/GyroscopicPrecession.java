package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Bodies / Gyroscopic Precession.
 */
public final class GyroscopicPrecession {
    private GyroscopicPrecession() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0, -1, 0);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(40, 1, 40).base);

        int segments = 7;
        float radius = 2.0f;
        float height = 2.0f;
        b3Vec3[] points = new b3Vec3[segments + 1];
        float delta = 2.0f * B3_PI / segments;
        for (int i = 0; i < segments; ++i) {
            points[i] = new b3Vec3(radius * (float) StrictMath.cos(i * delta), height,
                    radius * (float) StrictMath.sin(i * delta));
        }
        points[segments] = new b3Vec3();
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 15.0f * B3_PI / 180.0f);
        b3Vec3 angularVelocity = b3RotateVector(rotation, new b3Vec3(0, 75, 0));
        b3BodyId focus = new b3BodyId();
        for (int x = 0; x < 8; ++x) {
            for (int z = 0; z < 8; ++z) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos((x - 4) * 6.0f, height, (z - 4) * 6.0f);
                bodyDef.rotation = rotation.copy();
                bodyDef.allowFastRotation = true;
                b3BodyId body = b3CreateBody(world, bodyDef);
                if (!b3Body_IsValid(focus)) {
                    copy(focus, body);
                }
                b3CreateHullShape(body, b3DefaultShapeDef(), hull);
                b3Body_SetAngularVelocity(body, angularVelocity);
            }
        }
        b3DestroyHull(hull);
        return new SampleScene("gyroscopic-precession", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
