package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorPlum;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup and target-motion port of Bodies / Kinematic from {@code sample_bodies.cpp}.
 */
public final class Kinematic {
    private Kinematic() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);

        float amplitude = 2.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_kinematicBody;
        bodyDef.position = new b3Pos(2.0f * amplitude, amplitude + 1.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.1f, 1.0f, 0.2f).base);

        float[] time = { 0.0f };
        b3Pos[] targetPoint = { null };
        b3Vec3[] targetAxis = { null };
        SampleScene.StepHook beforeStep = (float timeStep) -> {
            float delay = 2.0f;
            if (timeStep > 0.0f && time[0] > delay) {
                float t = time[0] - delay;
                b3Pos point = new b3Pos(
                        2.0f * amplitude * (float) Math.cos(t),
                        amplitude * ((float) Math.sin(2.0f * t) + 1.0f) + 1.0f,
                        0.0f);
                b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 2.0f * t);
                targetPoint[0] = point.copy();
                targetAxis[0] = b3RotateVector(rotation, b3Vec3_axisY);
                b3Body_SetTargetTransform(body, new b3WorldTransform(point, rotation), timeStep, true);
            }
            time[0] += timeStep;
        };
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            if (targetPoint[0] == null) {
                return;
            }
            b3Vec3 halfAxis = b3MulSV(0.5f, targetAxis[0]);
            sink.line(b3OffsetPos(targetPoint[0], b3MulSV(-1.0f, halfAxis)),
                    b3OffsetPos(targetPoint[0], halfAxis), b3_colorPlum);
            sink.point(targetPoint[0], 10.0f, b3_colorPlum);
        };
        return new SampleScene("kinematic", world, body, beforeStep, null,
                java.util.List.of(), true, null, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
