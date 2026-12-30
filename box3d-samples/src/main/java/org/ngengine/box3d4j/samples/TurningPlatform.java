// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Turning Platform sample from Box3D.
 */
final class TurningPlatform extends LiveSample {
    private static final float PLATFORM_HALF_LENGTH = 4.0f;
    private static final float PLATFORM_HALF_THICKNESS = 0.25f;
    private static final float PLATFORM_HALF_WIDTH = 1.5f;
    private static final float BOX_HALF = 0.25f;
    private static final float BOX_MASS = 25.0f;
    private static final float SETTLE_TIME = 1.0f;
    private b3BodyId platformId;
    private final b3BodyId[] boxIds = new b3BodyId[2];
    private b3Vec3[] start = new b3Vec3[2];
    private final float[] slide = new float[2];
    private float spinRate;
    private float radius;
    private float time;
    private boolean started;
    private boolean platformRecycling;

    static SampleScene create(WorldDebugHooks hooks) {
        return new TurningPlatform(hooks).scene("turning-platform");
    }

    private TurningPlatform(WorldDebugHooks hooks) {
        super(hooks);

        spinRate = 0.12f;
        radius = 1.75f;
        platformRecycling = false;
        platformId = new b3BodyId();
        boxIds[0] = new b3BodyId();
        boxIds[1] = new b3BodyId();

        createScene();
        focus(boxIds[0]);
        controls.add(SampleControl.decimal("spinRate", "Spin (rad/s)", () -> spinRate, (Float value) -> {
            spinRate = value;
            createScene();
        }, 0, 0.5f, 0.01f, 2));
        controls.add(SampleControl.decimal("radius", "Radius", () -> radius, (Float value) -> {
            radius = value;
            createScene();
        }, 0, 3.5f, 0.1f, 2));
        controls.add(SampleControl.toggle(
                "platformRecycling", "Platform recycling", () -> platformRecycling, (Boolean value) -> {
                    platformRecycling = value;
                    createScene();
                }));
        controls.add(SampleControl.action("reset", "Reset", this::createScene));
    }

    private void createScene() {
        if (platformId.index1 != 0) {
            b3DestroyBody(platformId);
            b3DestroyBody(boxIds[0]);
            b3DestroyBody(boxIds[1]);
        }

        b3Vec3 omega = new b3Vec3(0.0f, spinRate, 0.0f);

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.angularVelocity = omega;
            bodyDef.enableContactRecycling = platformRecycling;
            platformId = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(PLATFORM_HALF_LENGTH, PLATFORM_HALF_THICKNESS, PLATFORM_HALF_WIDTH);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3_colorSlateGray;
            b3CreateHullShape(platformId, shapeDef, box.base);
        }

        b3BoxHull box = b3MakeBoxHull(BOX_HALF, BOX_HALF, BOX_HALF);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = BOX_MASS / (8.0f * BOX_HALF * BOX_HALF * BOX_HALF);

        for (int i = 0; i < 2; ++i) {
            // Start with the platform's surface velocity so there is no initial slip
            b3Vec3 start = new b3Vec3(i == 0 ? -radius : radius, PLATFORM_HALF_THICKNESS + BOX_HALF, 0.0f);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(start.x, start.y, start.z);
            bodyDef.linearVelocity = b3Cross(omega, start);
            bodyDef.angularVelocity = omega;
            bodyDef.enableContactRecycling = i == 0;
            bodyDef.enableSleep = false;
            boxIds[i] = b3CreateBody(world, bodyDef);

            shapeDef.baseMaterial.customColor = i == 0 ? b3_colorOrange : b3_colorDodgerBlue;
            b3CreateHullShape(boxIds[i], shapeDef, box.base);

            this.start[i] = b3Vec3_zero;
            slide[i] = 0.0f;
        }

        time = 0.0f;
        started = false;
        focus(boxIds[0]);
    }

    @Override
    void after(float timeStep) {
        time += timeStep;

        if (started == false && time >= SETTLE_TIME) {
            for (int i = 0; i < 2; ++i) {
                start[i] = b3Body_GetLocalPoint(platformId, b3Body_GetPosition(boxIds[i]));
            }
            started = true;
        }

        for (int i = 0; i < 2; i++) {
            if (started) {
                b3Vec3 local = b3Body_GetLocalPoint(platformId, b3Body_GetPosition(boxIds[i]));
                float delta = b3Distance(local, start[i]);
                slide[i] = delta;
            }
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < 2; i++) {
            sink.text(b3Body_GetPosition(boxIds[i]),
                    (i == 0 ? "Recycling on " : "Recycling off ") + slide[i] + " m", b3_colorWhite);
        }
    }
}
