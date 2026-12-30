// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldVector;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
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
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Rolling Deck sample from Box3D.
 */
final class RollingDeck extends LiveSample {
    private static final float DECK_HALF_LENGTH = 2.0f;
    private static final float DECK_HALF_WIDTH = 10.0f;
    private static final float DECK_HALF_THICKNESS = 0.25f;
    private static final float CRATE_HALF = 0.5f;
    private static final float CRATE_OFFSET = 8.0f;
    private static final float FRICTION = 1.0f;
    private static final float SETTLE_TIME = 1.0f;
    private b3BodyId deckId;
    private final b3BodyId[] crateIds = new b3BodyId[2];
    private final b3Vec3[] start = new b3Vec3[2];
    private final float[] maxSlide = new float[2];
    private final float[] maxNormalError = new float[2];
    private float rollDegrees;
    private float period;
    private float time;
    private boolean started;
    private boolean deckRecycling;

    static SampleScene create(WorldDebugHooks hooks) {
        return new RollingDeck(hooks).scene("rolling-deck");
    }

    private RollingDeck(WorldDebugHooks hooks) {
        super(hooks);

        rollDegrees = 8.0f;
        period = 6.0f;
        deckRecycling = false;
        deckId = new b3BodyId();
        crateIds[0] = new b3BodyId();
        crateIds[1] = new b3BodyId();

        createScene();
        focus(crateIds[0]);
        controls.add(SampleControl.decimal("rollDegrees", "Roll (deg)",
                () -> rollDegrees, (Float value) -> rollDegrees = value, 0, 15, 0.5f, 2));
        controls.add(SampleControl.decimal(
                "period", "Period (s)", () -> period, (Float value) -> period = value, 2, 12, 0.5f, 2));
        controls.add(SampleControl.toggle(
                "deckRecycling", "Deck recycling", () -> deckRecycling, (Boolean value) -> {
                    deckRecycling = value;
                    createScene();
                }));
        controls.add(SampleControl.action("reset", "Reset", this::createScene));
    }

    private void createScene() {
        if (deckId.index1 != 0) {
            b3DestroyBody(deckId);
            b3DestroyBody(crateIds[0]);
            b3DestroyBody(crateIds[1]);
        }

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = FRICTION;

        // The deck rolls about the world x axis through its center
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_kinematicBody;
            bodyDef.enableContactRecycling = deckRecycling;
            deckId = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(DECK_HALF_LENGTH, DECK_HALF_THICKNESS, DECK_HALF_WIDTH);
            shapeDef.baseMaterial.customColor = b3_colorSlateGray;
            b3CreateHullShape(deckId, shapeDef, box.base);
        }

        // The crates rest on the level deck, CRATE_OFFSET either side of the roll axis
        b3BoxHull box = b3MakeBoxHull(CRATE_HALF, CRATE_HALF, CRATE_HALF);
        for (int i = 0; i < 2; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position =
                    new b3Pos(0.0f, DECK_HALF_THICKNESS + CRATE_HALF, i == 0 ? CRATE_OFFSET : -CRATE_OFFSET);

            // The orange crate recycles its contact with the deck, the blue crate doesn't. Both
            // stay awake, so a small roll can't put them to sleep.
            bodyDef.enableContactRecycling = i == 0;
            bodyDef.enableSleep = false;
            crateIds[i] = b3CreateBody(world, bodyDef);

            shapeDef.baseMaterial.customColor = i == 0 ? b3_colorOrange : b3_colorDodgerBlue;
            b3CreateHullShape(crateIds[i], shapeDef, box.base);

            start[i] = b3Vec3_zero;
            maxSlide[i] = 0.0f;
            maxNormalError[i] = 0.0f;
        }

        time = 0.0f;
        started = false;
        focus(crateIds[0]);
    }

    private float rollAngle(float time) {
        float t = time - SETTLE_TIME;
        if (t <= 0.0f) {
            return 0.0f;
        }

        float ease = 1.0f;
        if (t < 0.25f * period) {
            float u = t / (0.25f * period);
            ease = u * u * (3.0f - 2.0f * u);
        }

        return ease * rollDegrees * B3_PI / 180.0f * (float) Math.sin(2.0f * B3_PI * t / period);
    }

    @Override
    void before(float timeStep) {
        if (timeStep > 0.0f) {
            b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, rollAngle(time + timeStep));
            b3Body_SetTargetTransform(deckId, new b3WorldTransform(new b3Pos(), rotation), timeStep, true);
        }
    }

    @Override
    void after(float timeStep) {
        time += timeStep;

        // Where the crates settled, in the deck's frame, measured from as the deck starts to roll
        if (started == false && time >= SETTLE_TIME) {
            for (int i = 0; i < 2; ++i) {
                start[i] = b3Body_GetLocalPoint(deckId, b3Body_GetPosition(crateIds[i]));
            }
            started = true;
        }

        for (int i = 0; i < 2; i++) {
            if (started) {
                b3Vec3 local = b3Body_GetLocalPoint(deckId, b3Body_GetPosition(crateIds[i]));
                float delta = b3Distance(local, start[i]);
                maxSlide[i] = Math.max(delta, maxSlide[i]);
                b3ContactData[] contacts = new b3ContactData[1];
                if (b3Body_GetContactData(crateIds[i], contacts, 1) > 0 && contacts[0].manifoldCount > 0) {
                    float dot = b3Dot(
                            contacts[0].manifolds[0].normal, b3Body_GetWorldVector(deckId, b3Vec3_axisY));
                    maxNormalError[i] = Math.max(
                            maxNormalError[i], (float) Math.acos(Math.min(1, Math.abs(dot))) * 180 / B3_PI);
                }
            }
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < 2; i++) {
            sink.text(b3Body_GetPosition(crateIds[i]),
                    (i == 0 ? "Recycling on " : "Recycling off ") + maxSlide[i] + " m", b3_colorWhite);
        }
    }
}
