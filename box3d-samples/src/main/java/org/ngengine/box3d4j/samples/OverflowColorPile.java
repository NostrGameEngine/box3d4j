package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Robustness / Overflow Color Pile and the shared upstream fixture.
 */
public final class OverflowColorPile {
    private static final int RING_COUNT = 5;
    private static final int PER_RING = 5;

    private OverflowColorPile() {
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

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3BoxHull groundBox = b3MakeBoxHull(20.0f, 1.0f, 20.0f);
        b3CreateHullShape(ground, b3DefaultShapeDef(), groundBox.base);

        float hubHalfX = 0.5f;
        float hubHalfY = 2.5f;
        float hubHalfZ = 0.5f;
        b3BodyDef hubDef = b3DefaultBodyDef();
        hubDef.type = b3_dynamicBody;
        hubDef.position = new b3Pos(0.0f, hubHalfY, 0.0f);
        b3BodyId hub = b3CreateBody(world, hubDef);
        b3ShapeDef hubShapeDef = b3DefaultShapeDef();
        hubShapeDef.density = 50.0f;
        b3CreateHullShape(hub, hubShapeDef,
                b3MakeBoxHull(hubHalfX, hubHalfY, hubHalfZ).base);

        float neighborHalf = 0.2f;
        float ringRadius = hubHalfX + neighborHalf - 0.03f;
        b3BoxHull neighborBox = b3MakeBoxHull(neighborHalf, neighborHalf, neighborHalf);
        b3ShapeDef neighborShape = b3DefaultShapeDef();
        float ringSpacing = 0.5f;
        float baseY = neighborHalf + 0.05f;
        for (int ring = 0; ring < RING_COUNT; ++ring) {
            float y = baseY + ringSpacing * ring;
            float thetaOffset = (ring & 1) != 0 ? B3_PI / PER_RING : 0.0f;
            for (int slot = 0; slot < PER_RING; ++slot) {
                float theta = thetaOffset + (2.0f * B3_PI * slot) / PER_RING;
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(
                        ringRadius * (float) Math.cos(theta),
                        y,
                        ringRadius * (float) Math.sin(theta));
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, neighborShape, neighborBox.base);
            }
        }
        return new SampleScene("overflow-color-pile", world, hub);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
