package org.box3d4j.samples;

import org.box3d4j.*;
import static org.box3d4j.B3.*;

/**
 * Shared Sample::AddGroundBox physics setup, with the native ground name and pose.
 */
final class SampleGround {
    private SampleGround() {
    }

    static b3BodyId create(b3WorldId world, float extent) {
        b3BodyDef body = b3DefaultBodyDef();
        body.name = "ground";
        body.position = new b3Pos(0, -1, 0);
        b3BodyId ground = b3CreateBody(world, body);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1, extent).base);
        return ground;
    }
}
