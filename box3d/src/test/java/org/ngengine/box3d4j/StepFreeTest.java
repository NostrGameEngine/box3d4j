package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

final class StepFreeTest {
    @Test
    void zeroStepOnlyUpdatesCollisionState() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef d = b3DefaultBodyDef();
            d.type = b3_dynamicBody;
            d.linearVelocity = new b3Vec3(1, 0, 0);
            b3BodyId b = b3CreateBody(w, d);
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3World_Step(w, 0, 4);
            assertEquals(0, b3Body_GetPosition(b).x);
            assertEquals(0, b3World_GetBodyEvents(w).moveCount);
        } finally {
            b3DestroyWorld(w);
        }
    }
}
