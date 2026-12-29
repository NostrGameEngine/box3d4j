package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.box3d4j.B3.b3Body_GetMass;
import static org.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetMotionLocks;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class MotionLockMassUpdateTest {
    @Test
    void fullRotationLockRecomputesInertiaAndUnlockRestoresShapeMass() {
        for (boolean awake : new boolean[] { true, false }) {
            b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
            try {
                b3BodyDef definition = b3DefaultBodyDef();
                definition.type = b3_dynamicBody;
                b3BodyId body = b3CreateBody(world, definition);
                b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(.2f, .3f, .4f).base);
                b3Matrix3 initial = b3Body_GetLocalRotationalInertia(body);
                float mass = b3Body_GetMass(body);
                b3Body_SetAwake(body, awake);
                b3MotionLocks locks = new b3MotionLocks();
                locks.angularX = locks.angularY = locks.angularZ = true;
                b3Body_SetMotionLocks(body, locks);
                b3Matrix3 locked = b3Body_GetLocalRotationalInertia(body);
                assertEquals(0, locked.cx.x);
                assertEquals(0, locked.cy.y);
                assertEquals(0, locked.cz.z);
                b3Matrix3 inverse = b3Body_GetWorldInverseRotationalInertia(body);
                assertEquals(0, inverse.cx.x);
                assertEquals(0, inverse.cy.y);
                assertEquals(0, inverse.cz.z);
                assertEquals(mass, b3Body_GetMass(body));
                locks.angularZ = false;
                b3Body_SetMotionLocks(body, locks);
                b3Matrix3 restored = b3Body_GetLocalRotationalInertia(body);
                assertEquals(initial.cx.x, restored.cx.x);
                assertEquals(initial.cy.y, restored.cy.y);
                assertEquals(initial.cz.z, restored.cz.z);
                assertEquals(mass, b3Body_GetMass(body));
            } finally {
                b3DestroyWorld(world);
            }
        }
    }
}
