package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Contact_GetData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Shape_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Shape_GetContactData;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

final class NarrowPhaseTest {
    @Test
    void speculativePairsCanRemainNonTouching() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef a = b3DefaultBodyDef();
            a.type = b3_staticBody;
            b3BodyId ba = b3CreateBody(w, a);
            b3ShapeId sa = b3CreateSphereShape(ba, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3BodyDef b = b3DefaultBodyDef();
            b.type = b3_dynamicBody;
            b.position = new b3Pos(1.58f, 0, 0);
            b3BodyId bb = b3CreateBody(w, b);
            b3CreateSphereShape(bb, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
            B3WorldPort.updateBroadPhasePairsForTest(w);
            B3WorldPort.updateContactsForTest(w);
            assertEquals(1, B3WorldPort.getContactCountForTest(w));
            b3ContactId id = B3WorldPort.getContactsForTest(w).get(0);
            assertFalse(B3WorldPort.isContactTouchingForTest(id));
            assertEquals(0, b3Contact_GetData(id).manifoldCount);
            assertEquals(1, b3Body_GetContactCapacity(bb));
            assertEquals(0, b3Body_GetContactData(bb, new b3ContactData[1], 1));
            assertEquals(1, b3Shape_GetContactCapacity(sa));
            assertEquals(0, b3Shape_GetContactData(sa, new b3ContactData[1], 1));
        } finally {
            b3DestroyWorld(w);
        }
    }
}
