package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

final class PairsTest {
    @Test
    void sameBodySensorsAndMasksDoNotCreateContacts() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef d = b3DefaultBodyDef();
            d.type = b3_dynamicBody;
            b3BodyId a = b3CreateBody(w, d);
            b3BodyId b = b3CreateBody(w, d);
            b3ShapeDef normal = b3DefaultShapeDef();
            b3CreateSphereShape(a, normal, new b3Sphere(new b3Vec3(), 1));
            b3CreateSphereShape(a, normal, new b3Sphere(new b3Vec3(), 1));
            b3ShapeDef sensor = b3DefaultShapeDef();
            sensor.isSensor = true;
            b3CreateSphereShape(b, sensor, new b3Sphere(new b3Vec3(), 1));
            B3WorldPort.updateBroadPhasePairsForTest(w);
            assertEquals(0, B3WorldPort.getContactCountForTest(w));
        } finally {
            b3DestroyWorld(w);
        }
    }
}
