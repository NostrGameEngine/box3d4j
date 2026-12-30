package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Shape_GetSensorCapacity;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

final class EventsTest {
    @Test
    void sensorRequiresEventsOnBothShapes() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.isSensor = true;
            sd.enableSensorEvents = true;
            b3ShapeId sensor = b3CreateSphereShape(a, sd, new b3Sphere(new b3Vec3(), 2));
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(w, bd);
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            B3WorldPort.stepZeroForTest(w);
            assertEquals(0, b3World_GetSensorEvents(w).beginCount);
            assertEquals(0, b3Shape_GetSensorCapacity(sensor));
        } finally {
            b3DestroyWorld(w);
        }
    }
}
