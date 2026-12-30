package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Shape_GetFilter;
import static org.ngengine.box3d4j.B3.b3Shape_GetSphere;
import static org.ngengine.box3d4j.B3.b3Shape_GetType;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import org.junit.jupiter.api.Test;

final class ShapeTest {
    @Test
    void geometryDefinitionsAndAccessorsAreCopied() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(w, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            b3Sphere source = new b3Sphere(new b3Vec3(1, 2, 3), 4);
            b3ShapeId s = b3CreateSphereShape(b, sd, source);
            source.center.x = 9;
            source.radius = 9;
            b3Sphere got = b3Shape_GetSphere(s);
            assertEquals(1, got.center.x);
            assertEquals(4, got.radius);
            got.center.x = 8;
            assertEquals(1, b3Shape_GetSphere(s).center.x);
            b3Filter f = b3Shape_GetFilter(s);
            f.categoryBits = 2;
            assertNotEquals(2, b3Shape_GetFilter(s).categoryBits);
            b3DestroyBody(b);
            assertFalse(b3Shape_IsValid(s));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void shortCapsulesBecomeSpheres() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId b = b3CreateBody(w, b3DefaultBodyDef());
            b3Capsule c = new b3Capsule(new b3Vec3(1, 2, 3), new b3Vec3(1, 2, 3), .5f);
            b3ShapeId s = b3CreateCapsuleShape(b, b3DefaultShapeDef(), c);
            assertEquals(b3_sphereShape, b3Shape_GetType(s));
            assertEquals(1, b3Shape_GetSphere(s).center.x);
            b3DestroyBody(b);
        } finally {
            b3DestroyWorld(w);
        }
    }
}
