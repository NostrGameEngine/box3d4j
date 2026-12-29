package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3SpringDamper;
import static org.box3d4j.B3.b3World_CastRay_Static;
import static org.box3d4j.B3.b3World_CastShape_Static;
import static org.box3d4j.B3.b3World_GetContactEvents;
import static org.box3d4j.B3.b3World_OverlapAABB_Static;
import static org.box3d4j.B3.b3World_OverlapShape_Static;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
import static org.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Compares raw float bits to tools/parity/box3d_extensions_probe.c on upstream 804557e.
 */
final class UpstreamExtensionsParityTest {
    private static final Path REFERENCE = Path.of("tools/parity/box3d_extensions_804557e.txt");

    private static void append(StringBuilder line, float value) {
        line.append(String.format(Locale.ROOT, " %08x", Float.floatToRawIntBits(value)));
    }

    private static void append(StringBuilder line, b3Vec3 vector) {
        append(line, vector.x);
        append(line, vector.y);
        append(line, vector.z);
    }

    @Test
    void springDamperMatchesNativeVelocity() throws IOException {
        StringBuilder line = new StringBuilder("spring");
        for (int i = 0; i <= 16; ++i) {
            append(line, b3SpringDamper(i * 0.75f, i / 8.0f, -1.25f, 2.0f, 1.0f / 60));
        }
        assertEquals(Files.readAllLines(REFERENCE).get(0), line.toString());
    }

    @Test
    void staticQueriesMatchNativeCallbacks() throws IOException {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            int[] types = { b3_dynamicBody, b3_staticBody, b3_kinematicBody };
            for (int i = 0; i < types.length; ++i) {
                b3BodyDef def = b3DefaultBodyDef();
                def.type = types[i];
                def.position.x = i;
                b3CreateSphereShape(b3CreateBody(world, def), b3DefaultShapeDef(),
                        new b3Sphere(new b3Vec3(), 0.5f));
            }
            StringBuilder line = new StringBuilder("static");
            b3OverlapResultFcn overlap = (b3ShapeId id, Object context) -> {
                line.append(' ').append(id.index1);
                return true;
            };
            b3CastResultFcn cast = (b3ShapeId id, b3Pos point, b3Vec3 normal, float fraction,
                    long material, int triangle, int child, Object context) -> {
                line.append(' ').append(id.index1);
                append(line, fraction);
                append(line, normal);
                return fraction;
            };
            b3QueryFilter filter = b3DefaultQueryFilter();
            b3AABB bounds = new b3AABB(new b3Vec3(-3, -3, -3), new b3Vec3(3, 3, 3));
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.25f);
            b3Pos origin = new b3Pos(-3, 0, 0);
            b3Vec3 motion = new b3Vec3(6, 0, 0);
            b3World_OverlapAABB_Static(world, bounds, filter, overlap, null);
            b3World_OverlapShape_Static(world, new b3Pos(1, 0, 0), proxy, filter, overlap, null);
            b3World_CastRay_Static(world, origin, motion, filter, cast, null);
            b3World_CastShape_Static(world, origin, proxy, motion, filter, cast, null);
            assertEquals(Files.readAllLines(REFERENCE).get(1), line.toString());
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void hitVelocitiesPrecedeGravityAndContactImpulses() throws IOException {
        b3WorldDef def = b3DefaultWorldDef();
        def.hitEventThreshold = 0.1f;
        b3WorldId world = b3CreateWorld(def);
        try {
            b3BodyDef body = b3DefaultBodyDef();
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.enableHitEvents = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(b3CreateBody(world, body), shape, sphere);
            body.type = b3_dynamicBody;
            body.position.y = 1.99f;
            body.linearVelocity = new b3Vec3(1, -3, 2);
            body.angularVelocity = new b3Vec3(4, 5, 6);
            b3CreateSphereShape(b3CreateBody(world, body), shape, sphere);
            b3World_Step(world, 1.0f / 60, 4);
            b3ContactEvents events = b3World_GetContactEvents(world);
            StringBuilder line = new StringBuilder("hit ").append(events.hitCount);
            b3World_Step(world, 1.0f / 60, 4);
            for (b3ContactHitEvent event : events.hitEvents) {
                line.append(' ').append(event.shapeIdA.index1).append(' ').append(event.shapeIdB.index1);
                append(line, event.linearVelocityA);
                append(line, event.angularVelocityA);
                append(line, event.linearVelocityB);
                append(line, event.angularVelocityB);
                append(line, event.approachSpeed);
            }
            assertEquals(Files.readAllLines(REFERENCE).get(2), line.toString());
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void buoyancyAndWindMatchNativeVelocitiesAndDragLimits() throws IOException {
        List<String> reference = Files.readAllLines(REFERENCE);
        int row = 3;
        for (int kind = 0; kind < 3; ++kind) {
            for (int sample = 0; sample < 11; ++sample) {
                assertEquals(reference.get(row++), fluid(kind, sample));
            }
        }
        assertEquals(reference.size(), row);
    }

    private static String fluid(int kind, int sample) {
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity = new b3Vec3(0, -10, 0);
        b3WorldId world = b3CreateWorld(def);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.linearVelocity = new b3Vec3(0.25f, 0.5f, -0.75f);
            bd.angularVelocity = new b3Vec3(0.25f, -0.5f, 0.125f);
            b3BodyId body = b3CreateBody(world, bd);
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.density = 2.0f;
            b3ShapeId id;
            if (kind == 0) {
                id = b3CreateSphereShape(body, shape, new b3Sphere(new b3Vec3(), 0.75f));
            } else if (kind == 1) {
                b3Capsule capsule = new b3Capsule(new b3Vec3(-1, -0.5f, 0), new b3Vec3(1, 0.5f, 0), 0.5f);
                id = b3CreateCapsuleShape(body, shape, capsule);
            } else {
                id = b3CreateHullShape(body, shape, b3MakeBoxHull(0.5f, 0.75f, 1).base);
            }
            b3World_Step(world, 1.0f / 60, 2);
            b3Vec3 velocity = new b3Vec3(1, -2, 3);
            if (sample < 9) {
                float drag = sample == 6 ? 10000.0f : 0.75f;
                b3Shape_ApplyBuoyancy(id, new b3Vec3(0, 1, 0), new b3Pos(0, (sample - 4) * 0.375f, 0),
                        1.25f, velocity, drag, drag, true);
            } else {
                b3Shape_ApplyWind(id, velocity, sample == 9 ? 0.5f : 100.0f, 0.3f, true);
            }
            b3World_Step(world, 1.0f / 60, 2);
            StringBuilder line = new StringBuilder("fluid ").append(kind).append(' ').append(sample);
            append(line, b3Body_GetLinearVelocity(body));
            append(line, b3Body_GetAngularVelocity(body));
            return line.toString();
        } finally {
            b3DestroyWorld(world);
        }
    }
}
