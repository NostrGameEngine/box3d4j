package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.ngengine.box3d4j.B3.b3World_SetPreSolveCallback;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentContinuousTreeTest {
    @Test
    void treeQueriesAndBulletStagingMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void treeQueriesAndBulletStagingMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream resource = getClass().getResourceAsStream("ccd-tree.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(resource)) {
            bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(48, bytes.getInt());
        for (int sample = 0; sample < 48; sample++) {
            assertEquals(sample, bytes.getInt());
            byte[] blob = new byte[bytes.getInt()];
            bytes.get(blob);
            b3WorldDef wd = b3DefaultWorldDef();
            wd.gravity = new b3Vec3(1, -10, -2);
            wd.enableSleep = false;
            wd.workerCount = workers;
            b3WorldId world = B3.b3CreateWorld(wd);
            List<String> calls = Collections.synchronizedList(new ArrayList<>());
            int[] phase = { 0 };
            try {
                b3World_SetCustomFilterCallback(world, (b3ShapeId a, b3ShapeId b, Object context) -> {
                    calls.add(phase[0] + ":" + a.index1 + ":" + b.index1);
                    return a.index1 % 7 != 0;
                }, null);
                b3World_SetPreSolveCallback(world,
                        (b3ShapeId a, b3ShapeId b, b3Pos p, b3Vec3 n, Object context) -> {
                            calls.add("2:" + a.index1 + ":" + b.index1);
                            return a.index1 % 11 != 0;
                        }, null);
                b3ShapeDef sd = b3DefaultShapeDef();
                sd.enableCustomFiltering = true;
                sd.enablePreSolveEvents = true;
                sd.enableSensorEvents = true;
                List<b3ShapeId> shapes = new ArrayList<>();
                for (int i = 0; i < 24; i++) {
                    b3BodyDef d = b3DefaultBodyDef();
                    d.position = new b3Pos(((i * 13) % 17 - 8) * .375f, (i % 4) * .125f,
                            ((i * 7) % 11 - 5) * .25f);
                    if ((sample & 1) != 0) {
                        d.type = i % 3 == 0 ? b3_kinematicBody : i % 3 == 1 ? b3_dynamicBody : b3_staticBody;
                        d.linearVelocity = new b3Vec3((i % 3 - 1) * 3f, 0, 0);
                    }
                    b3BodyId body = b3CreateBody(world, d);
                    sd.isSensor = i % 5 == 0;
                    if (i % 3 == 0) {
                        shapes.add(b3CreateSphereShape(body, sd, new b3Sphere(new b3Vec3(), .375f)));
                    } else if (i % 3 == 1) {
                        shapes.add(b3CreateCapsuleShape(body, sd,
                                new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.25f, 0, 0), .25f)));
                    } else {
                        shapes.add(b3CreateHullShape(body, sd, b3MakeBoxHull(.5f, .125f, .5f).base));
                    }
                }
                sd.isSensor = false;
                b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
                if (sample % 4 == 0) {
                    shapes.add(b3CreateHullShape(ground, sd, b3MakeBoxHull(4, .1f, 4).base));
                } else if (sample % 4 == 1) {
                    shapes.add(b3CreateMeshShape(ground, sd, B3MeshFormat.read(blob), new b3Vec3(1, 1, 1)));
                } else if (sample % 4 == 2) {
                    shapes.add(b3CreateHeightFieldShape(ground, sd, B3HeightFieldFormat.read(blob)));
                } else {
                    shapes.add(b3CreateBakedCompoundShape(ground, sd, B3CompoundFormat.read(blob)));
                }
                for (int k = 0; k < 2; k++) {
                    b3BodyDef d = b3DefaultBodyDef();
                    d.type = b3_dynamicBody;
                    d.isBullet = (sample & 2) != 0;
                    d.position = new b3Pos(-.5f + k, 3f + .25f * k, 0);
                    d.linearVelocity = new b3Vec3(2f - k, -90f, -.5f);
                    d.angularVelocity = new b3Vec3(.25f, .5f, .75f);
                    d.allowFastRotation = true;
                    d.safetyFactor = sample % 6 == 0 ? 100f : .5f;
                    b3BodyId body = b3CreateBody(world, d);
                    if (sample % 3 == 0) {
                        shapes.add(b3CreateSphereShape(body, sd,
                                new b3Sphere(new b3Vec3(-.25f, 0, .125f), .2f)));
                    } else if (sample % 3 == 1) {
                        shapes.add(b3CreateCapsuleShape(body, sd, new b3Capsule(
                                new b3Vec3(-.25f, -.25f, .125f), new b3Vec3(-.25f, .25f, .125f), .2f)));
                    } else {
                        shapes.add(b3CreateHullShape(body, sd,
                                b3MakeOffsetBoxHull(.25f, .2f, .3f, new b3Vec3(-.25f, 0, .125f)).base));
                    }
                }
                for (int frame = 0; frame < 6; frame++) {
                    calls.clear();
                    phase[0] = frame;
                    b3World_Step(world, 1f / 20f, (sample & 4) != 0 ? 4 : 1);
                    String context = "sample=" + sample + " frame=" + frame;
                    assertEquals(27, bytes.getInt());
                    for (int i = 0; i < 27; i++) {
                        int[] state = B3WorldPort.getBodyStateBitsForTest(world, i);
                        for (int field = 0; field < state.length; field++) {
                            assertEquals(bytes.getInt(), state[field],
                                    context + " body=" + i + " field=" + field);
                        }
                    }
                    assertEquals(shapes.size(), bytes.getInt());
                    for (int i = 0; i < shapes.size(); i++) {
                        b3AABB[] bounds = B3WorldPort.getShapeBoundsForTest(shapes.get(i));
                        for (int field = 0; field < 2; field++) {
                            assertVector(bytes, bounds[field].lowerBound,
                                    context + " shape=" + i + " bounds=" + field + " lower");
                            assertVector(bytes, bounds[field].upperBound,
                                    context + " shape=" + i + " bounds=" + field + " upper");
                        }
                    }
                    b3Counters counters = b3World_GetCounters(world);
                    assertEquals(bytes.getInt(), counters.distanceIterations,
                            context + " distance iterations");
                    assertEquals(bytes.getInt(), counters.pushBackIterations,
                            context + " push-back iterations");
                    assertEquals(bytes.getInt(), counters.rootIterations, context + " root iterations");
                    List<String> expected = new ArrayList<>();
                    for (int i = 0, n = bytes.getInt(); i < n; i++) {
                        expected.add(bytes.getInt() + ":" + bytes.getInt() + ":" + bytes.getInt());
                    }
                    // Sensor visitation and independent workers may reorder custom filter callbacks.
                    // Compare their multiplicity; pre-solve calls for each fast body retain CCD order.
                    if (frame == 0) {
                        for (int visitor = 26; visitor <= 27; visitor++) {
                            String suffix = ":" + visitor;
                            List<String> preExpected = new ArrayList<>();
                            List<String> preActual = new ArrayList<>();
                            for (String call : expected) {
                                if (call.startsWith("2:") && call.endsWith(suffix)) {
                                    preExpected.add(call);
                                }
                            }
                            for (String call : calls) {
                                if (call.startsWith("2:") && call.endsWith(suffix)) {
                                    preActual.add(call);
                                }
                            }
                            assertEquals(preExpected, preActual, context + " CCD order visitor=" + visitor);
                        }
                    }
                    Collections.sort(expected);
                    Collections.sort(calls);
                    assertEquals(expected, calls, context + " callbacks");
                    b3SensorEvents events = b3World_GetSensorEvents(world);
                    assertEquals(bytes.getInt(), events.beginCount, context + " sensor begins");
                    for (int i = 0; i < events.beginCount; i++) {
                        assertEquals(bytes.getInt(), events.beginEvents[i].sensorShapeId.index1);
                        assertEquals(bytes.getInt(), events.beginEvents[i].visitorShapeId.index1);
                    }
                    assertEquals(bytes.getInt(), events.endCount, context + " sensor ends");
                    for (int i = 0; i < events.endCount; i++) {
                        assertEquals(bytes.getInt(), events.endEvents[i].sensorShapeId.index1);
                        assertEquals(bytes.getInt(), events.endEvents[i].visitorShapeId.index1);
                    }
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertFalse(bytes.hasRemaining());
    }

    private static void assertVector(ByteBuffer bytes, b3Vec3 v, String context) {
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(v.x), context + " x");
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(v.y), context + " y");
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(v.z), context + " z");
    }
}
