package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.ngengine.box3d4j.B3.b3Contact_GetData;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.ngengine.box3d4j.B3.b3World_SetPreSolveCallback;
import static org.ngengine.box3d4j.B3.b3World_Step;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

final class CurrentCompoundContactTest {
    private final List<Integer> calls = new ArrayList<>();
    private int frame;
    private int reject;
    private String context;

    @Test
    void nativeCompoundCallbacksAndGraphMatchWithOneWorker() throws Exception {
        runFixture(1);
    }

    @Test
    void nativeCompoundCallbacksAndGraphMatchWithFourWorkers() throws Exception {
        runFixture(4);
    }

    private void runFixture(int workers) throws Exception {
        try (java.io.InputStream raw = getClass().getResourceAsStream("compound-contact.bin.gz")) {
            if (raw == null) {
                throw new AssertionError("missing native compound fixture");
            }
            try (java.util.zip.GZIPInputStream input = new java.util.zip.GZIPInputStream(raw)) {
                check(ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN), workers);
            }
        }
    }

    private void check(ByteBuffer bytes, int workers) {
        int count = bytes.getInt();
        equal(36, count, "scene count");
        for (int sample = 0; sample < count; sample++) {
            equal(sample, bytes.getInt(), "sample");
            bytes.getInt();
            int other = bytes.getInt();
            reject = bytes.getInt();
            int substeps = bytes.getInt();
            int steps = bytes.getInt();
            b3WorldDef wd = b3DefaultWorldDef();
            wd.workerCount = workers;
            wd.enableSleep = false;
            wd.enableContinuous = false;
            wd.frictionCallback = (float a, long ia, float b, long ib) -> {
                push(0, (int) ia, (int) ib, bits(a), bits(b));
                return .1f * a + .2f * b + .001f * ia + .002f * ib;
            };
            wd.restitutionCallback = (float a, long ia, float b, long ib) -> {
                push(1, (int) ia, (int) ib, bits(a), bits(b));
                return .02f * a + .03f * b + .0001f * ia + .0002f * ib;
            };
            b3WorldId world = b3CreateWorld(wd);
            try {
                b3World_SetContactRecycleDistance(world, 0);
                b3World_SetPreSolveCallback(world,
                        (b3ShapeId a, b3ShapeId b, b3Pos p, b3Vec3 n, Object c) -> {
                            b3Vec3 point = B3.b3ToVec3(p);
                            push(2, a.index1, b.index1, bits(point.x), bits(point.y), bits(point.z),
                                    bits(n.x), bits(n.y), bits(n.z));
                            return !(reject != 0 && frame == 0);
                        }, null);
                b3BodyDef ad = body(bytes);
                b3BodyDef bd = body(bytes);
                b3CompoundData compound = B3CompoundFormat.read(blob(bytes));
                b3HullData hull = B3HullFormat.read(blob(bytes));
                b3BodyId a = b3CreateBody(world, ad);
                b3BodyId b = b3CreateBody(world, bd);
                b3ShapeDef sd = b3DefaultShapeDef();
                sd.enablePreSolveEvents = true;
                b3CreateBakedCompoundShape(a, sd, compound);
                sd.baseMaterial.userMaterialId = 202;
                sd.baseMaterial.friction = .5f;
                sd.baseMaterial.restitution = .25f;
                sd.baseMaterial.rollingResistance = .25f;
                sd.baseMaterial.tangentVelocity = new b3Vec3(-.25f, .375f, .5f);
                if (other == 0) {
                    b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(), .75f));
                } else if (other == 1) {
                    b3CreateCapsuleShape(b, sd,
                            new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.25f, 0, 0), .75f));
                } else {
                    b3CreateHullShape(b, sd, hull);
                }
                for (frame = 0; frame < steps; frame++) {
                    context = "sample=" + sample + " frame=" + frame;
                    calls.clear();
                    b3World_Step(world, frame == 0 ? 0 : 1f / 60, substeps);
                    int callCount = bytes.getInt();
                    int[] expectedCalls = new int[callCount];
                    for (int i = 0; i < callCount; i++) {
                        expectedCalls[i] = bytes.getInt();
                    }
                    {
                        equal(callCount, calls.size(), "callback words");
                        for (int i = 0; i < callCount; i++) {
                            equal(expectedCalls[i], calls.get(i), "callback word=" + i);
                        }
                    }
                    state(bytes, world, 0);
                    state(bytes, world, 1);
                    contacts(bytes, world);
                    List<String> graph = new ArrayList<>();
                    for (int color = 0; color < B3_GRAPH_COLOR_COUNT; color++) {
                        StringBuilder line = new StringBuilder("graph ").append(color)
                                .append(" joints 0 convex ");
                        int convex = bytes.getInt();
                        line.append(convex);
                        for (int i = 0; i < convex; i++) {
                            line.append(' ').append(bytes.getInt());
                        }
                        int scalar = bytes.getInt();
                        line.append(" contacts ").append(scalar);
                        for (int i = 0; i < scalar; i++) {
                            line.append(' ').append(bytes.getInt());
                        }
                        graph.add(line.toString());
                    }
                    if (!graph.equals(B3WorldPort.getConstraintGraphLinesForTest(world))) {
                        throw new AssertionError(context + " graph expected=" + graph + " actual="
                                + B3WorldPort.getConstraintGraphLinesForTest(world));
                    }
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
        if (bytes.hasRemaining()) {
            throw new AssertionError("trailing data");
        }
    }

    private void state(ByteBuffer bytes, b3WorldId world, int body) {
        int[] actual = B3WorldPort.getBodyStateBitsForTest(world, body);
        for (int i = 0; i < actual.length; i++) {
            integer(bytes, actual[i], "body=" + body + " state=" + i);
        }
    }

    private void contacts(ByteBuffer bytes, b3WorldId world) {
        int count = bytes.getInt();
        List<b3ContactId> contacts = B3WorldPort.getContactsForTest(world);
        equal(count, contacts.size(), "contacts");
        for (int c = 0; c < count; c++) {
            b3ContactId id = contacts.get(c);
            int[] metadata = B3WorldPort.getMeshContactStateForTest(id, 0);
            for (int i = 0; i < metadata.length; i++) {
                integer(bytes, metadata[i], "contact=" + c + " metadata=" + i);
            }
            b3ContactData data = b3Contact_GetData(id);
            int manifoldCount = bytes.getInt();
            equal(manifoldCount, data.manifoldCount, "manifold count");
            for (int j = 0; j < manifoldCount; j++) {
                b3Manifold m = data.manifolds[j];
                vector(bytes, m.normal, "normal");
                scalar(bytes, m.twistImpulse, "twist");
                vector(bytes, m.frictionImpulse, "friction");
                vector(bytes, m.rollingImpulse, "rolling");
                int pointCount = bytes.getInt();
                equal(pointCount, m.pointCount, "point count");
                for (int k = 0; k < pointCount; k++) {
                    b3ManifoldPoint p = m.points[k];
                    vector(bytes, p.anchorA, "anchor A");
                    vector(bytes, p.anchorB, "anchor B");
                    scalar(bytes, p.separation, "separation");
                    scalar(bytes, p.normalImpulse, "normal impulse");
                    scalar(bytes, p.totalNormalImpulse, "total impulse");
                    scalar(bytes, p.normalVelocity, "normal velocity");
                    scalar(bytes, p.baseSeparation, "base separation");
                    integer(bytes, p.featureId, "feature");
                    integer(bytes, p.triangleIndex, "triangle");
                    integer(bytes, p.persisted ? 1 : 0, "persisted");
                }
            }
        }
    }

    private b3BodyDef body(ByteBuffer b) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b.getInt();
        d.position = new b3Pos(readVector(b));
        d.rotation = new b3Quat(readVector(b), b.getFloat());
        d.linearVelocity = readVector(b);
        d.angularVelocity = readVector(b);
        d.allowFastRotation = true;
        return d;
    }

    private byte[] blob(ByteBuffer b) {
        byte[] v = new byte[b.getInt()];
        b.get(v);
        return v;
    }

    private b3Vec3 readVector(ByteBuffer b) {
        return new b3Vec3(b.getFloat(), b.getFloat(), b.getFloat());
    }

    private void vector(ByteBuffer b, b3Vec3 v, String name) {
        scalar(b, v.x, name + " x");
        scalar(b, v.y, name + " y");
        scalar(b, v.z, name + " z");
    }

    private void scalar(ByteBuffer b, float v, String name) {
        integer(b, bits(v), name);
    }

    private void integer(ByteBuffer b, int v, String name) {
        int expected = b.getInt();
        equal(expected, v, name);
    }

    private int bits(float v) {
        return Float.floatToRawIntBits(v);
    }

    private void push(int... values) {
        for (int v : values) {
            calls.add(v);
        }
    }

    private void equal(int expected, int actual, String name) {
        if (expected != actual) {
            throw new AssertionError(context + " " + name + " expected=" + Integer.toHexString(expected)
                    + " actual=" + Integer.toHexString(actual));
        }
    }
}
