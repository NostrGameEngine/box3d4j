package org.box3d4j;

import org.junit.jupiter.api.Test;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.zip.GZIPInputStream;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.*;

final class CurrentWorldPairsTest {
    @Test
    void filteredContactOrderMatchesNativeWithOneAndFourWorkers() throws Exception {
        for (int workers : new int[] {1, 4}) {
            ByteBuffer fixture;
            try (InputStream input = getClass().getResourceAsStream("world-pairs-f36d061.bin.gz")) {
                assertNotNull(input);
                try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                    fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
                }
            }
            assertEquals(32, fixture.getInt());
            int totalContacts = 0, totalCalls = 0;
            for (int sample = 0; sample < 32; sample++) {
                assertEquals(sample, fixture.getInt());
                int bodyCount = fixture.getInt();
                b3WorldDef definition = b3DefaultWorldDef();
                definition.workerCount = workers;
                b3WorldId world = B3WorldPort.createWorldForCurrentReference(definition);
                try {
                    b3BodyId[] bodies = new b3BodyId[bodyCount];
                    List<Long> calls = Collections.synchronizedList(new ArrayList<>());
                    b3World_SetCustomFilterCallback(world, (a, b, context) -> {
                        calls.add(((long)a.index1 << 32) | b.index1);
                        return (a.index1 + b.index1) % 5 != 0;
                    }, null);
                    for (int i = 0; i < bodyCount; i++) {
                        b3BodyDef body = b3DefaultBodyDef();
                        body.type = fixture.getInt();
                        body.position = new b3Pos(vector(fixture));
                        bodies[i] = b3CreateBody(world, body);
                        int shapeCount = fixture.getInt();
                        for (int j = 0; j < shapeCount; j++) {
                            int kind = fixture.getInt();
                            b3ShapeDef shape = b3DefaultShapeDef();
                            shape.filter.categoryBits = fixture.getLong();
                            shape.filter.maskBits = fixture.getLong();
                            shape.filter.groupIndex = fixture.getInt();
                            shape.isSensor = fixture.getInt() != 0;
                            shape.enableCustomFiltering = fixture.getInt() != 0;
                            if (kind == 0) b3CreateSphereShape(bodies[i], shape, new b3Sphere(vector(fixture), fixture.getFloat()));
                            else {
                                byte[] blob = new byte[fixture.getInt()];
                                fixture.get(blob);
                                b3CreateBakedCompoundShape(bodies[i], shape, B3CompoundFormat.read(blob));
                            }
                        }
                    }
                    int jointCount = fixture.getInt();
                    for (int i = 0; i < jointCount; i++) {
                        b3FilterJointDef joint = b3DefaultFilterJointDef();
                        joint.base.bodyIdA = bodies[fixture.getInt()];
                        joint.base.bodyIdB = bodies[fixture.getInt()];
                        b3CreateFilterJoint(world, joint);
                    }
                    for (int phase = 0; phase < 2; phase++) {
                        calls.clear();
                        b3BroadPhase broadPhase = B3WorldPort.getBroadPhaseForTest(world);
                        if (phase == 1) {
                            for (int type = 0; type < b3_bodyTypeCount; type++) {
                                b3DynamicTree tree = broadPhase.trees[type];
                                for (int id = 0; id < tree.proxyCapacity; id++) {
                                    if (tree.proxies[id].node != B3_NULL_INDEX) B3BroadPhasePort.touchProxy(broadPhase, B3_PROXY_KEY(id, type));
                                }
                            }
                        }
                        B3WorldPort.updateBroadPhasePairsForTest(world);
                        assertNull(broadPhase.movedSiblings);
                        int callCount = fixture.getInt();
                        List<Long> expectedCalls = new ArrayList<>();
                        for (int i = 0; i < callCount; i++) expectedCalls.add(((long)fixture.getInt() << 32) | fixture.getInt());
                        if (workers > 1) { Collections.sort(expectedCalls); Collections.sort(calls); }
                        assertEquals(expectedCalls, calls, "filter calls, sample=" + sample + " phase=" + phase);
                        int contactCount = fixture.getInt();
                        int[] expectedContacts = new int[3 * contactCount];
                        for (int i = 0; i < expectedContacts.length; i++) expectedContacts[i] = fixture.getInt();
                        assertArrayEquals(expectedContacts, B3WorldPort.getBroadPhaseContactsForTest(world), "sample=" + sample + " phase=" + phase);
                        totalContacts += contactCount;
                        totalCalls += callCount;
                    }
                } finally {
                    b3DestroyWorld(world);
                }
            }
            assertEquals(4838, totalContacts);
            assertEquals(1827, totalCalls);
            assertFalse(fixture.hasRemaining());
        }
    }

    @Test
    void zeroTimeStepsAndCallbackFailuresJoinTheDeferredTreeTask() {
        for (boolean fail : new boolean[] {false, true}) {
            boolean[] queued = {false}, finished = {false}, collided = {false};
            b3WorldDef definition = b3DefaultWorldDef();
            definition.workerCount = 1;
            definition.enqueueTask = (task, context, user, name) -> {
                if (name.equals("rebuild tree")) {
                    queued[0] = true;
                    return (Runnable)() -> { task.invoke(context); finished[0] = true; };
                }
                task.invoke(context);
                return null;
            };
            definition.finishTask = (task, context) -> ((Runnable)task).run();
            b3WorldId world = B3WorldPort.createWorldForCurrentReference(definition);
            try {
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.enablePreSolveEvents = true;
                for (int i = 0; i < 2; i++) {
                    b3BodyDef body = b3DefaultBodyDef();
                    body.type = b3_dynamicBody;
                    body.position.x = .5f * i;
                    b3CreateSphereShape(b3CreateBody(world, body), shape, new b3Sphere(b3Vec3_zero, .5f));
                }
                b3World_SetPreSolveCallback(world, (a, b, point, normal, context) -> {
                    assertTrue(queued[0]);
                    assertFalse(finished[0]);
                    collided[0] = true;
                    if (fail) throw new IllegalStateException("pre-solve failure");
                    return true;
                }, null);
                if (fail) assertThrows(IllegalStateException.class, () -> b3World_Step(world, 0, 1));
                else b3World_Step(world, 0, 1);
                assertTrue(collided[0]);
                assertTrue(finished[0]);
                for (b3DynamicTree tree : B3WorldPort.getBroadPhaseForTest(world).trees) b3DynamicTree_ValidateNoMoved(tree);
            } finally {
                b3DestroyWorld(world);
            }
        }
    }

    @Test
    void refittedTreesRemainQueryableAfterMovingBodiesAcrossManyFrames() {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.gravity = new b3Vec3();
        definition.enableContinuous = false;
        definition.workerCount = 4;
        b3WorldId world = B3WorldPort.createWorldForCurrentReference(definition);
        try {
            b3BodyId[] bodies = new b3BodyId[24];
            b3ShapeId[] shapes = new b3ShapeId[bodies.length];
            for (int i = 0; i < bodies.length; i++) {
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.enableSleep = false;
                body.position = new b3Pos(4 * i, 3 * (i % 2), 0);
                body.linearVelocity = new b3Vec3(4, 0, 0);
                bodies[i] = b3CreateBody(world, body);
                shapes[i] = b3CreateSphereShape(bodies[i], b3DefaultShapeDef(), new b3Sphere(b3Vec3_zero, .25f));
            }
            for (int frame = 0; frame < 120; frame++) {
                b3World_Step(world, 1f / 60, 2);
                b3DynamicTree tree = B3WorldPort.getBroadPhaseForTest(world).trees[b3_dynamicBody];
                b3DynamicTree_Validate(tree);
                for (int i = 0; i < bodies.length; i++) {
                    b3Pos position = b3Body_GetPosition(bodies[i]);
                    List<Integer> found = new ArrayList<>();
                    b3World_OverlapAABB(world, new b3AABB(new b3Vec3(position), new b3Vec3(position)), b3DefaultQueryFilter(),
                        (shape, context) -> found.add(shape.index1), null);
                    assertEquals(List.of(shapes[i].index1), found);
                }
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }
}
