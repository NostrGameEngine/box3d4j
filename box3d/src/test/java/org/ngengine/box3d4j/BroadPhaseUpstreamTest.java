package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetShapeCount;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_IsEnabled;
import static org.ngengine.box3d4j.B3.b3Body_SetBullet;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3ContainsKey;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyA;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyB;
import static org.ngengine.box3d4j.B3.b3Joint_GetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3ShapePairKey;
import static org.ngengine.box3d4j.B3.b3Shape_GetFilter;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3World_RebuildStaticTree;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Mutation and brute-force pair regressions translated from current test_broad_phase.c.
 */
final class BroadPhaseUpstreamTest {
    @Test
    void StaticRebuildKeepsMarks() {
        for (boolean invoke : new boolean[] { false, true }) {
            b3WorldDef wd = b3DefaultWorldDef();
            wd.gravity = new b3Vec3();
            b3WorldId world = b3CreateWorld(wd);
            try {
                b3BodyDef bd = b3DefaultBodyDef();
                bd.type = b3_dynamicBody;
                bd.position = new b3Pos(0, 1, 0);
                b3BodyId sphere = b3CreateBody(world, bd);
                b3CreateSphereShape(sphere, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
                bd.type = b3_staticBody;
                bd.position = new b3Pos(100, 0, 0);
                b3BodyId ground = b3CreateBody(world, bd);
                b3HullData box = b3MakeBoxHull(2, .5f, 2).base;
                if (!invoke) {
                    b3CreateHullShape(ground, b3DefaultShapeDef(), box);
                }
                for (int i = 0; i < 3; i++) {
                    b3World_Step(world, 1f / 60, 4);
                }
                b3Body_SetTransform(ground, new b3Pos(), b3Quat_identity);
                if (invoke) {
                    b3ShapeDef sd = b3DefaultShapeDef();
                    sd.invokeContactCreation = true;
                    b3CreateHullShape(ground, sd, box);
                }
                b3World_RebuildStaticTree(world);
                b3World_Step(world, 1f / 60, 4);
                assertEquals(1, b3Body_GetContactCapacity(sphere));
            } finally {
                b3DestroyWorld(world);
            }
        }
    }

    @Test
    void BroadPhaseStressTest() {
        for (int seed : new int[] { 12345, 0xc0ffee, 777 }) {
            stress(1, seed, false);
            stress(4, seed, false);
            stress(3, seed, true);
        }
    }

    private static void stress(int workers, int seed, boolean sleep) {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.workerCount = workers;
        wd.enableSleep = sleep;
        wd.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(wd);
        Context c = new Context(world, seed);
        try {
            b3HeightFieldData tile = b3CreateGrid(65, 65, new b3Vec3(16, 1, 16), false);
            List<b3BodyId> statics = new ArrayList<>();
            for (int i = 0; i < 9; i++) {
                b3BodyDef bd = b3DefaultBodyDef();
                bd.position = new b3Pos(-3072 + 1024 * (i % 3), -30, 1024 * (i / 3));
                b3BodyId body = b3CreateBody(world, bd);
                statics.add(body);
                b3ShapeDef sd = b3DefaultShapeDef();
                sd.enableSpeculativeContact = false;
                b3CreateHeightFieldShape(body, sd, tile);
            }
            b3HeightFieldData grid = b3CreateGrid(5, 5, new b3Vec3(2, 1, 2), false);
            b3HullData box = b3MakeBoxHull(3, .5f, 3).base;
            b3BodyId[] clutter = new b3BodyId[60];
            for (int i = 0; i < clutter.length; i++) {
                b3BodyDef bd = b3DefaultBodyDef();
                bd.position = c.position();
                clutter[i] = b3CreateBody(world, bd);
                statics.add(clutter[i]);
                b3ShapeDef sd = b3DefaultShapeDef();
                sd.invokeContactCreation = i % 4 == 0;
                sd.enableSpeculativeContact = i % 2 == 0;
                if (i % 3 == 0) {
                    b3CreateHeightFieldShape(clutter[i], sd, grid);
                } else {
                    b3CreateHullShape(clutter[i], sd, box);
                }
            }
            for (int i = 0; i < c.bodies.length; i++) {
                if (c.randomInt(4) != 0) {
                    c.create(i);
                }
            }
            for (int step = 0; step < 400; step++) {
                int mutationCount = c.randomInt(4);
                for (int m = 0; m < mutationCount; m++) {
                    int slot = c.randomInt(64);
                    int action = c.randomInt(12);
                    b3BodyId body = c.bodies[slot];
                    if (body == null) {
                        if (action < 6) {
                            c.create(slot);
                        }
                        continue;
                    }
                    switch (action) {
                        case 0:
                            b3DestroyBody(body);
                            c.bodies[slot] = null;
                            break;
                        case 1:
                        case 2:
                            b3Body_SetTransform(body, c.position(), b3Quat_identity);
                            break;
                        case 3:
                            b3Body_SetLinearVelocity(body, c.velocity());
                            break;
                        case 4:
                            b3Body_Disable(body);
                            break;
                        case 5:
                            b3Body_Enable(body);
                            break;
                        case 6:
                            b3Body_SetBullet(body, c.randomInt(2) == 0);
                            break;
                        case 7:
                            b3Body_SetType(body, c.randomInt(3));
                            if (b3Body_GetType(body) != b3_staticBody) {
                                b3Body_SetLinearVelocity(body, c.velocity());
                            }
                            break;
                        case 8:
                            if (c.joints.size() < 4) {
                                int otherSlot = c.randomInt(64);
                                b3BodyId other = c.bodies[otherSlot];
                                if (otherSlot != slot && other != null
                                        && b3Body_GetType(body) == b3_dynamicBody
                                        && b3Body_GetType(other) == b3_dynamicBody) {
                                    b3WeldJointDef def = b3DefaultWeldJointDef();
                                    def.base.bodyIdA = body;
                                    def.base.bodyIdB = other;
                                    def.base.collideConnected = false;
                                    c.joints.add(b3CreateWeldJoint(world, def));
                                }
                            } else {
                                b3JointId joint = c.joints.get(c.randomInt(c.joints.size()));
                                if (b3Joint_IsValid(joint)) {
                                    b3Joint_SetCollideConnected(joint, c.randomInt(2) == 0);
                                }
                            }
                            break;
                        case 9:
                            b3Body_SetTransform(clutter[c.randomInt(60)], c.position(), b3Quat_identity);
                            break;
                        case 10:
                            b3World_RebuildStaticTree(world);
                            break;
                        default:
                            break;
                    }
                }
                for (int j = 0; j < c.joints.size();) {
                    if (!b3Joint_IsValid(c.joints.get(j))) {
                        c.joints.set(j, c.joints.get(c.joints.size() - 1));
                        c.joints.remove(c.joints.size() - 1);
                    } else {
                        j++;
                    }
                }
                for (b3BodyId body : c.bodies) {
                    if (body == null || !b3Body_IsEnabled(body)) {
                        continue;
                    }
                    b3Vec3 d = b3SubPos(b3Body_GetPosition(body), c.origin);
                    if (Math.abs(d.x) > 24 || Math.abs(d.y) > 24 || Math.abs(d.z) > 24) {
                        b3Body_SetTransform(body, c.position(), b3Quat_identity);
                        b3Body_SetLinearVelocity(body, c.velocity());
                    }
                }
                b3World_Step(world, 1f / 60, 4);
                b3World_Step(world, 0, 1);
                checkPairs(c, statics, sleep,
                        "workers=" + workers + " seed=" + seed + " sleep=" + sleep + " step=" + step);
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void checkPairs(Context c, List<b3BodyId> statics, boolean sleep, String context) {
        List<Shape> shapes = new ArrayList<>();
        for (b3BodyId body : statics) {
            addShapes(shapes, body);
        }
        for (b3BodyId body : c.bodies) {
            if (body != null) {
                addShapes(shapes, body);
            }
        }
        b3HashSet pairs = B3WorldPort.getBroadPhaseForTest(c.world).pairSet;
        for (int i = 0; i < shapes.size(); i++) {
            for (int j = i + 1; j < shapes.size(); j++) {
                Shape a = shapes.get(i);
                Shape b = shapes.get(j);
                if (a.body.index1 == b.body.index1) {
                    continue;
                }
                boolean expected = (a.type == b3_dynamicBody || b.type == b3_dynamicBody)
                        && filter(a.filter, b.filter) && b3AABB_Overlaps(a.bounds, b.bounds);
                if (expected) {
                    for (b3JointId joint : c.joints) {
                        if (b3Joint_GetCollideConnected(joint)) {
                            continue;
                        }
                        int ja = b3Joint_GetBodyA(joint).index1;
                        int jb = b3Joint_GetBodyB(joint).index1;
                        if (ja == a.body.index1 && jb == b.body.index1
                                || ja == b.body.index1 && jb == a.body.index1) {
                            expected = false;
                            break;
                        }
                    }
                }
                boolean actual = b3ContainsKey(pairs, b3ShapePairKey(a.index, b.index, 0));
                if (sleep && actual && !expected) {
                    continue;
                }
                if (expected != actual) {
                    fail(context + " shapes=" + a.index + "," + b.index + " expected=" + expected + " actual="
                            + actual);
                }
            }
        }
    }

    private static boolean filter(b3Filter a, b3Filter b) {
        if (a.groupIndex == b.groupIndex && a.groupIndex != 0) {
            return a.groupIndex > 0;
        }
        return (a.maskBits & b.categoryBits) != 0 && (b.maskBits & a.categoryBits) != 0;
    }

    private static void addShapes(List<Shape> shapes, b3BodyId body) {
        if (!b3Body_IsEnabled(body)) {
            return;
        }
        b3ShapeId[] ids = new b3ShapeId[b3Body_GetShapeCount(body)];
        int count = b3Body_GetShapes(body, ids, ids.length);
        for (int i = 0; i < count; i++) {
            if (B3WorldPort.getShapeProxyKeyForTest(ids[i]) != B3_NULL_INDEX) {
                shapes.add(new Shape(body, ids[i]));
            }
        }
    }

    private static final class Shape {
        final b3BodyId body;
        final int index;
        final int type;
        final b3Filter filter;
        final b3AABB bounds;

        Shape(b3BodyId body, b3ShapeId id) {
            this.body = body;
            index = id.index1 - 1;
            type = b3Body_GetType(body);
            filter = b3Shape_GetFilter(id);
            bounds = B3WorldPort.getShapeBoundsForTest(id)[1];
        }
    }

    private static final class Context {
        final b3WorldId world;
        final b3BodyId[] bodies = new b3BodyId[64];
        final List<b3JointId> joints = new ArrayList<>();
        final b3Pos origin = new b3Pos(-1900, 0, 1330);
        final b3HullData box = b3MakeBoxHull(.95f, .6f, 2.2f).base;
        int seed;

        Context(b3WorldId world, int seed) {
            this.world = world;
            this.seed = seed;
        }

        int next() {
            int x = seed;
            x ^= x << 13;
            x ^= x >>> 17;
            x ^= x << 5;
            seed = x;
            return x;
        }

        int randomInt(int count) {
            return Integer.remainderUnsigned(next(), count);
        }

        float randomFloat(float lo, float hi) {
            float u = (float) (next() & 0xffffff) / (float) 0x1000000;
            return lo + (hi - lo) * u;
        }

        b3Pos position() {
            return b3OffsetPos(origin,
                    new b3Vec3(randomFloat(-12, 12), randomFloat(-12, 12), randomFloat(-12, 12)));
        }

        b3Vec3 velocity() {
            float s = randomInt(4) == 0 ? 40 : 12;
            return new b3Vec3(randomFloat(-s, s), randomFloat(-s, s), randomFloat(-s, s));
        }

        void create(int slot) {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = randomInt(10) == 0 ? b3_kinematicBody : b3_dynamicBody;
            bd.position = position();
            bd.linearVelocity = velocity();
            bd.isBullet = randomInt(3) == 0;
            bd.gravityScale = 0;
            b3BodyId body = b3CreateBody(world, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.filter.categoryBits = 1L << randomInt(3);
            sd.filter.maskBits = randomInt(4) == 0 ? 5 : B3_DEFAULT_MASK_BITS;
            int count = 1 + randomInt(2);
            for (int i = 0; i < count; i++) {
                if (randomInt(2) == 0) {
                    b3CreateSphereShape(body, sd,
                            new b3Sphere(new b3Vec3(randomFloat(-1, 1), 0, 0), randomFloat(.2f, 1.5f)));
                } else {
                    b3CreateHullShape(body, sd, box);
                }
            }
            bodies[slot] = body;
        }
    }
}
