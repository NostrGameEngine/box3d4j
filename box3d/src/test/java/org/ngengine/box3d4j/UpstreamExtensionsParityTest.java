package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHollowBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3CreateMoverJoint;
import static org.ngengine.box3d4j.B3.b3CreatePogoJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTireJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMoverJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPogoJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultTireJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetMeshEdgeAngles;
import static org.ngengine.box3d4j.B3.b3GetMeshVertexFlags;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MotionLockJoint_EnableAngularLock;
import static org.ngengine.box3d4j.B3.b3MotionLockJoint_EnableLinearLock;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetCurrentLength;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetCurrentSpeed;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetImpulse;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetNormal;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetRestLength;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3SpringDamper;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetLateralForce;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetLateralImpulse;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetNormalForce;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetRollingForce;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetRollingImpulse;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetStopImpulse;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetSuspensionImpulse;
import static org.ngengine.box3d4j.B3.b3TireJoint_GetSuspensionLength;
import static org.ngengine.box3d4j.B3.b3TireJoint_IsSaturated;
import static org.ngengine.box3d4j.B3.b3TireJoint_SetBrakeForce;
import static org.ngengine.box3d4j.B3.b3TireJoint_SetContact;
import static org.ngengine.box3d4j.B3.b3World_CastRay_Static;
import static org.ngengine.box3d4j.B3.b3World_CastShape_Static;
import static org.ngengine.box3d4j.B3.b3World_EnableWarmStarting;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB_Static;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape_Static;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.math.BigInteger;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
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
        assertEquals(36, row);
    }

    @Test
    void meshAdjacencyMatchesBoundariesAndBothWindings() throws IOException {
        List<String> rows = Files.readAllLines(REFERENCE);
        b3Vec3 extent = new b3Vec3(1, 2, 3);
        assertEquals(88, rows.size());
        assertEquals(rows.get(84), meshEdges(b3CreateGridMesh(3, 3, 1, 1, true)));
        assertEquals(rows.get(85), meshEdges(b3CreateBoxMesh(new b3Vec3(), extent, true)));
        assertEquals(rows.get(86), meshEdges(b3CreateHollowBoxMesh(new b3Vec3(), extent)));
        assertEquals(rows.get(87), meshEdges(b3CreateGridMesh(2, 2, 1, 1, false)));
    }

    private static String meshEdges(b3MeshData mesh) {
        StringBuilder line = new StringBuilder("mesh");
        byte[] angles = b3GetMeshEdgeAngles(mesh);
        if (angles != null) {
            for (byte angle : angles) {
                line.append(' ').append(angle);
            }
        }
        line.append(" vertices");
        byte[] flags = b3GetMeshVertexFlags(mesh);
        if (flags != null) {
            for (byte flag : flags) {
                line.append(' ').append(flag);
            }
        }
        return line.toString();
    }

    @Test
    void moverTracksPlanarVelocityWithClampedImpulse() throws IOException {
        traceJoint(0);
    }

    @Test
    void pogoMatchesOffCenterForcesAndSpringVelocity() throws IOException {
        traceJoint(1);
    }

    @Test
    void revoluteSpringRespectsChangingTorqueLimits() throws IOException {
        traceJoint(2);
    }

    @Test
    void motionLocksMatchOneTwoAndThreeAxisBlocks() throws IOException {
        traceJoint(3);
    }

    @Test
    void tireFrictionAndBrakingMatchNativeImpulses() throws IOException {
        traceJoint(4);
    }

    @Test
    void tireSoftStopMatchesNativeImpulses() throws IOException {
        traceJoint(5);
    }

    @Test
    void jointTracesMatchNativeAcrossBodyTypesAndSubsteps() throws IOException, NoSuchAlgorithmException {
        Path reference = Path.of("tools/parity/box3d_joint_sweep_804557e.txt");
        List<String> expected = Files.readAllLines(reference);
        MessageDigest digest = MessageDigest.getInstance("SHA-256");
        for (int workers : new int[]{1, 4}) {
            int index = 0;
            for (int type : new int[]{b3_staticBody, b3_kinematicBody, b3_dynamicBody}) {
                for (int steps = 1; steps <= 8; steps *= 2) {
                    for (int kind = 0; kind < 6; ++kind) {
                        String key = type + " " + steps + " " + kind;
                        List<String> rows = traceJoint(kind, type, steps, workers, true);
                        String trace = String.join("\n", rows) + "\n";
                        byte[] hash = digest.digest(trace.getBytes(StandardCharsets.US_ASCII));
                        String hex = String.format(Locale.ROOT, "%064x", new BigInteger(1, hash));
                        assertEquals(expected.get(index++), key + " " + hex, "workers=" + workers);
                    }
                }
            }
            assertEquals(expected.size(), index);
        }
    }

    private static void traceJoint(int kind) throws IOException {
        int start = 36 + kind * 8;
        List<String> rows = Files.readAllLines(REFERENCE);
        assertEquals(rows.subList(start, start + 8), traceJoint(kind, b3_staticBody, 4, 1, false));
    }

    private static List<String> traceJoint(int kind, int type, int substeps, int workers, boolean sweep) {
        List<String> rows = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3(0, sweep ? -1.5f : 0, 0);
        wd.workerCount = workers;
        b3WorldId world = b3CreateWorld(wd);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = type;
            if (type != b3_staticBody) {
                bd.angularVelocity = new b3Vec3(0.25f, 0.5f, -0.75f);
                bd.linearVelocity = new b3Vec3(1, -1, 0.25f);
            }
            b3BodyId ground = b3CreateBody(world, bd);
            if (sweep) {
                b3CreateSphereShape(ground, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.375f));
            }
            bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position.y = kind == 1 ? 0.6f : 0.0f;
            if (kind >= 4) {
                bd.position.x = kind == 4 ? 0.53f : 0.49f;
                bd.linearVelocity = new b3Vec3(-1, 0.5f, 2);
            }
            if (kind == 3) {
                bd.angularVelocity = new b3Vec3(1, -3, 5);
                bd.linearVelocity = new b3Vec3(3, 1, 2);
            }
            b3BodyId body = b3CreateBody(world, bd);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
            b3JointDef base = b3DefaultMoverJointDef().base;
            base.bodyIdA = ground;
            base.bodyIdB = body;
            b3JointId joint = createJoint(world, base, kind);
            for (int step = 0; step < (sweep ? 32 : 8); ++step) {
                if (step == 3) {
                    if (kind == 0) {
                        b3MoverJoint_SetLinearVelocity(joint, new b3Vec3(-1, 0, 1));
                        b3MoverJoint_SetMaxVelocityForce(joint, 4);
                    } else if (kind == 1) {
                        b3PogoJoint_SetNormal(joint, new b3Vec3(0, 1, 0));
                        b3PogoJoint_SetRestLength(joint, 0.25f);
                    } else if (kind == 3) {
                        b3MotionLockJoint_EnableLinearLock(joint, 2, true);
                        b3MotionLockJoint_EnableAngularLock(joint, false);
                    } else if (kind >= 4) {
                        b3TireJoint_SetContact(joint, new b3Vec3(0.01f, 0, 0), new b3Vec3(0.8f, 0.6f, 0));
                        b3TireJoint_SetBrakeForce(joint, 2);
                    } else {
                        b3RevoluteJoint_SetMaxSpringTorque(joint, 0);
                    }
                }
                if (step == 5) {
                    b3World_EnableWarmStarting(world, false);
                    if (kind == 3) {
                        b3MotionLockJoint_EnableLinearLock(joint, 0, false);
                        b3MotionLockJoint_EnableLinearLock(joint, 1, false);
                    }
                }
                b3World_Step(world, 1.0f / 60, substeps);
                String prefix = sweep ? type + " " + substeps + " " : "joint ";
                StringBuilder line = new StringBuilder(prefix).append(kind).append(' ').append(step);
                append(line, b3Body_GetLinearVelocity(body));
                append(line, b3Body_GetAngularVelocity(body));
                append(line, b3Joint_GetConstraintForce(joint));
                append(line, b3Joint_GetConstraintTorque(joint));
                if (kind == 1) {
                    append(line, b3PogoJoint_GetImpulse(joint));
                    append(line, b3PogoJoint_GetCurrentSpeed(joint));
                    append(line, b3PogoJoint_GetCurrentLength(joint));
                }
                if (kind >= 4) {
                    append(line, b3TireJoint_GetSuspensionLength(joint));
                    append(line, b3TireJoint_GetNormalForce(joint));
                    append(line, b3TireJoint_GetLateralForce(joint));
                    append(line, b3TireJoint_GetRollingForce(joint));
                    append(line, b3TireJoint_GetSuspensionImpulse(joint));
                    append(line, b3TireJoint_GetStopImpulse(joint));
                    append(line, b3TireJoint_GetLateralImpulse(joint));
                    append(line, b3TireJoint_GetRollingImpulse(joint));
                    line.append(' ').append(b3TireJoint_IsSaturated(joint) ? 1 : 0);
                }
                rows.add(line.toString());
            }
            return rows;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3JointId createJoint(b3WorldId world, b3JointDef base, int kind) {
        if (kind == 0) {
            b3MoverJointDef def = b3DefaultMoverJointDef();
            def.base = base;
            def.linearVelocity = new b3Vec3(2, 5, -4);
            def.maxForce = 17;
            return b3CreateMoverJoint(world, def);
        }
        if (kind == 1) {
            b3PogoJointDef def = b3DefaultPogoJointDef();
            def.base = base;
            def.base.localFrameB.p.x = 0.25f;
            def.normal = new b3Vec3(0.6f, 0.8f, 0);
            def.restLength = 1;
            def.hertz = 4;
            def.dampingRatio = 0.75f;
            def.maxTensionForce = 30;
            def.maxCompressionForce = 50;
            def.impulse = 0.125f;
            def.velocity = 0.5f;
            return b3CreatePogoJoint(world, def);
        }
        if (kind == 3) {
            b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
            def.base = base;
            def.base.localFrameB.p.x = 0.05f;
            def.lockLinearX = true;
            def.lockLinearY = true;
            def.lockAngularXY = true;
            return b3CreateMotionLockJoint(world, def);
        }
        if (kind >= 4) {
            b3TireJointDef def = b3DefaultTireJointDef();
            def.base = base;
            def.normal = new b3Vec3(1, 0, 0);
            def.halfWidth = 0.1f;
            def.bumpStopHertz = kind == 4 ? 0 : 6;
            def.tireForceHeight = 0.05f;
            def.brakeForce = 50;
            def.maxSuspensionForce = 60;
            return b3CreateTireJoint(world, def);
        }
        b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
        def.base = base;
        def.enableSpring = true;
        def.hertz = 5;
        def.dampingRatio = 0.5f;
        def.targetAngle = 0.75f;
        def.maxSpringTorque = 0.75f;
        return b3CreateRevoluteJoint(world, def);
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
