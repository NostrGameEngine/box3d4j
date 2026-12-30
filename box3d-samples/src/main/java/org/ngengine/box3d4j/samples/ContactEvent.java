package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_ComputeAABB;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetShapeCount;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_GetUserData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeDebugColor;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetCapsule;
import static org.ngengine.box3d4j.B3.b3Shape_GetHull;
import static org.ngengine.box3d4j.B3.b3Shape_GetSphere;
import static org.ngengine.box3d4j.B3.b3Shape_GetType;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3_capsuleShape;
import static org.ngengine.box3d4j.B3.b3_colorGold;
import static org.ngengine.box3d4j.B3.b3_colorPlum;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_sphereShape;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ContactBeginTouchEvent;
import org.ngengine.box3d4j.b3ContactEvents;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotorJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Contact-driven debris pickup and wall shedding from the current native Events / Contact sample.
 */
public final class ContactEvent {
    private ContactEvent() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        State state;
        try {
            state = new State(world);
        } catch (RuntimeException | Error failure) {
            b3DestroyWorld(world);
            throw failure;
        }
        List<SampleControl> controls = List.of(
                SampleControl.action("spawn", "Spawn debris", state::spawn),
                SampleControl.decimal("torque", "Torque", () -> state.torque, (Float v) -> state.torque = v,
                        0, 60000,
                        1000),
                SampleControl.decimal("drive-x", "Drive X", () -> state.driveX, (Float v) -> state.driveX = v,
                        -1, 1,
                        0.25f, 2),
                SampleControl.decimal("drive-z", "Drive Z", () -> state.driveZ, (Float v) -> state.driveZ = v,
                        -1, 1,
                        0.25f, 2));
        return new SampleScene("contact-event", world, state.player, (float dt) -> state.before(),
                state::after,
                controls, true, null, (SampleOverlay.Sink sink) -> {
                    sink.text(new b3Pos(0, 12, 0), "Drive the player into debris to attach its shape",
                            b3_colorWhite);
                    sink.text(new b3Pos(0, 10, 0),
                            "Player shape count = " + b3Body_GetShapeCount(state.player), b3_colorWhite);
                });
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final b3WorldId world;
        final b3BodyId player;
        final b3BodyId walls;
        final b3ShapeId core;
        final b3JointId motor;
        final b3BodyId[] debris = new b3BodyId[200];
        final SampleRandom random = new SampleRandom(12345);
        final float initialMassExtent;
        float torque = 30000;
        float wait = 0.5f;
        float driveX;
        float driveZ;

        State(b3WorldId world) {
            this.world = world;
            b3BodyId ground = SampleGround.create(world, 80);
            b3BodyDef body = b3DefaultBodyDef();
            body.name = "walls";
            walls = b3CreateBody(world, body);
            b3ShapeDef shape = b3DefaultShapeDef();
            for (int i = 0; i < 4; ++i) {
                b3Vec3 p = new b3Vec3(i < 2 ? (i == 0 ? 80.5f : -80.5f) : 0, 5,
                        i >= 2 ? (i == 2 ? 80.5f : -80.5f) : 0);
                b3HullData hull = b3MakeTransformedBoxHull(i < 2 ? 0.5f : 80.5f, 5,
                        i < 2 ? 80.5f : 0.5f, new b3Transform(p, b3Quat_identity)).base;
                b3CreateHullShape(walls, shape, hull);
            }
            body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.name = "player";
            body.position = new b3Pos(0, 1, 0);
            body.angularDamping = 0.1f;
            body.enableSleep = false;
            player = b3CreateBody(world, body);
            shape = b3DefaultShapeDef();
            shape.enableContactEvents = true;
            shape.baseMaterial.friction = 0.6f;
            shape.baseMaterial.rollingResistance = 0.1f;
            shape.baseMaterial.customColor = b3MakeDebugColor(b3_colorPlum, b3_debugMaterialMetallic);
            core = b3CreateSphereShape(player, shape, new b3Sphere(b3Vec3_zero, 1));
            b3MotorJointDef joint = b3DefaultMotorJointDef();
            joint.base.bodyIdA = ground;
            joint.base.bodyIdB = player;
            joint.base.collideConnected = true;
            joint.maxVelocityTorque = torque;
            motor = b3CreateMotorJoint(world, joint);
            initialMassExtent = massExtent();
        }

        float massExtent() {
            b3Vec3 extents = b3AABB_Extents(b3Body_ComputeAABB(player));
            return (b3Body_GetMass(player) / 3) * (extents.x + extents.y + extents.z);
        }

        void before() {
            b3Vec3 direction = new b3Vec3(driveX, 0, driveZ);
            if (b3LengthSquared(direction) > 0) {
                float scale = massExtent() / initialMassExtent;
                b3MotorJoint_SetMaxVelocityTorque(motor, scale * torque);
                b3MotorJoint_SetAngularVelocity(motor,
                        b3MulSV(5, b3Cross(b3Vec3_axisY, b3Normalize(direction))));
            } else {
                b3MotorJoint_SetAngularVelocity(motor, b3Vec3_zero);
            }
        }

        void after(float dt) {
            int[] attach = new int[200];
            int attachCount = 0;
            List<b3ShapeId> remove = new ArrayList<>();
            b3ContactEvents events = b3World_GetContactEvents(world);
            for (int i = 0; i < events.beginCount; ++i) {
                b3ContactBeginTouchEvent event = events.beginEvents[i];
                b3ShapeId playerShape = event.shapeIdA;
                b3ShapeId otherShape = event.shapeIdB;
                if (!same(b3Shape_GetBody(playerShape), player)) {
                    playerShape = event.shapeIdB;
                    otherShape = event.shapeIdA;
                }
                b3BodyId other = b3Shape_GetBody(otherShape);
                Object data = b3Body_GetUserData(other);
                if (data instanceof Integer) {
                    if (attachCount < attach.length) {
                        attach[attachCount++] = (Integer) data;
                    }
                } else if (same(other, walls) && !same(playerShape, core)) {
                    b3ShapeId candidate = playerShape;
                    if (remove.size() < 200
                            && remove.stream().noneMatch((b3ShapeId id) -> same(id, candidate))) {
                        remove.add(candidate);
                    }
                }
            }
            for (int i = 0; i < attachCount; ++i) {
                attach(attach[i]);
            }
            for (b3ShapeId shape : remove) {
                b3DestroyShape(shape, false);
            }
            if (attachCount > 0 || !remove.isEmpty()) {
                b3Body_ApplyMassFromShapes(player);
            }
            if (dt > 0) {
                wait -= dt;
                if (wait < 0) {
                    spawn();
                    wait += 0.5f;
                }
            }
        }

        void spawn() {
            int index = 0;
            while (index < debris.length && debris[index] != null) {
                ++index;
            }
            if (index == debris.length) {
                return;
            }
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.position = new b3Pos(random.vector(new b3Vec3(-78, 1, -78), new b3Vec3(78, 6, 78)));
            body.rotation = random.quaternion();
            body.linearVelocity = random.uniform(-2, 2);
            body.angularVelocity = random.uniform(-1, 1);
            body.userData = index;
            b3BodyId id = b3CreateBody(world, body);
            debris[index] = id;
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.baseMaterial.restitution = 0.3f;
            if ((index + 1) % 3 == 0) {
                b3CreateSphereShape(id, shape, new b3Sphere(b3Vec3_zero, 0.5f));
            } else if ((index + 1) % 2 == 0) {
                b3CreateCapsuleShape(id, shape,
                        new b3Capsule(new b3Vec3(0, -0.25f, 0), new b3Vec3(0, 0.25f, 0), 0.25f));
            } else {
                b3CreateHullShape(id, shape, b3MakeBoxHull(0.4f, 0.6f, 0.5f).base);
            }
        }

        void attach(int index) {
            b3BodyId id = debris[index];
            if (id == null) {
                return;
            }
            b3Transform relative = b3InvMulWorldTransforms(b3Body_GetTransform(player),
                    b3Body_GetTransform(id));
            b3ShapeId[] shapes = new b3ShapeId[1];
            if (b3Body_GetShapes(id, shapes, 1) == 0) {
                return;
            }
            b3ShapeId source = shapes[0];
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.enableContactEvents = true;
            shape.baseMaterial.customColor = b3_colorGold;
            shape.updateBodyMass = false;
            int type = b3Shape_GetType(source);
            if (type == b3_sphereShape) {
                b3Sphere sphere = b3Shape_GetSphere(source);
                sphere.center = b3TransformPoint(relative, sphere.center);
                b3CreateSphereShape(player, shape, sphere);
            } else if (type == b3_capsuleShape) {
                b3Capsule capsule = b3Shape_GetCapsule(source);
                capsule.center1 = b3TransformPoint(relative, capsule.center1);
                capsule.center2 = b3TransformPoint(relative, capsule.center2);
                b3CreateCapsuleShape(player, shape, capsule);
            } else {
                b3CreateTransformedHullShape(player, shape, b3Shape_GetHull(source), relative, b3Vec3_one);
            }
            b3DestroyBody(id);
            debris[index] = null;
        }

        static boolean same(b3BodyId a, b3BodyId b) {
            return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
        }

        static boolean same(b3ShapeId a, b3ShapeId b) {
            return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
        }
    }
}
