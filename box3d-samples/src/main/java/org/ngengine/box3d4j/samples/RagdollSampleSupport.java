package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Shared direct setup/control port for the active upstream single-human samples.
 */
final class RagdollSampleSupport {
    enum Kind {
        BOX, MESH
    }

    private RagdollSampleSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(kind, world);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("joint-friction", "Joint Friction",
                        () -> state.frictionTorque, state::setFriction,
                        0.0f, 20.0f, 1.0f),
                SampleControl.decimal("hertz", "Hertz", () -> state.hertz,
                        state::setHertz, 0.0f, 20.0f, 0.1f, 1),
                SampleControl.decimal("damping", "Damping", () -> state.damping,
                        state::setDamping, 0.0f, 4.0f, 0.1f, 1),
                SampleControl.action("respawn", "Respawn", state::respawn));
        return new SampleScene(kind == Kind.BOX ? "ragdoll-box" : "ragdoll-mesh",
                world, state.focusBody, null, null, controls, true, state::close);
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State {
        final Kind kind;
        final b3WorldId world;
        final b3BodyId focusBody = new b3BodyId();
        final Human human = new Human();
        b3MeshData groundMesh;
        float frictionTorque = 5.0f;
        float hertz;
        float damping = 0.7f;

        State(Kind kind, b3WorldId world) {
            this.kind = kind;
            this.world = world;
            if (kind == Kind.BOX) {
                hertz = 1.0f;
                addGroundBox(world, 20.0f);
            } else {
                hertz = 2.0f;
                addMeshEnclosure();
            }
            spawn();
        }

        private void addMeshEnclosure() {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            groundMesh = b3CreateGridMesh(20, 20, 2.0f, 2, true);
            b3CreateMeshShape(ground, shapeDef, groundMesh, b3Vec3_one);
            b3Transform[] transforms = {
                    new b3Transform(new b3Vec3(0.0f, 5.0f, -20.0f), b3Quat_identity),
                    new b3Transform(new b3Vec3(0.0f, 5.0f, 20.0f), b3Quat_identity),
                    new b3Transform(new b3Vec3(-20.0f, 5.0f, 0.0f), b3Quat_identity),
                    new b3Transform(new b3Vec3(20.0f, 5.0f, 0.0f), b3Quat_identity)
            };
            for (int i = 0; i < transforms.length; ++i) {
                b3BoxHull wall = i < 2
                        ? b3MakeTransformedBoxHull(20.0f, 5.0f, 0.1f, transforms[i])
                        : b3MakeTransformedBoxHull(0.1f, 5.0f, 20.0f, transforms[i]);
                b3CreateHullShape(ground, shapeDef, wall.base);
            }
        }

        void setFriction(float value) {
            frictionTorque = value;
            human.setJointFrictionTorque(value);
        }

        void setHertz(float value) {
            hertz = value;
            human.setJointSpringHertz(value);
        }

        void setDamping(float value) {
            damping = value;
            human.setJointDampingRatio(value);
        }

        void respawn() {
            human.destroy();
            spawn();
        }

        private void spawn() {
            human.create(world, kind == Kind.BOX
                    ? new b3Pos(0.0f, 2.0f, 0.0f)
                    : new b3Pos(0.0f, 1.0f, 0.0f),
                    frictionTorque, hertz, damping, 1, null, false);
            if (kind == Kind.MESH) {
                human.createParallelAnchors();
            }
            copyId(focusBody, human.pelvis());
        }

        void close() {
            if (groundMesh != null) {
                b3DestroyMesh(groundMesh);
            }
        }
    }

    private static void addGroundBox(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
