package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Current sample_restitution.cpp physics, controls and renderer-neutral energy diagnostics.
 */
public final class RestitutionScenes {
    public enum Kind {
        VARYING, SINGLE_BOX, SINGLE_SPHERE, SPHERE_STACK, PROPAGATION,
        BOX, ROTATED_BOX, TWO_BOX, SPHERE, BOUNCE_IMPULSE
    }

    private RestitutionScenes() {
    }

    public static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        State state = new State(world, kind);
        state.ground();
        state.reset();
        return new SampleScene("restitution-" + kind.name().toLowerCase(Locale.ROOT).replace('_', '-'),
                world, state.focus, null, (float dt) -> state.measure(), state.controls(), true, null,
                state::draw);
    }

    public static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final b3WorldId world;
        final Kind kind;
        final b3BodyId focus = new b3BodyId();
        final List<b3BodyId> bodies = new ArrayList<>();
        float restitution;
        float spin;
        float friction;
        float safety = 0.5f;
        float height;
        float maxY;
        float startEnergy;
        float peakEnergy;
        int shapeType;
        int stackCount = 2;
        boolean gravity;

        State(b3WorldId world, Kind kind) {
            this.world = world;
            this.kind = kind;
            restitution = kind == Kind.BOUNCE_IMPULSE ? 0.5f : kind == Kind.SPHERE_STACK ? 1 : 0.9f;
            height = kind == Kind.BOUNCE_IMPULSE ? 20 : 5;
        }

        void ground() {
            if (kind == Kind.SPHERE_STACK || kind == Kind.BOX || kind == Kind.BOUNCE_IMPULSE) {
                b3BodyDef def = b3DefaultBodyDef();
                def.position = new b3Pos(0, -1, 0);
                b3BodyId ground = b3CreateBody(world, def);
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.baseMaterial.friction = 0;
                b3CreateHullShape(ground, shape, b3MakeBoxHull(40, 1, 40).base);
            } else {
                float extent = kind == Kind.VARYING ? 50
                        : kind == Kind.SINGLE_BOX
                                || kind == Kind.SINGLE_SPHERE ? 4
                                        : kind == Kind.PROPAGATION ? 40
                                                : kind == Kind.ROTATED_BOX ? 25
                                                        : kind == Kind.TWO_BOX ? 10 : 20;
                SampleGround.create(world, extent);
            }
            if (kind == Kind.BOX) {
                b3World_SetGravity(world, b3Vec3_zero);
            }
            if (kind == Kind.BOUNCE_IMPULSE) {
                b3World_SetGravity(world, new b3Vec3(0, -10, 0));
            }
        }

        void reset() {
            for (b3BodyId body : bodies) {
                b3DestroyBody(body);
            }
            bodies.clear();
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            b3ShapeDef shape = b3DefaultShapeDef();
            if (kind == Kind.VARYING || kind == Kind.SINGLE_BOX || kind == Kind.SINGLE_SPHERE
                    || kind == Kind.BOX || kind == Kind.SPHERE) {
                shape.density = 1;
            }
            switch (kind) {
                case VARYING:
                    shape.baseMaterial.friction = 0;
                    float x = -39;
                    float dr = 1.0f / 39;
                    for (int i = 0; i < 40; ++i) {
                        body.name = String.format(Locale.ROOT, "%.2f", shape.baseMaterial.restitution);
                        body.position = new b3Pos(x, 40, 0);
                        add(body, shape, shapeType == 0, 0.5f, 0.5f, 0.5f);
                        shape.baseMaterial.restitution += dr;
                        x += 2;
                    }
                    break;
                case SINGLE_BOX:
                case SINGLE_SPHERE:
                    body.position.y = kind == Kind.SINGLE_BOX ? 5 : 10;
                    body.safetyFactor = 0.01f;
                    shape.baseMaterial.restitution = 1;
                    shape.baseMaterial.friction = 0;
                    shape.enableHitEvents = true;
                    add(body, shape, kind == Kind.SINGLE_SPHERE, 0.5f, 0.5f, 0.5f);
                    break;
                case SPHERE_STACK:
                    b3World_SetGravity(world, gravity ? new b3Vec3(0, -10, 0) : b3Vec3_zero);
                    body.enableSleep = false;
                    shape.baseMaterial.friction = 0;
                    for (int i = 0; i < stackCount; ++i) {
                        body.position.y = 0.5f + i;
                        add(body, shape, true, 0.5f, 0.5f, 0.5f);
                    }
                    body.position.y = 0.5f + stackCount + 0.5f * 5.0f * (1.0f / 60);
                    body.linearVelocity.y = -5;
                    shape.baseMaterial.restitution = restitution;
                    shape.enableHitEvents = true;
                    add(body, shape, true, 0.5f, 0.5f, 0.5f);
                    break;
                case PROPAGATION:
                    body.enableSleep = false;
                    for (int column = 0; column < 3; ++column) {
                        body.position.x = 4.0f * (column - 1);
                        shape.baseMaterial.restitution = 0;
                        for (int k = 0; k < column; ++k) {
                            body.position.y = 0.5f + k;
                            add(body, shape, false, 0.5f, 0.5f, 0.5f);
                        }
                        body.position.y = 0.5f + column + 5;
                        shape.baseMaterial.restitution = restitution;
                        add(body, shape, true, 0.5f, 0.5f, 0.5f);
                    }
                    break;
                case BOX:
                    body.position.y = 0.25f + 0.5f * 5.0f * (1.0f / 60);
                    body.linearVelocity.y = -5;
                    body.angularVelocity.z = spin;
                    body.enableSleep = false;
                    shape.baseMaterial.friction = 0;
                    shape.baseMaterial.restitution = restitution;
                    shape.enableHitEvents = true;
                    add(body, shape, false, 1, 0.25f, 1);
                    break;
                case ROTATED_BOX:
                    body.safetyFactor = safety;
                    shape.baseMaterial.friction = friction;
                    shape.baseMaterial.restitution = restitution;
                    shape.filter.groupIndex = -1;
                    float angleStep = 0.5f * B3_PI / 12;
                    float positionX = -11;
                    for (int i = 0; i < 12; ++i) {
                        body.position = new b3Pos(positionX, 10, 0);
                        body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, i * angleStep);
                        add(body, shape, false, 0.5f, 0.5f, 0.5f);
                        positionX += 2;
                    }
                    break;
                case TWO_BOX:
                    shape.baseMaterial.restitution = 0.9f;
                    body.position.y = 0.5f;
                    add(body, shape, false, 0.5f, 0.5f, 0.5f);
                    body.position.x += 0.1f;
                    body.position.y = 6;
                    add(body, shape, false, 0.5f, 0.5f, 0.5f);
                    break;
                case SPHERE:
                    float sphereX = -9;
                    for (int i = 0; i < 10; ++i) {
                        body.name = String.format(Locale.ROOT, "%.2f", shape.baseMaterial.restitution);
                        body.position = new b3Pos(sphereX, 1, 0);
                        add(body, shape, true, 0.5f, 0.5f, 0.5f);
                        body.position.y = 4;
                        add(body, shape, true, 0.5f, 0.5f, 0.5f);
                        shape.baseMaterial.restitution += 1.0f / 9;
                        sphereX += 2;
                    }
                    break;
                case BOUNCE_IMPULSE:
                    body.position.y = 0.5f + height;
                    body.enableSleep = false;
                    shape.baseMaterial.friction = 0;
                    shape.baseMaterial.restitution = restitution;
                    shape.enableHitEvents = true;
                    add(body, shape, true, 0.5f, 0.5f, 0.5f);
                    break;
                default:
                    throw new AssertionError(kind);
            }
            b3BodyId last = bodies.get(bodies.size() - 1);
            focus.index1 = last.index1;
            focus.world0 = last.world0;
            focus.generation = last.generation;
            maxY = (float) b3Body_GetPosition(focus).y;
            startEnergy = energy();
            peakEnergy = startEnergy;
        }

        void add(b3BodyDef body, b3ShapeDef shape, boolean sphere, float x, float y, float z) {
            b3BodyId id = b3CreateBody(world, body);
            bodies.add(id);
            if (sphere) {
                b3CreateSphereShape(id, shape, new b3Sphere(b3Vec3_zero, x));
            } else {
                b3CreateHullShape(id, shape, b3MakeBoxHull(x, y, z).base);
            }
        }

        List<SampleControl> controls() {
            List<SampleControl> controls = new ArrayList<>();
            if (kind == Kind.VARYING) {
                controls.add(SampleControl.choice("shape", "Shape",
                        new String[] { "Sphere", "Box" }, () -> shapeType, (int value) -> {
                            shapeType = value;
                            reset();
                        }));
            }
            if (kind == Kind.SPHERE_STACK) {
                controls.add(SampleControl.choice("stack", "Stack", new String[] { "1", "2", "3", "4", "5" },
                        () -> stackCount - 1, (int value) -> {
                            stackCount = value + 1;
                            reset();
                        }));
                controls.add(SampleControl.toggle("gravity", "Gravity", () -> gravity,
                        (Boolean value) -> {
                            gravity = value;
                            reset();
                        }));
            }
            if (kind == Kind.SPHERE_STACK || kind == Kind.PROPAGATION || kind == Kind.BOX
                    || kind == Kind.ROTATED_BOX || kind == Kind.BOUNCE_IMPULSE) {
                controls.add(SampleControl.decimal("restitution", "Restitution", () -> restitution,
                        (Float value) -> {
                            restitution = value;
                            reset();
                        }, 0, 1, 0.05f, 2));
            }
            if (kind == Kind.BOX) {
                controls.add(SampleControl.decimal("spin", "Spin", () -> spin,
                        (Float value) -> {
                            spin = value;
                            reset();
                        }, -20, 20, 1, 1));
            }
            if (kind == Kind.ROTATED_BOX) {
                controls.add(SampleControl.decimal("friction", "Friction", () -> friction,
                        (Float value) -> {
                            friction = value;
                            reset();
                        }, 0, 1, 0.05f, 2));
                controls.add(SampleControl.decimal("safety-factor", "Safety Factor", () -> safety,
                        (Float value) -> {
                            safety = value;
                            reset();
                        }, 0.01f, 1, 0.05f, 2));
            }
            if (kind == Kind.BOUNCE_IMPULSE) {
                controls.add(SampleControl.decimal("height", "Height", () -> height,
                        (Float value) -> {
                            height = value;
                            reset();
                        }, 0.5f, 50, 0.5f, 1));
            }
            controls.add(SampleControl.action("reset", "Reset", this::reset));
            return controls;
        }

        float energy() {
            float value = 0;
            b3Vec3 g = b3World_GetGravity(world);
            for (b3BodyId body : bodies) {
                b3MassData mass = b3Body_GetMassData(body);
                b3Vec3 v = b3Body_GetLinearVelocity(body);
                b3Vec3 w = b3InvRotateVector(b3Body_GetRotation(body), b3Body_GetAngularVelocity(body));
                b3Pos p = b3Body_GetWorldCenterOfMass(body);
                value += 0.5f * mass.mass * b3Dot(v, v)
                        + 0.5f * b3Dot(w, b3MulMV(mass.inertia, w))
                        - mass.mass * (g.x * p.x + g.y * p.y + g.z * p.z);
            }
            return value;
        }

        void measure() {
            float y = (float) b3Body_GetPosition(focus).y;
            maxY = b3World_GetContactEvents(world).hitCount == 1 ? y : b3MaxFloat(maxY, y);
            peakEnergy = b3MaxFloat(peakEnergy, energy());
        }

        void draw(SampleOverlay.Sink sink) {
            sink.text(new b3Pos(0, 2, 0), String.format(Locale.ROOT,
                    "max Y %.3f, energy %.3f / start %.3f, peak %.3f", maxY, energy(), startEnergy,
                    peakEnergy), b3_colorWhite);
        }
    }
}
