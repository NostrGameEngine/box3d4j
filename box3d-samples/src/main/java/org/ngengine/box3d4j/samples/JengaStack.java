package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and interactive shape-choice port of Stacking / Jenga Stack.
 */
public final class JengaStack {
    private static final int SIZE = 40;

    private JengaStack() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 60.0f);

        int[] shapeChoice = { 1 };
        b3BodyId[] bodies = new b3BodyId[2 * SIZE];
        b3BodyId focus = new b3BodyId();
        Runnable rebuild = () -> createStack(world, bodies, focus, shapeChoice[0] == 0);
        rebuild.run();

        List<SampleControl> controls = List.of(
                SampleControl.choice("shape", "Shape", new String[] { "Capsule", "Hull" },
                        () -> shapeChoice[0], (int value) -> {
                            shapeChoice[0] = value;
                            rebuild.run();
                        }));
        return new SampleScene("jenga-stack", world, focus, null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void createStack(b3WorldId world, b3BodyId[] bodies, b3BodyId focus,
            boolean capsules) {
        for (int i = 0; i < bodies.length; ++i) {
            if (bodies[i] != null && b3Body_IsValid(bodies[i])) {
                b3DestroyBody(bodies[i]);
            }
            bodies[i] = null;
        }

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = capsules ? 0.1f : 0.01f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BoxHull box = b3MakeBoxHull(2.5f, 0.25f, 0.25f);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-2.5f, 0.0f, 0.0f),
                new b3Vec3(2.5f, 0.0f, 0.0f), 0.25f);

        int bodyIndex = 0;
        for (int i = 0; i < SIZE; ++i) {
            float alpha = (i & 1) == 1 ? 0.0f : 0.5f * B3_PI;
            float x = (i & 1) == 0 ? 1.75f : 0.0f;
            float z = (i & 1) == 0 ? 0.0f : 1.75f;

            bodyDef.position = new b3Pos(x, 0.5f * i + 0.25f, z);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, alpha);
            b3BodyId body1 = b3CreateBody(world, bodyDef);
            bodies[bodyIndex++] = body1;

            bodyDef.position = new b3Pos(-x, 0.5f * i + 0.25f, -z);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, alpha);
            b3BodyId body2 = b3CreateBody(world, bodyDef);
            bodies[bodyIndex++] = body2;

            if (capsules) {
                b3CreateCapsuleShape(body1, shapeDef, capsule);
                b3CreateCapsuleShape(body2, shapeDef, capsule);
            } else {
                b3CreateHullShape(body1, shapeDef, box.base);
                b3CreateHullShape(body2, shapeDef, box.base);
            }
        }
        copyId(focus, bodies[0]);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
