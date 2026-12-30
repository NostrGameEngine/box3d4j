package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Bullet vs Stack from {@code sample_continuous.cpp}.
 */
public final class BulletVersusStack {
    private BulletVersusStack() {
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
        addGround(world, 50.0f);

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3Transform wallTransform = new b3Transform(new b3Vec3(-1.0f, 5.0f, 0.0f), b3Quat_identity);
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeTransformedBoxHull(0.1f, 5.0f, 10.0f, wallTransform).base);

        b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int row = 0; row < 10; ++row) {
            bodyDef.position = new b3Pos(0.0f, 0.5f + 1.1f * row, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box);
            if (row == 9) {
                copyId(focus, body);
            }
        }

        State state = new State();
        SampleControl launch = SampleControl.action("launch", "Launch", () -> launch(world, state, focus));
        return new SampleScene("bullet-vs-stack", world, focus, null, List.of(launch));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void launch(b3WorldId world, State state, b3BodyId focus) {
        if (b3Body_IsValid(state.bullet)) {
            b3DestroyBody(state.bullet);
        }
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.isBullet = true;
        bodyDef.position = new b3Pos(20.5f, 5.5f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(-500.0f, 0.0f, 0.0f);
        state.bullet = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density *= 10.0f;
        b3CreateSphereShape(state.bullet, shapeDef, new b3Sphere(b3Vec3_zero, 0.25f));
        copyId(focus, state.bullet);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static final class State {
        b3BodyId bullet = new b3BodyId();
    }
}
