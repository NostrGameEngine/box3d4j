package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * A submerged body rises through the water surface and settles at half displacement.
 */
public final class SingleBuoyancy {
    private final b3WorldId world;
    private final b3BodyId focus = new b3BodyId();
    private final b3Pos surface = new b3Pos();
    private b3ShapeId shape;
    private int choice;

    private SingleBuoyancy(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        world = b3CreateWorld(def);
        createBody(2);
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        SingleBuoyancy sample = new SingleBuoyancy(hooks);
        SampleControl control = SampleControl.choice("shape", "Shape",
                new String[]{"Sphere", "Capsule", "Box"}, () -> sample.choice, sample::createBody);
        return new SampleScene("single-buoyancy", sample.world, sample.focus, sample::beforeStep, null,
                List.of(control), true, null, SingleBuoyancy::drawWater);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int step = 0; step < steps; step++) {
                scene.step();
            }
            return scene.result();
        }
    }

    private void createBody(int type) {
        if (shape != null) {
            b3DestroyBody(focus);
        }
        choice = type;
        b3BodyDef def = b3DefaultBodyDef();
        def.position = new b3Pos(0, -1, 0);
        def.type = b3_dynamicBody;
        b3BodyId body = b3CreateBody(world, def);
        focus.index1 = body.index1;
        focus.world0 = body.world0;
        focus.generation = body.generation;

        b3ShapeDef material = b3DefaultShapeDef();
        material.density = 1.0f;
        if (type == 0) {
            shape = b3CreateSphereShape(body, material, new b3Sphere(new b3Vec3(), 0.5f));
        } else if (type == 1) {
            b3Capsule capsule = new b3Capsule(new b3Vec3(-0.5f, 0, 0), new b3Vec3(0.5f, 0, 0), 0.3f);
            shape = b3CreateCapsuleShape(body, material, capsule);
        } else {
            shape = b3CreateHullShape(body, material, b3MakeBoxHull(0.8f, 0.3f, 0.5f).base);
        }
    }

    private void beforeStep(float timeStep) {
        if (timeStep > 0) {
            b3Shape_ApplyBuoyancy(shape, b3Vec3_axisY, surface, 2.0f, b3Vec3_zero, 1.0f, 1.0f, false);
        }
    }

    private static void drawWater(SampleOverlay.Sink sink) {
        for (int i = -10; i <= 10; i++) {
            float offset = 0.5f * i;
            sink.line(new b3Pos(-5, 0, offset), new b3Pos(5, 0, offset), b3_colorDodgerBlue);
            sink.line(new b3Pos(offset, 0, -5), new b3Pos(offset, 0, 5), b3_colorDodgerBlue);
        }
    }
}
