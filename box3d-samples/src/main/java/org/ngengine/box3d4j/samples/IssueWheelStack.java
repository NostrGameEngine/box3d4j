package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3World_SetContactTuning;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from current upstream Issues / GMod Wheel Stack.
 */
public final class IssueWheelStack {
    private IssueWheelStack() {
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
        SampleGround.create(world, 10);
        b3Vec3[] buffer = new b3Vec3[512];
        int count = 0;
        for (int[] span : WheelStackData.SPANS) {
            b3Vec3[] input = new b3Vec3[span[1]];
            System.arraycopy(WheelStackData.VERTICES, span[0], input, 0, span[1]);
            b3HullData hull = b3CreateHull(input, input.length, input.length);
            try {
                for (int i = 0; i < hull.vertexCount && count < buffer.length; ++i) {
                    buffer[count++] = hull.points[i];
                }
            } finally {
                b3DestroyHull(hull);
            }
        }
        b3HullData wheel = b3CreateHull(buffer, count, count);
        b3BodyId focus = new b3BodyId();
        try {
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.baseMaterial.friction = 0.6f;
            for (int i = 0; i < 30; ++i) {
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.name = "wheel";
                body.position = new b3Pos(0, 0.5f * 0.171f + 0.004f + i * (0.171f + 0.006f), 0);
                focus = b3CreateBody(world, body);
                b3CreateHullShape(focus, shape, wheel);
            }
        } finally {
            b3DestroyHull(wheel);
        }
        b3World_SetContactTuning(world, 240, 10, 3);
        return new SampleScene("issue-wheel-stack", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
