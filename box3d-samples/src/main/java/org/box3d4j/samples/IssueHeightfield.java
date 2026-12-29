package org.box3d4j.samples;

import org.box3d4j.*;
import java.util.List;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from current upstream Issues / Heightfield.
 */
public final class IssueHeightfield {
    private IssueHeightfield() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(def);
        b3WorldId world = b3CreateWorld(def);
        b3HeightFieldData field = b3CreateGrid(100, 100, new b3Vec3(1, 1, 1), false);
        b3ShapeDef shape = b3DefaultShapeDef();
        b3BodyDef body = b3DefaultBodyDef();
        b3CreateHeightFieldShape(b3CreateBody(world, body), shape, field);
        b3HullData hull = b3CreateCylinder(20, 5, -10, 24);
        body.type = b3_dynamicBody; body.position = new b3Pos(50, 20, 50);
        body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, B3_PI / 4);
        b3BodyId focus = b3CreateBody(world, body);
        try { b3CreateHullShape(focus, shape, hull); }
        finally { b3DestroyHull(hull); }
        return new SampleScene("issue-heightfield", world, focus, null, null,
            List.of(), true, () -> b3DestroyHeightField(field));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
