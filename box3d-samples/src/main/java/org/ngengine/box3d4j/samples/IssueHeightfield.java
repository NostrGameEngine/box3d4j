package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from current upstream Issues / Heightfield.
 */
public final class IssueHeightfield {
    private IssueHeightfield() {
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
        b3HeightFieldData field = b3CreateGrid(100, 100, new b3Vec3(1, 1, 1), false);
        b3ShapeDef shape = b3DefaultShapeDef();
        b3BodyDef body = b3DefaultBodyDef();
        b3CreateHeightFieldShape(b3CreateBody(world, body), shape, field);
        b3HullData hull = b3CreateCylinder(20, 5, -10, 24);
        body.type = b3_dynamicBody;
        body.position = new b3Pos(50, 20, 50);
        body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, B3_PI / 4);
        b3BodyId focus = b3CreateBody(world, body);
        try {
            b3CreateHullShape(focus, shape, hull);
        } finally {
            b3DestroyHull(hull);
        }
        return new SampleScene("issue-heightfield", world, focus, null, null,
                List.of(), true, () -> b3DestroyHeightField(field));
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
