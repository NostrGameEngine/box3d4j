package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.junit.jupiter.api.Test;

final class MouseDragControllerTest {
    @Test
    void rayGrabCreatesARealConstraintAndMovesTheDynamicBody() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        MouseDragController controller = new MouseDragController();
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));

            assertTrue(controller.begin(world, new b3Pos(-5.0f, 0.0f, 0.0f),
                    new b3Vec3(10.0f, 0.0f, 0.0f), b3Vec3_axisX));
            assertTrue(controller.isDragging());
            controller.updateRay(new b3Pos(-5.0f, 2.0f, 0.0f),
                    new b3Vec3(10.0f, -2.0f, 0.0f));
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            double movedY = b3Body_GetPosition(body).y;
            assertTrue(movedY > 0.2f, "body y=" + movedY);

            controller.end();
            assertFalse(controller.isDragging());
        } finally {
            controller.end();
            b3DestroyWorld(world);
        }
    }
}
