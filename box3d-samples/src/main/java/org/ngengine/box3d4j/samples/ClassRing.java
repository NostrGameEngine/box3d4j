package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from upstream Bodies / Class Ring.
 */
public final class ClassRing {
    private ClassRing() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);

        SampleGround.create(world, 100);
        b3BodyDef body = b3DefaultBodyDef();
        body.type = b3_dynamicBody;
        body.position = new b3Pos(0, 1, 0);
        body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 13.0f * B3_PI / 180.0f);
        body.allowFastRotation = true;
        body.enableContactRecycling = false;
        b3BodyId focus = b3CreateBody(world, body);
        b3ShapeDef shape = b3DefaultShapeDef();
        shape.density = 1;
        b3Vec3[] vertices = new b3Vec3[24];
        b3CosSin cs = b3ComputeCosSin(2.0f * B3_PI / 24);
        float x = 0.9f;
        float y = 0;
        for (int i = 0; i < 24; ++i) {
            vertices[i] = new b3Vec3(x, y, 0);
            float nextX = cs.cosine * x - cs.sine * y;
            float nextY = cs.sine * x + cs.cosine * y;
            x = nextX;
            y = nextY;
        }
        for (int i = 0; i < 24; ++i) {
            b3CreateCapsuleShape(focus, shape,
                    new b3Capsule(vertices[i], vertices[(i + 1) % 24], 0.1f));
        }
        shape.density = 2;
        b3CreateSphereShape(focus, shape, new b3Sphere(new b3Vec3(0, -0.65f, 0), 0.3f));
        b3Body_SetAngularVelocity(focus, b3RotateVector(body.rotation, new b3Vec3(0, 100, 0)));
        return new SampleScene("class-ring", world, focus);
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
