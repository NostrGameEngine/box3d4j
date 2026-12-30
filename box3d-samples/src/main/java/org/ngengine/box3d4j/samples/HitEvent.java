package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ContactEvents;
import org.ngengine.box3d4j.b3ContactHitEvent;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct articulated-chain setup and contact-hit collection port of Events / Hit.
 */
public final class HitEvent {
    private static final int MAX_EVENTS = 32;

    private HitEvent() {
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

        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3MeshData grid = b3CreateGridMesh(20, 20, 8.0f, 6, true);
        b3SurfaceMaterial[] materials = new b3SurfaceMaterial[6];
        for (int i = 0; i < materials.length; ++i) {
            materials[i] = b3DefaultSurfaceMaterial();
            materials[i].userMaterialId = i + 1L;
        }
        b3ShapeDef groundShape = b3DefaultShapeDef();
        groundShape.materials = materials;
        groundShape.materialCount = materials.length;
        b3CreateMeshShape(ground, groundShape, grid, b3Vec3_one);
        b3DestroyMesh(grid);

        b3WeldJointDef jointDef = b3DefaultWeldJointDef();
        jointDef.angularHertz = 10.0f;
        jointDef.angularDampingRatio = 2.0f;
        float radius = 0.75f;
        float y = radius;
        float length = 1.5f;
        float offset = 0.05f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableHitEvents = true;
        shapeDef.baseMaterial.rollingResistance = 0.2f;
        shapeDef.baseMaterial.userMaterialId = 42;
        shapeDef.updateBodyMass = false;
        b3Pos origin = new b3Pos();
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = origin;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3BodyId focus = body;
        float velocityScale = 0.5f;

        for (int i = 0; i < 22; ++i) {
            b3Capsule capsule = new b3Capsule(new b3Vec3(offset, y, 0.0f),
                    new b3Vec3(0.0f, y + length, -offset), radius);
            b3CreateCapsuleShape(body, shapeDef, capsule);
            if ((i + 1) % 3 == 0 || i == 21) {
                b3Body_ApplyMassFromShapes(body);
                b3Pos center = b3Body_GetWorldCenterOfMass(body);
                b3Vec3 omega = new b3Vec3(0.0f, 0.0f, -velocityScale);
                b3Vec3 velocity = b3Cross(omega, b3SubPos(center, origin));
                b3Body_SetAngularVelocity(body, omega);
                b3Body_SetLinearVelocity(body, velocity);
                if (i < 21) {
                    b3BodyId previous = body;
                    body = b3CreateBody(world, bodyDef);
                    jointDef.base.bodyIdA = previous;
                    jointDef.base.bodyIdB = body;
                    jointDef.base.localFrameA.p = new b3Vec3(0.0f, y + length + radius, 0.0f);
                    jointDef.base.localFrameB.p = new b3Vec3(0.0f, y + length + radius, 0.0f);
                    b3CreateWeldJoint(world, jointDef);
                    velocityScale *= 0.75f;
                }
            }
            y += length + 2.0f * radius;
            radius = 0.95f * radius;
            offset = -offset;
        }

        b3ContactHitEvent[] retainedEvents = new b3ContactHitEvent[MAX_EVENTS];
        int[] eventCount = { 0 };
        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3ContactEvents events = b3World_GetContactEvents(world);
            int count = Math.min(events.hitCount, MAX_EVENTS - eventCount[0]);
            for (int i = 0; i < count; ++i) {
                b3ContactHitEvent source = events.hitEvents[i];
                b3ContactHitEvent retained = new b3ContactHitEvent();
                retained.point = source.point.copy();
                retained.normal = source.normal.copy();
                retained.approachSpeed = source.approachSpeed;
                retained.userMaterialIdA = source.userMaterialIdA;
                retained.userMaterialIdB = source.userMaterialIdB;
                retainedEvents[eventCount[0]++] = retained;
            }
        };
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            b3Pos axes = new b3Pos(0.0f, 0.1f, 0.0f);
            sink.line(axes, b3OffsetPos(axes, new b3Vec3(4.0f, 0.0f, 0.0f)), b3_colorRed);
            sink.line(axes, b3OffsetPos(axes, new b3Vec3(0.0f, 4.0f, 0.0f)), b3_colorGreen);
            sink.line(axes, b3OffsetPos(axes, new b3Vec3(0.0f, 0.0f, 4.0f)), b3_colorBlue);
            for (int i = 0; i < eventCount[0]; ++i) {
                b3ContactHitEvent event = retainedEvents[i];
                b3Pos end = b3OffsetPos(event.point,
                        b3MulSV(-event.approachSpeed, event.normal));
                sink.point(event.point, 10.0f, b3_colorYellow);
                sink.line(event.point, end, b3_colorYellow);
                sink.text(event.point, String.format(Locale.ROOT, "%.1f, %d",
                        event.approachSpeed, event.userMaterialIdA), b3_colorWhite);
            }
        };
        return new SampleScene("hit-event", world, focus, null, afterStep,
                java.util.List.of(), true, null, overlay);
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
