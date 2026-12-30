package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Contact_GetData;
import static org.ngengine.box3d4j.B3.b3Contact_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3_colorCrimson;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3ContactEvents;
import org.ngengine.box3d4j.b3ContactId;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3ManifoldPoint;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and retained-contact event port of Events / Persistent Contact.
 */
public final class PersistentContact {
    private PersistentContact() {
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
        b3MeshData mesh = b3CreateGridMesh(20, 20, 2.0f, 2, true);
        b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, b3Vec3_one);
        b3DestroyMesh(mesh);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-18.0f, 1.0f, 0.5f);
        bodyDef.linearVelocity = new b3Vec3(4.0f, 0.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 20.0f;
        shapeDef.enableContactEvents = true;
        shapeDef.baseMaterial.rollingResistance = 0.01f;
        b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));

        b3ContactId[] persistent = { null };
        b3ContactData[] contactData = { null };
        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3ContactEvents events = b3World_GetContactEvents(world);
            if (events.beginCount > 0) {
                persistent[0] = events.beginEvents[0].contactId;
            }
            for (int i = 0; i < events.endCount; ++i) {
                if (sameContact(persistent[0], events.endEvents[i].contactId)) {
                    persistent[0] = null;
                    break;
                }
            }
            if (persistent[0] != null && b3Contact_IsValid(persistent[0])) {
                contactData[0] = b3Contact_GetData(persistent[0]);
            } else {
                persistent[0] = null;
                contactData[0] = null;
            }
        };
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            b3ContactData data = contactData[0];
            if (data == null || !b3Shape_IsValid(data.shapeIdA)) {
                return;
            }
            b3Pos centerOfMass = b3Body_GetWorldCenterOfMass(b3Shape_GetBody(data.shapeIdA));
            for (int i = 0; i < data.manifoldCount; ++i) {
                b3Manifold manifold = data.manifolds[i];
                for (int j = 0; j < manifold.pointCount; ++j) {
                    b3ManifoldPoint point = manifold.points[j];
                    b3Pos p1 = b3OffsetPos(centerOfMass, point.anchorA);
                    b3Pos p2 = b3OffsetPos(p1,
                            b3MulSV(point.totalNormalImpulse, manifold.normal));
                    sink.line(p1, p2, b3_colorCrimson);
                    sink.point(p1, 6.0f, b3_colorCrimson);
                    sink.text(p1, String.format(Locale.ROOT, "%.2f",
                            point.totalNormalImpulse), b3_colorGray);
                }
            }
        };
        return new SampleScene("persistent-contact", world, body, null, afterStep,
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

    private static boolean sameContact(b3ContactId a, b3ContactId b) {
        return a != null && b != null && a.index1 == b.index1 && a.world0 == b.world0
                && a.generation == b.generation;
    }
}
