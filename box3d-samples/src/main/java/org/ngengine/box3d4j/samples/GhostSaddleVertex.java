// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetClosestPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Drops a body on a mixed convex and concave vertex and checks support against the entire fan.
 */
final class GhostSaddleVertex extends GhostFan {
    private static final int[] SPOKES = {4, 6, 8, 12};
    private int spokeIndex = 1;
    private float gullyDegrees = 12;
    private float dropHeight = 1;
    private float minHeight;
    private boolean upright;
    private boolean showCone = true;
    private final List<b3Vec3> cone = new ArrayList<>();
    private int held;
    private int fell;
    private int rolled;
    private int near;
    private int unsupported;
    private float deepest;
    private String last = "";

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostSaddleVertex(hooks).scene("ghost-saddle-vertex");
    }

    private GhostSaddleVertex(WorldDebugHooks hooks) {
        super(hooks);
        slopeDegrees = 20;
        probe = SPHERE;
        build();
        launch();
        controls.add(SampleControl.choice(
                "spokeIndex", "Spokes", new String[] {"4", "6", "8", "12"}, () -> spokeIndex, (int value) -> {
                    spokeIndex = value;
                    build();
                    launch();
                }));
        controls.add(
                SampleControl.decimal("slopeDegrees", "Slope", () -> (float) slopeDegrees, (Float value) -> {
                    slopeDegrees = value;
                    build();
                    launch();
                }, 5.0f, 30.0f, 1, 2));
        controls.add(SampleControl.decimal("gullyDegrees", "Gully", () -> gullyDegrees, (Float value) -> {
            gullyDegrees = value;
            build();
            launch();
        }, 0.0f, 40.0f, 1, 2));
        controls.add(SampleControl.decimal("jitter", "Jitter", () -> (float) jitter, (Float value) -> {
            jitter = value;
            build();
            launch();
        }, 0.0f, 0.45f, 0.01f, 2));
        controls.add(SampleControl.choice("probe", "Probe",
                new String[] {"Box", "Cylinder", "Sphere", "Capsule"}, () -> probe, (int value) -> {
                    probe = value;
                    launch();
                }));
        controls.add(SampleControl.toggle("upright", "Upright", () -> upright, (Boolean value) -> {
            upright = value;
            launch();
        }));
        controls.add(SampleControl.decimal("dropHeight", "Drop Height", () -> dropHeight, (Float value) -> {
            dropHeight = value;
            launch();
        }, 0.0f, 2.0f, 0.01f, 2));
        controls.add(SampleControl.decimal("offset", "Offset", () -> (float) offset, (Float value) -> {
            offset = value;
            launch();
        }, 0.0f, 0.5f, 0.01f, 2));
        controls.add(SampleControl.decimal("yaw", "Yaw", () -> (float) yaw, (Float value) -> {
            yaw = value;
            launch();
        }, 0.0f, 45.0f, 1, 2));
        controls.add(SampleControl.action("launch", "Launch", this::launch));
        controls.add(SampleControl.toggle(
                "showCone", "Show cone", () -> showCone, (Boolean value) -> showCone = value));
        diagnostics();
    }

    @Override
    float height(float r, float angle, int i) {
        float top = 1.5f * (float) Math.tan((slopeDegrees + gullyDegrees) * B3_DEG_TO_RAD);
        float slope = (i & 1) != 0 ? -(slopeDegrees + gullyDegrees) : gullyDegrees - slopeDegrees;
        return top + r * (float) Math.tan(slope * B3_DEG_TO_RAD);
    }

    private void build() {
        fan(SPOKES[spokeIndex], 1, 1.5f);
        minHeight = hub.y;
        for (b3Vec3 p : ring) {
            minHeight = Math.min(minHeight, p.y);
        }
        cone.clear();
        float golden = B3_PI * (3 - (float) Math.sqrt(5));
        for (int i = 0; i < 3000; i++) {
            float y = 1 - 2 * (i + 0.5f) / 3000;
            b3Vec3 d = b3MulSV((float) Math.sqrt(Math.max(0, 1 - y * y)), direction(golden * i));
            d.y = y;
            if (admits(d)) {
                cone.add(d);
            }
        }
    }

    @Override
    void clear() {
        super.clear();
        held = 0;
        fell = 0;
        rolled = 0;
        last = "";
    }

    private boolean admits(b3Vec3 direction) {
        for (b3Vec3 p : ring) {
            if (b3Dot(direction, b3Normalize(b3Sub(p, hub))) > 0.0175f) {
                return false;
            }
        }
        return true;
    }

    private boolean edgesAdmit(b3Vec3 d, int i) {
        int n = ring.length;
        b3Vec3 a = b3Normalize(b3Sub(ring[i], hub));
        b3Vec3 b = b3Normalize(b3Sub(ring[(i + 1) % n], hub));
        return b3Dot(d, inward(hub, a, ring[(i + n - 1) % n])) <= 0.0175f
                && b3Dot(d, inward(hub, b, ring[(i + 2) % n])) <= 0.0175f;
    }

    private void launch() {
        b3Vec3 start = b3Add(hub, new b3Vec3(offset, 0.5f + dropHeight, 0));
        launch(start, b3Vec3_axisX);
        if (upright) {
            b3Quat tilt = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI);
            b3Body_SetTransform(probeId, new b3Pos(start), b3MulQuat(tilt, b3Body_GetRotation(probeId)));
        }
        near = 0;
        unsupported = 0;
        deepest = 0;
    }

    private boolean supported() {
        b3ContactData[] contacts = new b3ContactData[Math.max(1, b3Body_GetContactCapacity(probeId))];
        int count = b3Body_GetContactData(probeId, contacts, contacts.length);
        for (int i = 0; i < count; i++) {
            for (int j = 0; j < contacts[i].manifoldCount; j++) {
                b3Manifold m = contacts[i].manifolds[j];
                for (int k = 0; k < m.pointCount; k++) {
                    if (m.points[k].totalNormalImpulse > 0) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    @Override
    void after(float dt) {
        b3Vec3 p = b3ToVec3(b3Body_GetWorldCenter(probeId));
        float distance = b3Body_GetClosestPoint(probeId, new b3Vec3(), hub);
        float gap = distance - (roller(probe) ? radius(probe) : 0);
        if (gap <= 0.02f) {
            near++;
            if (!supported()) {
                unsupported++;
            }
            if (distance > 0) {
                deepest = Math.max(deepest, -gap);
            }
        }
        runSteps++;
        float r = (float) Math.sqrt(p.x * p.x + p.z * p.z);
        if (r < 0.6f && p.y < hub.y - 0.5f) {
            fell++;
        } else if (r > 1.8f || p.y < minHeight - 1) {
            rolled++;
        } else if (runSteps >= 240) {
            held++;
        } else {
            return;
        }
        last = "Near " + near + "  unsupported " + unsupported + "  depth " + deepest;
        launch();
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        b3Vec3 closest = new b3Vec3();
        float distance = b3Body_GetClosestPoint(probeId, closest, hub);
        b3Vec3 d = distance > 0 ? b3Normalize(b3Sub(closest, hub)) : b3Vec3_axisY;
        if (showCone) {
            for (b3Vec3 p : cone) {
                sink.point(new b3Pos(b3MulAdd(hub, 0.7f, p)), 2, b3_colorDodgerBlue);
            }
        }
        for (int i = 0; i < ring.length; i++) {
            b3Vec3 p = b3MulSV(1f / 3, b3Add(hub, b3Add(ring[i], ring[(i + 1) % ring.length])));
            sink.point(new b3Pos(p), 4, edgesAdmit(d, i) ? b3_colorGreen : b3_colorRed);
        }
        sink.line(new b3Pos(hub), new b3Pos(b3Add(hub, d)), admits(d) ? b3_colorGreen : b3_colorRed);
        sink.text(new b3Pos(0, 2, 0),
                "Held " + held + "  fell through " + fell + "  rolled off " + rolled + "  " + last,
                b3_colorWhite);
    }
}
