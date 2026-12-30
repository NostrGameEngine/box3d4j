// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import java.util.Arrays;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Runs a probe through the center of a peak, pit or saddle from eight headings.
 */
final class GhostHubPeak extends GhostFan {
    private static final int[] FANS = {6, 12, 24, 48};
    private int fanIndex = 1;
    private int hubShape;
    private int heading;
    private b3Vec3 d;
    private b3Vec3 origin;
    private Run run;
    private final Run[] results = new Run[8];

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostHubPeak(hooks).scene("ghost-hub-peak");
    }

    private GhostHubPeak(WorldDebugHooks hooks) {
        super(hooks);
        speed = 5;
        slopeDegrees = 10;
        jitter = 0.3f;
        build();
        launch();
        controls.add(SampleControl.choice(
                "hubShape", "Hub", new String[] {"Peak", "Pit", "Saddle"}, () -> hubShape, (int value) -> {
                    hubShape = value;
                    build();
                    heading = 0;
                    launch();
                }));
        controls.add(SampleControl.choice(
                "fanIndex", "Fan", new String[] {"6", "12", "24", "48"}, () -> fanIndex, (int value) -> {
                    fanIndex = value;
                    build();
                    heading = 0;
                    launch();
                }));
        controls.add(
                SampleControl.decimal("slopeDegrees", "Slope", () -> (float) slopeDegrees, (Float value) -> {
                    slopeDegrees = value;
                    build();
                    heading = 0;
                    launch();
                }, 1.0f, 20.0f, 1, 2));
        controls.add(SampleControl.decimal("jitter", "Jitter", () -> (float) jitter, (Float value) -> {
            jitter = value;
            build();
            heading = 0;
            launch();
        }, 0.0f, 0.45f, 0.01f, 2));
        controls.add(SampleControl.choice("probe", "Probe",
                new String[] {"Box", "Cylinder", "Sphere", "Capsule"}, () -> probe, (int value) -> {
                    probe = value;
                    heading = 0;
                    launch();
                }));
        controls.add(SampleControl.decimal("speed", "Speed", () -> (float) speed, (Float value) -> {
            speed = value;
            heading = 0;
            launch();
        }, 0.5f, 15.0f, 0.1f, 2));
        controls.add(SampleControl.decimal("yaw", "Yaw", () -> (float) yaw, (Float value) -> {
            yaw = value;
            heading = 0;
            launch();
        }, 0.0f, 45.0f, 1, 2));
        controls.add(SampleControl.decimal("offset", "Offset", () -> (float) offset, (Float value) -> {
            offset = value;
            heading = 0;
            launch();
        }, 0.0f, 0.5f, 0.01f, 2));
        controls.add(SampleControl.action("launch", "Launch", () -> {
            heading = 0;
            launch();
        }));
        diagnostics();
    }

    @Override
    float height(float r, float angle, int i) {
        if (r >= 3) {
            return 0;
        }
        float slope = (float) Math.tan(slopeDegrees * B3_DEG_TO_RAD);
        if (hubShape == 2) {
            return slope * r * (1 - r / 3) * (float) Math.cos(3 * angle);
        }
        return (hubShape == 0 ? slope : -slope) * (3 - r);
    }

    private void build() {
        fan(FANS[fanIndex], 10, 1);
        Arrays.fill(results, null);
    }

    private void launch() {
        d = direction(heading * 2 * B3_PI / 8);
        origin = origin(6.5f, d);
        origin.y = radius(probe) + 0.01f;
        launch(origin, d);
        lastHeight = origin.y;
        run = start();
    }

    @Override
    void after(float dt) {
        run.ghosts += countGhosts(probeId, center);
        run.vertices += vertexGhosts;
        b3Vec3 p = b3ToVec3(b3Body_GetWorldCenter(probeId));
        run.peak = Math.max(run.peak, verticalSpeed(p.y, dt));
        if (b3Dot(b3Sub(p, origin), d) > 13 || p.y < -4 || p.x * p.x + p.z * p.z > 81 || ++runSteps > 900) {
            finish(run);
            results[heading] = run;
            runCount++;
            heading = (heading + 1) % 8;
            launch();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        super.draw(sink);
        for (int i = 0; i < 8; i++) {
            Run r = results[i];
            if (r != null) {
                sink.text(new b3Pos(b3MulSV(7, direction(i * B3_PI / 4))),
                        i * 45 + " deg  ghosts " + r.ghosts + "  vertex " + r.vertices + "  loss " + r.loss
                                + "%  peak " + r.peak,
                        b3_colorWhite);
            }
        }
    }
}
