// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Compares lateral drift and vertical vibration along different grid diagonals.
 */
final class GhostDiagonalRoll extends GhostRun {
    private boolean wave = true;
    private float amplitude = 0.1f;
    private float wavelength = 6;
    private float headingDegrees = 45;
    private b3Vec3 d;
    private b3Vec3 origin;
    private Run run;
    private float sum;
    private float distance;
    private String last = "";

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostDiagonalRoll(hooks).scene("ghost-diagonal-roll");
    }

    private GhostDiagonalRoll(WorldDebugHooks hooks) {
        super(hooks);
        speed = 5;
        cellSize = 0.25f;
        diagonal = 1;
        probe = SPHERE;
        build();
        launch();
        controls.add(SampleControl.toggle("wave", "Wave", () -> wave, (Boolean value) -> {
            wave = value;
            build();
            launch();
        }));
        controls.add(SampleControl.decimal("amplitude", "Amplitude", () -> amplitude, (Float value) -> {
            amplitude = value;
            build();
            launch();
        }, 0.0f, 0.5f, 0.01f, 2));
        controls.add(SampleControl.decimal("wavelength", "Wavelength", () -> wavelength, (Float value) -> {
            wavelength = value;
            build();
            launch();
        }, 1.0f, 10.0f, 0.1f, 2));
        controls.add(SampleControl.decimal("cellSize", "Cell Size", () -> (float) cellSize, (Float value) -> {
            cellSize = value;
            build();
            launch();
        }, 0.2f, 1.0f, 0.01f, 2));
        controls.add(SampleControl.choice("diagonal", "Diagonals",
                new String[] {"Along +x+z", "Along +x-z", "Alternate"}, () -> diagonal, (int value) -> {
                    diagonal = value;
                    build();
                    launch();
                }));
        controls.add(SampleControl.choice("probe", "Probe",
                new String[] {"Box", "Cylinder", "Sphere", "Capsule"}, () -> probe, (int value) -> {
                    probe = value;
                    launch();
                }));
        controls.add(SampleControl.decimal("speed", "Speed", () -> (float) speed, (Float value) -> {
            speed = value;
            launch();
        }, 0.5f, 15.0f, 0.1f, 2));
        controls.add(
                SampleControl.decimal("headingDegrees", "Heading", () -> headingDegrees, (Float value) -> {
                    headingDegrees = value;
                    launch();
                }, 0.0f, 45.0f, 1, 2));
        controls.add(SampleControl.decimal("offset", "Offset", () -> (float) offset, (Float value) -> {
            offset = value;
            launch();
        }, 0.0f, 0.5f, 0.01f, 2));
        controls.add(SampleControl.action("launch", "Launch", this::launch));
        diagnostics();
    }

    private float height(float x, float z) {
        return wave ? amplitude * (float) Math.sin(2 * B3_PI * (x + z) / ((float) Math.sqrt(2) * wavelength))
                    : 0;
    }

    private void build() {
        int n = Math.max(1, (int) (20 / cellSize + 0.5f));
        float[] a = samples(-20, 20, 2 * n);
        grid(a, a, (int i, int j) -> height(a[i], a[j]), diagonal);
    }

    private void launch() {
        d = direction(headingDegrees * B3_DEG_TO_RAD);
        origin = origin(25, d);
        origin.y = height(origin.x, origin.z) + radius(probe) + 0.01f;
        launch(origin, d);
        lastHeight = origin.y;
        run = start();
        sum = 0;
        distance = 0;
    }

    @Override
    void after(float dt) {
        run.ghosts += countGhosts(probeId, center);
        b3Vec3 p = b3ToVec3(b3Body_GetWorldCenter(probeId));
        float v = verticalSpeed(p.y, dt);
        if (++runSteps > 10) {
            sum += v * v;
        }
        distance = b3Dot(b3Sub(p, origin), d);
        if (distance > 50 || Math.abs(p.x) > 19.5f || Math.abs(p.z) > 19.5f || p.y < -3 || runSteps > 1800) {
            finish(run);
            b3Vec3 side = new b3Vec3(-d.z, 0, d.x);
            b3Vec3 velocity = b3Body_GetLinearVelocity(probeId);
            float drift = (float) Math.atan2(b3Dot(velocity, side), b3Dot(velocity, d)) / B3_DEG_TO_RAD;
            last = "Loss " + run.loss + "%  drift " + drift + " deg  lateral " + b3Dot(b3Sub(p, origin), side)
                    + " m  RMS " + Math.sqrt(sum / Math.max(1, runSteps - 10));
            runCount++;
            launch();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        super.draw(sink);
        sink.text(new b3Pos(0, 2, 0), distance + " m  " + last, b3_colorWhite);
    }
}
