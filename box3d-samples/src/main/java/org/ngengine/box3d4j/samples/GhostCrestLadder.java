// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Tracks the speed and energy lost at each of nine successively steeper crests.
 */
final class GhostCrestLadder extends GhostRun {
    private static final float[] ANGLES = {1, 2, 3, 4, 5, 6, 8, 12, 20};
    private final float[] starts = new float[ANGLES.length];
    private final Run[] runs = new Run[ANGLES.length];
    private final float[] expected = new float[ANGLES.length];
    private int window;
    private float length;

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostCrestLadder(hooks).scene("ghost-crest-ladder");
    }

    private GhostCrestLadder(WorldDebugHooks hooks) {
        super(hooks);
        speed = 4;
        cellSize = 0.25f;
        diagonal = 2;
        build();
        launch();
        controls.add(SampleControl.choice("probe", "Probe",
                new String[] {"Box", "Cylinder", "Sphere", "Capsule"}, () -> probe, (int value) -> {
                    probe = value;
                    launch();
                }));
        controls.add(SampleControl.decimal("speed", "Speed", () -> (float) speed, (Float value) -> {
            speed = value;
            launch();
        }, 0.5f, 15.0f, 0.1f, 2));
        controls.add(SampleControl.decimal("yaw", "Yaw", () -> (float) yaw, (Float value) -> {
            yaw = value;
            launch();
        }, 0.0f, 45.0f, 1, 2));
        controls.add(SampleControl.decimal("cellSize", "Cell Size", () -> (float) cellSize, (Float value) -> {
            cellSize = value;
            build();
            launch();
        }, 0.1f, 1.0f, 0.01f, 2));
        controls.add(SampleControl.choice("diagonal", "Diagonals",
                new String[] {"Along +x+z", "Along +x-z", "Alternate"}, () -> diagonal, (int value) -> {
                    diagonal = value;
                    build();
                    launch();
                }));
        controls.add(SampleControl.action("launch", "Launch", this::launch));
        diagnostics();
    }

    private void build() {
        List<b3Vec2> corners = new ArrayList<>();
        corners.add(new b3Vec2());
        float x = 5;
        for (int i = 0; i < ANGLES.length; i++) {
            starts[i] = x;
            corners.add(new b3Vec2(x, 0));
            corners.add(new b3Vec2(x + 1.5f, 1.5f * (float) Math.tan(0.5f * ANGLES[i] * B3_DEG_TO_RAD)));
            corners.add(new b3Vec2(x + 3, 0));
            x += 5.5f;
        }
        length = x + 5;
        corners.add(new b3Vec2(length, 0));
        List<b3Vec2> points = new ArrayList<>();
        for (int i = 1; i < corners.size(); i++) {
            b3Vec2 a = corners.get(i - 1);
            b3Vec2 b = corners.get(i);
            int count = Math.max(1, (int) Math.ceil((b.x - a.x) / cellSize - 0.001f));
            for (int j = 0; j < count; j++) {
                float t = (float) j / count;
                points.add(new b3Vec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)));
            }
        }
        points.add(new b3Vec2(length, 0));
        float[] xs = new float[points.size()];
        for (int i = 0; i < xs.length; i++) {
            xs[i] = points.get(i).x;
        }
        grid(xs, samples(-2, 2, (int) Math.ceil(4 / cellSize - 0.001f)),
                (int i, int j) -> points.get(i).y, diagonal);
        Arrays.fill(runs, null);
    }

    private void launch() {
        lastHeight = radius(probe) + 0.01f;
        launch(new b3Vec3(2, lastHeight, 0), b3Vec3_axisX);
        window = -1;
    }

    @Override
    void after(float dt) {
        int hits = countGhosts(probeId, center);
        b3Pos p = b3Body_GetWorldCenter(probeId);
        float vy = verticalSpeed((float) p.y, dt);
        int next = -1;
        for (int i = 0; i < starts.length; i++) {
            if (p.x >= starts[i] && p.x < starts[i] + 5.5f) {
                next = i;
                break;
            }
        }
        if (window != next) {
            if (window >= 0) {
                finish(runs[window]);
            }
            if (next >= 0) {
                runs[next] = start();
                expected[next] = b3Length(b3Body_GetLinearVelocity(probeId))
                        * (float) Math.sin(0.5f * ANGLES[next] * B3_DEG_TO_RAD);
            }
            window = next;
        }
        if (window >= 0) {
            Run run = runs[window];
            run.ghosts += hits;
            run.peak = Math.max(run.peak, vy);
        }
        if (p.x > length - 3 || p.y < -2 || ++runSteps > 1800) {
            if (window >= 0) {
                finish(runs[window]);
            }
            runCount++;
            launch();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        super.draw(sink);
        for (int i = 0; i < runs.length; i++) {
            Run r = runs[i];
            String label = ANGLES[i] + " deg";
            if (r != null) {
                label += "  ghosts " + r.ghosts + "  loss " + r.loss + "%  peak " + r.peak + " / "
                        + expected[i];
            }
            sink.text(new b3Pos(starts[i] + 1.5f, 0.9f, 2), label, b3_colorWhite);
        }
    }
}
