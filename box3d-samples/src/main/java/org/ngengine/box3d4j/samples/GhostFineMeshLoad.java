// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3World_GetProfile;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Loads a dense mesh with two large sliders or a pile of 4096 small boxes.
 */
final class GhostFineMeshLoad extends GhostSample {
    private static final int PILE_COUNT = 64;
    private static final float[] CELLS = {0.1f, 0.25f, 0.5f};
    private static final class LargeStats {
        int ghosts;
        int points;
        int manifolds;
        float peakSpeed;
    }

    private final LargeStats[] largeStats = {new LargeStats(), new LargeStats()};
    private final List<b3BodyId> bodies = new ArrayList<>();
    private b3BodyId wallsId = new b3BodyId();
    private b3Pos[] centers;
    private int mode;
    private int cellIndex;
    private int passSteps;
    private boolean countGhosts = true;
    private final float[] times = new float[60];
    private int frames;
    private float peak;

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostFineMeshLoad(hooks).scene("ghost-fine-mesh-load");
    }

    private GhostFineMeshLoad(WorldDebugHooks hooks) {
        super(hooks);
        speed = 3;
        build();
        controls.add(SampleControl.choice(
                "mode", "Mode", new String[] {"Large bodies", "Pile"}, () -> mode, (int value) -> {
                    mode = value;
                    build();
                }));
        controls.add(SampleControl.choice("cellIndex", "Cell Size", new String[] {"0.1", "0.25", "0.5"},
                () -> cellIndex, (int value) -> {
                    cellIndex = value;
                    build();
                }));
        controls.add(SampleControl.action("launch", "Launch", this::build));
        controls.add(SampleControl.decimal("speed", "Speed", () -> (float) speed, (Float value) -> {
            speed = value;
            if (mode == 0) {
                launchLarge();
            }
        }, 0, 10, 0.1f, 2));
        controls.add(SampleControl.toggle(
                "countGhosts", "Count ghosts", () -> countGhosts, (Boolean value) -> countGhosts = value));
        diagnostics();
    }

    private void destroyBodies() {
        for (b3BodyId id : bodies) {
            b3DestroyBody(id);
        }
        bodies.clear();
        if (wallsId.index1 != 0) {
            b3DestroyBody(wallsId);
            wallsId = new b3BodyId();
        }
    }

    private void build() {
        destroyBodies();
        if (mode == 0) {
            float size = CELLS[cellIndex];
            grid(samples(-16, 16, Math.round(32 / size)), samples(-10, 10, Math.round(20 / size)),
                    (int i, int j) -> 0, 2);
            launchLarge();
        } else {
            float[] a = samples(-10, 10, 80);
            float k = B3_PI / 2;
            grid(a, a, (int i, int j) -> 0.3f * (float) Math.sin(k * a[i]) * (float) Math.sin(k * a[j]), 2);
            createPile();
        }
        centers = new b3Pos[bodies.size()];
    }

    @Override
    void clear() {
        super.clear();
        frames = 0;
        peak = 0;
        for (LargeStats stats : largeStats) {
            stats.ghosts = 0;
        }
    }

    @Override
    void before(float dt) {
        for (int i = 0; i < bodies.size(); i++) {
            centers[i] = b3Body_GetWorldCenter(bodies.get(i));
        }
    }

    @Override
    void after(float dt) {
        float time = b3World_GetProfile(world).step;
        times[frames++ % times.length] = time;
        peak = Math.max(peak, time);
        if (countGhosts) {
            for (int i = 0; i < bodies.size(); i++) {
                int hits = countGhosts(bodies.get(i), centers[i]);
                if (mode == 0) {
                    largeStats[i].ghosts += hits;
                }
            }
        }
        if (mode == 0) {
            updateLarge();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        super.draw(sink);
        float total = 0;
        int n = Math.min(frames, times.length);
        for (int i = 0; i < n; i++) {
            total += times[i];
        }
        sink.text(new b3Pos(0, 2, 0), "Mean " + total / Math.max(1, n) + " ms  peak " + peak + " ms",
                b3_colorWhite);
        if (mode == 0) {
            for (int i = 0; i < 2; i++) {
                LargeStats s = largeStats[i];
                sink.text(b3Body_GetPosition(bodies.get(i)),
                        s.manifolds + " manifolds, " + s.points + " points, " + s.ghosts + " ghosts, peak "
                                + s.peakSpeed,
                        b3_colorWhite);
            }
        }
    }

    private void launchLarge() {
        destroyBodies();

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.linearVelocity = new b3Vec3(speed, 0.0f, 0.0f);
        bodyDef.enableSleep = false;

        // Recycling would skip the collision under test on some steps and make the step time bimodal
        bodyDef.enableContactRecycling = false;

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.0f;

        // A 4 m box over about 3200 triangles at the finest cells
        bodyDef.position = new b3Pos(-13.0f, 0.5f, -5.0f);
        bodyDef.name = "big box";
        b3BodyId boxId = b3CreateBody(world, bodyDef);
        b3BoxHull box = b3MakeBoxHull(2.0f, 0.5f, 2.0f);
        b3CreateHullShape(boxId, shapeDef, box.base);
        bodies.add(boxId);

        // A 6 m capsule lying across the direction of travel
        bodyDef.position = new b3Pos(-13.0f, 0.5f, 5.0f);
        bodyDef.name = "long capsule";
        b3BodyId capsuleId = b3CreateBody(world, bodyDef);
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 0.0f, -2.5f), new b3Vec3(0.0f, 0.0f, 2.5f), 0.5f);
        b3CreateCapsuleShape(capsuleId, shapeDef, capsule);
        bodies.add(capsuleId);

        // Ghosts accumulate over passes, the peak is per pass
        largeStats[0].peakSpeed = 0.0f;
        largeStats[1].peakSpeed = 0.0f;
        focus(boxId);
        passSteps = 0;
    }

    private void createPile() {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "walls";
        wallsId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull[] walls = {
                b3MakeOffsetBoxHull(10.5f, 1.5f, 0.5f, new b3Vec3(0.0f, 1.0f, -10.5f)),
                b3MakeOffsetBoxHull(10.5f, 1.5f, 0.5f, new b3Vec3(0.0f, 1.0f, 10.5f)),
                b3MakeOffsetBoxHull(0.5f, 1.5f, 10.5f, new b3Vec3(-10.5f, 1.0f, 0.0f)),
                b3MakeOffsetBoxHull(0.5f, 1.5f, 10.5f, new b3Vec3(10.5f, 1.0f, 0.0f)),
        };
        for (b3BoxHull wall : walls) {
            b3CreateHullShape(wallsId, shapeDef, wall.base);
        }

        b3BoxHull box = b3MakeBoxHull(0.1f, 0.1f, 0.1f);
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "pile box";
        float spacing = 0.3f;
        float start = -0.5f * spacing * (PILE_COUNT - 1);
        for (int i = 0; i < PILE_COUNT; ++i) {
            for (int j = 0; j < PILE_COUNT; ++j) {
                int index = PILE_COUNT * i + j;
                bodyDef.position = new b3Pos(start + spacing * i, 1.5f, start + spacing * j);
                bodyDef.rotation = b3MakeQuatFromAxisAngle(
                        b3Normalize(new b3Vec3(1.0f, 2.0f, 3.0f)), 0.37f * (float) index);
                b3BodyId bodyId = b3CreateBody(world, bodyDef);
                b3CreateHullShape(bodyId, shapeDef, box.base);
                bodies.add(bodyId);
            }
        }
    }

    private void updateLarge() {
        passSteps += 1;
        boolean settled = passSteps > 10;
        boolean done = true;
        for (int i = 0; i < 2; ++i) {
            b3BodyId bodyId = bodies.get(i);
            LargeStats stats = largeStats[i];

            b3ContactData[] contacts = new b3ContactData[4];
            int contactCount = b3Body_GetContactData(bodyId, contacts, 4);
            stats.manifolds = 0;
            stats.points = 0;
            for (int j = 0; j < contactCount; ++j) {
                stats.manifolds += contacts[j].manifoldCount;
                for (int k = 0; k < contacts[j].manifoldCount; ++k) {
                    stats.points += contacts[j].manifolds[k].pointCount;
                }
            }

            b3Vec3 v = b3Body_GetLinearVelocity(bodyId);
            b3Vec3 w = b3Body_GetAngularVelocity(bodyId);
            float offPlane = b3AbsFloat(v.y) + b3Length(w);
            stats.peakSpeed = settled ? b3MaxFloat(stats.peakSpeed, offPlane) : 0.0f;

            done = done && (float) b3Body_GetPosition(bodyId).x > 13.0f;
        }

        if (done) {
            launchLarge();
        }
    }
}
