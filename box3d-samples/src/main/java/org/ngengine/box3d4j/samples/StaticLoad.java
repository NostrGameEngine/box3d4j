// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Shape_GetContactData;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_nullShapeId;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3ContactHitEvent;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;

/**
 * Static Load sample from Box3D.
 */
final class StaticLoad extends LiveSample {
    private static final float BOX_HALF = 1.0f;
    private static final float TABLE_TOP = 3.0f;
    private static final float DROP_X = 1.5f;
    private static final int SETTLE_STEPS = 10;
    private b3BodyId bodyA = new b3BodyId();
    private b3BodyId bodyB = new b3BodyId();
    private b3BodyId bodyC;
    private b3ShapeId shapeA;
    private b3ShapeId shapeB;
    private b3ShapeId shapeC;
    private float massA;
    private float massB;
    private float densityA = 1000;
    private float densityB = 1000;
    private float dropHeight = 3;
    private float plateHalfHeight = 0.15f;
    private boolean includeB = true;
    private boolean sleepB = true;
    private boolean dropped;
    private int steps;
    private float peak;
    private float load;
    private float direct;
    private float viaPlate;
    private float onPlate;
    private float impact;

    static SampleScene create(WorldDebugHooks hooks) {
        return new StaticLoad(hooks).scene("static-load");
    }

    private StaticLoad(WorldDebugHooks hooks) {
        super(hooks);

        // The weld to the wall lives in game code, so Box3D only sees two static bodies
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "wall";
            bodyDef.position = new b3Pos(-4.25f, 4.0f, 0.0f);
            b3BodyId wallId = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(0.25f, 4.0f, 3.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(wallId, shapeDef, box.base);
        }

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "C";
            bodyDef.position = new b3Pos(0.0f, TABLE_TOP - 1.0f, 0.0f);
            bodyC = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(4.0f, 1.0f, 2.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.enableHitEvents = true;
            shapeC = b3CreateHullShape(bodyC, shapeDef, box.base);
        }

        reset();
        controls.add(SampleControl.toggle("includeB", "Include plate", () -> includeB, (Boolean value) -> {
            includeB = value;
            reset();
        }));
        controls.add(SampleControl.toggle("sleepB", "Sleep plate", () -> sleepB, (Boolean value) -> {
            sleepB = value;
            reset();
        }));
        controls.add(SampleControl.decimal(
                "plateHalfHeight", "Plate half height", () -> plateHalfHeight, (Float value) -> {
                    plateHalfHeight = value;
                    reset();
                }, 0.001f, 0.5f, 0.01f, 3));
        controls.add(SampleControl.decimal("dropHeight", "Drop height", () -> dropHeight, (Float value) -> {
            dropHeight = value;
            reset();
        }, 0, 10, 0.1f, 2));
        controls.add(SampleControl.decimal("densityA", "Box density", () -> densityA, (Float value) -> {
            densityA = value;
            reset();
        }, 1, 5000, 100, 2));
        controls.add(SampleControl.decimal("densityB", "Plate density", () -> densityB, (Float value) -> {
            densityB = value;
            reset();
        }, 1, 5000, 100, 2));
        controls.add(SampleControl.action("reset", "Reset", this::reset));
    }

    private void reset() {
        if (bodyA.index1 != 0) {
            b3DestroyBody(bodyA);
        }

        if (bodyB.index1 != 0) {
            b3DestroyBody(bodyB);
        }

        bodyA = b3_nullBodyId;
        bodyB = b3_nullBodyId;
        shapeA = b3_nullShapeId;
        shapeB = b3_nullShapeId;

        steps = 0;
        dropped = false;
        massA = 0;
        massB = 0;
        peak = 0;
        impact = 0;
        focus(bodyC);
        if (includeB) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.name = "B";
            bodyDef.position = new b3Pos(DROP_X, TABLE_TOP + plateHalfHeight, 0.0f);
            bodyB = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(1.5f, plateHalfHeight, 1.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = densityB;
            shapeDef.enableHitEvents = true;
            shapeB = b3CreateHullShape(bodyB, shapeDef, box.base);
        } else {
            dropA();
        }
    }

    private void dropA() {
        float baseY = TABLE_TOP;
        if (includeB) {
            if (sleepB) {
                b3Body_SetAwake(bodyB, false);
            }

            baseY += 2.0f * plateHalfHeight;
        }

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "A";
        bodyDef.position = new b3Pos(DROP_X, baseY + dropHeight + BOX_HALF, 0.0f);
        bodyA = b3CreateBody(world, bodyDef);

        b3BoxHull box = b3MakeBoxHull(BOX_HALF, BOX_HALF, BOX_HALF);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = densityA;
        shapeDef.enableHitEvents = true;
        shapeA = b3CreateHullShape(bodyA, shapeDef, box.base);

        massA = b3Body_GetMass(bodyA);
        massB = includeB ? b3Body_GetMass(bodyB) : 0.0f;
        dropped = true;
        focus(bodyA);
    }

    private static float impulse(b3ShapeId id, b3ShapeId target) {
        if (!b3Shape_IsValid(id)) {
            return 0;
        }
        int capacity = b3Shape_GetContactCapacity(id);
        if (capacity == 0) {
            return 0;
        }
        b3ContactData[] data = new b3ContactData[capacity];
        int count = b3Shape_GetContactData(id, data, capacity);
        float total = 0;
        for (int i = 0; i < count; i++) {
            b3ContactData c = data[i];
            if (target != null && c.shapeIdA.index1 != target.index1 && c.shapeIdB.index1 != target.index1) {
                continue;
            }
            for (int j = 0; j < c.manifoldCount; j++) {
                b3Manifold m = c.manifolds[j];
                for (int k = 0; k < m.pointCount; k++) {
                    total += m.points[k].totalNormalImpulse;
                }
            }
        }
        return total;
    }

    @Override
    void after(float dt) {
        if (dt <= 0) {
            return;
        }
        ++steps;
        load = impulse(shapeC, null) / dt;
        direct = impulse(shapeC, shapeA) / dt;
        viaPlate = impulse(shapeC, shapeB) / dt;
        onPlate = impulse(shapeA, shapeB) / dt;
        for (b3ContactHitEvent hit : b3World_GetContactEvents(world).hitEvents) {
            if (hit != null) {
                impact = Math.max(impact, hit.approachSpeed);
            }
        }
        peak = Math.max(peak, load);
        if (!dropped && steps >= SETTLE_STEPS) {
            dropA();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        sink.text(new b3Pos(0, 4, 0),
                "Table " + load + " N, peak " + peak + " N, weight "
                        + (-(massA + massB) * b3World_GetGravity(world).y) + " N",
                b3_colorWhite);
        sink.text(new b3Pos(0, 5, 0),
                "A-C " + direct + " N, B-C " + viaPlate + " N, A-B " + onPlate + " N, impact " + impact
                        + " m/s",
                b3_colorWhite);
    }
}
