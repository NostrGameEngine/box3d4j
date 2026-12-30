// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MakeDebugColor;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetDensity;
import static org.ngengine.box3d4j.B3.b3Shape_GetHull;
import static org.ngengine.box3d4j.B3.b3Shape_GetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorPeru;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorTan;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3ContactEvents;
import org.ngengine.box3d4j.b3ContactHitEvent;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shatter sample from Box3D.
 */
final class Shatter extends LiveSample {
    private static final int COLUMNS = 7;
    private static final int ROWS = 3;
    private static final int PIECE_CAPACITY = COLUMNS * ROWS;
    private static final float POLE_RADIUS = 0.35f;
    private b3BodyId poleId;
    private b3BodyId bodyId;
    private final b3BodyId[] pieceIds = new b3BodyId[PIECE_CAPACITY];
    private int pieceCount;
    private float speed;
    private float spin;
    private float velocityFraction;
    private boolean shattered;
    private b3Pos hitPoint;
    private float approachSpeed;
    private b3Vec3 preLinearVelocity;
    private b3Vec3 preAngularVelocity;
    private b3Vec3 postLinearVelocity;
    private b3Vec3 postAngularVelocity;

    static SampleScene create(WorldDebugHooks hooks) {
        return new Shatter(hooks).scene("shatter");
    }

    private Shatter(WorldDebugHooks hooks) {
        super(hooks);

        ground(40.0f);

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "pole";
            poleId = b3CreateBody(world, bodyDef);

            b3HullData poleHull = b3CreateCylinder(8.0f, POLE_RADIUS, 0.0f, 16);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.customColor = b3MakeDebugColor(b3_colorSlateGray, b3_debugMaterialMetallic);
            b3CreateHullShape(poleId, shapeDef, poleHull);
            b3DestroyHull(poleHull);
        }

        b3World_SetHitEventThreshold(world, 5.0f);

        bodyId = b3_nullBodyId;
        pieceCount = 0;
        speed = 30.0f;
        spin = 2.0f;

        // 50% of the pre-hit velocity so the impact is not totally ignored.
        velocityFraction = 0.5f;

        shattered = false;
        hitPoint = b3Pos_zero;
        approachSpeed = 0.0f;
        preLinearVelocity = b3Vec3_zero;
        preAngularVelocity = b3Vec3_zero;
        postLinearVelocity = b3Vec3_zero;
        postAngularVelocity = b3Vec3_zero;

        launch();
        controls.add(SampleControl.decimal(
                "speed", "Speed", () -> speed, (Float value) -> speed = value, 10, 60, 1, 2));
        controls.add(SampleControl.decimal(
                "spin", "Spin", () -> spin, (Float value) -> spin = value, -8, 8, 0.5f, 2));
        controls.add(SampleControl.decimal("velocityFraction", "Fraction",
                () -> velocityFraction, (Float value) -> { velocityFraction = value; }, 0, 1, 0.05f, 2));
        controls.add(SampleControl.action("launch", "Launch", this::launch));
    }

    private void launch() {
        if (bodyId.index1 != 0 && b3Body_IsValid(bodyId)) {
            b3DestroyBody(bodyId);
        }
        bodyId = b3_nullBodyId;

        for (int i = 0; i < pieceCount; ++i) {
            if (pieceIds[i].index1 != 0 && b3Body_IsValid(pieceIds[i])) {
                b3DestroyBody(pieceIds[i]);
            }
            pieceIds[i] = b3_nullBodyId;
        }
        pieceCount = 0;
        shattered = false;

        float hx = 0.25f;
        float hy = 0.3f;
        float hz = 0.35f;

        float launchX = -25.0f;
        float launchY = 6.0f;
        float distance = -launchX - POLE_RADIUS - hx;
        float travelTime = distance / speed;
        b3Vec3 gravity = b3World_GetGravity(world);
        float vy = -0.5f * gravity.y * travelTime;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "panel";
        bodyDef.position = new b3Pos(launchX, launchY, 0.0f);
        // Pre-rotate so the panel arrives level at the pole while spinning
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, -spin * travelTime);
        bodyDef.linearVelocity = new b3Vec3(speed, vy, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(spin, 0.0f, 0.0f);
        bodyId = b3CreateBody(world, bodyDef);
        focus(bodyId);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableHitEvents = true;
        shapeDef.updateBodyMass = false;
        shapeDef.baseMaterial.friction = 0.5f;

        for (int row = 0; row < ROWS; ++row) {
            float y = (row - 0.5f * (ROWS - 1)) * (2.0f * hy);
            for (int col = 0; col < COLUMNS; ++col) {
                float z = (col - 0.5f * (COLUMNS - 1)) * (2.0f * hz);
                shapeDef.baseMaterial.customColor = ((row + col) % 2 == 0) ? b3_colorPeru : b3_colorTan;

                b3BoxHull box = b3MakeOffsetBoxHull(hx, hy, hz, new b3Vec3(0.0f, y, z));
                b3CreateHullShape(bodyId, shapeDef, box.base);
            }
        }

        b3Body_ApplyMassFromShapes(bodyId);
    }

    private void shatterBody(b3Vec3 linearVelocity, b3Vec3 angularVelocity) {
        b3WorldTransform bodyTransform = b3Body_GetTransform(bodyId);
        b3Pos bodyCenter = b3Body_GetWorldCenter(bodyId);

        b3ShapeId[] shapeIds = new b3ShapeId[PIECE_CAPACITY];
        int shapeCount = b3Body_GetShapes(bodyId, shapeIds, PIECE_CAPACITY);

        for (int i = 0; i < shapeCount; ++i) {
            b3HullData hull = b3Shape_GetHull(shapeIds[i]);
            b3Pos pieceCenter = b3TransformWorldPoint(bodyTransform, hull.center);
            b3Vec3 r = b3SubPos(pieceCenter, bodyCenter);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = pieceCenter;
            bodyDef.rotation = bodyTransform.q;
            bodyDef.linearVelocity = b3Add(linearVelocity, b3Cross(angularVelocity, r));
            bodyDef.angularVelocity = angularVelocity;

            b3BodyId pieceId = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = b3Shape_GetDensity(shapeIds[i]);
            shapeDef.baseMaterial = b3Shape_GetSurfaceMaterial(shapeIds[i]);

            b3Transform localShift = new b3Transform(b3Neg(hull.center), b3Quat_identity);
            b3CreateTransformedHullShape(pieceId, shapeDef, hull, localShift, b3Vec3_one);

            pieceIds[pieceCount] = pieceId;
            pieceCount += 1;
        }

        b3DestroyBody(bodyId);
        bodyId = b3_nullBodyId;
        shattered = true;
        focus(pieceIds[0]);
    }

    @Override
    void after(float dt) {
        if (dt <= 0) {
            return;
        }

        if (bodyId.index1 == 0) {
            return;
        }

        b3ContactEvents events = b3World_GetContactEvents(world);
        for (int i = 0; i < events.hitCount; ++i) {
            b3ContactHitEvent event = events.hitEvents[i];
            b3BodyId bodyIdA = b3Shape_GetBody(event.shapeIdA);
            b3BodyId bodyIdB = b3Shape_GetBody(event.shapeIdB);

            boolean isA = (bodyIdA.index1 == bodyId.index1 && bodyIdA.generation == bodyId.generation
                    && bodyIdA.world0 == bodyId.world0);
            boolean isB = (bodyIdB.index1 == bodyId.index1 && bodyIdB.generation == bodyId.generation
                    && bodyIdB.world0 == bodyId.world0);
            if (isA == false && isB == false) {
                continue;
            }

            hitPoint = event.point;
            approachSpeed = event.approachSpeed;

            preLinearVelocity = isA ? event.linearVelocityA : event.linearVelocityB;
            preAngularVelocity = isA ? event.angularVelocityA : event.angularVelocityB;

            postLinearVelocity = b3Body_GetLinearVelocity(bodyId);
            postAngularVelocity = b3Body_GetAngularVelocity(bodyId);

            float alpha = b3ClampFloat(velocityFraction, 0.0f, 1.0f);
            b3Vec3 linearVelocity = b3Lerp(postLinearVelocity, preLinearVelocity, alpha);
            b3Vec3 angularVelocity = b3Lerp(postAngularVelocity, preAngularVelocity, alpha);
            shatterBody(linearVelocity, angularVelocity);

            break;
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        if (shattered) {
            sink.point(hitPoint, 6, b3_colorOrange);
            sink.text(hitPoint, "Impact " + approachSpeed + " m/s", b3_colorWhite);
        }
    }
}
