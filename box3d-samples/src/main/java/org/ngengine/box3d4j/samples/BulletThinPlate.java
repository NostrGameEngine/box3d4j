// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import java.util.Arrays;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Bullet Thin Plate sample from Box3D.
 */
final class BulletThinPlate extends LiveSample {
    private static final float PLATE_Y = 1.0f;
    private static final float PLATE_HALF_THICKNESS = 0.0125f;
    private static final float PLATE_HALF_LENGTH = 5.0f;
    private static final float PLATE_HALF_WIDTH = 0.5f;
    private static final float DROP_HEIGHT = 2.0f;
    private static final int FIRE_INTERVAL = 60;
    private b3MeshData mesh;
    private final b3BodyId[] bulletIds = new b3BodyId[2];
    private final int[] shotCount = new int[2];
    private final int[] crossCount = new int[2];
    private final boolean[] crossed = new boolean[2];
    private int stepsSinceFire = 0;
    private float firedRadius = 0.01f;
    private float radius = 0.01f;
    private float speed = 300.0f;
    private float lateralSpeed = 30.0f;
    private boolean autoFire = true;

    static SampleScene create(WorldDebugHooks hooks) {
        return new BulletThinPlate(hooks).scene("bullet-thin-plate");
    }

    private BulletThinPlate(WorldDebugHooks hooks) {
        super(hooks);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.0f;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "hull plate";
        bodyDef.position = new b3Pos(0.0f, PLATE_Y, -1.0f);
        b3BodyId hullPlateId = b3CreateBody(world, bodyDef);

        // Top face at the body origin
        b3Transform offset = b3Transform_identity.copy();
        offset.p.y = -PLATE_HALF_THICKNESS;
        b3BoxHull hull =
                b3MakeTransformedBoxHull(PLATE_HALF_LENGTH, PLATE_HALF_THICKNESS, PLATE_HALF_WIDTH, offset);
        b3CreateHullShape(hullPlateId, shapeDef, hull.base);

        bodyDef.name = "mesh plate";
        bodyDef.position = new b3Pos(0.0f, PLATE_Y, 1.0f);
        b3BodyId meshPlateId = b3CreateBody(world, bodyDef);

        mesh = b3CreateBoxMesh(new b3Vec3(0.0f, -PLATE_HALF_THICKNESS, 0.0f),
                new b3Vec3(PLATE_HALF_LENGTH, PLATE_HALF_THICKNESS, PLATE_HALF_WIDTH), true);
        b3CreateMeshShape(meshPlateId, shapeDef, mesh, b3Vec3_one);

        for (int i = 0; i < 2; ++i) {
            bulletIds[i] = b3_nullBodyId;
            shotCount[i] = 0;
            crossCount[i] = 0;
            crossed[i] = false;
        }

        fire();
        focus(bulletIds[0]);
        controls.add(SampleControl.decimal(
                "radius", "Radius", () -> radius, (Float value) -> radius = value, 0.005f, 0.1f, 0.005f, 3));
        controls.add(SampleControl.decimal(
                "speed", "Speed", () -> speed, (Float value) -> speed = value, 10, 1000, 10, 2));
        controls.add(SampleControl.decimal("lateralSpeed", "Lateral",
                () -> lateralSpeed, (Float value) -> lateralSpeed = value, 0, 100, 5, 2));
        controls.add(SampleControl.toggle(
                "autoFire", "Auto fire", () -> autoFire, (Boolean value) -> autoFire = value));
        controls.add(SampleControl.action("fire", "Fire", this::fire));
        controls.add(SampleControl.action("clear", "Clear counts", () -> {
            Arrays.fill(shotCount, 0);
            Arrays.fill(crossCount, 0);
        }));
    }

    private void fire() {
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.0f;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.isBullet = true;
        bodyDef.enableSleep = false;
        bodyDef.linearVelocity = new b3Vec3(lateralSpeed, -speed, 0.0f);

        b3Sphere sphere = new b3Sphere(b3Vec3_zero, radius);

        for (int i = 0; i < 2; ++i) {
            if (bulletIds[i].index1 != 0) {
                b3DestroyBody(bulletIds[i]);
            }

            bodyDef.position =
                    new b3Pos(-PLATE_HALF_LENGTH + 1.0f, PLATE_Y + DROP_HEIGHT, i == 0 ? -1.0f : 1.0f);
            bulletIds[i] = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(bulletIds[i], shapeDef, sphere);

            shotCount[i] += 1;
            crossed[i] = false;
        }

        firedRadius = radius;
        stepsSinceFire = 0;
        focus(bulletIds[0]);
    }

    @Override
    void after(float dt) {
        if (dt <= 0) {
            return;
        }

        float plateBottom = PLATE_Y - 2.0f * PLATE_HALF_THICKNESS;
        for (int i = 0; i < 2; ++i) {
            float y = (float) b3Body_GetPosition(bulletIds[i]).y;

            // A sphere that slid off the far end falls past the plate legitimately
            float x = (float) b3Body_GetPosition(bulletIds[i]).x;
            if (crossed[i] == false && x < PLATE_HALF_LENGTH && y + firedRadius < plateBottom) {
                crossed[i] = true;
                crossCount[i] += 1;
            }
        }

        stepsSinceFire += 1;
        if (autoFire && stepsSinceFire >= FIRE_INTERVAL) {
            fire();
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < 2; i++) {
            sink.text(new b3Pos(0, 1.5f, i == 0 ? -1 : 1), crossCount[i] + "/" + shotCount[i] + " crossed",
                    b3_colorWhite);
        }
    }
}
