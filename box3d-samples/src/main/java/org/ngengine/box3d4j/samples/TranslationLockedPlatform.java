// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSM;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Translation Locked Platform sample from Box3D.
 */
final class TranslationLockedPlatform extends LiveSample {
    private static final float PLATFORM_Y = 2.0f;
    private static final float PLATFORM_HALF_HEIGHT = 0.05f;
    private static final float RADIUS = 0.5f;
    private final b3BodyId[] spheres = new b3BodyId[2];

    static SampleScene create(WorldDebugHooks hooks) {
        return new TranslationLockedPlatform(hooks).scene("translation-locked-platform", 1.0f / 50, 4);
    }

    private TranslationLockedPlatform(WorldDebugHooks hooks) {
        super(hooks);

        b3World_SetGravity(world, new b3Vec3(0.0f, -20.0f, 0.0f));

        ground(20.0f);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.5f;
        b3BoxHull box = b3MakeBoxHull(2.0f, PLATFORM_HALF_HEIGHT, 0.5f);
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, RADIUS);

        for (int i = 0; i < 2; ++i) {
            float x = i == 0 ? -3.0f : 3.0f;
            b3BodyDef platformDef = b3DefaultBodyDef();
            platformDef.type = i == 0 ? b3_staticBody : b3_dynamicBody;
            platformDef.position = new b3Pos(x, PLATFORM_Y, 0.0f);
            platformDef.gravityScale = 0.0f;
            platformDef.enableSleep = false;
            b3BodyId platformId = b3CreateBody(world, platformDef);
            b3CreateHullShape(platformId, shapeDef, box.base);

            if (platformDef.type == b3_dynamicBody) {
                lock(platformId, true, true, true, 3);
            }

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(x, PLATFORM_Y + PLATFORM_HALF_HEIGHT + RADIUS + 0.1f, 0.0f);
            bodyDef.enableSleep = false;
            spheres[i] = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(spheres[i], shapeDef, sphere);

            b3MassData massData = b3Body_GetMassData(spheres[i]);
            massData.inertia = b3MulSM(10.0f / massData.mass, massData.inertia);
            massData.mass = 10.0f;
            b3Body_SetMassData(spheres[i], massData);
        }
        focus(spheres[1]);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (b3BodyId id : spheres) {
            b3Pos p = b3Body_GetPosition(id);
            sink.text(p, "Gap " + (p.y - PLATFORM_Y - PLATFORM_HALF_HEIGHT - RADIUS), b3_colorWhite);
        }
    }
}
