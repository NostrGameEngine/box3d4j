package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayDeque;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Creates bounded-lifetime CCD spheres fired by the interactive debugger.
 */
final class ProjectileShooter {
    static final float RADIUS = 0.55f;
    static final float SPEED = 85.0f;
    static final int MAX_PROJECTILES = 64;

    private final ArrayDeque<b3BodyId> projectiles = new ArrayDeque<>();

    b3BodyId shoot(b3WorldId worldId, b3Pos origin, b3Vec3 direction) {
        if (!b3World_IsValid(worldId) || origin == null || direction == null) {
            return new b3BodyId();
        }
        float lengthSquared = b3LengthSquared(direction);
        if (lengthSquared <= 1000.0f * Float.MIN_NORMAL) {
            return new b3BodyId();
        }
        float inverseLength = 1.0f / (float) Math.sqrt(lengthSquared);
        float dx = inverseLength * direction.x;
        float dy = inverseLength * direction.y;
        float dz = inverseLength * direction.z;

        while (projectiles.size() >= MAX_PROJECTILES) {
            b3BodyId oldest = projectiles.removeFirst();
            if (b3Body_IsValid(oldest)) {
                b3DestroyBody(oldest);
            }
        }

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.isBullet = true;
        bodyDef.position = new b3Pos(origin.x + 1.5f * RADIUS * dx,
                origin.y + 1.5f * RADIUS * dy, origin.z + 1.5f * RADIUS * dz);
        bodyDef.linearVelocity = new b3Vec3(SPEED * dx, SPEED * dy, SPEED * dz);
        bodyDef.linearDamping = 0.02f;
        b3BodyId body = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 16.0f;
        shapeDef.baseMaterial.friction = 0.35f;
        shapeDef.baseMaterial.restitution = 0.12f;
        shapeDef.baseMaterial.customColor = 0xE4572E;
        shapeDef.enableHitEvents = true;
        b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(), RADIUS));
        projectiles.addLast(body);
        return body;
    }

    void clear() {
        projectiles.clear();
    }
}
