package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetShapeCount;
import static org.ngengine.box3d4j.B3.b3Body_IsBullet;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Counters;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;
import org.junit.jupiter.api.Test;

final class ProjectileShooterTest {
    @Test
    void shotIsAHeavyCcdSphereMovingAlongTheRay() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            ProjectileShooter shooter = new ProjectileShooter();
            b3BodyId projectile = shooter.shoot(world, new b3Pos(1.0f, 2.0f, 3.0f),
                    new b3Vec3(0.0f, 0.0f, -4.0f));
            assertTrue(b3Body_IsValid(projectile));
            assertTrue(b3Body_IsBullet(projectile));
            assertEquals(ProjectileShooter.SPEED,
                    -b3Body_GetLinearVelocity(projectile).z, 1.0e-5f);
            assertEquals(1, b3Body_GetShapeCount(projectile));
            assertTrue(b3Body_GetMass(projectile) > 10.0f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void projectilePopulationIsBoundedAndInvalidShotsAreIgnored() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            ProjectileShooter shooter = new ProjectileShooter();
            for (int i = 0; i < ProjectileShooter.MAX_PROJECTILES + 9; ++i) {
                shooter.shoot(world, new b3Pos(), new b3Vec3(1.0f, 0.0f, 0.0f));
            }
            b3Counters counters = b3World_GetCounters(world);
            assertEquals(ProjectileShooter.MAX_PROJECTILES, counters.bodyCount);
            b3BodyId invalid = shooter.shoot(world, new b3Pos(), new b3Vec3());
            assertFalse(b3Body_IsValid(invalid));
            assertEquals(ProjectileShooter.MAX_PROJECTILES,
                    b3World_GetCounters(world).bodyCount);
        } finally {
            b3DestroyWorld(world);
        }
    }
}
