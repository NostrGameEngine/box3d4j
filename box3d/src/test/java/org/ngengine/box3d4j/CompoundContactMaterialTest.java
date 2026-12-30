package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class CompoundContactMaterialTest {
    @Test
    void sphereCapsuleAndHullChildrenUseTheirOwnMaterials() {
        for (int type = 0; type < 3; type++) {
            checkChild(type);
        }
    }

    private static void checkChild(int type) {
        b3SurfaceMaterial first = b3DefaultSurfaceMaterial();
        first.friction = 0.04f;
        first.restitution = 0.1f;
        first.userMaterialId = 101;
        b3SurfaceMaterial second = b3DefaultSurfaceMaterial();
        second.friction = 0.81f;
        second.restitution = 0.6f;
        second.userMaterialId = 202;
        b3CompoundDef compoundDefinition = new b3CompoundDef();
        if (type == 0) {
            compoundDefinition.spheres = new b3CompoundSphereDef[2];
            compoundDefinition.sphereCount = 2;
            for (int i = 0; i < 2; i++) {
                b3CompoundSphereDef child = new b3CompoundSphereDef();
                child.sphere = new b3Sphere(new b3Vec3(i == 0 ? -3 : 3, 0, 0), 0.5f);
                child.material = i == 0 ? first : second;
                compoundDefinition.spheres[i] = child;
            }
        } else if (type == 1) {
            compoundDefinition.capsules = new b3CompoundCapsuleDef[2];
            compoundDefinition.capsuleCount = 2;
            for (int i = 0; i < 2; i++) {
                float x = i == 0 ? -3 : 3;
                b3CompoundCapsuleDef child = new b3CompoundCapsuleDef();
                child.capsule = new b3Capsule(new b3Vec3(x, 0, -0.5f), new b3Vec3(x, 0, 0.5f), 0.5f);
                child.material = i == 0 ? first : second;
                compoundDefinition.capsules[i] = child;
            }
        } else {
            compoundDefinition.hulls = new b3CompoundHullDef[2];
            compoundDefinition.hullCount = 2;
            for (int i = 0; i < 2; i++) {
                b3CompoundHullDef child = new b3CompoundHullDef();
                child.hull = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
                child.transform = new b3Transform(new b3Vec3(i == 0 ? -3 : 3, 0, 0), b3Quat_identity);
                child.material = i == 0 ? first : second;
                compoundDefinition.hulls[i] = child;
            }
        }
        b3CompoundData compound = b3CreateCompound(compoundDefinition);
        boolean[] seen = new boolean[2];
        float[] mixed = { -1, -1 };
        b3WorldDef worldDefinition = b3DefaultWorldDef();
        worldDefinition.frictionCallback = (float a, long idA, float b, long idB) -> {
            seen[0] |= idA == 101 || idB == 101;
            seen[1] |= idA == 202 || idB == 202;
            mixed[0] = (float) Math.sqrt(a * b);
            return mixed[0];
        };
        worldDefinition.restitutionCallback = (float a, long idA, float b, long idB) -> {
            mixed[1] = Math.max(a, b);
            return mixed[1];
        };
        b3WorldId world = b3CreateWorld(worldDefinition);
        try {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateBakedCompoundShape(ground, b3DefaultShapeDef(), compound);
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.gravityScale = 0;
            bodyDefinition.position = new b3Pos(3, 3, 0);
            bodyDefinition.linearVelocity = new b3Vec3(0, -30, 0);
            b3BodyId body = b3CreateBody(world, bodyDefinition);
            b3ShapeDef shapeDefinition = b3DefaultShapeDef();
            shapeDefinition.baseMaterial.friction = 1;
            shapeDefinition.baseMaterial.restitution = 0.2f;
            shapeDefinition.baseMaterial.userMaterialId = 999;
            b3CreateSphereShape(body, shapeDefinition, new b3Sphere(new b3Vec3(), 0.5f));
            for (int i = 0; i < 30; i++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            assertTrue(seen[1], "The struck child must supply its material, type=" + type);
            assertFalse(seen[0], "The unstruck child's material must not be mixed");
            assertEquals(0.9f, mixed[0], 1e-6f);
            assertEquals(0.6f, mixed[1], 1e-6f);
        } finally {
            b3DestroyWorld(world);
            b3DestroyCompound(compound);
        }
    }
}
