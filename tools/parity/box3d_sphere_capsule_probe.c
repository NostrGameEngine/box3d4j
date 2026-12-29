// SPDX-License-Identifier: MIT

#include "box3d/collision.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintVec(const char* label, b3Vec3 v)
{
    printf("%s %08x %08x %08x\n", label, Bits(v.x), Bits(v.y), Bits(v.z));
}

static void PrintCast(const char* label, b3CastOutput out)
{
    printf("%s %d %08x %08x %08x %08x %08x %08x %08x\n", label, out.hit,
           Bits(out.fraction), Bits(out.point.x), Bits(out.point.y), Bits(out.point.z),
           Bits(out.normal.x), Bits(out.normal.y), Bits(out.normal.z));
}

int main(void)
{
    b3Sphere sphere = {{1.0f, 0.0f, 0.0f}, 1.0f};
    b3Capsule capsule = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 1.0f};
    b3MassData sm = b3ComputeSphereMass(&sphere, 1.0f);
    b3MassData cm = b3ComputeCapsuleMass(&capsule, 1.0f);
    printf("sphereMass %08x %08x %08x %08x\n", Bits(sm.mass), Bits(sm.inertia.cx.x),
           Bits(sm.inertia.cy.y), Bits(sm.inertia.cz.z));
    printf("capsuleMass %08x %08x %08x %08x\n", Bits(cm.mass), Bits(cm.inertia.cx.x),
           Bits(cm.inertia.cy.y), Bits(cm.inertia.cz.z));

    b3AABB sa = b3ComputeSphereAABB(&sphere, b3Transform_identity);
    b3AABB ca = b3ComputeCapsuleAABB(&capsule, b3Transform_identity);
    PrintVec("sphereLower", sa.lowerBound);
    PrintVec("sphereUpper", sa.upperBound);
    PrintVec("capsuleLower", ca.lowerBound);
    PrintVec("capsuleUpper", ca.upperBound);

    b3Sphere unit = {{0.0f, 0.0f, 0.0f}, 1.0f};
    b3RayCastInput ray1 = {{-4.0f, 0.0f, 0.0f}, {8.0f, 0.0f, 0.0f}, 1.0f};
    b3RayCastInput ray2 = {{0.3f, 0.0f, 0.0f}, {8.0f, 0.0f, 0.0f}, 1.0f};
    PrintCast("sphereHit", b3RayCastSphere(&unit, &ray1));
    PrintCast("sphereOverlap", b3RayCastSphere(&unit, &ray2));

    b3Capsule rayCapsule = {{-2.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, 1.0f};
    b3RayCastInput ray3 = {{0.0f, 3.0f, 0.0f}, {0.0f, -6.0f, 0.0f}, 1.0f};
    b3RayCastInput ray4 = {{-3.0f, 3.0f, 0.0f}, {4.0f, -4.0f, 0.0f}, 1.0f};
    b3RayCastInput ray5 = {{5.0f, 0.0f, 0.0f}, {-8.0f, 0.0f, 0.0f}, 1.0f};
    PrintCast("capsuleSide", b3RayCastCapsule(&rayCapsule, &ray3));
    PrintCast("capsuleOblique", b3RayCastCapsule(&rayCapsule, &ray4));
    PrintCast("capsuleCap", b3RayCastCapsule(&rayCapsule, &ray5));
    return 0;
}
