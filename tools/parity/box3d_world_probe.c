// SPDX-License-Identifier: MIT

#include "box3d/box3d.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

int main(void)
{
    b3SetLengthUnitsPerMeter(2.0f);

    b3WorldDef worldDef = b3DefaultWorldDef();
    printf("world %08x %08x %08x %08x %08x %08x %08x %d %d %u %d\n",
        Bits(worldDef.gravity.x), Bits(worldDef.gravity.y), Bits(worldDef.gravity.z),
        Bits(worldDef.restitutionThreshold), Bits(worldDef.hitEventThreshold),
        Bits(worldDef.contactHertz), Bits(worldDef.contactDampingRatio),
        worldDef.enableSleep, worldDef.enableContinuous, worldDef.workerCount,
        worldDef.internalValue);
    printf("world2 %08x %08x %d %d %d %d %d\n",
        Bits(worldDef.contactSpeed), Bits(worldDef.maximumLinearSpeed),
        worldDef.capacity.staticShapeCount, worldDef.capacity.dynamicShapeCount,
        worldDef.capacity.staticBodyCount, worldDef.capacity.dynamicBodyCount,
        worldDef.capacity.contactCount);

    b3BodyDef bodyDef = b3DefaultBodyDef();
    printf("body %d %08x %08x %08x %08x %08x %d %d %d %d %d %d %d\n",
        bodyDef.type, Bits(bodyDef.rotation.v.x), Bits(bodyDef.rotation.v.y),
        Bits(bodyDef.rotation.v.z), Bits(bodyDef.rotation.s), Bits(bodyDef.sleepThreshold),
        bodyDef.enableSleep, bodyDef.isAwake, bodyDef.isBullet, bodyDef.isEnabled,
        bodyDef.allowFastRotation, bodyDef.enableContactRecycling, bodyDef.internalValue);
    printf("body2 %08x %d%d%d%d%d%d %d %d\n", Bits(bodyDef.gravityScale),
        bodyDef.motionLocks.linearX, bodyDef.motionLocks.linearY, bodyDef.motionLocks.linearZ,
        bodyDef.motionLocks.angularX, bodyDef.motionLocks.angularY, bodyDef.motionLocks.angularZ,
        bodyDef.name == NULL, bodyDef.userData == NULL);

    b3Filter filter = b3DefaultFilter();
    b3QueryFilter query = b3DefaultQueryFilter();
    b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    printf("filter %016llx %016llx %d query %016llx %016llx %llu %d\n",
        (unsigned long long)filter.categoryBits, (unsigned long long)filter.maskBits,
        filter.groupIndex, (unsigned long long)query.categoryBits,
        (unsigned long long)query.maskBits, (unsigned long long)query.id,
        query.name == NULL);
    printf("material %08x %08x %08x %08x %08x %08x %llu %08x\n",
        Bits(material.friction), Bits(material.restitution), Bits(material.rollingResistance),
        Bits(material.tangentVelocity.x), Bits(material.tangentVelocity.y),
        Bits(material.tangentVelocity.z), (unsigned long long)material.userMaterialId,
        material.customColor);
    printf("shape %08x %08x %08x %08x %d %d %d %d %d %d %d %d %d\n",
        Bits(shapeDef.density), Bits(shapeDef.explosionScale),
        Bits(shapeDef.baseMaterial.friction), Bits(shapeDef.baseMaterial.restitution),
        shapeDef.enableCustomFiltering, shapeDef.isSensor, shapeDef.enableSensorEvents,
        shapeDef.enableContactEvents, shapeDef.enableHitEvents, shapeDef.enablePreSolveEvents,
        shapeDef.invokeContactCreation, shapeDef.updateBodyMass, shapeDef.internalValue);

    printf("registry0 %d %d\n", b3GetWorldCount(), b3GetMaxWorldCount() >= b3GetWorldCount());
    b3WorldId first = b3CreateWorld(&worldDef);
    uint16_t baseGeneration = first.generation;
    printf("created %u %u %d %d %d %d %d %08x %08x %08x %08x %d\n",
        first.index1, first.generation - baseGeneration, b3GetWorldCount(), b3GetMaxWorldCount() >= b3GetWorldCount(),
        b3World_IsValid(first), b3World_IsSleepingEnabled(first),
        b3World_IsContinuousEnabled(first), Bits(b3World_GetRestitutionThreshold(first)),
        Bits(b3World_GetHitEventThreshold(first)), Bits(b3World_GetMaximumLinearSpeed(first)),
        Bits(b3World_GetContactRecycleDistance(first)), b3World_GetWorkerCount(first));

    b3World_EnableSleeping(first, false);
    b3World_EnableContinuous(first, false);
    b3World_EnableWarmStarting(first, false);
    b3World_SetRestitutionThreshold(first, -2.0f);
    b3World_SetHitEventThreshold(first, -3.0f);
    b3World_SetContactRecycleDistance(first, -4.0f);
    b3World_SetMaximumLinearSpeed(first, 123.0f);
    b3World_SetGravity(first, (b3Vec3){1.0f, 2.0f, 3.0f});
    b3World_SetWorkerCount(first, 99);
    b3Vec3 gravity = b3World_GetGravity(first);
    printf("mutated %d %d %d %08x %08x %08x %08x %08x %08x %08x %d\n",
        b3World_IsSleepingEnabled(first), b3World_IsContinuousEnabled(first),
        b3World_IsWarmStartingEnabled(first), Bits(b3World_GetRestitutionThreshold(first)),
        Bits(b3World_GetHitEventThreshold(first)), Bits(b3World_GetContactRecycleDistance(first)),
        Bits(b3World_GetMaximumLinearSpeed(first)), Bits(gravity.x), Bits(gravity.y),
        Bits(gravity.z), b3World_GetWorkerCount(first));

    b3DestroyWorld(first);
    printf("destroyed %d %d %d\n", b3World_IsValid(first), b3GetWorldCount(), b3GetMaxWorldCount() >= 1);
    b3WorldId second = b3CreateWorld(&worldDef);
    printf("reused %u %u %d %d %d\n", second.index1, second.generation - baseGeneration,
        b3GetWorldCount(), b3GetMaxWorldCount() >= b3GetWorldCount(), b3World_IsValid(second));
    b3DestroyWorld(second);
    return 0;
}
