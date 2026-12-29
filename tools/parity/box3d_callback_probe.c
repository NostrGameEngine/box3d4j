// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int customCount, preSolveCount;
static int customContextOk, preSolveContextOk;
static int customA, customB, preSolveA, preSolveB;
static int customAllow = 1, preSolveAllow;
static b3Pos preSolvePoint;
static b3Vec3 preSolveNormal;
static uint32_t B(float v) { uint32_t x; memcpy(&x, &v, 4); return x; }

static bool customFilter(b3ShapeId a, b3ShapeId b, void* context) {
    customCount += 1; customA = a.index1; customB = b.index1;
    customContextOk = context == (void*)(uintptr_t)77;
    return customAllow != 0;
}

static bool preSolve(b3ShapeId a, b3ShapeId b, b3Pos point, b3Vec3 normal, void* context) {
    preSolveCount += 1; preSolveA = a.index1; preSolveB = b.index1;
    preSolvePoint = point; preSolveNormal = normal;
    preSolveContextOk = context == (void*)(uintptr_t)88;
    return preSolveAllow != 0;
}

static void makePair(b3WorldId world, bool custom, bool pre) {
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    shapeDef.enableCustomFiltering = custom;
    shapeDef.enablePreSolveEvents = pre;
    shapeDef.enableContactEvents = true;
    b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    b3BodyDef groundDef = b3DefaultBodyDef();
    b3BodyId ground = b3CreateBody(world, &groundDef);
    b3CreateSphereShape(ground, &shapeDef, &sphere);
    b3BodyDef bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){1.9f, 0.0f, 0.0f};
    b3BodyId body = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(body, &shapeDef, &sphere);
}

int main(void) {
    b3WorldDef worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    b3WorldId world = b3CreateWorld(&worldDef);
    b3World_SetCustomFilterCallback(world, customFilter, (void*)(uintptr_t)77);
    makePair(world, true, false);
    b3World_Step(world, 0.0f, 1);
    printf("custom-accept %d %d %d %d %d\n", customCount, customA, customB, customContextOk,
           b3World_GetContactEvents(world).beginCount);
    b3DestroyWorld(world);

    customCount = 0; customAllow = 0;
    world = b3CreateWorld(&worldDef);
    b3World_SetCustomFilterCallback(world, customFilter, (void*)(uintptr_t)77);
    makePair(world, true, false);
    b3World_Step(world, 0.0f, 1);
    printf("custom-reject %d %d %d %d %d\n", customCount, customA, customB, customContextOk,
           b3World_GetContactEvents(world).beginCount);
    b3DestroyWorld(world);

    world = b3CreateWorld(&worldDef);
    b3World_SetPreSolveCallback(world, preSolve, (void*)(uintptr_t)88);
    makePair(world, false, true);
    b3World_Step(world, 0.0f, 1);
    printf("pre-reject %d %d %d %d %08x %08x %08x %08x %08x %08x %d\n", preSolveCount,
           preSolveA, preSolveB, preSolveContextOk, B(preSolvePoint.x), B(preSolvePoint.y), B(preSolvePoint.z),
           B(preSolveNormal.x), B(preSolveNormal.y), B(preSolveNormal.z), b3World_GetContactEvents(world).beginCount);
    b3DestroyWorld(world);
    return 0;
}
