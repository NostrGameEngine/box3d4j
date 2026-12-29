// SPDX-License-Identifier: MIT

#include "box3d/collision.h"
#include "tree_probe.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static b3AABB Box(int i)
{
    float x = (float)((i * 7) % 11) - 5.0f;
    float y = 0.25f * (float)((i * 5) % 7) - 0.5f;
    float z = (float)((i * 3) % 13) - 6.0f;
    float ex = 0.2f + 0.05f * (float)(i % 4);
    float ey = 0.3f + 0.03f * (float)(i % 3);
    float ez = 0.25f + 0.04f * (float)(i % 5);
    return (b3AABB){{x-ex,y-ey,z-ez},{x+ex,y+ey,z+ez}};
}

static void PrintTree(const b3DynamicTree* tree) { PrintPairedTree(tree); }

typedef struct QueryContext { int count; } QueryContext;

static bool QueryCallback(int proxyId, uint64_t userData, void* rawContext)
{
    QueryContext* context = rawContext;
    printf("query %d %d %llu\n", context->count++, proxyId, (unsigned long long)userData);
    return true;
}

typedef struct ClosestContext
{
    const b3DynamicTree* tree;
    b3Vec3 point;
    int count;
} ClosestContext;

static float ClosestCallback(float minimum, int proxyId, uint64_t userData, void* rawContext)
{
    ClosestContext* context = rawContext;
    b3AABB a = b3DynamicTree_GetAABB(context->tree, proxyId);
    b3Vec3 q = b3Clamp(context->point, a.lowerBound, a.upperBound);
    float distance = b3LengthSquared(b3Sub(context->point, q));
    printf("closest %d %d %llu %08x %08x\n", context->count++, proxyId,
           (unsigned long long)userData, Bits(minimum), Bits(distance));
    return distance;
}

typedef struct CastContext { int count; } CastContext;

static float RayCallback(const b3RayCastInput* input, int proxyId, uint64_t userData, void* rawContext)
{
    CastContext* context = rawContext;
    int count = context->count++;
    float result = count == 0 ? 0.75f : (count == 1 ? 0.45f : -1.0f);
    printf("ray %d %d %llu %08x %08x\n", count, proxyId, (unsigned long long)userData,
           Bits(input->maxFraction), Bits(result));
    return result;
}

static float BoxCallback(const b3BoxCastInput* input, int proxyId, uint64_t userData, void* rawContext)
{
    CastContext* context = rawContext;
    int count = context->count++;
    float result = count == 0 ? 0.8f : (count == 1 ? 0.5f : -1.0f);
    printf("box %d %d %llu %08x %08x\n", count, proxyId, (unsigned long long)userData,
           Bits(input->maxFraction), Bits(result));
    return result;
}

static void PrintTraversals(const b3DynamicTree* tree)
{
    QueryContext query = {0};
    b3AABB queryBox = {{-4.5f,-1.0f,-5.0f},{4.5f,1.5f,5.0f}};
    b3TreeStats stats = b3DynamicTree_Query(tree, queryBox, 0x25ull, false, QueryCallback, &query);
    printf("query-stats %d %d %d\n", stats.nodeVisits, stats.leafVisits, query.count);

    ClosestContext closest = {tree, {0.25f,0.2f,-0.5f}, 0};
    float minimum = 1000.0f;
    stats = b3DynamicTree_QueryClosest(tree, closest.point, ~0ull, false, ClosestCallback, &closest, &minimum);
    printf("closest-stats %d %d %d %08x\n", stats.nodeVisits, stats.leafVisits, closest.count, Bits(minimum));

    CastContext ray = {0};
    b3RayCastInput rayInput = {{-12.0f,0.0f,-10.0f},{25.0f,0.0f,20.0f},1.0f};
    stats = b3DynamicTree_RayCast(tree, &rayInput, ~0ull, false, RayCallback, &ray);
    printf("ray-stats %d %d %d\n", stats.nodeVisits, stats.leafVisits, ray.count);

    CastContext box = {0};
    b3BoxCastInput boxInput = {{{-12.5f,-0.4f,-10.5f},{-11.5f,0.4f,-9.5f}}, {25.0f,0.0f,20.0f}, 1.0f};
    stats = b3DynamicTree_BoxCast(tree, &boxInput, ~0ull, false, BoxCallback, &box);
    printf("box-stats %d %d %d\n", stats.nodeVisits, stats.leafVisits, box.count);
}

static void PrintFileHash(const char* fileName)
{
    FILE* file = fopen(fileName, "rb");
    uint64_t hash = 1469598103934665603ull;
    int size = 0;
    int value;
    while ((value = fgetc(file)) != EOF)
    {
        hash ^= (uint8_t)value;
        hash *= 1099511628211ull;
        size += 1;
    }
    fclose(file);
    printf("save %d %016llx\n", size, (unsigned long long)hash);
}

int main(int argc, char** argv)
{
    if (argc == 2 && strcmp(argv[1], "three") == 0)
    {
        b3DynamicTree tree = b3DynamicTree_Create(16);
        float radius = 0.25f;
        float halfExtent = radius + 0.02f + 0.03125f;
        for (int i = 0; i < 3; ++i)
        {
            float x = 2.0f * (float)i;
            b3AABB box = {{x - halfExtent, -halfExtent, -halfExtent},
                          {x + halfExtent, halfExtent, halfExtent}};
            int id = b3DynamicTree_CreateProxy(&tree, box, 1, (uint64_t)i);
            printf("id %d %d\n", i, id);
        }
        PrintTree(&tree);
        printf("rebuild %d\n", b3DynamicTree_Rebuild(&tree, false));
        PrintTree(&tree);
        b3DynamicTree_Destroy(&tree);
        return 0;
    }

    b3DynamicTree tree = b3DynamicTree_Create(2);
    int ids[20];
    for (int i = 0; i < 20; ++i)
    {
        ids[i] = b3DynamicTree_CreateProxy(&tree, Box(i), 1ull << (i % 8), 1000ull + (uint64_t)i);
        printf("id %d %d\n", i, ids[i]);
    }
    b3AABB moved = {{8.0f,-1.0f,-2.0f},{9.0f,1.0f,-1.0f}};
    b3DynamicTree_MoveProxy(&tree, ids[3], moved);
    b3AABB enlarged = Box(5);
    enlarged.lowerBound.x -= 1.0f; enlarged.upperBound.z += 2.0f;
    b3DynamicTree_EnlargeProxy(&tree, ids[5], enlarged);
    b3DynamicTree_SetCategoryBits(&tree, ids[7], 0xA5A5ull);
    b3DynamicTree_DestroyProxy(&tree, ids[1]);
    b3DynamicTree_DestroyProxy(&tree, ids[9]);
    b3AABB extra1 = {{-9,-2,4},{-8,0,5}};
    b3AABB extra2 = {{3,-3,8},{4,-2,9}};
    int reuse1 = b3DynamicTree_CreateProxy(&tree, extra1, 0x100ull, 2001ull);
    int reuse2 = b3DynamicTree_CreateProxy(&tree, extra2, 0x200ull, 2002ull);
    printf("reuse %d %d\n", reuse1, reuse2);
    b3DynamicTree_Validate(&tree);
    PrintTraversals(&tree);
    PrintTree(&tree);
    printf("rebuild-partial %d\n", b3DynamicTree_Rebuild(&tree, false));
    b3DynamicTree_ValidateNoMoved(&tree);
    PrintTree(&tree);
    printf("rebuild-full %d\n", b3DynamicTree_Rebuild(&tree, true));
    b3DynamicTree_ValidateNoMoved(&tree);
    PrintTree(&tree);
    const char* fileName = "build/parity/native_dynamic_tree.bin";
    b3DynamicTree_Save(&tree, fileName);
    PrintFileHash(fileName);
    b3DynamicTree loaded = b3DynamicTree_Load(fileName, 2.0f);
    b3DynamicTree_Validate(&loaded);
    PrintTree(&loaded);
    b3DynamicTree_Destroy(&loaded);
    b3DynamicTree_Destroy(&tree);
    return 0;
}
