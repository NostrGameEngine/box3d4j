// SPDX-License-Identifier: MIT
#include "box3d/collision.h"
#include "utils.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TEST_COUNT 1024

uint32_t g_randomSeed = RAND_SEED;

typedef struct Ray { b3Vec3 origin, translation; } Ray;
typedef struct QueryData
{
	Ray rays[TEST_COUNT];
	b3AABB overlaps[TEST_COUNT];
	b3Sphere closest[TEST_COUNT];
} QueryData;

typedef struct Traversal
{
	const b3DynamicTree* tree;
	b3Vec3 point;
	b3Vec3 closest;
	uint64_t hash;
	int count;
	bool haveClosest;
} Traversal;

static uint32_t Bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static uint64_t Mix(uint64_t hash, uint64_t value)
{
	hash ^= value;
	return hash * 1099511628211ull;
}

static uint64_t HashTree(const b3DynamicTree* tree)
{
    uint64_t hash = Mix(1469598103934665603ull, tree->version);
    hash = Mix(hash, (uint32_t)tree->nodeEnd);
    hash = Mix(hash, (uint32_t)tree->nodeCapacity);
    hash = Mix(hash, (uint32_t)tree->pairFreeList);
    hash = Mix(hash, (uint32_t)tree->proxyCount);
    hash = Mix(hash, (uint32_t)tree->proxyCapacity);
    hash = Mix(hash, (uint32_t)tree->proxyFreeList);

    for (int i = 0; i < tree->nodeEnd; ++i)
    {
        const b3TreeNode* node = tree->nodes + i;
        hash = Mix(hash, node->flagIndex);
        hash = Mix(hash, (uint32_t)node->height);
        hash = Mix(hash, Bits(node->aabb.lowerBound.x));
        hash = Mix(hash, Bits(node->aabb.lowerBound.y));
        hash = Mix(hash, Bits(node->aabb.lowerBound.z));
        hash = Mix(hash, Bits(node->aabb.upperBound.x));
        hash = Mix(hash, Bits(node->aabb.upperBound.y));
        hash = Mix(hash, Bits(node->aabb.upperBound.z));
        hash = Mix(hash, (uint32_t)tree->parents[i]);
    }
    for (int i = 0; i < tree->proxyCapacity; ++i)
    {
        const b3TreeProxy* proxy = tree->proxies + i;
        hash = Mix(hash, proxy->userData);
        hash = Mix(hash, proxy->categoryBits);
        hash = Mix(hash, (uint32_t)proxy->node);
        hash = Mix(hash, (uint32_t)proxy->next);
    }
    return hash;
}

static void PrintTree(const char* phase, const char* name, const b3DynamicTree* tree)
{
	b3AABB bounds = b3DynamicTree_GetRootBounds(tree);
	printf("tree %s %s %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %016llx\n",
		phase, name, tree->proxyCount, tree->nodeEnd, tree->nodeCapacity, tree->pairFreeList,
		b3DynamicTree_GetHeight(tree), Bits(b3DynamicTree_GetAreaRatio(tree)),
		Bits(bounds.lowerBound.x), Bits(bounds.lowerBound.y), Bits(bounds.lowerBound.z),
		Bits(bounds.upperBound.x), Bits(bounds.upperBound.y), Bits(bounds.upperBound.z),
		(unsigned long long)HashTree(tree));
}

static int ReadTree(const char* name, float scale, b3DynamicTree* tree)
{
	char path[160];
	snprintf(path, sizeof(path), "vendor/box3d/data/trees/%s.txt", name);
	FILE* file = fopen(path, "r");
	if (file == NULL) return -1;
	char line[512];
	int count = 0;
	while (fgets(line, sizeof(line), file))
	{
		float x1, y1, z1, x2, y2, z2;
		if (sscanf(line, "%f %f %f %f %f %f", &x1, &y1, &z1, &x2, &y2, &z2) != 6)
			continue;
		b3AABB bounds = {{scale * x1, scale * y1, scale * z1},
			{scale * x2, scale * y2, scale * z2}};
		b3DynamicTree_CreateProxy(tree, bounds, 1, (uint64_t)count);
		count += 1;
	}
	fclose(file);
	return count;
}

static void Generate(const b3DynamicTree* tree, QueryData* queries)
{
	b3AABB bounds = b3DynamicTree_GetRootBounds(tree);
	b3Vec3 extents = b3AABB_Extents(bounds);
	float radius = (extents.x + extents.y + extents.z) / 3.0f;
	for (int i = 0; i < TEST_COUNT; ++i)
	{
		queries->rays[i].origin = RandomVec3(bounds.lowerBound, bounds.upperBound);
		b3Vec3 end = RandomVec3(bounds.lowerBound, bounds.upperBound);
		queries->rays[i].translation = b3Sub(end, queries->rays[i].origin);
		float scale = RandomFloatRange(0.01f, 0.2f);
		b3Vec3 center = RandomVec3(bounds.lowerBound, bounds.upperBound);
		b3Vec3 p1 = b3MulSub(center, scale, extents);
		b3Vec3 p2 = b3MulAdd(center, scale, extents);
		queries->overlaps[i].lowerBound = b3Min(p1, p2);
		queries->overlaps[i].upperBound = b3Max(p1, p2);
		queries->closest[i].center = center;
		queries->closest[i].radius = scale * radius;
	}
}

static float RayCallback(const b3RayCastInput* input, int proxyId, uint64_t userData, void* raw)
{
	(void)input;
	Traversal* traversal = raw;
	traversal->hash = Mix(Mix(traversal->hash, (uint32_t)proxyId), userData);
	traversal->count += 1;
	return 1.0f;
}

static bool QueryCallback(int proxyId, uint64_t userData, void* raw)
{
	Traversal* traversal = raw;
	traversal->hash = Mix(Mix(traversal->hash, (uint32_t)proxyId), userData);
	traversal->count += 1;
	return true;
}

static float ClosestCallback(float minimum, int proxyId, uint64_t userData, void* raw)
{
	Traversal* traversal = raw;
	traversal->hash = Mix(Mix(traversal->hash, (uint32_t)proxyId), userData);
	traversal->count += 1;
	b3AABB bounds = b3DynamicTree_GetAABB(traversal->tree, proxyId);
	b3Vec3 point = b3ClosestPointToAABB(traversal->point, bounds);
	float distance = b3DistanceSquared(traversal->point, point);
	if (distance < minimum)
	{
		traversal->closest = point;
		traversal->haveClosest = true;
	}
	return distance;
}

static void PrintQueries(const char* name, const b3DynamicTree* tree, const QueryData* queries)
{
	Traversal ray = {tree, b3Vec3_zero, b3Vec3_zero, 1469598103934665603ull, 0, false};
	b3RayCastInput input = {queries->rays[0].origin, queries->rays[0].translation, 1.0f};
	b3TreeStats stats = b3DynamicTree_RayCast(tree, &input, B3_DEFAULT_MASK_BITS, false,
		RayCallback, &ray);
	printf("ray %s %d %d %d %016llx\n", name, stats.nodeVisits, stats.leafVisits,
		ray.count, (unsigned long long)ray.hash);

	Traversal overlap = {tree, b3Vec3_zero, b3Vec3_zero, 1469598103934665603ull, 0, false};
	stats = b3DynamicTree_Query(tree, queries->overlaps[0], B3_DEFAULT_MASK_BITS, false,
		QueryCallback, &overlap);
	printf("overlap %s %d %d %d %016llx\n", name, stats.nodeVisits, stats.leafVisits,
		overlap.count, (unsigned long long)overlap.hash);

	b3Sphere query = queries->closest[0];
	float distance = query.radius * query.radius;
	Traversal closest = {tree, query.center, query.center, 1469598103934665603ull, 0, false};
	stats = b3DynamicTree_QueryClosest(tree, query.center, B3_DEFAULT_MASK_BITS, false,
		ClosestCallback, &closest, &distance);
	printf("closest %s %d %d %d %016llx %d %08x %08x %08x %08x\n", name,
		stats.nodeVisits, stats.leafVisits, closest.count, (unsigned long long)closest.hash,
		closest.haveClosest ? 1 : 0, Bits(distance), Bits(closest.closest.x),
		Bits(closest.closest.y), Bits(closest.closest.z));
}

int main(void)
{
	const char* names[3] = {"bounds01", "bounds02", "bounds03"};
	float scales[3] = {1.0f, 1.0f, 0.01f};
	for (int fileIndex = 0; fileIndex < 3; ++fileIndex)
	{
		b3DynamicTree tree = b3DynamicTree_Create(512);
		if (ReadTree(names[fileIndex], scales[fileIndex], &tree) < 0) return 2;
		b3DynamicTree_Validate(&tree);
		QueryData queries;
		Generate(&tree, &queries);
		PrintTree("initial", names[fileIndex], &tree);
		PrintQueries(names[fileIndex], &tree, &queries);
		if (fileIndex == 0)
		{
			b3DynamicTree_Rebuild(&tree, true);
			PrintTree("top-down", names[fileIndex], &tree);
		}
		b3DynamicTree_Destroy(&tree);
	}
	return 0;
}
