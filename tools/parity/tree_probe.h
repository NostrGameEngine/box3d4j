// SPDX-License-Identifier: MIT
#pragma once

#include "broad_phase.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t TreeBits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintPairedNodes(const b3TreeNode* nodes, int count, const int32_t* parents)
{
    for (int i = 0; i < count; ++i)
    {
        const b3TreeNode* node = nodes + i;
        printf("node %d %08x %d %08x %08x %08x %08x %08x %08x", i, node->flagIndex,
               node->height, TreeBits(node->aabb.lowerBound.x), TreeBits(node->aabb.lowerBound.y),
               TreeBits(node->aabb.lowerBound.z), TreeBits(node->aabb.upperBound.x),
               TreeBits(node->aabb.upperBound.y), TreeBits(node->aabb.upperBound.z));
        if (parents != NULL) printf(" %d", parents[i]);
        printf("\n");
    }
}

static void PrintPairedTree(const b3DynamicTree* tree)
{
    b3AABB root = b3DynamicTree_GetRootBounds(tree);
    printf("tree %016llx %d %d %d %d %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %d\n",
           (unsigned long long)tree->version, tree->nodeEnd, tree->nodeCapacity, tree->pairFreeList,
           tree->proxyCount, tree->proxyCapacity, tree->proxyFreeList, tree->rebuildCapacity,
           tree->dfsOrdered, b3DynamicTree_GetHeight(tree), TreeBits(b3DynamicTree_GetAreaRatio(tree)),
           TreeBits(root.lowerBound.x), TreeBits(root.lowerBound.y), TreeBits(root.lowerBound.z),
           TreeBits(root.upperBound.x), TreeBits(root.upperBound.y), TreeBits(root.upperBound.z),
           b3DynamicTree_GetByteCount(tree));
    PrintPairedNodes(tree->nodes, tree->nodeEnd, tree->parents);
    for (int i = 0; i < tree->proxyCapacity; ++i)
    {
        const b3TreeProxy* proxy = tree->proxies + i;
        printf("proxy %d %016llx %016llx %d %d\n", i, (unsigned long long)proxy->userData,
               (unsigned long long)proxy->categoryBits, proxy->node, proxy->next);
    }
}

static int CountMoved(const b3BroadPhase* bp)
{
    int count = 0;
    for (int type = 0; type < b3_bodyTypeCount; ++type)
    {
        const b3DynamicTree* tree = bp->trees + type;
        for (int i = 0; i < tree->proxyCapacity; ++i)
        {
            int node = tree->proxies[i].node;
            if (node != B3_NULL_INDEX && b3IsNodeMoved(tree->nodes + node)) count += 1;
        }
    }
    return count;
}

static void PrintMoved(const b3BroadPhase* bp)
{
    printf("moves %d\n", CountMoved(bp));
    for (int type = 0; type < b3_bodyTypeCount; ++type)
    {
        const b3DynamicTree* tree = bp->trees + type;
        int* ids = malloc((size_t)(tree->proxyCount + 1) * sizeof(int));
        int count = b3DynamicTree_GatherMovedProxies(tree, ids);
        for (int i = 0; i < count; ++i) printf("move %d %d %d\n", type, i, ids[i]);
        free(ids);
    }
}
