// SPDX-License-Identifier: MIT

#include "box3d/collision.h"
#include "shape.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintMesh(const char* label, const b3MeshData* mesh)
{
    printf("%s %016llx %d %016llx %08x %d %d %d %d %d %d %d %d %d %d %d\n", label,
           (unsigned long long)mesh->version, mesh->byteCount, (unsigned long long)mesh->hash, Bits(mesh->surfaceArea),
           mesh->treeHeight, mesh->degenerateCount, mesh->nodeOffset, mesh->nodeCount,
           mesh->vertexOffset, mesh->vertexCount, mesh->triangleOffset, mesh->triangleCount,
           mesh->materialOffset, mesh->materialCount, mesh->flagsOffset);
    printf("bounds %08x %08x %08x %08x %08x %08x height %d\n",
           Bits(mesh->bounds.lowerBound.x), Bits(mesh->bounds.lowerBound.y), Bits(mesh->bounds.lowerBound.z),
           Bits(mesh->bounds.upperBound.x), Bits(mesh->bounds.upperBound.y), Bits(mesh->bounds.upperBound.z), b3GetHeight(mesh));
    const b3MeshNode* nodes = b3GetMeshNodes(mesh);
    for (int i = 0; i < mesh->nodeCount; ++i)
    {
        const b3MeshNode* n = nodes + i;
        printf("n %d %08x %08x %08x %08x %08x %08x %u %u %u %u %u\n", i,
               Bits(n->lowerBound.x), Bits(n->lowerBound.y), Bits(n->lowerBound.z),
               Bits(n->upperBound.x), Bits(n->upperBound.y), Bits(n->upperBound.z),
               n->data.asNode.axis, n->data.asNode.childOffset, n->data.asLeaf.type,
               n->data.asLeaf.triangleCount, n->triangleOffset);
    }
    const b3Vec3* vertices = b3GetMeshVertices(mesh);
    for (int i = 0; i < mesh->vertexCount; ++i)
    {
        printf("v %d %08x %08x %08x\n", i, Bits(vertices[i].x), Bits(vertices[i].y), Bits(vertices[i].z));
    }
    const b3MeshTriangle* triangles = b3GetMeshTriangles(mesh);
    const uint8_t* materials = b3GetMeshMaterialIndices(mesh);
    const uint8_t* flags = b3GetMeshFlags(mesh);
    for (int i = 0; i < mesh->triangleCount; ++i)
    {
        printf("t %d %d %d %d %u %02x\n", i, triangles[i].index1, triangles[i].index2,
               triangles[i].index3, materials[i], flags[i]);
    }
}

static void PrintSummary(const char* label, const b3MeshData* mesh)
{
    unsigned flagSum = 0, materialSum = 0;
    const uint8_t* flags = b3GetMeshFlags(mesh);
    const uint8_t* materials = b3GetMeshMaterialIndices(mesh);
    for (int i = 0; i < mesh->triangleCount; ++i) { flagSum += flags[i]; materialSum += materials[i]; }
    printf("proc %s %d %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %u %u\n",
           label, mesh->byteCount, (unsigned long long)mesh->hash, mesh->nodeCount, mesh->vertexCount, mesh->triangleCount,
           mesh->treeHeight, Bits(mesh->surfaceArea), Bits(mesh->bounds.lowerBound.x), Bits(mesh->bounds.lowerBound.y),
           Bits(mesh->bounds.lowerBound.z), Bits(mesh->bounds.upperBound.x), Bits(mesh->bounds.upperBound.y),
           Bits(mesh->bounds.upperBound.z), flagSum, materialSum);
}

static void PrintCast(const char* label, b3CastOutput output)
{
    printf("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d\n", label, output.hit,
           Bits(output.fraction), Bits(output.point.x), Bits(output.point.y), Bits(output.point.z),
           Bits(output.normal.x), Bits(output.normal.y), Bits(output.normal.z), output.iterations,
           output.triangleIndex, output.materialIndex);
}

typedef struct QueryContext
{
    int count;
} QueryContext;

static bool PrintQueryTriangle(b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, void* rawContext)
{
    QueryContext* context = rawContext;
    printf("query %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x\n", context->count,
           triangleIndex, Bits(a.x), Bits(a.y), Bits(a.z), Bits(b.x), Bits(b.y), Bits(b.z),
           Bits(c.x), Bits(c.y), Bits(c.z));
    context->count += 1;
    return true;
}

static void PrintQueries(const b3MeshData* data)
{
    b3Mesh shape = {data, {-2.0f, 1.5f, 0.5f}};
    b3RayCastInput ray = {{0.0f, 3.0f, 0.0f}, {0.0f, -6.0f, 0.0f}, 1.0f};
    PrintCast("ray", b3RayCastMesh(&shape, &ray));

    b3Vec3 point = {0.2f, 3.0f, 0.1f};
    b3ShapeCastInput cast = {{&point, 1, 0.25f}, {0.0f, -5.0f, 0.0f}, 1.0f, false};
    PrintCast("shape", b3ShapeCastMesh(&shape, &cast));

    b3ShapeProxy overlapProxy = {&point, 1, 0.25f};
    b3Transform overlapTransform = {{0.2f, 1.45f, 0.1f}, b3Quat_identity};
    printf("overlap %d ", b3OverlapMesh(&shape, overlapTransform, &overlapProxy));
    overlapTransform.p.y = -4.0f;
    printf("%d\n", b3OverlapMesh(&shape, overlapTransform, &overlapProxy));

    b3PlaneResult planes[8];
    b3Capsule mover = {{-0.2f, 1.7f, 0.0f}, {0.2f, 1.7f, 0.0f}, 0.3f};
    int planeCount = b3CollideMoverAndMesh(planes, 8, &shape, &mover);
    printf("mover %d\n", planeCount);
    for (int i = 0; i < planeCount; ++i)
    {
        printf("plane %d %08x %08x %08x %08x %08x %08x %08x\n", i,
               Bits(planes[i].plane.normal.x), Bits(planes[i].plane.normal.y), Bits(planes[i].plane.normal.z),
               Bits(planes[i].plane.offset), Bits(planes[i].point.x), Bits(planes[i].point.y), Bits(planes[i].point.z));
    }

    QueryContext context = {0};
    b3AABB bounds = {{-0.5f, 1.4f, -0.5f}, {0.5f, 1.6f, 0.5f}};
    b3QueryMesh(&shape, bounds, PrintQueryTriangle, &context);
    printf("query-count %d\n", context.count);
}

int main(void)
{
    b3Vec3 vertices[9];
    int index = 0;
    for (int z = 0; z < 3; ++z)
    {
        for (int x = 0; x < 3; ++x)
        {
            vertices[index++] = (b3Vec3){(float)x - 1.0f, 0.1f * (float)(x * z), (float)z - 1.0f};
        }
    }
    int indices[24];
    uint8_t materials[8];
    index = 0;
    int triangle = 0;
    for (int z = 0; z < 2; ++z)
    {
        for (int x = 0; x < 2; ++x)
        {
            int i1 = z * 3 + x;
            int i2 = i1 + 1;
            int i3 = i1 + 3;
            int i4 = i3 + 1;
            indices[index++] = i1; indices[index++] = i3; indices[index++] = i2;
            materials[triangle] = (uint8_t)(triangle % 3); triangle++;
            indices[index++] = i2; indices[index++] = i3; indices[index++] = i4;
            materials[triangle] = (uint8_t)(triangle % 3); triangle++;
        }
    }
    b3MeshDef def = {0};
    def.vertices = vertices; def.vertexCount = 9; def.indices = indices; def.triangleCount = 8;
    def.materialIndices = materials; def.identifyEdges = true;
    b3MeshData* mesh = b3CreateMesh(&def, NULL, 0);
    PrintMesh("sah", mesh);
    b3DestroyMesh(mesh);

    b3Vec3 weldVertices[5] = {{0,0,0}, {1,0,0}, {0,0,1}, {0.0001f,0,0}, {1,0,1}};
    int weldIndices[6] = {0,2,1, 3,4,2};
    uint8_t weldMaterials[2] = {4, 7};
    def = (b3MeshDef){0};
    def.vertices = weldVertices; def.vertexCount = 5; def.indices = weldIndices; def.triangleCount = 2;
    def.materialIndices = weldMaterials; def.weldVertices = true; def.weldTolerance = 0.001f;
    def.useMedianSplit = true; def.identifyEdges = true;
    mesh = b3CreateMesh(&def, NULL, 0);
    PrintMesh("weld", mesh);
    b3DestroyMesh(mesh);
    mesh = b3CreateGridMesh(3, 2, 0.5f, 3, true); PrintSummary("grid", mesh); b3DestroyMesh(mesh);
    mesh = b3CreateWaveMesh(3, 2, 0.5f, 0.2f, 0.3f, 0.4f); PrintSummary("wave", mesh); b3DestroyMesh(mesh);
    mesh = b3CreateTorusMesh(4, 5, 2.0f, 0.5f); PrintSummary("torus", mesh); b3DestroyMesh(mesh);
    mesh = b3CreateBoxMesh((b3Vec3){1,2,3}, (b3Vec3){0.5f,1,1.5f}, true); PrintSummary("box", mesh); b3DestroyMesh(mesh);
    mesh = b3CreateHollowBoxMesh((b3Vec3){1,2,3}, (b3Vec3){0.5f,1,1.5f}); PrintSummary("hollow", mesh); b3DestroyMesh(mesh);
    mesh = b3CreatePlatformMesh((b3Vec3){1,2,3}, 2.0f, 1.0f, 3.0f); PrintSummary("platform", mesh); b3DestroyMesh(mesh);
    mesh = b3CreateBoxMesh((b3Vec3){0,0,0}, (b3Vec3){1,1,1}, true); PrintQueries(mesh); b3DestroyMesh(mesh);
    return 0;
}
