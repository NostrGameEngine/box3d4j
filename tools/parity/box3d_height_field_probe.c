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

static void PrintHeightField(const char* label, const b3HeightFieldData* hf)
{
    printf("hf %s %016llx %d %016llx %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d %d %d %d\n",
           label, (unsigned long long)hf->version, hf->byteCount, (unsigned long long)hf->hash,
           Bits(hf->aabb.lowerBound.x), Bits(hf->aabb.lowerBound.y), Bits(hf->aabb.lowerBound.z),
           Bits(hf->aabb.upperBound.x), Bits(hf->aabb.upperBound.y), Bits(hf->aabb.upperBound.z),
           Bits(hf->minHeight), Bits(hf->maxHeight), Bits(hf->heightScale),
           Bits(hf->scale.x), Bits(hf->scale.y), Bits(hf->scale.z), hf->columnCount, hf->rowCount,
           hf->heightsOffset, hf->materialOffset, hf->flagsOffset, hf->clockwise);
    int heightCount = hf->columnCount * hf->rowCount;
    int cellCount = (hf->columnCount - 1) * (hf->rowCount - 1);
    const uint16_t* heights = b3GetHeightFieldCompressedHeights(hf);
    const uint8_t* materials = b3GetHeightFieldMaterialIndices(hf);
    const uint8_t* flags = b3GetHeightFieldFlags(hf);
    for (int i = 0; i < heightCount; ++i) printf("height %d %u\n", i, heights[i]);
    for (int i = 0; i < cellCount; ++i) printf("cell %d %u %02x %02x\n", i, materials[i], flags[2*i], flags[2*i+1]);
    for (int i = 0; i < 2 * cellCount; ++i)
    {
        if (materials[i >> 1] == B3_HEIGHT_FIELD_HOLE) continue;
        b3Triangle t = b3GetHeightFieldTriangle(hf, i);
        printf("tri %d %d %d %d %02x %u %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
               i, t.i1, t.i2, t.i3, flags[i], b3GetHeightFieldMaterial(hf, i),
               Bits(t.vertices[0].x), Bits(t.vertices[0].y), Bits(t.vertices[0].z),
               Bits(t.vertices[1].x), Bits(t.vertices[1].y), Bits(t.vertices[1].z),
               Bits(t.vertices[2].x), Bits(t.vertices[2].y), Bits(t.vertices[2].z));
    }
}

typedef struct QueryContext { int count; } QueryContext;

static bool PrintQuery(b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, void* rawContext)
{
    QueryContext* context = rawContext;
    printf("query %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x\n", context->count,
           triangleIndex, Bits(a.x), Bits(a.y), Bits(a.z), Bits(b.x), Bits(b.y), Bits(b.z),
           Bits(c.x), Bits(c.y), Bits(c.z));
    context->count += 1;
    return true;
}

static void PrintCast(const char* label, b3CastOutput output)
{
    printf("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d\n", label, output.hit,
           Bits(output.fraction), Bits(output.point.x), Bits(output.point.y), Bits(output.point.z),
           Bits(output.normal.x), Bits(output.normal.y), Bits(output.normal.z), output.iterations,
           output.triangleIndex, output.materialIndex);
}

static void PrintInteractions(const b3HeightFieldData* hf)
{
    b3RayCastInput verticalRay = {{1.2f,2.0f,1.3f}, {0.0f,-4.0f,0.0f}, 1.0f};
    PrintCast("vertical-ray", b3RayCastHeightField(hf, &verticalRay));
    b3RayCastInput diagonalRay = {{-1.0f,2.0f,-1.0f}, {8.0f,-4.0f,10.0f}, 1.0f};
    PrintCast("diagonal-ray", b3RayCastHeightField(hf, &diagonalRay));
    b3Vec3 castPoint = {1.2f,2.0f,1.3f};
    b3ShapeCastInput cast = {{&castPoint, 1, 0.2f}, {0.0f,-4.0f,0.0f}, 1.0f, false};
    PrintCast("shape", b3ShapeCastHeightField(hf, &cast));
    b3Vec3 point = {1.2f, 0.1f, 1.3f};
    b3ShapeProxy proxy = {&point, 1, 0.2f};
    printf("overlap %d ", b3OverlapHeightField(hf, b3Transform_identity, &proxy));
    point.y = 3.0f;
    printf("%d\n", b3OverlapHeightField(hf, b3Transform_identity, &proxy));
    b3PlaneResult planes[8];
    b3Capsule mover = {{1.0f, 0.2f, 1.0f}, {1.4f, 0.2f, 1.4f}, 0.3f};
    int planeCount = b3CollideMoverAndHeightField(planes, 8, hf, &mover);
    printf("mover %d\n", planeCount);
    for (int i = 0; i < planeCount; ++i)
    {
        printf("plane %d %08x %08x %08x %08x %08x %08x %08x\n", i,
               Bits(planes[i].plane.normal.x), Bits(planes[i].plane.normal.y), Bits(planes[i].plane.normal.z),
               Bits(planes[i].plane.offset), Bits(planes[i].point.x), Bits(planes[i].point.y), Bits(planes[i].point.z));
    }
    QueryContext context = {0};
    b3AABB bounds = {{0.5f,-0.1f,0.5f}, {2.5f,0.1f,2.5f}};
    b3QueryHeightField(hf, bounds, PrintQuery, &context);
    printf("query-count %d\n", context.count);
}

int main(void)
{
    float heights[12] = {-1.5f, -0.2f, 0.8f, 2.0f, -1.0f, 0.1f, 1.2f, 1.8f, -0.5f, 0.4f, 1.5f, 2.5f};
    uint8_t materials[6] = {2, 3, B3_HEIGHT_FIELD_HOLE, 5, 7, 9};
    b3HeightFieldDef def = {0};
    def.heights = heights; def.materialIndices = materials; def.scale = (b3Vec3){0.5f, 2.0f, 1.5f};
    def.countX = 4; def.countZ = 3; def.globalMinimumHeight = -2.0f; def.globalMaximumHeight = 2.0f;
    b3HeightFieldData* hf = b3CreateHeightField(&def); PrintHeightField("generic", hf); b3DestroyHeightField(hf);
    def.clockwiseWinding = true;
    hf = b3CreateHeightField(&def); PrintHeightField("clockwise", hf); b3DestroyHeightField(hf);
    hf = b3CreateGrid(5, 6, (b3Vec3){1.0f, 0.25f, 2.0f}, true); PrintHeightField("grid", hf); PrintInteractions(hf); b3DestroyHeightField(hf);
    hf = b3CreateWave(5, 6, (b3Vec3){1.0f, 0.25f, 2.0f}, 0.2f, 0.3f, true); PrintHeightField("wave", hf); b3DestroyHeightField(hf);
    return 0;
}
