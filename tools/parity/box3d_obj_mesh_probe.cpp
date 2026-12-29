// SPDX-License-Identifier: MIT
#include <cstdint>
#include <cstdio>
#include <cstring>

#define TINYOBJLOADER_IMPLEMENTATION
#define TINYOBJLOADER_USE_MAPBOX_EARCUT
#include "tiny_obj_loader.h"

static uint64_t AddByte(uint64_t hash, uint8_t value)
{
	return (hash ^ value) * UINT64_C(1099511628211);
}

static uint64_t AddWord(uint64_t hash, uint32_t value)
{
	for (int i = 0; i < 4; ++i) hash = AddByte(hash, uint8_t(value >> (8 * i)));
	return hash;
}

int main(int argc, char** argv)
{
	if (argc != 2) return 2;
	tinyobj::ObjReaderConfig config;
	config.triangulate = true;
	tinyobj::ObjReader reader;
	if (!reader.ParseFromFile(argv[1], config)) return 3;
	const tinyobj::attrib_t& attrib = reader.GetAttrib();
	const std::vector<tinyobj::shape_t>& shapes = reader.GetShapes();
	uint64_t vertexHash = UINT64_C(1469598103934665603);
	for (float value : attrib.vertices)
	{
		uint32_t bits;
		memcpy(&bits, &value, sizeof(bits));
		vertexHash = AddWord(vertexHash, bits);
	}
	uint64_t indexHash = UINT64_C(1469598103934665603);
	uint64_t materialHash = UINT64_C(1469598103934665603);
	int triangleCount = 0;
	int materialIndex = 0;
	for (const tinyobj::shape_t& shape : shapes)
	{
		int baseIndex = 0;
		for (unsigned char count : shape.mesh.num_face_vertices)
		{
			if (count == 3)
			{
				for (int i = 0; i < 3; ++i)
				{
					indexHash = AddWord(indexHash,
						uint32_t(shape.mesh.indices[baseIndex + i].vertex_index));
				}
				materialHash = AddByte(materialHash, uint8_t(materialIndex));
				materialIndex = (materialIndex + 1) % 3;
				triangleCount += 1;
			}
			baseIndex += count;
		}
	}
	printf("obj %zu %d %016llx %016llx %016llx\n", attrib.vertices.size() / 3,
		triangleCount, (unsigned long long)vertexHash, (unsigned long long)indexHash,
		(unsigned long long)materialHash);
	return 0;
}
