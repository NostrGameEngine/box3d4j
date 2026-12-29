#include <box3d/box3d.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t fbits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void print_vec3(b3Vec3 value)
{
	printf(" %08x %08x %08x", fbits(value.x), fbits(value.y), fbits(value.z));
}

static void print_pos(b3Pos value)
{
	printf(" %08x %08x %08x", fbits(value.x), fbits(value.y), fbits(value.z));
}

static void print_player_state(const char* label, b3RecPlayer* player, b3WorldId initialWorld)
{
	int bodyCount = b3RecPlayer_GetBodyCount(player);
	b3WorldId world = b3RecPlayer_GetWorldId(player);
	printf("%s %d %d %d %d %d", label, b3RecPlayer_GetFrame(player),
		b3RecPlayer_IsAtEnd(player) ? 1 : 0,
		b3RecPlayer_HasDiverged(player) ? 1 : 0,
		b3RecPlayer_GetDivergeFrame(player), bodyCount);
	for (int i = 0; i < bodyCount; ++i) {
		b3BodyId id = b3RecPlayer_GetBodyId(player, i);
		printf(" %d %u", id.index1, id.generation);
	}
	int stableWorld = world.index1 == initialWorld.index1 && world.generation == initialWorld.generation;
	printf(" %d %d %d\n", b3RecPlayer_GetFrameQueryCount(player),
		b3RecPlayer_GetKeyframeBytes(player) > 0 ? 1 : 0, stableWorld);
}

int main(int argc, char** argv)
{
	if (argc != 2) return 1;
	b3Recording* recording = b3LoadRecordingFromFile(argv[1]);
	if (recording == NULL) return 2;
	b3RecPlayer* player = b3CreatePlayer(
		b3Recording_GetData(recording), b3Recording_GetSize(recording), 1);
	if (player == NULL) {
		b3DestroyRecording(recording);
		return 3;
	}
	b3WorldId initialWorld = b3RecPlayer_GetWorldId(player);
	b3RecPlayerInfo info = b3RecPlayer_GetInfo(player);
	printf("I %d %d %08x %d %08x", info.frameCount, info.workerCount,
		fbits(info.timeStep), info.subStepCount, fbits(info.lengthScale));
	print_vec3(info.bounds.lowerBound);
	print_vec3(info.bounds.upperBound);
	printf("\n");

	while (b3RecPlayer_StepFrame(player)) {
		int bodyCount = b3RecPlayer_GetBodyCount(player);
		int queryCount = b3RecPlayer_GetFrameQueryCount(player);
		printf("F %d %d %d %d %d", b3RecPlayer_GetFrame(player),
			b3RecPlayer_IsAtEnd(player) ? 1 : 0,
			b3RecPlayer_HasDiverged(player) ? 1 : 0,
			b3RecPlayer_GetDivergeFrame(player), bodyCount);
		for (int i = 0; i < bodyCount; ++i) {
			b3BodyId id = b3RecPlayer_GetBodyId(player, i);
			printf(" %d %u", id.index1, id.generation);
		}
		printf(" %d\n", queryCount);
		for (int i = 0; i < queryCount; ++i) {
			b3RecQueryInfo query = b3RecPlayer_GetFrameQuery(player, i);
			printf("Q %d %d %016llx %016llx %d %016llx %016llx %s", i,
				(int)query.type, (unsigned long long)query.filter.categoryBits,
				(unsigned long long)query.filter.maskBits, query.hitCount,
				(unsigned long long)query.key, (unsigned long long)query.id,
				query.name != NULL ? query.name : "-");
			print_vec3(query.aabb.lowerBound);
			print_vec3(query.aabb.upperBound);
			print_pos(query.origin);
			print_vec3(query.translation);
			printf("\n");
			for (int j = 0; j < query.hitCount; ++j) {
				b3RecQueryHit hit = b3RecPlayer_GetFrameQueryHit(player, i, j);
				printf("H %d %d %d %u", i, j, hit.shape.index1, hit.shape.generation);
				// Overlaps record only shape IDs. Native hit scratch leaves the cast fields uninitialized.
				if (query.type == b3_recQueryOverlapAABB || query.type == b3_recQueryOverlapShape) {
					printf("\n");
					continue;
				}
				print_pos(hit.point);
				print_vec3(hit.normal);
				printf(" %08x\n", fbits(hit.fraction));
			}
		}
	}
	printf("E %d %d %d %d\n", b3RecPlayer_GetFrame(player),
		b3RecPlayer_IsAtEnd(player) ? 1 : 0,
		b3RecPlayer_HasDiverged(player) ? 1 : 0,
		b3RecPlayer_GetDivergeFrame(player));
	b3RecPlayer_SetKeyframePolicy(player, 64u * 1024u * 1024u, 1);
	printf("K %zu %d %d %d\n", b3RecPlayer_GetKeyframeBudget(player),
		b3RecPlayer_GetKeyframeMinInterval(player), b3RecPlayer_GetKeyframeInterval(player),
		b3RecPlayer_GetKeyframeBytes(player) > 0 ? 1 : 0);
	b3RecPlayer_Restart(player);
	b3RecPlayer_SeekFrame(player, 2);
	print_player_state("S", player, initialWorld);
	b3RecPlayer_SeekFrame(player, 1);
	print_player_state("R", player, initialWorld);
	b3RecPlayer_SeekFrame(player, 3);
	print_player_state("T", player, initialWorld);
	b3DestroyPlayer(player);
	b3DestroyRecording(recording);
	return 0;
}
