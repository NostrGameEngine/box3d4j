#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"
#include "world_snapshot.h"

#include <stdio.h>

int main(int argc,char**argv)
{
	if(argc!=2)return 1;b3WorldDef def=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&def);b3World*world=b3GetWorldFromId(id);b3Recording*rec=b3CreateRecording(64);b3RecBuffer buffer={0};int size=b3SerializeWorld(world,&buffer,rec);FILE*f=fopen(argv[1],"wb");if(f==NULL)return 2;fwrite(buffer.data,1,(size_t)size,f);fclose(f);uint64_t hash=B3_SNAP_FNV_INIT;for(int i=0;i<size;++i)hash=(hash^buffer.data[i])*B3_SNAP_FNV_PRIME;printf("%d %016llx\n",size,(unsigned long long)hash);b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(id);return 0;
}
