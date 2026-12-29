#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"
#include "world_snapshot.h"

#include <stdio.h>

int main(int argc,char**argv)
{
	if(argc!=2)return 1;b3WorldDef worldDef=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&worldDef);b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.position=(b3Vec3){-1.0f,2.0f,4.0f};b3BodyId body=b3CreateBody(id,&bodyDef);b3ShapeDef shapeDef=b3DefaultShapeDef();shapeDef.density=625.0f;shapeDef.baseMaterial.friction=0.45f;shapeDef.enableContactEvents=true;b3Capsule capsule={.center1={-0.5f,0.25f,1.0f},.center2={1.5f,-0.75f,2.0f},.radius=0.6f};b3CreateCapsuleShape(body,&shapeDef,&capsule);b3World*world=b3GetWorldFromId(id);b3Recording*rec=b3CreateRecording(64);b3RecBuffer buffer={0};int size=b3SerializeWorld(world,&buffer,rec);FILE*f=fopen(argv[1],"wb");if(f==NULL)return 2;fwrite(buffer.data,1,(size_t)size,f);fclose(f);printf("%d\n",size);b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(id);return 0;
}
