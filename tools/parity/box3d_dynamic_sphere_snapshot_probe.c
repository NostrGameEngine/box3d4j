#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"
#include "world_snapshot.h"

#include <stdio.h>

int main(int argc,char**argv)
{
	if(argc!=2)return 1;b3WorldDef worldDef=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&worldDef);b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.type=b3_dynamicBody;bodyDef.position=(b3Vec3){3.0f,-2.0f,1.0f};bodyDef.linearVelocity=(b3Vec3){1.0f,2.0f,-1.0f};bodyDef.angularVelocity=(b3Vec3){0.5f,-0.25f,0.75f};b3BodyId body=b3CreateBody(id,&bodyDef);b3ShapeDef shapeDef=b3DefaultShapeDef();shapeDef.density=900.0f;shapeDef.baseMaterial.friction=0.42f;b3Sphere sphere={.center={0.5f,-0.25f,0.75f},.radius=1.1f};b3CreateSphereShape(body,&shapeDef,&sphere);b3World*world=b3GetWorldFromId(id);b3Recording*rec=b3CreateRecording(64);b3RecBuffer buffer={0};int size=b3SerializeWorld(world,&buffer,rec);FILE*f=fopen(argv[1],"wb");if(f==NULL)return 2;fwrite(buffer.data,1,(size_t)size,f);fclose(f);printf("%d\n",size);b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(id);return 0;
}
