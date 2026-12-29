#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>

int main(int argc,char**argv)
{
	if(argc!=4)return 1;int targetIndex=atoi(argv[2]),targetGeneration=atoi(argv[3]);if(targetIndex<1||targetIndex>B3_MAX_WORLDS||targetGeneration<0)return 1;b3WorldDef worldDef=b3DefaultWorldDef();b3WorldId holders[B3_MAX_WORLDS]={0};for(int i=1;i<targetIndex;++i)holders[i-1]=b3CreateWorld(&worldDef);for(int i=0;i<targetGeneration;++i){b3WorldId burn=b3CreateWorld(&worldDef);b3DestroyWorld(burn);}b3WorldId world=b3CreateWorld(&worldDef);b3Recording*recording=b3CreateRecording(64);b3World_StartRecording(world,recording);b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.type=b3_dynamicBody;b3BodyId body=b3CreateBody(world,&bodyDef);b3ShapeDef shapeDef=b3DefaultShapeDef();shapeDef.density=800.0f;b3Capsule capsule={.center1={-0.5f,0.0f,0.25f},.center2={0.75f,1.0f,-0.25f},.radius=0.4f};b3CreateCapsuleShape(body,&shapeDef,&capsule);b3World_Step(world,1.0f/120.0f,2);b3World_StopRecording(world);int ok=b3SaveRecordingToFile(recording,argv[1]);printf("%d\n",b3Recording_GetSize(recording));b3DestroyRecording(recording);b3DestroyWorld(world);for(int i=0;i<targetIndex-1;++i)b3DestroyWorld(holders[i]);return ok?0:2;
}
