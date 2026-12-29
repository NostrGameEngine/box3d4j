#include <box3d/box3d.h>

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value){uint32_t bits;memcpy(&bits,&value,4);return bits;}
static void Segment(b3Pos a,b3Pos b,b3HexColor color,void* context){(void)context;printf("s %08x %08x %08x %08x %08x %08x %06x\n",Bits((float)a.x),Bits((float)a.y),Bits((float)a.z),Bits((float)b.x),Bits((float)b.y),Bits((float)b.z),color&0xFFFFFF);}
static void Point(b3Pos p,float size,b3HexColor color,void* context){(void)context;printf("p %08x %08x %08x %08x %06x\n",Bits((float)p.x),Bits((float)p.y),Bits((float)p.z),Bits(size),color&0xFFFFFF);}

static b3BodyId Body(b3WorldId worldId,b3BodyType type,float x,float radius)
{
	b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.type=type;bodyDef.position=(b3Vec3){x,0,0};
	b3BodyId body=b3CreateBody(worldId,&bodyDef);b3ShapeDef shapeDef=b3DefaultShapeDef();
	b3Sphere sphere={.center={0,0,0},.radius=radius};b3CreateSphereShape(body,&shapeDef,&sphere);return body;
}

static b3DebugDraw Draw(void){b3DebugDraw draw=b3DefaultDebugDraw();draw.DrawSegmentFcn=Segment;draw.DrawPointFcn=Point;draw.drawContacts=true;return draw;}

int main(void)
{
	b3WorldDef worldDef=b3DefaultWorldDef();worldDef.gravity=(b3Vec3){0,0,0};b3WorldId worldId=b3CreateWorld(&worldDef);
	Body(worldId,b3_staticBody,0,1);Body(worldId,b3_dynamicBody,1.25f,.5f);b3World_Step(worldId,1.0f/60.0f,1);
	b3DebugDraw draw=Draw();puts("normal");draw.drawContactNormals=true;b3World_Draw(worldId,&draw,UINT64_MAX);
	draw=Draw();puts("force");draw.drawContactForces=true;b3World_Draw(worldId,&draw,UINT64_MAX);
	draw=Draw();puts("graph");draw.drawGraphColors=true;b3World_Draw(worldId,&draw,UINT64_MAX);
	b3DestroyWorld(worldId);return 0;
}
