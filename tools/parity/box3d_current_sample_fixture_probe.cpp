#include "sample_lock.h"
// SPDX-License-Identifier: MIT
// Physics setup extracted from pinned 804557e samples; renderer and timing UI omitted.
#include "box3d/box3d.h"
#include <cstdio>
struct SampleContext { bool restart=false; };
struct MechanicalEnergy { float Total() const { return 0; } };
static MechanicalEnergy MeasureEnergy(b3WorldId,const b3BodyId*,int){ return {}; }
extern "C" void Emit(b3WorldId,int);
struct Sample {
 b3WorldId m_worldId;SampleContext* m_context;
 Sample(SampleContext*c):m_context(c){auto d=b3DefaultWorldDef();d.workerCount=1;m_worldId=b3CreateWorld(&d);}
 ~Sample(){b3DestroyWorld(m_worldId);}
 b3BodyId AddGroundBox(float e){auto d=b3DefaultBodyDef();d.name="ground";d.position={0,-1,0};auto id=b3CreateBody(m_worldId,&d);auto s=b3DefaultShapeDef();auto h=b3MakeBoxHull(e,1,e);b3CreateHullShape(id,&s,&h.base);return id;}
 void SetGroundShape(b3ShapeId){}
 void CreateWorld(const b3Capacity*) { b3DestroyWorld(m_worldId);auto d=b3DefaultWorldDef();d.workerCount=1;m_worldId=b3CreateWorld(&d);}
};
static const b3Vec3 s_metalWheel1Verts[317] = {
	{ 0.010279f, 0.086341f, 0.051768f },	{ -0.010314f, -0.084708f, 0.051804f },	{ 0.010279f, -0.084708f, 0.051768f },
	{ -0.010314f, 0.086341f, 0.051804f },	{ 0.029138f, -0.084708f, -0.043911f },	{ 0.043724f, -0.084708f, -0.029376f },
	{ 0.010098f, -0.084708f, -0.051759f },	{ -0.010494f, -0.084708f, -0.051723f }, { 0.051638f, -0.084708f, -0.010364f },
	{ 0.051674f, -0.084708f, 0.010229f },	{ 0.043827f, -0.084708f, 0.029268f },	{ 0.029291f, -0.084708f, 0.043855f },
	{ -0.029353f, -0.084708f, 0.043957f },	{ -0.051889f, -0.084708f, -0.010183f }, { -0.051853f, -0.084708f, 0.010409f },
	{ -0.043939f, -0.084708f, 0.029421f },	{ -0.029506f, -0.084708f, -0.043809f }, { -0.044042f, -0.084708f, -0.029222f },
	{ -0.029353f, 0.086341f, 0.043957f },	{ 0.043724f, 0.086341f, -0.029376f },	{ 0.029138f, 0.086341f, -0.043911f },
	{ 0.010098f, 0.086341f, -0.051759f },	{ 0.051638f, 0.086341f, -0.010364f },	{ 0.051674f, 0.086341f, 0.010229f },
	{ -0.044042f, 0.086341f, -0.029222f },	{ 0.043827f, 0.086341f, 0.029268f },	{ -0.051889f, 0.086341f, -0.010183f },
	{ -0.043939f, 0.086341f, 0.029421f },	{ -0.029506f, 0.086341f, -0.043809f },	{ 0.035354f, 0.070897f, 0.035658f },
	{ 0.035354f, -0.069397f, 0.035658f },	{ -0.035498f, 0.070897f, 0.035658f },	{ -0.035498f, -0.069397f, 0.035658f },
	{ 0.035354f, -0.069397f, 0.365503f },	{ 0.035354f, 0.070897f, 0.365503f },	{ -0.035498f, 0.070897f, 0.365503f },
	{ -0.035498f, -0.069397f, 0.365503f },	{ 0.035354f, 0.070897f, -0.365033f },	{ 0.035354f, -0.069397f, -0.365033f },
	{ -0.035498f, 0.070897f, -0.365033f },	{ -0.035498f, -0.069397f, -0.365033f }, { 0.035354f, -0.069397f, -0.035187f },
	{ 0.035354f, 0.070897f, -0.035187f },	{ -0.035498f, 0.070897f, -0.035187f },	{ -0.035498f, -0.069397f, -0.035187f },
	{ -0.035494f, -0.069397f, -0.035191f }, { -0.365340f, -0.069397f, -0.035191f }, { -0.035494f, 0.070897f, -0.035191f },
	{ -0.365340f, 0.070897f, -0.035191f },	{ -0.365340f, -0.069397f, 0.035661f },	{ -0.035494f, -0.069397f, 0.035661f },
	{ -0.035494f, 0.070897f, 0.035661f },	{ -0.365340f, 0.070897f, 0.035661f },	{ 0.035350f, 0.070897f, -0.035191f },
	{ 0.365196f, 0.070897f, -0.035191f },	{ 0.035350f, -0.069397f, -0.035191f },	{ 0.365196f, -0.069397f, -0.035191f },
	{ 0.365196f, 0.070897f, 0.035661f },	{ 0.035350f, 0.070897f, 0.035661f },	{ 0.035350f, -0.069397f, 0.035661f },
	{ 0.365196f, -0.069397f, 0.035661f },	{ -0.070802f, 0.086337f, 0.355420f },	{ -0.070802f, -0.084705f, 0.355420f },
	{ -0.097081f, 0.086335f, 0.487537f },	{ -0.097081f, -0.084704f, 0.487537f },	{ -0.000108f, 0.086337f, 0.362383f },
	{ -0.000108f, 0.086335f, 0.497088f },	{ -0.000108f, -0.084704f, 0.497088f },	{ -0.000108f, -0.084705f, 0.362383f },
	{ -0.138787f, -0.084705f, 0.334799f },	{ -0.138787f, 0.086337f, 0.334799f },	{ -0.070810f, -0.084705f, 0.355419f },
	{ -0.070810f, 0.086337f, 0.355419f },	{ -0.097090f, 0.086335f, 0.487536f },	{ -0.190336f, 0.086335f, 0.459250f },
	{ -0.190336f, -0.084704f, 0.459250f },	{ -0.097090f, -0.084704f, 0.487536f },	{ -0.138795f, 0.086337f, 0.334796f },
	{ -0.138795f, -0.084705f, 0.334796f },	{ -0.201442f, 0.086337f, 0.301310f },	{ -0.201442f, -0.084705f, 0.301310f },
	{ -0.276280f, -0.084704f, 0.413313f },	{ -0.276280f, 0.086335f, 0.413313f },	{ -0.190344f, 0.086335f, 0.459247f },
	{ -0.190344f, -0.084704f, 0.459247f },	{ -0.201450f, -0.084705f, 0.301306f },	{ -0.256361f, -0.084705f, 0.256241f },
	{ -0.201450f, 0.086337f, 0.301306f },	{ -0.256361f, 0.086337f, 0.256241f },	{ -0.351612f, 0.086335f, 0.351492f },
	{ -0.351612f, -0.084704f, 0.351492f },	{ -0.276288f, 0.086335f, 0.413309f },	{ -0.276288f, -0.084704f, 0.413309f },
	{ -0.301431f, -0.084705f, 0.201325f },	{ -0.413435f, -0.084704f, 0.276163f },	{ -0.413435f, 0.086335f, 0.276163f },
	{ -0.301431f, 0.086337f, 0.201325f },	{ -0.256367f, -0.084705f, 0.256236f },	{ -0.256367f, 0.086337f, 0.256236f },
	{ -0.351618f, 0.086335f, 0.351487f },	{ -0.351618f, -0.084704f, 0.351487f },	{ -0.334922f, -0.084705f, 0.138670f },
	{ -0.459374f, -0.084704f, 0.190220f },	{ -0.459374f, 0.086335f, 0.190220f },	{ -0.334922f, 0.086337f, 0.138670f },
	{ -0.301436f, 0.086337f, 0.201318f },	{ -0.301436f, -0.084705f, 0.201318f },	{ -0.413440f, 0.086335f, 0.276156f },
	{ -0.413440f, -0.084704f, 0.276156f },	{ -0.487663f, -0.084704f, 0.096966f },	{ -0.355546f, -0.084705f, 0.070686f },
	{ -0.459377f, -0.084704f, 0.190212f },	{ -0.334926f, -0.084705f, 0.138663f },	{ -0.355546f, 0.086337f, 0.070686f },
	{ -0.334926f, 0.086337f, 0.138663f },	{ -0.487663f, 0.086335f, 0.096966f },	{ -0.459377f, 0.086335f, 0.190212f },
	{ -0.362511f, -0.084705f, -0.000016f }, { -0.355549f, -0.084705f, 0.070678f },	{ -0.497217f, -0.084704f, -0.000016f },
	{ -0.487665f, -0.084704f, 0.096957f },	{ -0.497217f, 0.086335f, -0.000016f },	{ -0.362511f, 0.086337f, -0.000016f },
	{ -0.355549f, 0.086337f, 0.070678f },	{ -0.487665f, 0.086335f, 0.096957f },	{ -0.362512f, 0.086337f, -0.000024f },
	{ -0.362512f, -0.084705f, -0.000024f }, { -0.355549f, 0.086337f, -0.070717f },	{ -0.355549f, -0.084705f, -0.070717f },
	{ -0.497217f, -0.084704f, -0.000024f }, { -0.487666f, -0.084704f, -0.096997f }, { -0.497217f, 0.086335f, -0.000024f },
	{ -0.487666f, 0.086335f, -0.096997f },	{ -0.334927f, -0.084705f, -0.138702f }, { -0.355548f, 0.086337f, -0.070726f },
	{ -0.355548f, -0.084705f, -0.070726f }, { -0.334927f, 0.086337f, -0.138702f },	{ -0.487665f, -0.084704f, -0.097005f },
	{ -0.459379f, -0.084704f, -0.190252f }, { -0.487665f, 0.086335f, -0.097005f },	{ -0.459379f, 0.086335f, -0.190252f },
	{ -0.413442f, -0.084704f, -0.276196f }, { -0.301439f, -0.084705f, -0.201358f }, { -0.334925f, -0.084705f, -0.138710f },
	{ -0.459376f, -0.084704f, -0.190260f }, { -0.334925f, 0.086337f, -0.138710f },	{ -0.301439f, 0.086337f, -0.201358f },
	{ -0.459376f, 0.086335f, -0.190260f },	{ -0.413442f, 0.086335f, -0.276196f },	{ -0.256370f, -0.084705f, -0.256276f },
	{ -0.301434f, 0.086337f, -0.201365f },	{ -0.301434f, -0.084705f, -0.201365f }, { -0.256370f, 0.086337f, -0.256276f },
	{ -0.413438f, 0.086335f, -0.276203f },	{ -0.351621f, 0.086335f, -0.351527f },	{ -0.413438f, -0.084704f, -0.276203f },
	{ -0.351621f, -0.084704f, -0.351527f }, { -0.256364f, -0.084705f, -0.256283f }, { -0.201453f, 0.086337f, -0.301347f },
	{ -0.256364f, 0.086337f, -0.256283f },	{ -0.201453f, -0.084705f, -0.301347f }, { -0.276292f, -0.084704f, -0.413350f },
	{ -0.351615f, -0.084704f, -0.351534f }, { -0.351615f, 0.086335f, -0.351534f },	{ -0.276292f, 0.086335f, -0.413350f },
	{ -0.201447f, -0.084705f, -0.301352f }, { -0.276285f, -0.084704f, -0.413355f }, { -0.138799f, -0.084705f, -0.334838f },
	{ -0.190349f, -0.084704f, -0.459289f }, { -0.276285f, 0.086335f, -0.413355f },	{ -0.201447f, 0.086337f, -0.301352f },
	{ -0.190349f, 0.086335f, -0.459289f },	{ -0.138799f, 0.086337f, -0.334838f },	{ -0.190341f, 0.086335f, -0.459293f },
	{ -0.190341f, -0.084704f, -0.459293f }, { -0.138791f, -0.084705f, -0.334842f }, { -0.138791f, 0.086337f, -0.334842f },
	{ -0.070815f, 0.086337f, -0.355462f },	{ -0.070815f, -0.084705f, -0.355462f }, { -0.097095f, 0.086335f, -0.487579f },
	{ -0.097095f, -0.084704f, -0.487579f }, { -0.070807f, 0.086337f, -0.355464f },	{ -0.097086f, 0.086335f, -0.487581f },
	{ -0.097086f, -0.084704f, -0.487581f }, { -0.070807f, -0.084705f, -0.355464f }, { -0.000113f, -0.084705f, -0.362427f },
	{ -0.000113f, 0.086337f, -0.362427f },	{ -0.000113f, 0.086335f, -0.497132f },	{ -0.000113f, -0.084704f, -0.497132f },
	{ 0.070588f, 0.086337f, -0.355465f },	{ 0.096868f, -0.084704f, -0.487582f },	{ 0.096868f, 0.086335f, -0.487582f },
	{ 0.070588f, -0.084705f, -0.355465f },	{ -0.000105f, 0.086337f, -0.362427f },	{ -0.000105f, 0.086335f, -0.497133f },
	{ -0.000105f, -0.084704f, -0.497133f }, { -0.000105f, -0.084705f, -0.362427f }, { 0.190123f, -0.084704f, -0.459294f },
	{ 0.190123f, 0.086335f, -0.459294f },	{ 0.138573f, -0.084705f, -0.334843f },	{ 0.138573f, 0.086337f, -0.334843f },
	{ 0.070597f, 0.086337f, -0.355463f },	{ 0.070597f, -0.084705f, -0.355463f },	{ 0.096876f, -0.084704f, -0.487580f },
	{ 0.096876f, 0.086335f, -0.487580f },	{ 0.201229f, -0.084705f, -0.301354f },	{ 0.276067f, -0.084704f, -0.413358f },
	{ 0.201229f, 0.086337f, -0.301354f },	{ 0.138581f, -0.084705f, -0.334840f },	{ 0.138581f, 0.086337f, -0.334840f },
	{ 0.190131f, 0.086335f, -0.459292f },	{ 0.276067f, 0.086335f, -0.413358f },	{ 0.190131f, -0.084704f, -0.459292f },
	{ 0.201236f, 0.086337f, -0.301350f },	{ 0.256147f, -0.084705f, -0.256286f },	{ 0.256147f, 0.086337f, -0.256286f },
	{ 0.201236f, -0.084705f, -0.301350f },	{ 0.351398f, -0.084704f, -0.351537f },	{ 0.351398f, 0.086335f, -0.351537f },
	{ 0.276074f, -0.084704f, -0.413353f },	{ 0.276074f, 0.086335f, -0.413353f },	{ 0.301218f, -0.084705f, -0.201369f },
	{ 0.301218f, 0.086337f, -0.201369f },	{ 0.256154f, -0.084705f, -0.256280f },	{ 0.256154f, 0.086337f, -0.256280f },
	{ 0.413221f, 0.086335f, -0.276207f },	{ 0.413221f, -0.084704f, -0.276207f },	{ 0.351405f, 0.086335f, -0.351531f },
	{ 0.351405f, -0.084704f, -0.351531f },	{ 0.334709f, 0.086337f, -0.138715f },	{ 0.301223f, 0.086337f, -0.201362f },
	{ 0.334709f, -0.084705f, -0.138715f },	{ 0.301223f, -0.084705f, -0.201362f },	{ 0.459160f, -0.084704f, -0.190264f },
	{ 0.459160f, 0.086335f, -0.190264f },	{ 0.413226f, 0.086335f, -0.276200f },	{ 0.413226f, -0.084704f, -0.276200f },
	{ 0.334713f, -0.084705f, -0.138707f },	{ 0.355333f, -0.084705f, -0.070731f },	{ 0.334713f, 0.086337f, -0.138707f },
	{ 0.355333f, 0.086337f, -0.070731f },	{ 0.459164f, 0.086335f, -0.190257f },	{ 0.487450f, 0.086335f, -0.097010f },
	{ 0.487450f, -0.084704f, -0.097010f },	{ 0.459164f, -0.084704f, -0.190257f },	{ 0.355335f, -0.084705f, -0.070722f },
	{ 0.362298f, -0.084705f, -0.000029f },	{ 0.355335f, 0.086337f, -0.070722f },	{ 0.362298f, 0.086337f, -0.000029f },
	{ 0.497003f, -0.084704f, -0.000029f },	{ 0.497003f, 0.086335f, -0.000029f },	{ 0.487452f, 0.086335f, -0.097002f },
	{ 0.487452f, -0.084704f, -0.097002f },	{ 0.362298f, -0.084705f, -0.000021f },	{ 0.497003f, -0.084704f, -0.000021f },
	{ 0.355336f, -0.084705f, 0.070673f },	{ 0.487453f, -0.084704f, 0.096952f },	{ 0.497003f, 0.086335f, -0.000021f },
	{ 0.362298f, 0.086337f, -0.000021f },	{ 0.355336f, 0.086337f, 0.070673f },	{ 0.487453f, 0.086335f, 0.096952f },
	{ 0.355334f, -0.084705f, 0.070681f },	{ 0.355334f, 0.086337f, 0.070681f },	{ 0.487451f, 0.086335f, 0.096961f },
	{ 0.487451f, -0.084704f, 0.096961f },	{ 0.334714f, -0.084705f, 0.138658f },	{ 0.459165f, -0.084704f, 0.190207f },
	{ 0.334714f, 0.086337f, 0.138658f },	{ 0.459165f, 0.086335f, 0.190207f },	{ 0.334711f, 0.086337f, 0.138666f },
	{ 0.301225f, 0.086337f, 0.201313f },	{ 0.459163f, 0.086335f, 0.190215f },	{ 0.413229f, 0.086335f, 0.276151f },
	{ 0.334711f, -0.084705f, 0.138666f },	{ 0.301225f, -0.084705f, 0.201313f },	{ 0.413229f, -0.084704f, 0.276151f },
	{ 0.459163f, -0.084704f, 0.190215f },	{ 0.301221f, -0.084705f, 0.201321f },	{ 0.256157f, -0.084705f, 0.256232f },
	{ 0.301221f, 0.086337f, 0.201321f },	{ 0.256157f, 0.086337f, 0.256232f },	{ 0.413224f, -0.084704f, 0.276159f },
	{ 0.413224f, 0.086335f, 0.276159f },	{ 0.351408f, 0.086335f, 0.351483f },	{ 0.351408f, -0.084704f, 0.351483f },
	{ 0.201240f, -0.084705f, 0.301302f },	{ 0.201240f, 0.086337f, 0.301302f },	{ 0.256151f, -0.084705f, 0.256238f },
	{ 0.256151f, 0.086337f, 0.256238f },	{ 0.351402f, 0.086335f, 0.351489f },	{ 0.351402f, -0.084704f, 0.351489f },
	{ 0.276078f, 0.086335f, 0.413305f },	{ 0.276078f, -0.084704f, 0.413305f },	{ 0.138586f, -0.084705f, 0.334793f },
	{ 0.201233f, -0.084705f, 0.301307f },	{ 0.190135f, -0.084704f, 0.459244f },	{ 0.276071f, -0.084704f, 0.413311f },
	{ 0.201233f, 0.086337f, 0.301307f },	{ 0.138586f, 0.086337f, 0.334793f },	{ 0.276071f, 0.086335f, 0.413311f },
	{ 0.190135f, 0.086335f, 0.459244f },	{ 0.138578f, -0.084705f, 0.334797f },	{ 0.070602f, -0.084705f, 0.355417f },
	{ 0.138578f, 0.086337f, 0.334797f },	{ 0.070602f, 0.086337f, 0.355417f },	{ 0.190127f, 0.086335f, 0.459248f },
	{ 0.190127f, -0.084704f, 0.459248f },	{ 0.096881f, 0.086335f, 0.487534f },	{ 0.096881f, -0.084704f, 0.487534f },
	{ 0.070593f, -0.084705f, 0.355419f },	{ 0.096873f, 0.086335f, 0.487536f },	{ 0.096873f, -0.084704f, 0.487536f },
	{ 0.070593f, 0.086337f, 0.355419f },	{ -0.000100f, 0.086337f, 0.362382f },	{ -0.000100f, 0.086335f, 0.497087f },
	{ -0.000100f, -0.084704f, 0.497087f },	{ -0.000100f, -0.084705f, 0.362382f },
};

typedef struct WheelHullSpan
{
	int offset;
	int count;
} WheelHullSpan;
static const WheelHullSpan s_metalWheel1Hulls[37] = {
	{ 0, 29 },	{ 29, 8 },	{ 37, 8 },	{ 45, 8 },	{ 53, 8 },	{ 61, 8 },	{ 69, 8 },	{ 77, 8 },	{ 85, 8 },	{ 93, 8 },
	{ 101, 8 }, { 109, 8 }, { 117, 8 }, { 125, 8 }, { 133, 8 }, { 141, 8 }, { 149, 8 }, { 157, 8 }, { 165, 8 }, { 173, 8 },
	{ 181, 8 }, { 189, 8 }, { 197, 8 }, { 205, 8 }, { 213, 8 }, { 221, 8 }, { 229, 8 }, { 237, 8 }, { 245, 8 }, { 253, 8 },
	{ 261, 8 }, { 269, 8 }, { 277, 8 }, { 285, 8 }, { 293, 8 }, { 301, 8 }, { 309, 8 },
};
#define s_metalWheel1HullCount 37

// 30 metal_wheel1 props (37-piece convex decompositions) stacked. Body-pair contact merging
// lets them settle and sleep instead of wobbling.
struct SpinningCapsule : Sample {

	explicit SpinningCapsule( SampleContext* context )
		: Sample( context )
	{
		

		m_length = 4.0f;
		m_tolerance = b3World_GetIsotropicInertiaTolerance( m_worldId );
		CreateScene();
	}
void CreateScene()
	{
		// The tolerance only applies to bodies created after it is set
		b3Capacity capacity = {};
		CreateWorld( &capacity );
		b3World_SetIsotropicInertiaTolerance( m_worldId, m_tolerance );

		AddGroundBox( 20.0f );

		float radius = 0.2f;
		float halfLength = 0.5f * m_length;
		b3Capsule capsule = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, radius };

		// Stand on the lower cap, tilted about it
		b3Quat rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 15.0f * B3_PI / 180.0f );
		b3Vec3 axis = b3RotateVector( rotation, b3Vec3_axisY );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = b3OffsetPos( { 0.0f, radius, 0.0f }, halfLength * axis );
		bodyDef.rotation = rotation;
		bodyDef.angularVelocity = 20.0f * axis;
		m_capsuleId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3CreateCapsuleShape( m_capsuleId, &shapeDef, &capsule );
	}


	b3BodyId m_capsuleId;
	float m_length;
	float m_tolerance;

};
struct ClassRing : Sample {

	explicit ClassRing( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 100.0f );

		constexpr int n = 24;
		constexpr float r = 1.0f;
		constexpr float tubeRadius = 0.1f * r;
		constexpr float axisRadius = r - tubeRadius;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, r, 0.0f };
		bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisX, 13.0f * B3_PI / 180.0f );
		bodyDef.allowFastRotation = true;
		bodyDef.enableContactRecycling = false;
		b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;

		// Band built from a loop of capsules.
		b3Vec3 vertices[n];
		float deltaAngle = 2.0f * B3_PI / n;
		b3CosSin cs = b3ComputeCosSin( deltaAngle );
		float x = axisRadius, y = 0.0f;
		for ( int i = 0; i < n; ++i )
		{
			vertices[i] = { x, y, 0.0f };
			float x2 = cs.cosine * x - cs.sine * y;
			float y2 = cs.sine * x + cs.cosine * y;
			x = x2;
			y = y2;
		}

		for ( int i = 0; i < n; ++i )
		{
			b3Capsule capsule = { vertices[i], vertices[( i + 1 ) % n], tubeRadius };
			b3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}

		// Heavy gem provides the mass asymmetry that drives the inversion
		shapeDef.density = 2.0f;
		b3Sphere sphere = { .center = { 0.0f, -0.65f * r, 0.0f }, .radius = 0.3f };
		b3CreateSphereShape( bodyId, &shapeDef, &sphere );

		b3Vec3 angularVelocity = b3RotateVector( bodyDef.rotation, { 0.0f, 100.0f, 0.0f } );
		b3Body_SetAngularVelocity( bodyId, angularVelocity );

		m_ringId = bodyId;
	}



	b3BodyId m_ringId;

};
struct OffsetKinematic : Sample {

	explicit OffsetKinematic( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 20.0f );

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.name = "kinematic";
			bodyDef.type = b3_kinematicBody;
			bodyDef.position.y = 3.0;
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
			b3Vec3 offset = { 0.5f, 0.5f, 1.0f };
			b3BoxHull box = b3MakeTransformedBoxHull( 0.5f, 0.5f, 1.0f, { .p = offset, .q = b3Quat_identity} );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( bodyId, &shapeDef, &box.base );

			b3MassData massData = b3Body_GetMassData( bodyId );
			massData.center = offset;
			b3Body_SetMassData( bodyId, massData );

			b3Vec3 angularVelocity = {1.0f, -1.0f, 2.0f};
			b3Body_SetAngularVelocity( bodyId, angularVelocity );
		}
	}



};
struct HugeBox : Sample {

	explicit HugeBox( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 400.0f );

		{
			float a = 100.0f;

			b3BoxHull cube = b3MakeCubeHull( a );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.name = "cube";
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { 0.0f, a, 0.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( { 0.0f, 0.0f, 1.0f }, 0.2f );
			m_bodyId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( m_bodyId, &shapeDef, &cube.base );
		}
	}



	b3BodyId m_bodyId;

};
struct SlideTwistOffCenterShape : Sample {

	explicit SlideTwistOffCenterShape( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 50.0f );

		b3Quat orientation = b3MakeQuatFromAxisAngle( b3Vec3_axisX, 20.0f * B3_DEG_TO_RAD );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		b3ShapeDef shapeDef = b3DefaultShapeDef();

		bodyDef.position = { 0.0f, 4.0f, 0.0f };
		bodyDef.rotation = orientation;
		b3BodyId planeBody = b3CreateBody( m_worldId, &bodyDef );

		b3BoxHull plane = b3MakeBoxHull( 10.0f, 0.5f, 10.0f );
		shapeDef.baseMaterial.friction = 0.6f;
		b3CreateHullShape( planeBody, &shapeDef, &plane.base );

		b3Vec3 boxLocalCenter = { 1.0f, 0.5f, 1.0f };
		b3Vec3 boxOffset = b3RotateVector( orientation, boxLocalCenter );

		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { -boxOffset.x, 5.0f - boxOffset.y, -boxOffset.z };
		bodyDef.rotation = orientation;
		// bodyDef.angularVelocity = 25.0f * b3RotateVector( orientation, b3Vec3_axisY );
		b3BodyId boxBody = b3CreateBody( m_worldId, &bodyDef );
		b3BoxHull mBox = b3MakeOffsetBoxHull( 1.0f, 0.5f, 1.0f, boxLocalCenter );
		shapeDef.baseMaterial.friction = 0.3f;
		b3CreateHullShape( boxBody, &shapeDef, &mBox.base );

		b3Body_SetAngularVelocity( boxBody, 25.0f * b3RotateVector( orientation, b3Vec3_axisY ) );
	}



};
struct FoldOut : Sample {

	explicit FoldOut( SampleContext* context )
		: Sample( context )
	{
		

		float halfLength = 2.0f;
		float spacing = 1.0f;

		b3BoxHull box = b3MakeBoxHull( halfLength, 0.1f, 0.25f );

		b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, b3Vec3_axisY );

		b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
		jointDef.base.localFrameA.p = { -halfLength, 1.0f, 0.0f };
		jointDef.base.localFrameA.q = axisQuat;
		jointDef.base.localFrameB.q = axisQuat;
		jointDef.base.drawScale = 0.5f;
		jointDef.base.constraintHertz = 240.0f;
		jointDef.enableMotor = true;
		jointDef.maxMotorTorque = 1000.0f;

		b3BodyId prevBodyId = AddGroundBox( 20.0f );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position.y = 0.5f * spacing;
		bodyDef.type = b3_dynamicBody;
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density *= 2.0f;

		for ( int i = 0; i < 6; ++i )
		{
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( bodyId, &shapeDef, &box.base );

			float x = ( i & 1 ) ? halfLength : -halfLength;

			jointDef.base.bodyIdA = prevBodyId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameB.p = { x, -0.5f * spacing, 0.0f };
			b3CreateRevoluteJoint( m_worldId, &jointDef );

			bodyDef.position.y += spacing;
			jointDef.base.localFrameA.p = { -x, 0.5f * spacing, 0.0f };
			prevBodyId = bodyId;
		}
	}



};
struct EdgeCrossing : Sample {

	explicit EdgeCrossing( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 40.0f );

		b3Vec3 h = { 0.2f, 0.02f, 0.04f };
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		b3ShapeDef shapeDef = b3DefaultShapeDef();

		bodyDef.position.x = -10.0f;
		bodyDef.position.z = -2.0f;

		b3BoxHull box1 = b3MakeBoxHull( h.x, h.y, h.z );
		b3BoxHull box2 = b3MakeBoxHull( h.x, h.z, h.y );

		b3Vec3 axis = b3Normalize( { 0.1f, 0.9f, 0.0f } );
		for ( float angle = -B3_PI; angle < B3_PI + 0.001f; angle += 0.1f * B3_PI )
		{
			bodyDef.position.y = h.y;
			bodyDef.rotation = b3Quat_identity;
			b3BodyId bodyId1 = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( bodyId1, &shapeDef, &box1.base );

			bodyDef.position.y = 20.0f * h.y;
			bodyDef.rotation = b3MakeQuatFromAxisAngle( axis, angle );
			b3BodyId boxBody2 = b3CreateBody( m_worldId, &bodyDef );

			b3CreateHullShape( boxBody2, &shapeDef, &box1.base );

			bodyDef.position.x += 1.0f;
		}

		bodyDef.position.x = -10.0f;
		bodyDef.position.z = 0.0f;

		for ( float angle = -B3_PI; angle < B3_PI + 0.001f; angle += 0.1f * B3_PI )
		{
			bodyDef.position.y = h.z;
			bodyDef.rotation = b3Quat_identity;
			b3BodyId bodyId1 = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( bodyId1, &shapeDef, &box2.base );

			bodyDef.position.y = 20.0f * h.z;
			bodyDef.rotation = b3MakeQuatFromAxisAngle( axis, angle );
			b3BodyId boxBody2 = b3CreateBody( m_worldId, &bodyDef );

			b3CreateHullShape( boxBody2, &shapeDef, &box2.base );

			bodyDef.position.x += 1.0f;
		}

		bodyDef.position.x = -10.0f;
		bodyDef.position.z = 2.0f;

		for ( float angle = -B3_PI; angle < B3_PI + 0.001f; angle += 0.1f * B3_PI )
		{
			bodyDef.position.y = h.y;
			bodyDef.rotation = b3Quat_identity;
			b3BodyId bodyId1 = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( bodyId1, &shapeDef, &box1.base );

			bodyDef.position.y = 20.0f * h.y;
			bodyDef.rotation = b3MakeQuatFromAxisAngle( axis, angle );
			b3BodyId boxBody2 = b3CreateBody( m_worldId, &bodyDef );

			b3CreateHullShape( boxBody2, &shapeDef, &box2.base );

			bodyDef.position.x += 1.0f;
		}
	}



};
struct VaryingRestitution : Sample {

	enum ShapeType
	{
		e_sphereShape = 0,
		e_boxShape
	};

	explicit VaryingRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 50.0f );

		m_shapeType = e_sphereShape;

		CreateBodies();
	}
void CreateBodies()
	{
		for ( int i = 0; i < m_count; ++i )
		{
			if ( B3_IS_NON_NULL( m_bodyIds[i] ) )
			{
				b3DestroyBody( m_bodyIds[i] );
				m_bodyIds[i] = b3_nullBodyId;
			}
		}

		b3Sphere sphere = { b3Vec3_zero, 0.5f };
		b3BoxHull box = b3MakeCubeHull( 0.5f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		shapeDef.baseMaterial.friction = 0.0f;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		float dr = 1.0f / ( m_count > 1 ? m_count - 1 : 1 );
		float x = -1.0f * ( m_count - 1 );
		float dx = 2.0f;

		for ( int i = 0; i < m_count; ++i )
		{
			char buffer[32];
			snprintf( buffer, 32, "%.2f", shapeDef.baseMaterial.restitution );
			bodyDef.name = buffer;
			bodyDef.position = { x, 40.0f, 0.0f };
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

			m_bodyIds[i] = bodyId;

			if ( m_shapeType == e_sphereShape )
			{
				b3CreateSphereShape( bodyId, &shapeDef, &sphere );
			}
			else
			{
				b3CreateHullShape( bodyId, &shapeDef, &box.base );
			}

			shapeDef.baseMaterial.restitution += dr;
			x += dx;
		}
	}


	static constexpr int m_count = 40;

	b3BodyId m_bodyIds[m_count] = {};
	ShapeType m_shapeType;

};
struct SingleBoxRestitution : Sample {

	explicit SingleBoxRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 4.0f );

		m_height = 5.0f;
		m_maxY = 5.0f;

		b3BoxHull box = b3MakeCubeHull( 0.5f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.enableHitEvents = true;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, m_height, 0.0f };
		bodyDef.safetyFactor = 0.01f;
		m_bodyId = b3CreateBody( m_worldId, &bodyDef );
		b3CreateHullShape( m_bodyId, &shapeDef, &box.base );

		m_startEnergy = MeasureEnergy( m_worldId, &m_bodyId, 1 ).Total();
		m_peakEnergy = m_startEnergy;
	}



	b3BodyId m_bodyId;
	float m_maxY;
	float m_startEnergy = 0.0f;
	float m_peakEnergy = 0.0f;
	float m_height;

};
struct SingleSphereRestitution : Sample {

	explicit SingleSphereRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 4.0f );

		b3Sphere sphere = { b3Vec3_zero, 0.5f };

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.enableHitEvents = true;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, 10.0f, 0.0f };
		bodyDef.safetyFactor = 0.01f;
		m_bodyId = b3CreateBody( m_worldId, &bodyDef );
		b3CreateSphereShape( m_bodyId, &shapeDef, &sphere );

		m_maxY = (float)bodyDef.position.y;

		m_startEnergy = MeasureEnergy( m_worldId, &m_bodyId, 1 ).Total();
		m_peakEnergy = m_startEnergy;
	}



	b3BodyId m_bodyId;
	float m_maxY;
	float m_startEnergy = 0.0f;
	float m_peakEnergy = 0.0f;

};
struct SphereStackRestitution : Sample {

	static constexpr float m_impactSpeed = 5.0f;
	static constexpr int m_maxStackCount = 3;

	explicit SphereStackRestitution( SampleContext* context )
		: Sample( context )
	{
		

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		b3BoxHull box = b3MakeBoxHull( 40.0f, 1.0f, 40.0f );
		b3ShapeId groundShapeId = b3CreateHullShape( groundId, &shapeDef, &box.base );
		SetGroundShape( groundShapeId );

		CreateScene();
	}
b3BodyId CreateBall( float y, float velocityY, float restitution, bool hitEvents )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, y, 0.0f };
		bodyDef.linearVelocity = { 0.0f, velocityY, 0.0f };
		bodyDef.enableSleep = false;
		b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = restitution;
		shapeDef.enableHitEvents = hitEvents;
		b3Sphere sphere = { b3Vec3_zero, 0.5f };
		b3CreateSphereShape( bodyId, &shapeDef, &sphere );

		return bodyId;
	}
void CreateScene()
	{
		for ( int i = 0; i < m_bodyCount; ++i )
		{
			b3DestroyBody( m_bodyIds[i] );
		}
		m_bodyCount = 0;

		if ( m_gravity )
		{
			b3World_SetGravity( m_worldId, { 0.0f, -10.0f, 0.0f } );
		}
		else
		{
			b3World_SetGravity( m_worldId, b3Vec3_zero );
		}

		for ( int i = 0; i < m_stackCount; ++i )
		{
			m_bodyIds[m_bodyCount] = CreateBall( 0.5f + 1.0f * i, 0.0f, 0.0f, false );
			m_bodyCount += 1;
		}

		// Start half a step of travel above contact so the impact lands mid step, matching the test
		m_startHeight = 0.5f + 1.0f * m_stackCount + 0.5f * m_impactSpeed * ( 1.0f / 60.0f );

		m_impactorId = CreateBall( m_startHeight, -m_impactSpeed, m_restitution, true );
		m_bodyIds[m_bodyCount] = m_impactorId;
		m_bodyCount += 1;

		m_startEnergy = MeasureEnergy( m_worldId, m_bodyIds, m_bodyCount ).Total();
		m_peakEnergy = m_startEnergy;

		m_coefficient = 0.0f;
		m_latched = false;
		m_hit = false;
	}


	b3BodyId m_bodyIds[m_maxStackCount + 1] = {};
	b3BodyId m_impactorId = b3_nullBodyId;
	int m_bodyCount = 0;
	int m_stackCount = 2;
	float m_restitution = 1.0f;
	float m_startHeight = 0.0f;
	float m_coefficient = 0.0f;
	float m_startEnergy = 0.0f;
	float m_peakEnergy = 0.0f;
	bool m_gravity = false;
	bool m_latched = false;
	bool m_hit = false;

};
struct RestitutionPropagation : Sample {

	static constexpr int m_columnCount = 3;
	static constexpr float m_dropHeight = 5.0f;

	explicit RestitutionPropagation( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 40.0f );

		CreateScene();
	}
void CreateScene()
	{
		for ( int i = 0; i < m_bodyCount; ++i )
		{
			b3DestroyBody( m_bodyIds[i] );
		}
		m_bodyCount = 0;
		m_crateCount = 0;
		m_kick = 0.0f;

		b3BoxHull box = b3MakeCubeHull( 0.5f );
		b3Sphere sphere = { b3Vec3_zero, 0.5f };

		for ( int column = 0; column < m_columnCount; ++column )
		{
			float x = 4.0f * ( column - 1 );

			for ( int k = 0; k < column; ++k )
			{
				b3BodyDef bodyDef = b3DefaultBodyDef();
				bodyDef.type = b3_dynamicBody;
				bodyDef.position = { x, 0.5f + 1.0f * k, 0.0f };
				bodyDef.enableSleep = false;
				b3BodyId crateId = b3CreateBody( m_worldId, &bodyDef );

				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3CreateHullShape( crateId, &shapeDef, &box.base );

				m_bodyIds[m_bodyCount++] = crateId;
				m_crateIds[m_crateCount++] = crateId;
			}

			m_restHeight[column] = 0.5f + 1.0f * column;

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { x, m_restHeight[column] + m_dropHeight, 0.0f };
			bodyDef.enableSleep = false;
			b3BodyId ballId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.restitution = m_restitution;
			b3CreateSphereShape( ballId, &shapeDef, &sphere );

			m_bodyIds[m_bodyCount++] = ballId;
			m_ballIds[column] = ballId;
			m_apex[column] = 0.0f;
			m_rebounding[column] = false;
			m_done[column] = false;
		}
	}


	b3BodyId m_bodyIds[2 * m_columnCount] = {};
	b3BodyId m_ballIds[m_columnCount] = {};
	b3BodyId m_crateIds[m_columnCount] = {};
	float m_restHeight[m_columnCount] = {};
	float m_apex[m_columnCount] = {};
	bool m_rebounding[m_columnCount] = {};
	bool m_done[m_columnCount] = {};
	int m_bodyCount = 0;
	int m_crateCount = 0;
	float m_restitution = 0.9f;
	float m_kick = 0.0f;

};
struct BoxRestitution : Sample {

	static constexpr float m_impactSpeed = 5.0f;

	explicit BoxRestitution( SampleContext* context )
		: Sample( context )
	{
		

		// Gravity would bias the measured coefficient
		b3World_SetGravity( m_worldId, b3Vec3_zero );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		b3BoxHull box = b3MakeBoxHull( 40.0f, 1.0f, 40.0f );
		b3ShapeId groundShapeId = b3CreateHullShape( groundId, &shapeDef, &box.base );
		SetGroundShape( groundShapeId );

		CreateScene();
	}
void CreateScene()
	{
		if ( B3_IS_NON_NULL( m_boxId ) )
		{
			b3DestroyBody( m_boxId );
		}

		// Start half a step of travel above contact so the impact lands mid step, matching the test
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, 0.25f + 0.5f * m_impactSpeed * ( 1.0f / 60.0f ), 0.0f };
		bodyDef.linearVelocity = { 0.0f, -m_impactSpeed, 0.0f };
		bodyDef.angularVelocity = { 0.0f, 0.0f, m_spin };
		bodyDef.enableSleep = false;
		m_boxId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = m_restitution;
		shapeDef.enableHitEvents = true;
		b3BoxHull box = b3MakeBoxHull( 1.0f, 0.25f, 1.0f );
		b3CreateHullShape( m_boxId, &shapeDef, &box.base );

		m_startEnergy = MeasureEnergy( m_worldId, &m_boxId, 1 ).Total();
		m_peakEnergy = m_startEnergy;

		m_coefficient = 0.0f;
		m_latched = false;
		m_hit = false;
	}


	b3BodyId m_boxId = b3_nullBodyId;
	float m_restitution = 0.9f;
	float m_spin = 0.0f;
	float m_coefficient = 0.0f;
	float m_startEnergy = 0.0f;
	float m_peakEnergy = 0.0f;
	bool m_latched = false;
	bool m_hit = false;

};
struct RotatedBoxRestitution : Sample {

	static constexpr int m_count = 12;
	static constexpr float m_dropHeight = 10.0f;

	explicit RotatedBoxRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 2.0f * m_count + 1.0f );

		CreateScene();
	}
void CreateScene()
	{
		for ( int i = 0; i < m_count; ++i )
		{
			if ( B3_IS_NON_NULL( m_bodyIds[i] ) )
			{
				b3DestroyBody( m_bodyIds[i] );
				m_bodyIds[i] = b3_nullBodyId;
			}
		}

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.safetyFactor = m_safetyFactor;

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = m_friction;
		shapeDef.baseMaterial.restitution = m_restitution;

		// Boxes in a negative group never collide with each other
		shapeDef.filter.groupIndex = -1;

		b3BoxHull box = b3MakeCubeHull( 0.5f );

		// A cube repeats every quarter turn
		float dq = 0.5f * B3_PI / m_count;
		float x = -1.0f * ( m_count - 1 );

		for ( int i = 0; i < m_count; ++i )
		{
			bodyDef.position = { x, m_dropHeight, 0.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, i * dq );
			m_bodyIds[i] = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( m_bodyIds[i], &shapeDef, &box.base );

			m_startEnergy[i] = MeasureEnergy( m_worldId, &m_bodyIds[i], 1 ).Total();

			x += 2.0f;
		}
	}


	b3BodyId m_bodyIds[m_count] = {};
	float m_startEnergy[m_count] = {};
	float m_restitution = 0.9f;
	float m_friction = 0.0f;
	float m_safetyFactor = 0.5f;

};
struct TwoBoxRestitution : Sample {

	explicit TwoBoxRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 10.0f );

		b3BoxHull box = b3MakeCubeHull( 0.5f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.restitution = 0.9f;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		bodyDef.position.y = 0.5f;
		m_bodyIds[0] = b3CreateBody( m_worldId, &bodyDef );
		b3CreateHullShape( m_bodyIds[0], &shapeDef, &box.base );

		bodyDef.position.x += 0.1f;
		bodyDef.position.y = 6.0f;
		m_bodyIds[1] = b3CreateBody( m_worldId, &bodyDef );
		b3CreateHullShape( m_bodyIds[1], &shapeDef, &box.base );

		m_startEnergy = MeasureEnergy( m_worldId, m_bodyIds, 2 ).Total();
		m_peakEnergy = m_startEnergy;
	}



	b3BodyId m_bodyIds[2] = {};
	float m_startEnergy = 0.0f;
	float m_peakEnergy = 0.0f;

};
struct SphereRestitution : Sample {

	explicit SphereRestitution( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 2.0f * m_count );

		b3Sphere sphere = { b3Vec3_zero, 0.5f };

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.restitution = 0.0f;

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		float dr = 1.0f / ( m_count > 1 ? m_count - 1 : 1 );
		float x = -1.0f * ( m_count - 1 );
		float dx = 2.0f;

		for ( int i = 0; i < m_count; ++i )
		{
			char buffer[32];
			snprintf( buffer, 32, "%.2f", shapeDef.baseMaterial.restitution );
			bodyDef.name = buffer;

			bodyDef.position = { x, 1.0f, 0.0f };
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
			b3CreateSphereShape( bodyId, &shapeDef, &sphere );

			bodyDef.position = { x, 4.0f, 0.0f };
			bodyId = b3CreateBody( m_worldId, &bodyDef );
			b3CreateSphereShape( bodyId, &shapeDef, &sphere );

			shapeDef.baseMaterial.restitution += dr;
			x += dx;
		}
	}



	static constexpr int m_count = 10;

};
struct BounceImpulse : Sample {

	explicit BounceImpulse( SampleContext* context )
		: Sample( context )
	{
		

		b3World_SetGravity( m_worldId, { 0.0f, -10.0f, 0.0f } );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		b3BoxHull box = b3MakeBoxHull( 40.0f, 1.0f, 40.0f );
		b3ShapeId groundShapeId = b3CreateHullShape( groundId, &shapeDef, &box.base );
		SetGroundShape( groundShapeId );

		CreateScene();
	}
void CreateScene()
	{
		if ( B3_IS_NON_NULL( m_ballId ) )
		{
			b3DestroyBody( m_ballId );
		}

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, 0.5f + m_dropHeight, 0.0f };
		bodyDef.enableSleep = false;
		m_ballId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = m_restitution;
		shapeDef.enableHitEvents = true;
		b3Sphere sphere = { b3Vec3_zero, 0.5f };
		b3CreateSphereShape( m_ballId, &shapeDef, &sphere );

		m_mass = b3Body_GetMass( m_ballId );

		m_approachSpeed = 0.0f;
		m_totalImpulse = 0.0f;
		m_expectedImpulse = 0.0f;
		m_contactSteps = 0;
		m_hit = false;
		m_bouncing = false;
	}


	b3BodyId m_ballId = b3_nullBodyId;
	float m_restitution = 0.5f;
	float m_dropHeight = 20.0f;
	float m_mass = 0.0f;
	float m_approachSpeed = 0.0f;
	float m_totalImpulse = 0.0f;
	float m_expectedImpulse = 0.0f;
	int m_contactSteps = 0;
	bool m_hit = false;
	bool m_bouncing = false;

};
struct RestitutionOvershoot : Sample {

	static constexpr float m_boxHalf = 0.5f;
	static constexpr float m_floorHalfXZ = 0.375f;
	static constexpr float m_floorHalfY = 0.25f;
	static constexpr float m_dropHeight = 10.0f;
	static constexpr float m_tolerance = 0.05f;

	explicit RestitutionOvershoot( SampleContext* context )
		: Sample( context )
	{
		

		b3BoxHull floor = b3MakeBoxHull( m_floorHalfXZ, m_floorHalfY, m_floorHalfXZ );
		b3BodyDef floorDef = b3DefaultBodyDef();
		floorDef.type = b3_staticBody;
		floorDef.position = { 0.0f, -m_floorHalfY, 0.0f };
		b3BodyId floorBody = b3CreateBody( m_worldId, &floorDef );

		b3ShapeDef floorShape = b3DefaultShapeDef();
		b3CreateHullShape( floorBody, &floorShape, &floor.base );

		b3BoxHull box = b3MakeBoxHull( m_boxHalf, m_boxHalf, m_boxHalf );
		b3BodyDef boxDef = b3DefaultBodyDef();
		boxDef.type = b3_dynamicBody;
		boxDef.position = { 0.0f, m_dropHeight, 0.0f };
		boxDef.safetyFactor = 0.1f;
		m_boxBody = b3CreateBody( m_worldId, &boxDef );

		b3ShapeDef boxShape = b3DefaultShapeDef();
		boxShape.baseMaterial.restitution = 1.0f;
		b3CreateHullShape( m_boxBody, &boxShape, &box.base );

		m_currentY = m_dropHeight;
		m_maxBounceY = 0.0f;
		m_bounced = false;
		m_failed = false;
		m_startEnergy = MeasureEnergy( m_worldId, &m_boxBody, 1 ).Total();
		m_maxEnergy = m_startEnergy;
		m_energyFailed = false;
	}



	static constexpr float m_energyTolerance = 0.001f;

	b3BodyId m_boxBody = {};
	float m_currentY = 0.0f;
	float m_maxBounceY = 0.0f;
	float m_startEnergy = 0.0f;
	float m_maxEnergy = 0.0f;
	bool m_bounced = false;
	bool m_failed = false;
	bool m_energyFailed = false;

};
struct HeightfieldIssue : Sample {

	explicit HeightfieldIssue( SampleContext* context )
		: Sample( context )
	{
		

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BodyDef bodyDef = b3DefaultBodyDef();

		m_heightField = b3CreateGrid( 100, 100, { 1, 1, 1 }, false );
		b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );
		b3CreateHeightFieldShape( groundId, &shapeDef, m_heightField );

		b3HullData* hull = b3CreateCylinder( 20, 5, -10, 24 );
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 50, 20, 50 };
		bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisX, B3_PI / 4 );
		b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
		b3CreateHullShape( bodyId, &shapeDef, hull );
		b3DestroyHull( hull );
	}



	b3HeightFieldData* m_heightField;

};
struct ThinWallPushOut : Sample {

	static constexpr float m_wallHalfThickness = 0.1f;
	static constexpr float m_wallHalfHeight = 1.5f;
	static constexpr float m_moverHalfExtent = 0.5f;
	static constexpr float m_tolerance = 0.01f;

	explicit ThinWallPushOut( SampleContext* context )
		: Sample( context )
	{
		

		// Furniture is dragged into place, never dropped
		b3World_SetGravity( m_worldId, b3Vec3_zero );

		b3BodyId groundId = AddGroundBox( 20.0f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BodyDef bodyDef = b3DefaultBodyDef();

		bodyDef.name = "wall";
		bodyDef.position = { 0.0f, m_wallHalfHeight, 0.0f };
		b3BodyId wallId = b3CreateBody( m_worldId, &bodyDef );

		b3BoxHull wall = b3MakeBoxHull( m_wallHalfThickness, m_wallHalfHeight, 2.0f );
		b3CreateHullShape( wallId, &shapeDef, &wall.base );

		bodyDef.name = "mover";
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { m_startX, m_wallHalfHeight, 0.0f };

		// Velocity is zeroed every step, so without this the mover falls asleep on the first one
		bodyDef.enableSleep = false;

		// A room planner slides items on the floor plane and yaws them to face a wall
		m_moverId = b3CreateBody( m_worldId, &bodyDef );

		b3BoxHull mover = b3MakeBoxHull( m_moverHalfExtent, m_moverHalfExtent, m_moverHalfExtent );
		shapeDef.baseMaterial.friction = 0.0f;
		b3CreateHullShape( m_moverId, &shapeDef, &mover.base );
		SampleLock(groundId, m_moverId, false, false, true, true, b3MakeQuatFromAxisAngle(b3Vec3_axisX, -0.5f * B3_PI));
	}



	b3BodyId m_moverId = {};
	float m_startX = 0.2f;

};
struct WheelStack : Sample {

	explicit WheelStack( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 10.0f );

		constexpr int N = 512;
		b3Vec3 buffer[N];
		int bufferCount = 0;
		for ( int h = 0; h < s_metalWheel1HullCount; ++h )
		{
			const WheelHullSpan& span = s_metalWheel1Hulls[h];
			m_hulls[h] = b3CreateHull( &s_metalWheel1Verts[span.offset], span.count, span.count );

			const b3Vec3* points = b3GetHullPoints( m_hulls[h] );
			for ( int j = 0; j < m_hulls[h]->vertexCount && bufferCount < N; ++j )
			{
				buffer[bufferCount] = points[j];
				++bufferCount;
			}
		}

		// Create a single hull that wraps the input hulls.
		b3HullData* wheelHull = b3CreateHull( buffer, bufferCount, bufferCount );

		const float height = 0.171f;
		const float spacing = height + 0.006f;
		const float startY = 0.5f * height + 0.004f;

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.6f;

		for ( int i = 0; i < m_wheelCount; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.name = "wheel";
			bodyDef.position = { 0.0f, startY + i * spacing, 0.0f };
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

			// for ( int h = 0; h < s_metalWheel1HullCount; ++h )
			//{
			//	b3CreateHullShape( bodyId, &shapeDef, m_hulls[h] );
			// }

			// Using a single hull improves the simulation.
			b3CreateHullShape( bodyId, &shapeDef, wheelHull );
		}

		b3DestroyHull( wheelHull );

		b3World_SetContactTuning( m_worldId, 240.0f, 10.0f, 3.0f );
	}



	b3HullData* m_hulls[s_metalWheel1HullCount];
	static constexpr int m_wheelCount = 30;

};
struct SafetyFactor : Sample {

	explicit SafetyFactor( SampleContext* context )
		: Sample( context )
	{
		

		AddGroundBox( 20.0f );

		m_bodyId = b3_nullBodyId;
		m_extent = 0.5f;
		m_height = 0.3f;
		m_safetyFactor = 0.1f;
		m_overlap = 0.0f;

		Launch();
	}
void Launch()
	{
		if ( B3_IS_NON_NULL( m_bodyId ) )
		{
			b3DestroyBody( m_bodyId );
		}

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = { 0.0f, m_height + m_extent, 0.0f };
		bodyDef.safetyFactor = m_safetyFactor;
		m_bodyId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BoxHull box = b3MakeBoxHull( m_extent, m_extent, m_extent );
		b3CreateHullShape( m_bodyId, &shapeDef, &box.base );

		m_overlap = 0.0f;
	}


	b3BodyId m_bodyId;
	float m_extent;
	float m_height;
	float m_safetyFactor;
	float m_overlap;

};
int main(){SampleContext context;
{SpinningCapsule s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{ClassRing s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{OffsetKinematic s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{HugeBox s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SlideTwistOffCenterShape s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{FoldOut s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{EdgeCrossing s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{VaryingRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SingleBoxRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SingleSphereRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SphereStackRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{RestitutionPropagation s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{BoxRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{RotatedBoxRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{TwoBoxRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SphereRestitution s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{BounceImpulse s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{RestitutionOvershoot s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{HeightfieldIssue s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{ThinWallPushOut s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3Body_SetLinearVelocity(s.m_moverId,b3Vec3_zero);b3Body_SetAngularVelocity(s.m_moverId,b3Vec3_zero);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{WheelStack s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
{SafetyFactor s(&context);for(int f=0;f<=60;f++){Emit(s.m_worldId,f);b3World_Step(s.m_worldId,1.f/60.f,4);}}
return 0;}
