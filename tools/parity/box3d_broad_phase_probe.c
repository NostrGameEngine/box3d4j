// SPDX-License-Identifier: MIT

#include "broad_phase.h"
#include "tree_probe.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value){uint32_t bits;memcpy(&bits,&value,4);return bits;}
static b3AABB Box(float x,float y,float z,float e){return(b3AABB){{x-e,y-e,z-e},{x+e,y+e,z+e}};}

static void PrintTree(int type, const b3DynamicTree* tree) { printf("type %d\n", type); PrintPairedTree(tree); }

int main(void)
{
    b3Capacity capacity={0};capacity.staticShapeCount=2;capacity.dynamicShapeCount=3;capacity.contactCount=4;
    b3BroadPhase bp={0};b3CreateBroadPhase(&bp,&capacity);
    int s0=b3BroadPhase_CreateProxy(&bp,b3_staticBody,Box(0,0,0,1),1,10,false);
    int s1=b3BroadPhase_CreateProxy(&bp,b3_staticBody,Box(4,0,0,1),2,11,true);
    int k0=b3BroadPhase_CreateProxy(&bp,b3_kinematicBody,Box(0,3,0,0.5f),4,20,false);
    int d0=b3BroadPhase_CreateProxy(&bp,b3_dynamicBody,Box(0.5f,0,0,0.75f),8,30,false);
    int d1=b3BroadPhase_CreateProxy(&bp,b3_dynamicBody,Box(8,0,0,0.5f),16,31,false);
    b3BroadPhase_MoveProxy(&bp,d0,Box(1,0,0,0.75f));
    b3BroadPhase_MarkProxyMoved(&bp,d1,Box(8,0,0,1.5f));
    b3BroadPhase_DestroyProxy(&bp,k0);
    int k1=b3BroadPhase_CreateProxy(&bp,b3_kinematicBody,Box(-3,0,0,0.5f),32,21,false);
    b3BroadPhase_MoveProxy(&bp,s0,Box(0,0,0,1.25f));
    printf("keys %d %d %d %d %d %d\n",s0,s1,k0,d0,d1,k1);
    printf("shape %d %d %d %d %d overlap %d %d\n",b3BroadPhase_GetShapeIndex(&bp,s0),b3BroadPhase_GetShapeIndex(&bp,s1),b3BroadPhase_GetShapeIndex(&bp,k1),b3BroadPhase_GetShapeIndex(&bp,d0),b3BroadPhase_GetShapeIndex(&bp,d1),b3BroadPhase_TestOverlap(&bp,s0,d0),b3BroadPhase_TestOverlap(&bp,s1,d1));
    PrintMoved(&bp);
    printf("pairs %d %d\n",bp.pairSet.capacity,bp.pairSet.count);
    for(int type=0;type<b3_bodyTypeCount;++type)PrintTree(type,bp.trees+type);
    b3ValidateBroadPhase(&bp);
    b3DestroyBroadPhase(&bp);
    return 0;
}
