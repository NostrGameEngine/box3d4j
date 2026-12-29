// Generate against Box3D f36d061 with scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
static uint32_t seed=0x9e3779b9;
static uint32_t random32(void){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static void write32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
int main(void){
 write32(48);
 for(int sample=0;sample<48;sample++){
  int n=sample<24?sample+1:25+(sample-24)*11;
  b3AABB boxes[300];b3DynamicTree tree=b3DynamicTree_Create(n);
  write32(n);
  for(int i=0;i<n;i++){
   float x=.125f*(float)((int)(random32()%129)-64),y=.125f*(float)((int)(random32()%129)-64),z=.125f*(float)((int)(random32()%129)-64);
   if(sample%4==0)x=y=z=0;
   float r=.125f*(float)(1+random32()%8);
   boxes[i]=(b3AABB){{x-r,y-r,z-r},{x+r,y+r,z+r}};
   fwrite(boxes+i,sizeof(b3AABB),1,stdout);
   b3DynamicTree_CreateProxy(&tree,boxes[i],~0ull,(uint64_t)i);
  }
  b3DynamicTree_Rebuild(&tree,true);
  write32(tree.nodeEnd);fwrite(tree.nodes,sizeof(b3TreeNode),(size_t)tree.nodeEnd,stdout);
  b3DynamicTree_Destroy(&tree);
 }
 return ferror(stdout)?1:0;
}
