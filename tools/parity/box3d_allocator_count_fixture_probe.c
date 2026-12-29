// Generate against 804557e. The custom allocator uses aligned sentinel storage;
// no large memory allocation or memory access is performed.
#include "box3d/box3d.h"
#include "core.h"
#include <stdalign.h>
#include <stdint.h>
#include <stdio.h>
static alignas(B3_ALIGNMENT) unsigned char storage[2][B3_ALIGNMENT];static int next;
static void* alloc(size_t size,int alignment){if(size!=(size_t)(1u<<30)||alignment!=B3_ALIGNMENT||next>=2)return NULL;return storage[next++];}
static void release(void* memory,size_t size){(void)memory;if(size!=(size_t)(1u<<30))next=-100;}
static void writeCount(void){uint64_t v=(uint64_t)b3GetByteCount();uint8_t bytes[8];for(int i=0;i<8;i++)bytes[i]=(uint8_t)(v>>(8*i));fwrite(bytes,1,8,stdout);}
int main(void){b3SetAllocator(alloc,release);writeCount();void* a=b3Alloc(1u<<30);writeCount();void* b=b3Alloc(1u<<30);writeCount();b3Free(b,1u<<30);writeCount();b3Free(a,1u<<30);writeCount();b3SetAllocator(NULL,NULL);return next==2&&!ferror(stdout)?0:1;}
