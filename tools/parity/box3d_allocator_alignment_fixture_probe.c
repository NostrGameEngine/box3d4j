// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/base.h"
#include "core.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static int allocationCount,freeCount,lastSize,lastAlignment;
static size_t lastFreeSize;
static void* allocate(size_t size,int alignment){allocationCount++;lastSize=(int)size;lastAlignment=alignment;return aligned_alloc((size_t)alignment,size);}
static void release(void* memory,size_t size){freeCount++;lastFreeSize=size;free(memory);}
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void w64(uint64_t v){w32((uint32_t)v);w32((uint32_t)(v>>32));}
int main(void){int sizes[]={1,16,17,31,32,33,64,65,96,97,0,128};b3SetAllocator(allocate,release);w32(sizeof(sizes)/sizeof(*sizes));
for(int i=0;i<(int)(sizeof(sizes)/sizeof(*sizes));i++){int n=sizes[i];void*p=b3Alloc((size_t)n);w32(n);w32(allocationCount);w32(lastSize);w32(lastAlignment);w32(p?((uintptr_t)p&31u):0);w64((uint64_t)b3GetByteCount());b3Free(p,(size_t)n);w32(freeCount);w64(lastFreeSize);w64((uint64_t)b3GetByteCount());}
b3SetAllocator(NULL,NULL);return ferror(stdout)?1:0;}
