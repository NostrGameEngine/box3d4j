#include <stdio.h>
#include <inttypes.h>
#include "rapidhash.h"
int main(void) {
    uint8_t bytes[4097];
    for(int family = 0; family < 3; family++) {
        for(int i = 0; i < 4097; i++) bytes[i] = (uint8_t)(family == 0 ? 0 : family == 1 ? i * 17 + 0xa5 : i * i + i * 31 + 7);
        for(int n = 0; n < 4097; n++) {
            uint64_t hash = n <= 0 ? 1 : rapidhash(bytes,n);
            if(hash == 0) hash = 1;
            printf("%d %d %016" PRIx64 "\n", family, n, hash);
        }
    }
}
