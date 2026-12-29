#include "body.h"
#include "shape.h"

#include <stddef.h>
#include <stdio.h>

#define FIELD(type, field) printf(#type "." #field "=%zu\n", offsetof(type, field))

int main(void)
{
    printf("sizeof(b3Body)=%zu\n", sizeof(b3Body));
    FIELD(b3Body, sleepThreshold);
    FIELD(b3Body, sleepVelocity);
    FIELD(b3Body, mass);
    FIELD(b3Body, flags);
    FIELD(b3Body, nameId);
    FIELD(b3Body, type);
    FIELD(b3Body, generation);

    printf("sizeof(b3Shape)=%zu\n", sizeof(b3Shape));
    FIELD(b3Shape, localCentroid);
    FIELD(b3Shape, materialCount);
    FIELD(b3Shape, material);
    FIELD(b3Shape, materials);
    FIELD(b3Shape, filter);
    FIELD(b3Shape, userData);
    FIELD(b3Shape, userShape);
    FIELD(b3Shape, nameId);
    FIELD(b3Shape, generation);
    FIELD(b3Shape, flags);
    FIELD(b3Shape, capsule);
    return 0;
}
