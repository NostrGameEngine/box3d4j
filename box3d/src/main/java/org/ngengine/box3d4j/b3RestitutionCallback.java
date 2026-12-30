package org.ngengine.box3d4j;

/**
 * Mixes the restitution of two materials.
 */
@FunctionalInterface
public interface b3RestitutionCallback {
    float invoke(float restitutionA, long userMaterialIdA, float restitutionB, long userMaterialIdB);
}
