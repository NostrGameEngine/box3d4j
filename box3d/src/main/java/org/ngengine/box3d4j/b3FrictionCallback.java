package org.ngengine.box3d4j;

/**
 * Mixes the friction of two materials.
 */
@FunctionalInterface
public interface b3FrictionCallback {
    float invoke(float frictionA, long userMaterialIdA, float frictionB, long userMaterialIdB);
}
