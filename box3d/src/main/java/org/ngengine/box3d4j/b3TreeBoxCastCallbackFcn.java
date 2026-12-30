package org.ngengine.box3d4j;

/**
 * Callback for dynamic-tree AABB sweeps.
 */
@FunctionalInterface
public interface b3TreeBoxCastCallbackFcn {
    float invoke(b3BoxCastInput input, int proxyId, long userData, Object context);
}
