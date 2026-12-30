package org.ngengine.box3d4j;

/**
 * Callback for closest-proxy dynamic-tree queries.
 */
@FunctionalInterface
public interface b3TreeQueryClosestCallbackFcn {
    float invoke(float distanceSqrMin, int proxyId, long userData, Object context);
}
