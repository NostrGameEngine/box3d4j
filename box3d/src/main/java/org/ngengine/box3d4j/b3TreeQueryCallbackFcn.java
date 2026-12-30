package org.ngengine.box3d4j;

/**
 * Callback for dynamic-tree AABB queries.
 */
@FunctionalInterface
public interface b3TreeQueryCallbackFcn {
    boolean invoke(int proxyId, long userData, Object context);
}
