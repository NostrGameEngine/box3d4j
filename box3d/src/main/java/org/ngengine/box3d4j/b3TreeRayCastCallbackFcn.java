package org.ngengine.box3d4j;

/**
 * Callback for dynamic-tree ray casts.
 */
@FunctionalInterface
public interface b3TreeRayCastCallbackFcn {
    float invoke(b3RayCastInput input, int proxyId, long userData, Object context);
}
