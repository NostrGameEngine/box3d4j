package org.ngengine.box3d4j;

/**
 * A unit of work submitted through a Box3D task scheduler.
 */
@FunctionalInterface
public interface b3TaskCallback {
    void invoke(Object taskContext);
}
