package org.ngengine.box3d4j;

/**
 * User warning logger matching Box3D's {@code b3LogFcn}.
 */
@FunctionalInterface
public interface b3LogFcn {
    void invoke(String message);
}
