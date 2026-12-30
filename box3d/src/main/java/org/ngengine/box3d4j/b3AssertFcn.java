package org.ngengine.box3d4j;

/**
 * User assertion callback matching Box3D's {@code b3AssertFcn}.
 */
@FunctionalInterface
public interface b3AssertFcn {
    int invoke(String condition, String fileName, int lineNumber);
}
