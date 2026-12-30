package org.ngengine.box3d4j;

import java.lang.invoke.MethodHandles;
import java.lang.invoke.VarHandle;

/**
 * Isolates JVM atomics so single-threaded transpilers can replace this class
 * without weakening the concurrent tree update path on the JVM.
 */
final class B3TreeNodeFlags {
    private static final VarHandle FLAGS;
    static {
        try {
            FLAGS = MethodHandles.lookup().findVarHandle(b3TreeNode.class, "flagIndex", int.class);
        } catch (ReflectiveOperationException error) {
            throw new ExceptionInInitializerError(error);
        }
    }

    private B3TreeNodeFlags() {
    }

    static int get(b3TreeNode node) {
        return (int) FLAGS.getVolatile(node);
    }

    static int getAndOr(b3TreeNode node, int flags) {
        return (int) FLAGS.getAndBitwiseOr(node, flags);
    }
}
