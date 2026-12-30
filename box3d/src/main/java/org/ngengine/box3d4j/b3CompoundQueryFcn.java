package org.ngengine.box3d4j;

@FunctionalInterface
public interface b3CompoundQueryFcn {
    boolean invoke(b3CompoundData compound, int childIndex, Object context);
}
