package org.ngengine.box3d4j;

import java.util.Arrays;
import java.util.BitSet;
import java.util.Objects;
import java.util.function.BiFunction;

/**
 * Lazy bounded world-slot metadata. Access is serialized by B3WorldPort's existing monitor.
 * Generations never wrap: a slot retires after its last representable generation is destroyed.
 */
final class B3WorldRegistry<T> {
    private final int maximumSlots;
    private Object[] slots;
    private int[] generations;
    private BitSet free;
    private int size;

    B3WorldRegistry(int initialSlots, int maximumSlots) {
        if (initialSlots < 1 || maximumSlots < initialSlots || maximumSlots > B3.B3_MAX_WORLD_IDS) {
            throw new IllegalArgumentException("world registry bounds");
        }
        this.maximumSlots = maximumSlots;
        slots = new Object[initialSlots];
        generations = new int[initialSlots];
        free = new BitSet(initialSlots);
        free.set(0, initialSlots);
    }

    int capacity() {
        return slots.length;
    }

    int size() {
        return size;
    }

    @SuppressWarnings("unchecked")
    T get(int index) {
        return index < 0 || index >= slots.length ? null : (T) slots[index];
    }

    T create(BiFunction<Integer, Integer, T> factory) {
        Objects.requireNonNull(factory, "factory");
        int index = freeIndex();
        // Construct before publication: a failed physical allocation owns no live registry slot.
        T value = Objects.requireNonNull(factory.apply(index, generations[index]), "world");
        slots[index] = value;
        free.clear(index);
        size++;
        return value;
    }

    void replace(int index, T expected, T replacement) {
        if (get(index) != expected || expected == null) {
            throw new IllegalStateException("world registry ownership");
        }
        slots[index] = Objects.requireNonNull(replacement, "world");
    }

    /**
     * Call only after actual disposal succeeds. Failed cleanup keeps the live owner reserved.
     */
    void remove(int index, T expected) {
        if (get(index) != expected || expected == null) {
            throw new IllegalStateException("world registry ownership");
        }
        slots[index] = null;
        generations[index]++; // 65536 is a private exhausted sentinel, never encoded into an ID.
        if (generations[index] <= 0xFFFF) {
            free.set(index);
        }
        size--;
    }

    private int freeIndex() {
        // Keep upstream's lowest-free-index allocation order, including holes after destruction.
        int available = free.nextSetBit(0);
        if (available >= 0) {
            return available;
        }
        if (slots.length == maximumSlots) {
            throw new IllegalStateException("World ID space exhausted (" + maximumSlots + " slots)");
        }
        int previousLength = slots.length;
        int length = (int) Math.min((long) maximumSlots, 2L * previousLength);
        // Publish all metadata together after every bounded allocation succeeds.
        Object[] expandedSlots = Arrays.copyOf(slots, length);
        int[] expandedGenerations = Arrays.copyOf(generations, length);
        BitSet expandedFree = (BitSet) free.clone();
        expandedFree.set(previousLength, length);
        slots = expandedSlots;
        generations = expandedGenerations;
        free = expandedFree;
        return previousLength;
    }
}
