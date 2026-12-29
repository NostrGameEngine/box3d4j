package org.box3d4j.samples;

import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.IntConsumer;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

/** Renderer-neutral interactive control exposed by a live sample. */
public final class SampleControl {
    public enum Kind { ACTION, TOGGLE, CHOICE, FLOAT }

    public final String id;
    public final String label;
    public final Kind kind;
    private final Runnable action;
    private final BooleanSupplier booleanValue;
    private final Consumer<Boolean> booleanSetter;
    private final String[] choices;
    private final IntSupplier choiceValue;
    private final IntConsumer choiceSetter;
    private final Supplier<Float> floatValue;
    private final Consumer<Float> floatSetter;
    private final float minimum;
    private final float maximum;
    private final float step;
    private final int decimals;

    private SampleControl(String id, String label, Kind kind, Runnable action,
                          BooleanSupplier booleanValue, Consumer<Boolean> booleanSetter,
                          String[] choices, IntSupplier choiceValue, IntConsumer choiceSetter,
                          Supplier<Float> floatValue, Consumer<Float> floatSetter,
                          float minimum, float maximum, float step, int decimals) {
        this.id = id;
        this.label = label;
        this.kind = kind;
        this.action = action;
        this.booleanValue = booleanValue;
        this.booleanSetter = booleanSetter;
        this.choices = choices;
        this.choiceValue = choiceValue;
        this.choiceSetter = choiceSetter;
        this.floatValue = floatValue;
        this.floatSetter = floatSetter;
        this.minimum = minimum;
        this.maximum = maximum;
        this.step = step;
        this.decimals = decimals;
    }

    public static SampleControl action(String id, String label, Runnable action) {
        return new SampleControl(id, label, Kind.ACTION, action, null, null,
            null, null, null, null, null, 0.0f, 0.0f, 0.0f, 0);
    }

    public static SampleControl toggle(String id, String label, BooleanSupplier value,
                                       Consumer<Boolean> setter) {
        return new SampleControl(id, label, Kind.TOGGLE, null, value, setter,
            null, null, null, null, null, 0.0f, 0.0f, 0.0f, 0);
    }

    public static SampleControl choice(String id, String label, String[] choices,
                                       IntSupplier value, IntConsumer setter) {
        if (choices.length == 0) throw new IllegalArgumentException("choices must not be empty");
        return new SampleControl(id, label, Kind.CHOICE, null, null, null,
            choices.clone(), value, setter, null, null, 0.0f, 0.0f, 0.0f, 0);
    }

    public static SampleControl decimal(String id, String label, Supplier<Float> value,
                                        Consumer<Float> setter, float minimum, float maximum,
                                        float step) {
        return decimal(id, label, value, setter, minimum, maximum, step, 0);
    }

    public static SampleControl decimal(String id, String label, Supplier<Float> value,
                                        Consumer<Float> setter, float minimum, float maximum,
                                        float step, int decimals) {
        return new SampleControl(id, label, Kind.FLOAT, null, null, null,
            null, null, null, value, setter, minimum, maximum, step, decimals);
    }

    public boolean isEnabled() {
        return booleanValue != null && booleanValue.getAsBoolean();
    }

    public String valueLabel() {
        if (kind == Kind.TOGGLE) return isEnabled() ? "ON" : "OFF";
        if (kind == Kind.CHOICE) return choices[clampChoice(choiceValue.getAsInt())];
        if (kind == Kind.FLOAT) return String.format(Locale.ROOT, "%." + decimals + "f", floatValue.get());
        return "";
    }

    public void activate() {
        if (kind == Kind.ACTION) action.run();
        else if (kind == Kind.TOGGLE) booleanSetter.accept(!booleanValue.getAsBoolean());
    }

    public void adjust(int direction) {
        if (kind == Kind.CHOICE) {
            int current = clampChoice(choiceValue.getAsInt());
            choiceSetter.accept((current + direction + choices.length) % choices.length);
        } else if (kind == Kind.FLOAT) {
            float value = floatValue.get() + direction * step;
            floatSetter.accept(Math.max(minimum, Math.min(maximum, value)));
        }
    }

    private int clampChoice(int value) {
        return Math.max(0, Math.min(choices.length - 1, value));
    }
}
