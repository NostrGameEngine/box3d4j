package org.ngengine.box3d4j.samples;

/**
 * Runs every currently ported sample without graphics.
 */
public final class SampleRunner {
    private SampleRunner() {
    }

    public static void main(String[] args) {
        int steps = args.length == 0 ? 120 : Integer.parseInt(args[0]);
        for (SampleCatalog.Entry entry : SampleCatalog.entries()) {
            System.out.println(entry.run(steps));
        }
    }
}
