package org.ngengine.box3d4j;

import java.util.ArrayList;
import java.util.List;
import java.util.ServiceLoader;

/**
 * Loads exactly the solver requested for this JVM.
 */
final class B3SolverBackends {
    private B3SolverBackends() {
    }

    static B3SolverBackend load() {
        String requested = System.getProperty("box3d4j.solver", "scalar").trim().toLowerCase();
        List<String> available = new ArrayList<>();
        for (B3SolverBackend backend : ServiceLoader.load(B3SolverBackend.class)) {
            available.add(backend.id());
            if (backend.id().equals(requested)) {
                return backend;
            }
        }
        // Preserve the original single-artifact Java 11 behavior. The dedicated scalar provider
        // replaces this compatibility path whenever box3d-solver-scalar is present.
        if (requested.equals("scalar")) {
            return new CoreScalarFallback();
        }
        throw new IllegalStateException("Box3D solver backend '" + requested
                + "' is not on the runtime classpath; available backends: " + available);
    }

    private static final class CoreScalarFallback implements B3SolverBackend {
        @Override
        public String id() {
            return "scalar";
        }

        @Override
        public void beginStep() {
        }

        @Override
        public Object prepareContacts(B3WorldPort.SolverBodyStore store, boolean useStore,
                B3WorldPort.ContactConstraint[] c) {
            return c;
        }

        @Override
        public void warmStartContacts(Object p, int s, int e) {
            B3WorldPort.warmStartContactsScalar(contacts(p), s, e);
        }

        @Override
        public void solveContacts(B3WorldPort.WorldSlot w, Object p, int s, int e, float h, boolean b) {
            B3WorldPort.solveContactsScalar(w, contacts(p), s, e, h, b);
        }

        @Override
        public void applyRestitution(B3WorldPort.WorldSlot w, Object p, int s, int e) {
            B3WorldPort.applyRestitutionScalar(w, contacts(p), s, e);
        }

        @Override
        public void storeImpulses(Object p, int s, int e) {
            B3WorldPort.storeImpulsesScalar(contacts(p), s, e);
        }

        private static B3WorldPort.ContactConstraint[] contacts(Object p) {
            return (B3WorldPort.ContactConstraint[]) p;
        }
    }
}
