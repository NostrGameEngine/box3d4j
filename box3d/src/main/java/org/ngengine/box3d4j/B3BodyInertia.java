package org.ngengine.box3d4j;

/**
 * Principal-inertia deviation without an eigenvalue decomposition.
 */
final class B3BodyInertia {
    private B3BodyInertia() {
    }

    static boolean requiresGyroscopicTorque(b3Matrix3 inertia, float tolerance) {
        float mean = (inertia.cx.x + inertia.cy.y + inertia.cz.z) / 3.0f;
        float dx = inertia.cx.x - mean;
        float dy = inertia.cy.y - mean;
        float dz = inertia.cz.z - mean;
        float offDiagonal = inertia.cy.x * inertia.cy.x + inertia.cz.x * inertia.cz.x
                + inertia.cz.y * inertia.cz.y;
        float deviation = dx * dx + dy * dy + dz * dz + 2.0f * offDiagonal;
        return 2.0f * deviation > 3.0f * tolerance * tolerance * mean * mean;
    }
}
