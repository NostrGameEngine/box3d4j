package org.ngengine.box3d4j;

/**
 * Profiling data for the most recent world step. Times are milliseconds.
 */
public class b3Profile {
    public float step;
    public float pairs;
    public float collide;
    public float solve;
    public float solverSetup;
    public float constraints;
    public float prepareConstraints;
    public float integrateVelocities;
    public float warmStart;
    public float solveImpulses;
    public float integratePositions;
    public float relaxImpulses;
    public float restitution;
    /**
     * Compatibility alias for the restitution stage duration.
     */
    public float applyRestitution;
    public float storeImpulses;
    public float splitIslands;
    public float transforms;
    public float sensorHits;
    public float jointEvents;
    public float hitEvents;
    public float refit;
    public float bullets;
    public float sleepIslands;
    public float sensors;

    public b3Profile copy() {
        b3Profile result = new b3Profile();
        result.step = step;
        result.pairs = pairs;
        result.collide = collide;
        result.solve = solve;
        result.solverSetup = solverSetup;
        result.constraints = constraints;
        result.prepareConstraints = prepareConstraints;
        result.integrateVelocities = integrateVelocities;
        result.warmStart = warmStart;
        result.solveImpulses = solveImpulses;
        result.integratePositions = integratePositions;
        result.relaxImpulses = relaxImpulses;
        result.restitution = restitution;
        result.applyRestitution = applyRestitution;
        result.storeImpulses = storeImpulses;
        result.splitIslands = splitIslands;
        result.transforms = transforms;
        result.sensorHits = sensorHits;
        result.jointEvents = jointEvents;
        result.hitEvents = hitEvents;
        result.refit = refit;
        result.bullets = bullets;
        result.sleepIslands = sleepIslands;
        result.sensors = sensors;
        return result;
    }
}
