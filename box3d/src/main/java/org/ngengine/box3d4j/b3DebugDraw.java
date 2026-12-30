package org.ngengine.box3d4j;

/**
 * Callback bundle and options passed to {@link B3#b3World_Draw}.
 */
public class b3DebugDraw {
    public b3DrawShapeFcn DrawShapeFcn;
    public b3DrawSegmentFcn DrawSegmentFcn;
    public b3DrawTransformFcn DrawTransformFcn;
    public b3DrawPointFcn DrawPointFcn;
    public b3DrawSphereFcn DrawSphereFcn;
    public b3DrawCapsuleFcn DrawCapsuleFcn;
    public b3DrawBoundsFcn DrawBoundsFcn;
    public b3DrawBoxFcn DrawBoxFcn;
    public b3DrawStringFcn DrawStringFcn;
    public b3AABB drawingBounds = new b3AABB();
    public float forceScale;
    public float jointScale;
    public boolean drawShapes;
    public boolean drawJoints;
    public boolean drawJointExtras;
    public boolean drawBounds;
    public boolean drawMass;
    public boolean drawSleep;
    public boolean drawBodyNames;
    public boolean drawContacts;
    public boolean drawAnchorA;
    public boolean drawGraphColors;
    public boolean drawContactFeatures;
    public boolean drawContactNormals;
    public boolean drawContactForces;
    public boolean drawFrictionForces;
    public boolean drawIslands;
    public Object context;
}
