package org.ngengine.box3d4j;

/**
 * Public identifiers and current manifolds for one persistent contact.
 */
public class b3ContactData {
    public b3ContactId contactId = new b3ContactId();
    public b3ShapeId shapeIdA = new b3ShapeId();
    public b3ShapeId shapeIdB = new b3ShapeId();
    public b3Manifold[] manifolds;
    public int manifoldCount;
}
