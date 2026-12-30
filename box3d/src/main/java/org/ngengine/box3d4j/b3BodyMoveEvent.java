package org.ngengine.box3d4j;

public class b3BodyMoveEvent {
    public Object userData;
    public b3WorldTransform transform = new b3WorldTransform();
    public b3BodyId bodyId = new b3BodyId();
    public boolean fellAsleep;
}
