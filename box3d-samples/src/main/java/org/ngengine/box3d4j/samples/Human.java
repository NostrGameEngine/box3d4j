package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetBullet;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3InvMulQuat;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3NormalizeQuat;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorLightYellow;
import static org.ngengine.box3d4j.B3.b3_colorMediumTurquoise;
import static org.ngengine.box3d4j.B3.b3_colorNavajoWhite;
import static org.ngengine.box3d4j.B3.b3_colorPeru;
import static org.ngengine.box3d4j.B3.b3_colorTan;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_revoluteJoint;
import static org.ngengine.box3d4j.B3.b3_sphericalJoint;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3FilterJointDef;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3ParallelJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Data-driven direct port of {@code shared/human.c}'s 12-bone ragdoll fixture.
 */
final class Human {
    static final int BONE_COUNT = 12;

    private static final int PANT = 0;
    private static final int SHIRT = 1;
    private static final int SKIN = 2;
    private static final int SPHERICAL = b3_sphericalJoint;
    private static final int REVOLUTE = b3_revoluteJoint;

    final Bone[] bones = new Bone[BONE_COUNT];
    final b3JointId[] filterJoints = { new b3JointId(), new b3JointId(), new b3JointId() };
    b3WorldId world;
    float frictionTorque;
    boolean spawned;

    Human() {
        for (int i = 0; i < bones.length; ++i) {
            bones[i] = new Bone(SPECS[i]);
        }
    }

    void create(b3WorldId worldId, b3Pos position, float torque, float hertz,
            float dampingRatio, int groupIndex, Object userData,
            boolean colorize) {
        if (spawned) {
            throw new IllegalStateException("human is already spawned");
        }
        world = worldId;
        frictionTorque = torque;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.userData = userData;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        float defaultDensity = shapeDef.density;
        int[] skinColors = { b3_colorNavajoWhite, b3_colorLightYellow,
                b3_colorPeru, b3_colorTan };
        int skinColor = skinColors[Math.floorMod(groupIndex, skinColors.length)];

        for (int i = 0; i < bones.length; ++i) {
            Bone bone = bones[i];
            BoneSpec spec = bone.spec;
            bodyDef.name = spec.name;
            bodyDef.rotation = spec.reference.q.copy();
            bodyDef.position = b3OffsetPos(position, spec.reference.p);
            bone.bodyId = b3CreateBody(worldId, bodyDef);
            shapeDef.filter.groupIndex = spec.grouped ? -groupIndex : 0;
            shapeDef.baseMaterial.customColor = colorize
                    ? spec.color == PANT ? b3_colorDodgerBlue
                            : spec.color == SHIRT ? b3_colorMediumTurquoise : skinColor
                    : 0;
            shapeDef.baseMaterial.friction = spec.friction;
            shapeDef.baseMaterial.rollingResistance = spec.rollingResistance;
            b3CreateCapsuleShape(bone.bodyId, shapeDef, spec.capsule);
            if (spec.foot != null) {
                shapeDef.density = 0.5f * defaultDensity;
                b3CreateCapsuleShape(bone.bodyId, shapeDef, spec.foot);
                shapeDef.density = defaultDensity;
            }
        }

        for (int i = 1; i < bones.length; ++i) {
            Bone bone = bones[i];
            BoneSpec spec = bone.spec;
            b3BodyId parent = bones[spec.parent].bodyId;
            b3Transform frameA = spec.frameA.copy();
            b3Transform frameB = spec.frameB.copy();
            frameA.q = b3NormalizeQuat(frameA.q);
            frameB.q = b3NormalizeQuat(frameB.q);
            if (spec.jointType == REVOLUTE) {
                b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
                def.base.bodyIdA = parent;
                def.base.bodyIdB = bone.bodyId;
                def.base.localFrameA = frameA;
                def.base.localFrameB = frameB;
                def.enableLimit = true;
                def.lowerAngle = spec.twistLow;
                def.upperAngle = spec.twistHigh;
                def.enableSpring = hertz > 0.0f;
                def.hertz = hertz;
                def.dampingRatio = dampingRatio;
                def.enableMotor = true;
                def.maxMotorTorque = spec.jointFriction * torque;
                bone.jointId = b3CreateRevoluteJoint(worldId, def);
            } else {
                b3SphericalJointDef def = b3DefaultSphericalJointDef();
                def.base.bodyIdA = parent;
                def.base.bodyIdB = bone.bodyId;
                def.base.localFrameA = frameA;
                def.base.localFrameB = frameB;
                def.enableConeLimit = true;
                def.coneAngle = spec.swingLimit;
                def.enableTwistLimit = true;
                def.lowerTwistAngle = spec.twistLow;
                def.upperTwistAngle = spec.twistHigh;
                def.enableSpring = hertz > 0.0f;
                def.hertz = hertz;
                def.dampingRatio = dampingRatio;
                def.enableMotor = true;
                def.maxMotorTorque = spec.jointFriction * torque;
                bone.jointId = b3CreateSphericalJoint(worldId, def);
            }
        }

        b3FilterJointDef filter = b3DefaultFilterJointDef();
        int[][] pairs = { { 4, 6 }, { 3, 8 }, { 3, 10 } };
        for (int i = 0; i < pairs.length; ++i) {
            filter.base.bodyIdA = bones[pairs[i][0]].bodyId;
            filter.base.bodyIdB = bones[pairs[i][1]].bodyId;
            filterJoints[i] = b3CreateFilterJoint(worldId, filter);
        }
        spawned = true;
    }

    void destroy() {
        if (!spawned) {
            return;
        }
        for (int i = 0; i < filterJoints.length; ++i) {
            if (b3Joint_IsValid(filterJoints[i])) {
                b3DestroyJoint(filterJoints[i], false);
            }
            filterJoints[i] = new b3JointId();
        }
        for (int i = 1; i < bones.length; ++i) {
            if (b3Joint_IsValid(bones[i].jointId)) {
                b3DestroyJoint(bones[i].jointId, false);
                bones[i].jointId = new b3JointId();
            }
        }
        for (Bone bone : bones) {
            if (b3Body_IsValid(bone.bodyId)) {
                b3DestroyBody(bone.bodyId);
            }
            bone.bodyId = new b3BodyId();
        }
        spawned = false;
    }

    void setVelocity(b3Vec3 velocity) {
        for (Bone bone : bones) {
            b3Body_SetLinearVelocity(bone.bodyId, velocity);
        }
    }

    void setJointFrictionTorque(float torque) {
        frictionTorque = torque;
        for (int i = 1; i < bones.length; ++i) {
            Bone bone = bones[i];
            float value = bone.spec.jointFriction * torque;
            if (bone.spec.jointType == REVOLUTE) {
                b3RevoluteJoint_SetMaxMotorTorque(bone.jointId, value);
            } else {
                b3SphericalJoint_SetMaxMotorTorque(bone.jointId, value);
            }
        }
    }

    void setJointSpringHertz(float hertz) {
        for (int i = 1; i < bones.length; ++i) {
            Bone bone = bones[i];
            if (bone.spec.jointType == REVOLUTE) {
                b3RevoluteJoint_SetSpringHertz(bone.jointId, hertz);
            } else {
                b3SphericalJoint_SetSpringHertz(bone.jointId, hertz);
            }
        }
    }

    void setJointDampingRatio(float damping) {
        for (int i = 1; i < bones.length; ++i) {
            Bone bone = bones[i];
            if (bone.spec.jointType == REVOLUTE) {
                b3RevoluteJoint_SetSpringDampingRatio(bone.jointId, damping);
            } else {
                b3SphericalJoint_SetSpringDampingRatio(bone.jointId, damping);
            }
        }
    }

    void setBullet(boolean flag) {
        for (Bone bone : bones) {
            b3Body_SetBullet(bone.bodyId, flag);
        }
    }

    void createParallelAnchors() {
        b3BodyDef anchorDef = b3DefaultBodyDef();
        anchorDef.type = b3_kinematicBody;
        b3Quat worldFrame = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ,
                b3Vec3_axisY);
        b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
        jointDef.hertz = 8.0f;
        jointDef.dampingRatio = 1.0f;
        jointDef.maxTorque = 800.0f;
        for (Bone bone : bones) {
            b3WorldTransform transform = b3Body_GetTransform(bone.bodyId);
            anchorDef.position = transform.p.copy();
            anchorDef.rotation = transform.q.copy();
            bone.anchorId = b3CreateBody(world, anchorDef);
            jointDef.base.bodyIdA = bone.anchorId;
            jointDef.base.bodyIdB = bone.bodyId;
            b3Quat frame = b3InvMulQuat(transform.q, worldFrame);
            jointDef.base.localFrameA.q = frame.copy();
            jointDef.base.localFrameB.q = frame.copy();
            bone.anchorJointId = b3CreateParallelJoint(world, jointDef);
        }
    }

    b3BodyId pelvis() {
        return bones[0].bodyId;
    }

    static final class Bone {
        final BoneSpec spec;
        b3BodyId bodyId = new b3BodyId();
        b3JointId jointId = new b3JointId();
        b3BodyId anchorId = new b3BodyId();
        b3JointId anchorJointId = new b3JointId();

        Bone(BoneSpec spec) {
            this.spec = spec;
        }
    }

    private static final BoneSpec[] SPECS = {
            s("pelvis", -1, t(0.000000, 0.996219, -0.023868, 1.000000, 0.000000, 0.000000, 0.000000),
                    c(0.040000, 0.000001, 0.000000, -0.040000, -0.000001, 0.000000, 0.150000), false, PANT, 0,
                    null, null, 0, 0, 0, 1.0f,
                    0.6f, 0.1f, null),
            s("spine_01", 0, t(0.000000, 1.017288, -0.024882, 1.000000, 0.000000, 0.000000, 0.000000),
                    c(0.029876, -0.146581, 0.006260, -0.029876, -0.146574, 0.006260, 0.145663), true, SHIRT,
                    SPHERICAL,
                    t(0.000000, -0.021069, 0.001014, -0.642737, 0.000000, 0.000000, -0.766087),
                    t(0.0, 0.0, 0.0, -0.707107, 0.000000, 0.000000, -0.707107), 35.0, -17.5, 17.5, 1.0f,
                    0.5f, 0.1f, null),
            s("spine_03", 1, t(0.000000, 1.267766, -0.022320, 1.000000, 0.000000, 0.000000, 0.000000),
                    c(0.063996, -0.117434, -0.040199, -0.063996, -0.117432, -0.040199, 0.165004), false,
                    SHIRT, SPHERICAL,
                    t(0.000000, -0.250478, -0.002562, -0.642766, 0.000000, 0.000000, -0.766063),
                    t(0.0, 0.0, 0.0, -0.707107, 0.000000, 0.000000, -0.707107), 35.0, -17.5, 17.5, 1.0f,
                    0.5f, 0.1f, null),
            s("neck_01", 2, t(0.000000, 1.498783, 0.024462, 0.987879, 0.000000, 0.000000, 0.155228),
                    c(0.000000, -0.212340, 0.000000, 0.000000, -0.087340, 0.000000, 0.110000), false, SKIN,
                    SPHERICAL,
                    t(0.000000, -0.231017, -0.046781, -0.516157, -0.000002, 0.000003, -0.856494),
                    t(0.0, 0.0, 0.0, -0.707108, -0.000002, 0.000002, -0.707106), 30.0, -17.5, 17.5, 1.0f,
                    0.2f, 0.05f, null),
            s("thigh_l", 0, t(0.092175, 0.971562, -0.011177, 0.471412, 0.529510, -0.499888, -0.497495),
                    c(-0.047269, 0.000001, 0.000000, -0.379769, 0.000005, 0.000000, 0.091539), true, PANT,
                    SPHERICAL,
                    t(0.092175, 0.024656, -0.012691, -0.460186, -0.365368, -0.637662, 0.498118),
                    t(0.0, 0.0, 0.0, -0.499997, -0.500003, 0.500002, 0.499998), 30.0, -10.0, 10.0, 1.0f,
                    0.6f, 0.1f, null),
            s("calf_l", 4, t(0.118720, 0.534541, -0.035362, 0.521188, 0.480597, -0.546380, -0.445935),
                    c(-0.445000, 0.000001, 0.000000, 0.005000, -0.000001, 0.000000, 0.080000), false, PANT,
                    REVOLUTE,
                    t(-0.438494, -0.000175, 0.000000, 0.344866, -0.938652, 0.000002, -0.000008),
                    t(0.0, 0.0, 0.0, -0.008182, -0.999967, 0.000001, -0.000007), 0, -30.0, 30.0, 1.0f,
                    0.1f, 0.0f, c(-0.456371, 0.129321, 0.000013, -0.359977, 0.014394, 0.000013, 0.070000)),
            s("thigh_r", 0, t(-0.092175, 0.971562, -0.011177, -0.497495, 0.499888, 0.529510, -0.471412),
                    c(0.047269, -0.000001, 0.000000, 0.379769, -0.000005, 0.000000, 0.092587), true, PANT,
                    SPHERICAL,
                    t(-0.092175, 0.024656, -0.012691, 0.380666, 0.491846, 0.488644, -0.611889),
                    t(0.0, 0.0, 0.0, -0.500002, 0.499998, -0.499998, 0.500002), 30.0, -10.0, 10.0, 1.0f,
                    0.6f, 0.1f, null),
            s("calf_r", 6, t(-0.118720, 0.534541, -0.035362, -0.445935, 0.546380, 0.480597, -0.521188),
                    c(0.445000, -0.000002, 0.000003, -0.005000, 0.000000, 0.000003, 0.080000), false, PANT,
                    REVOLUTE,
                    t(0.438494, 0.000175, 0.000000, 0.000007, 0.000005, -0.344860, -0.938654),
                    t(0.0, 0.0, 0.0, 0.000006, 0.000005, 0.008188, -0.999966), 0, -30.0, 30.0, 1.0f,
                    0.1f, 0.0f, c(0.369113, -0.006830, 0.000017, 0.465507, -0.121757, 0.000017, 0.070000)),
            s("upperarm_l", 2, t(0.185817, 1.443630, 0.031306, 0.560220, -0.307179, 0.366233, -0.676512),
                    c(0.296038, 0.004386, -0.000794, -0.016086, 0.004384, -0.016127, 0.065000), false, SHIRT,
                    SPHERICAL,
                    t(0.185817, -0.175865, -0.053625, -0.559466, -0.213784, -0.670199, 0.438323),
                    t(0.0, 0.0, 0.0, -0.500953, -0.502617, -0.509318, -0.486844), 45.0, -20.0, 20.0, 0.8f,
                    0.6f, 0.1f, null),
            s("lowerarm_l", 8, t(0.347683, 1.193455, 0.029378, 0.406736, -0.493012, 0.089135, -0.763911),
                    c(0.312329, -0.008256, -0.016454, 0.033153, 0.008259, -0.002741, 0.060000), false, SKIN,
                    REVOLUTE,
                    t(0.297979, 0.000361, 0.000000, 0.916726, 0.399352, 0.000839, -0.011456),
                    t(0.0, 0.0, 0.0, 0.999922, -0.003857, 0.004659, -0.010908), 0, -35.0, 35.0, 0.06f,
                    0.3f, 0.1f, null),
            s("upperarm_r", 2, t(-0.185817, 1.443630, 0.031306, 0.676512, 0.366233, 0.307179, 0.560220),
                    c(-0.300237, -0.000001, -0.000319, 0.011887, 0.000001, 0.015013, 0.065000), false, SHIRT,
                    SPHERICAL,
                    t(-0.185817, -0.175865, -0.053625, 0.213793, 0.559449, 0.438334, -0.670204),
                    t(0.0, 0.0, 0.0, -0.509319, 0.486843, 0.500954, -0.502617), 45.0, -20.0, 20.0, 0.8f,
                    0.6f, 0.1f, null),
            s("lowerarm_r", 10, t(-0.347683, 1.193455, 0.029378, 0.763911, 0.089135, 0.493012, 0.406736),
                    c(-0.312649, -0.000003, 0.016471, -0.032986, 0.000000, 0.002732, 0.060000), false, SKIN,
                    REVOLUTE,
                    t(-0.297979, -0.000361, 0.000000, -0.405444, 0.914059, 0.010541, 0.000852),
                    t(0.0, 0.0, 0.0, -0.002794, 0.999936, 0.010042, 0.004364), 0, -35.0, 35.0, 0.06f,
                    0.3f, 0.1f, null)
    };

    private static BoneSpec s(String name, int parent, b3Transform reference,
            b3Capsule capsule, boolean grouped, int color,
            int jointType, b3Transform frameA, b3Transform frameB,
            double swing, double low, double high, double jointFriction,
            float friction, float rollingResistance, b3Capsule foot) {
        return new BoneSpec(name, parent, reference, capsule, grouped, color,
                jointType, frameA, frameB, radians(swing), radians(low), radians(high),
                (float) jointFriction, friction, rollingResistance, foot);
    }

    private static b3Transform t(double px, double py, double pz, double qx,
            double qy, double qz, double qs) {
        return new b3Transform(new b3Vec3((float) px, (float) py, (float) pz),
                new b3Quat(new b3Vec3((float) qx, (float) qy, (float) qz), (float) qs));
    }

    private static b3Capsule c(double x1, double y1, double z1, double x2,
            double y2, double z2, double radius) {
        return new b3Capsule(new b3Vec3((float) x1, (float) y1, (float) z1),
                new b3Vec3((float) x2, (float) y2, (float) z2), (float) radius);
    }

    private static float radians(double degrees) {
        return (float) degrees * B3_DEG_TO_RAD;
    }

    private static final class BoneSpec {
        final String name;
        final int parent;
        final b3Transform reference;
        final b3Capsule capsule;
        final boolean grouped;
        final int color;
        final int jointType;
        final b3Transform frameA;
        final b3Transform frameB;
        final float swingLimit;
        final float twistLow;
        final float twistHigh;
        final float jointFriction;
        final float friction;
        final float rollingResistance;
        final b3Capsule foot;

        BoneSpec(String name, int parent, b3Transform reference, b3Capsule capsule,
                boolean grouped, int color, int jointType, b3Transform frameA,
                b3Transform frameB, float swingLimit, float twistLow,
                float twistHigh, float jointFriction, float friction,
                float rollingResistance, b3Capsule foot) {
            this.name = name;
            this.parent = parent;
            this.reference = reference;
            this.capsule = capsule;
            this.grouped = grouped;
            this.color = color;
            this.jointType = jointType;
            this.frameA = frameA;
            this.frameB = frameB;
            this.swingLimit = swingLimit;
            this.twistLow = twistLow;
            this.twistHigh = twistHigh;
            this.jointFriction = jointFriction;
            this.friction = friction;
            this.rollingResistance = rollingResistance;
            this.foot = foot;
        }
    }
}
