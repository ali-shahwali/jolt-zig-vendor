//! Checks that the `jolt` module links and runs: Jolt starts, and joltc and JPHX calls work.

const std = @import("std");
const jolt = @import("jolt");

test "Jolt starts, makes a shape and a JPHX material, and shuts down" {
    try std.testing.expect(jolt.JPH_Init());
    defer jolt.JPH_Shutdown();

    const shape = jolt.JPH_SphereShape_Create(0.5) orelse return error.ShapeCreateFailed;
    defer jolt.JPH_Shape_Destroy(@ptrCast(shape));

    const material = jolt.JPHX_PhysicsMaterial_Create(7, 0.5, 0.25) orelse return error.MaterialCreateFailed;
    defer jolt.JPH_PhysicsMaterial_Destroy(material);
    try std.testing.expectEqual(@as(u32, 7), jolt.JPHX_PhysicsMaterial_GetIndex(material));
    try std.testing.expectEqual(@as(f32, 0.5), jolt.JPHX_PhysicsMaterial_GetFriction(material));
    try std.testing.expectEqual(@as(f32, 0.25), jolt.JPHX_PhysicsMaterial_GetRestitution(material));

    jolt.JPHX_PhysicsMaterial_Set(material, 0.75, 0.125);
    try std.testing.expectEqual(@as(f32, 0.75), jolt.JPHX_PhysicsMaterial_GetFriction(material));
    try std.testing.expectEqual(@as(f32, 0.125), jolt.JPHX_PhysicsMaterial_GetRestitution(material));
}

test "a material from joltc is not a JPHX material" {
    try std.testing.expectEqual(@as(u32, 0), jolt.JPHX_PhysicsMaterial_GetIndex(null));
    try std.testing.expectEqual(@as(f32, 0), jolt.JPHX_PhysicsMaterial_GetFriction(null));
    try std.testing.expectEqual(@as(f32, 0), jolt.JPHX_PhysicsMaterial_GetRestitution(null));
}

test "JPHX ragdoll motor torque limits and motor state setters" {
    try std.testing.expect(jolt.JPH_Init());
    defer jolt.JPH_Shutdown();

    // Null-safety checks.
    jolt.JPHX_RagdollSettings_SetPartMotorTorqueLimits(null, 0, -10, 10);
    jolt.JPHX_SwingTwistConstraint_SetMotorState(null, jolt.JPH_MotorState_Off, jolt.JPH_MotorState_Off);
    jolt.JPHX_Ragdoll_SetMotorState(null, jolt.JPH_MotorState_Off);
    jolt.JPHX_Ragdoll_SetMotorTorqueLimits(null, -10, 10);

    const bp = jolt.JPH_BroadPhaseLayerInterfaceTable_Create(2, 1) orelse return error.OutOfMemory;
    jolt.JPH_BroadPhaseLayerInterfaceTable_MapObjectToBroadPhaseLayer(bp, 0, 0);
    jolt.JPH_BroadPhaseLayerInterfaceTable_MapObjectToBroadPhaseLayer(bp, 1, 0);
    const obj_filter = jolt.JPH_ObjectLayerPairFilterTable_Create(2) orelse return error.OutOfMemory;
    jolt.JPH_ObjectLayerPairFilterTable_EnableCollision(obj_filter, 0, 1);
    const ovb = jolt.JPH_ObjectVsBroadPhaseLayerFilterTable_Create(bp, 1, obj_filter, 2) orelse return error.OutOfMemory;

    var sys_settings: jolt.JPH_PhysicsSystemSettings = std.mem.zeroes(jolt.JPH_PhysicsSystemSettings);
    sys_settings.maxBodies = 64;
    sys_settings.maxBodyPairs = 64;
    sys_settings.maxContactConstraints = 64;
    sys_settings.broadPhaseLayerInterface = bp;
    sys_settings.objectLayerPairFilter = obj_filter;
    sys_settings.objectVsBroadPhaseLayerFilter = ovb;
    const system = jolt.JPH_PhysicsSystem_Create(&sys_settings) orelse return error.OutOfMemory;
    defer jolt.JPH_PhysicsSystem_Destroy(system);

    const skeleton = jolt.JPH_Skeleton_Create() orelse return error.OutOfMemory;
    _ = jolt.JPH_Skeleton_AddJoint2(skeleton, "root", -1);
    _ = jolt.JPH_Skeleton_AddJoint2(skeleton, "child", 0);
    jolt.JPH_Skeleton_CalculateParentJointIndices(skeleton);

    const settings = jolt.JPH_RagdollSettings_Create() orelse return error.OutOfMemory;
    defer jolt.JPH_RagdollSettings_Destroy(settings);
    jolt.JPH_RagdollSettings_SetSkeleton(settings, skeleton);
    jolt.JPH_RagdollSettings_ResizeParts(settings, 2);

    const shape = jolt.JPH_SphereShape_Create(0.1) orelse return error.OutOfMemory;
    defer jolt.JPH_Shape_Destroy(@ptrCast(shape));
    const ident_q: jolt.JPH_Quat = .{ .x = 0, .y = 0, .z = 0, .w = 1 };
    const p0: jolt.JPH_RVec3 = .{ .x = 0, .y = 1, .z = 0 };
    const p1: jolt.JPH_RVec3 = .{ .x = 0, .y = 1.4, .z = 0 };
    jolt.JPH_RagdollSettings_SetPartShape(settings, 0, @ptrCast(shape));
    jolt.JPH_RagdollSettings_SetPartPosition(settings, 0, &p0);
    jolt.JPH_RagdollSettings_SetPartRotation(settings, 0, &ident_q);
    jolt.JPH_RagdollSettings_SetPartMotionType(settings, 0, jolt.JPH_MotionType_Dynamic);
    jolt.JPH_RagdollSettings_SetPartObjectLayer(settings, 0, 1);
    jolt.JPH_RagdollSettings_SetPartMassProperties(settings, 0, 5.0);

    jolt.JPH_RagdollSettings_SetPartShape(settings, 1, @ptrCast(shape));
    jolt.JPH_RagdollSettings_SetPartPosition(settings, 1, &p1);
    jolt.JPH_RagdollSettings_SetPartRotation(settings, 1, &ident_q);
    jolt.JPH_RagdollSettings_SetPartMotionType(settings, 1, jolt.JPH_MotionType_Dynamic);
    jolt.JPH_RagdollSettings_SetPartObjectLayer(settings, 1, 1);
    jolt.JPH_RagdollSettings_SetPartMassProperties(settings, 1, 5.0);

    var st: jolt.JPH_SwingTwistConstraintSettings = undefined;
    jolt.JPH_SwingTwistConstraintSettings_Init(&st);
    st.space = jolt.JPH_ConstraintSpace_WorldSpace;
    st.position1 = p1;
    st.position2 = p1;
    st.twistAxis1 = .{ .x = 0, .y = 1, .z = 0 };
    st.twistAxis2 = .{ .x = 0, .y = 1, .z = 0 };
    st.planeAxis1 = .{ .x = 1, .y = 0, .z = 0 };
    st.planeAxis2 = .{ .x = 1, .y = 0, .z = 0 };
    jolt.JPH_RagdollSettings_SetPartToParent(settings, 1, &st);
    jolt.JPHX_RagdollSettings_SetPartMotorTorqueLimits(settings, 1, -125.0, 125.0);

    _ = jolt.JPH_RagdollSettings_Stabilize(settings);
    jolt.JPH_RagdollSettings_DisableParentChildCollisions(settings, null, 0);
    jolt.JPH_RagdollSettings_CalculateBodyIndexToConstraintIndex(settings);
    jolt.JPH_RagdollSettings_CalculateConstraintIndexToBodyIdxPair(settings);

    const ragdoll = jolt.JPH_RagdollSettings_CreateRagdoll(settings, system, 1, 0) orelse return error.OutOfMemory;
    defer jolt.JPH_Ragdoll_Destroy(ragdoll);
    jolt.JPH_Ragdoll_AddToPhysicsSystem(ragdoll, jolt.JPH_Activation_Activate, false);
    defer jolt.JPH_Ragdoll_RemoveFromPhysicsSystem(ragdoll, false);

    try std.testing.expectEqual(@as(c_int, 1), jolt.JPH_Ragdoll_GetConstraintCount(ragdoll));
    const c: *jolt.JPH_SwingTwistConstraint = @ptrCast(jolt.JPH_Ragdoll_GetConstraint(ragdoll, 0) orelse return error.MissingConstraint);

    var readback: jolt.JPH_SwingTwistConstraintSettings = undefined;
    jolt.JPH_SwingTwistConstraint_GetSettings(c, &readback);
    try std.testing.expectEqual(@as(f32, -125.0), readback.swingMotorSettings.minTorqueLimit);
    try std.testing.expectEqual(@as(f32, 125.0), readback.swingMotorSettings.maxTorqueLimit);
    try std.testing.expectEqual(@as(f32, -125.0), readback.twistMotorSettings.minTorqueLimit);
    try std.testing.expectEqual(@as(f32, 125.0), readback.twistMotorSettings.maxTorqueLimit);

    jolt.JPHX_Ragdoll_SetMotorTorqueLimits(ragdoll, -42.0, 42.0);
    jolt.JPH_SwingTwistConstraint_GetSettings(c, &readback);
    try std.testing.expectEqual(@as(f32, -42.0), readback.swingMotorSettings.minTorqueLimit);
    try std.testing.expectEqual(@as(f32, 42.0), readback.swingMotorSettings.maxTorqueLimit);
    try std.testing.expectEqual(@as(f32, -42.0), readback.twistMotorSettings.minTorqueLimit);
    try std.testing.expectEqual(@as(f32, 42.0), readback.twistMotorSettings.maxTorqueLimit);

    jolt.JPHX_Ragdoll_SetMotorState(ragdoll, jolt.JPH_MotorState_Position);
    jolt.JPHX_Ragdoll_SetMotorState(ragdoll, jolt.JPH_MotorState_Off);
    jolt.JPHX_SwingTwistConstraint_SetMotorState(c, jolt.JPH_MotorState_Position, jolt.JPH_MotorState_Off);
}
