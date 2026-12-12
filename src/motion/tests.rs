use super::*;
use crate::kinematics;
use crate::model::ArmConfig;

fn inspect_input_with_tcp(tcp_offset: [f64; 3]) -> PlanInput {
    let mut config = ArmConfig::rebot_dm();
    config.tcp_offset = tcp_offset;
    config.rebuild_effective_check_points().unwrap();
    let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
    PlanInput {
        epoch: 1,
        workspace_revision: 0,
        q0,
        j7: 0.0,
        limits: config.limits.clone(),
        speed_cap: config.speed_cap,
        arm: config.arm_model.clone(),
        ws: config.workspace.clone(),
        cam: config.camera_mount.clone(),
        power: None,
        static_restricted: false,
        tcp_offset,
        goal_frame: GoalFrame::Tcp,
    }
}

#[test]
fn stationary_tcp_pitch_rotation_keeps_tcp_position_invariant() {
    let tcp_offset = [0.04, 0.0, 0.0];
    let input = inspect_input_with_tcp(tcp_offset);
    let start_tcp = start_pose(&input);
    let start_end = input.arm.fk(&input.q0);
    let dr = kinematics::rpy_to_r(0.0, 0.25, 0.0);
    let goal_tcp = Pose::new(kinematics::mat_mul(&start_tcp.r, &dr), start_tcp.p);
    let path = plan_cartesian_opts(
        &input,
        goal_tcp,
        Speed::default(),
        PathOpts::default(),
    )
    .expect("stationary TCP pitch rotation must succeed");
    assert!(path.q.len() >= 3);
    for (i, q_f32) in path.q.iter().enumerate() {
        let q: [f64; 6] = std::array::from_fn(|j| f64::from(q_f32[j]));
        let p_tcp = end_to_tcp(&input.arm.fk(&q), &tcp_offset).p;
        let err = kinematics::norm(&kinematics::sub(&p_tcp, &start_tcp.p));
        assert!(
            err < kinematics::PAR.tol_pos,
            "sample {i} TCP drifted by {err:.6} m >= tol_pos"
        );
    }
    let final_q: [f64; 6] = std::array::from_fn(|j| f64::from(path.last()[j]));
    let end_disp = kinematics::norm(&kinematics::sub(&input.arm.fk(&final_q).p, &start_end.p));
    assert!(
        end_disp > 0.005,
        "end_link must orbit around TCP pivot, moved only {end_disp:.5} m"
    );
}

#[test]
fn move_relative_camera_frame_keeps_raw_end_link_camera_axes() {
    let mut input = inspect_input_with_tcp([0.05, 0.0, 0.0]);
    input.cam.rot_deg = 90.0;
    input.cam.tilt_deg = 0.0;
    let start_end = input.arm.fk(&input.q0);
    let start_tcp = end_to_tcp(&start_end, &input.tcp_offset);
    let rec = input.arm.r_end_cam(&input.cam, f64::from(input.cam.tilt_deg));
    let rc = kinematics::cam_rotation(&start_end, &rec);
    let dz_cam = 0.02;
    let spec = GoalSpec::Relative {
        frame: RelFrame::Camera,
        d: [0.0, 0.0, dz_cam],
        dyaw: 0.0,
        dpitch: 0.0,
        droll: 0.0,
        level: false,
        auto_yaw: None,
    };
    let (goal, opts) = resolve_goal_opts(&input, &spec);
    let path = plan_cartesian_opts(&input, goal, Speed::default(), opts)
        .expect("camera-frame relative move with TCP offset must succeed");
    let final_q: [f64; 6] = std::array::from_fn(|j| f64::from(path.last()[j]));
    let actual_delta = kinematics::sub(
        &end_to_tcp(&input.arm.fk(&final_q), &input.tcp_offset).p,
        &start_tcp.p,
    );
    let z_cam = kinematics::column(&rc, 2);
    let expected_delta = [z_cam[0] * dz_cam, z_cam[1] * dz_cam, z_cam[2] * dz_cam];
    let diff = kinematics::norm(&kinematics::sub(&actual_delta, &expected_delta));
    assert!(diff < 1e-3, "camera-axis displacement diff={diff:.6}");
}

#[test]
fn max_reach_checks_tcp_offset_when_nonzero() {
    let mut input = inspect_input_with_tcp([0.05, 0.0, 0.0]);
    // At q = [0; 6] (HOME), end_link +X points radially forward (+X_base), so tcp_offset increases reach.
    input.q0 = [0.0; 6];
    let end_pose = input.arm.fk(&input.q0);
    let end_r = kinematics::shoulder_reach_from(&end_pose.p, &kinematics::SHOULDER_RZ);
    let tcp_p = end_to_tcp(&end_pose, &input.tcp_offset).p;
    let tcp_r = kinematics::shoulder_reach_from(&tcp_p, &kinematics::SHOULDER_RZ);
    assert!(tcp_r > end_r + 0.04, "end_r={end_r:.4}, tcp_r={tcp_r:.4}");
    let mut ws = input.ws.unwrap();
    ws.max_reach_m = Some(((end_r + tcp_r) * 0.5) as f32);
    let viol = kinematics::workspace_violation_pose_at_tcp(
        &end_pose,
        &ws,
        &input.cam,
        kinematics::SHOULDER_RZ,
        &input.tcp_offset,
    );
    let w = viol.worst.expect("tcp_origin must trigger reach violation");
    assert_eq!(w.limit, "reach");
    assert!((w.value - tcp_r).abs() < 1e-6);
}
