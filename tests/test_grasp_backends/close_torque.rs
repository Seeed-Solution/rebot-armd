use super::*;

async fn assert_refused(sc: &Scene, body: &Value, code: &str) {
    let source = RecordingSource::unreachable();
    let dry = grasp::dry_run_task(&sc.sup, &source, body).await.fields();
    assert_eq!(dry["reachable"], false, "{dry:?}");
    assert_eq!(dry["code"], code, "{dry:?}");
    assert!(dry["message"].as_str().unwrap().contains("close_torque_nm"), "{dry:?}");
    let live = sc.prepare_live(body).await.err().expect("refuse before planning");
    let api = armd::api::rest::ApiError::from(live);
    assert_eq!(api.code.as_deref().unwrap_or(&api.error), code);
    assert!(api.message.contains("close_torque_nm"), "{}", api.message);
    assert_eq!(source.mode_calls.load(Ordering::SeqCst), 0);
    assert!(sc.sup.hub().latest().is_none_or(|s| s.obs.action.is_none()));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn close_torque_is_per_grasp_and_validated_before_planning() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({}), vec![], [0.30, 0.0, 0.26]).await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut body = sc.request(&poly, 0.035);
        for strategy in ["legacy", "adaptive"] {
            body["strategy"] = json!(strategy);
            for invalid in [json!(false), json!("0.2"), json!(-0.2), json!(0), json!(1e100),
                            json!(1e-100), json!(0.01), json!(1.01)] {
                body["close_torque_nm"] = invalid;
                assert_refused(&sc, &body, "INVALID_COMMAND").await;
            }
            for limit in [0.0667_f32, 0.2, 1.0] {
                body["close_torque_nm"] = json!(limit);
                let pending = sc.prepare_live(&body).await.unwrap();
                assert_eq!(pending.request.close_torque_nm, Some(limit));
            }
            body["close_torque_nm"] = Value::Null;
            assert_eq!(sc.prepare_live(&body).await.unwrap().request.close_torque_nm, None);
            body.as_object_mut().unwrap().remove("close_torque_nm");
            assert_eq!(sc.prepare_live(&body).await.unwrap().request.close_torque_nm, None);
        }
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn suction_refuses_close_torque_before_tool_io() {
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    )).unwrap();
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    let setup = GraspSetup::default();
    cfg.grasp = Some(setup.clone());
    for owner in Owner::BOTH {
        let sc = Scene::start(owner, cfg.clone(), setup.clone(), vec![0.0; cfg.dof]).await;
        let body = json!({"label":"sheet","box_norm":[0.4,0.4,0.6,0.6],"close_torque_nm":0.2});
        assert_refused(&sc, &body, "UNSUPPORTED").await;
        sc.stop();
    }
}
