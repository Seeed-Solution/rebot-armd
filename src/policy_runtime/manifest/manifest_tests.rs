use super::*;
use std::fs;
use tempfile::tempdir;

fn base_manifest() -> serde_json::Value {
    serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "test_policy",
        "robot": "so-arm101",
        "unit_mode": "so101_norm",
        "action_dim": 6,
        "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
        "model_file": "model.rmlp",
        "normalization": {
            "state_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "state_std": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
            "action_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "action_std": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
        }
    })
}

#[test]
fn release_digest_matches_python_golden_vector() {
    // Golden output from `rebot_companion.release_gate.compute_policy_digest_from_bytes(
    //   b'{"hello":1}', b'\x08\x01', 'sub/model.onnx')`
    let d = compute_release_digest(br#"{"hello":1}"#, b"\x08\x01", "sub/model.onnx");
    assert_eq!(d, "e2c302076321dddd3806d044bc73024b31a3c852ef9fdc00d14e6ca961f14803");
}

#[test]
fn strict_contract_accepts_valid_manifest_and_nested_norm_and_output_space() {
    let bytes = serde_json::to_vec(&base_manifest()).unwrap();
    let c = StrictPolicyContract::parse(&bytes).unwrap();
    assert_eq!(c.unit_mode, UnitMode::So101Norm);
    assert_eq!(c.action_dim, 6);
    assert_eq!(c.joint_names.len(), 6);
    assert!(c.normalization.state_mean.is_some());

    // Also accept outputs.action.space + nested normalization.{state,action}.{mean,std}
    let nested = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "unit_mode": "rad",
        "action_dim": 7,
        "outputs": { "action": { "name": "action", "shape": [1, 7], "space": "joint_positions" } },
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6", "j7"],
        "normalization": {
            "state": { "mean": vec![0.0; 7], "std": vec![2.0; 7] },
            "action": { "mean": vec![1.0; 7], "std": vec![0.5; 7] }
        },
        "max_step_rad": 0.25,
        "max_first_step_rad": 0.1
    });
    let c2 = StrictPolicyContract::parse(&serde_json::to_vec(&nested).unwrap()).unwrap();
    assert_eq!(c2.unit_mode, UnitMode::Rad);
    assert_eq!(c2.action_dim, 7);
    assert_eq!(c2.normalization.state_std.unwrap(), vec![2.0; 7]);
    assert_eq!(c2.max_step_rad, Some(0.25));
    assert_eq!(c2.max_first_step_rad, Some(0.1));
}

#[test]
fn strict_contract_rejects_missing_and_invalid_fields() {
    // Missing unit_mode
    let mut m = base_manifest();
    m.as_object_mut().unwrap().remove("unit_mode");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Unknown unit_mode
    let mut m = base_manifest();
    m["unit_mode"] = serde_json::json!("deg");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Missing joint_names
    let mut m = base_manifest();
    m.as_object_mut().unwrap().remove("joint_names");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Duplicate joint_names
    let mut m = base_manifest();
    m["joint_names"] = serde_json::json!(["j1", "j1", "j3", "j4", "j5", "j6"]);
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Missing action_space
    let mut m = base_manifest();
    m.as_object_mut().unwrap().remove("action_space");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Non-joint_positions action_space
    let mut m = base_manifest();
    m["action_space"] = serde_json::json!("cartesian_xy_target");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // std <= 0
    let mut m = base_manifest();
    m["normalization"]["state_std"] = serde_json::json!([1.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Unpaired normalization stats
    let mut m = base_manifest();
    m["normalization"].as_object_mut().unwrap().remove("action_std");
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Wrong action_dim
    let mut m = base_manifest();
    m["action_dim"] = serde_json::json!(5);
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());

    // Non-positive max_step_rad
    let mut m = base_manifest();
    m["max_step_rad"] = serde_json::json!(0.0);
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err());
}

#[test]
fn snapshot_rejects_path_traversal_empty_files_and_external_onnx_data() {
    let dir = tempdir().unwrap();
    let mut m = base_manifest();
    m["model_file"] = serde_json::json!("../escape.onnx");
    fs::write(dir.path().join("policy.json"), serde_json::to_vec(&m).unwrap()).unwrap();
    let err = PolicySnapshot::load_from_dir(dir.path()).unwrap_err();
    assert!(matches!(err, PolicyError::InvalidPath(_)));

    // Absolute path
    m["model_file"] = serde_json::json!("/etc/passwd");
    fs::write(dir.path().join("policy.json"), serde_json::to_vec(&m).unwrap()).unwrap();
    let err = PolicySnapshot::load_from_dir(dir.path()).unwrap_err();
    assert!(matches!(err, PolicyError::InvalidPath(_)));

    // Empty model file
    m["model_file"] = serde_json::json!("model.onnx");
    fs::write(dir.path().join("policy.json"), serde_json::to_vec(&m).unwrap()).unwrap();
    fs::write(dir.path().join("model.onnx"), b"").unwrap();
    let err = PolicySnapshot::load_from_dir(dir.path()).unwrap_err();
    assert!(matches!(err, PolicyError::InvalidArtifact(_)));

    // External data in ONNX TensorProto (data_location = 1)
    fn encode_varint(mut v: u64, out: &mut Vec<u8>) {
        loop {
            let b = (v & 0x7F) as u8;
            v >>= 7;
            if v == 0 {
                out.push(b);
                break;
            }
            out.push(b | 0x80);
        }
    }
    fn encode_ld(field: u64, data: &[u8], out: &mut Vec<u8>) {
        encode_varint((field << 3) | 2, out);
        encode_varint(data.len() as u64, out);
        out.extend_from_slice(data);
    }
    let mut tensor = Vec::new();
    encode_ld(8, b"ext_w", &mut tensor);
    encode_varint(14 << 3, &mut tensor); // data_location = field 14, wire 0
    encode_varint(1, &mut tensor); // EXTERNAL = 1
    let mut graph = Vec::new();
    encode_ld(5, &tensor, &mut graph); // initializer = field 5
    let mut model = Vec::new();
    encode_ld(7, &graph, &mut model); // graph = field 7

    fs::write(dir.path().join("model.onnx"), &model).unwrap();
    let err = PolicySnapshot::load_from_dir(dir.path()).unwrap_err();
    assert!(matches!(err, PolicyError::ExternalOnnxData(_)));
}
