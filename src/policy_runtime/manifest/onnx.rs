use super::PolicyError;

const MAX_ONNX_PROTO_DEPTH: usize = 32;

// ---------------------------------------------------------------------------
// Pure-Rust ONNX Protobuf External-Tensor-Data Scanner
// ---------------------------------------------------------------------------

enum PbValue<'a> {
    Varint(u64),
    LenDelimited(&'a [u8]),
    Fixed,
}

fn read_varint(buf: &[u8], pos: &mut usize) -> Result<u64, PolicyError> {
    let mut result: u64 = 0;
    let mut shift: u32 = 0;
    loop {
        if *pos >= buf.len() {
            return Err(PolicyError::InvalidArtifact(
                "truncated protobuf varint in ONNX model".into(),
            ));
        }
        let b = buf[*pos];
        *pos += 1;
        result |= ((b & 0x7F) as u64) << shift;
        if (b & 0x80) == 0 {
            return Ok(result);
        }
        shift += 7;
        if shift >= 70 {
            return Err(PolicyError::InvalidArtifact(
                "malformed protobuf varint in ONNX model".into(),
            ));
        }
    }
}

fn next_pb_field<'a>(
    buf: &'a [u8],
    pos: &mut usize,
) -> Result<Option<(u64, u8, PbValue<'a>)>, PolicyError> {
    if *pos >= buf.len() {
        return Ok(None);
    }
    let tag = read_varint(buf, pos)?;
    let field_num = tag >> 3;
    let wire_type = (tag & 0x07) as u8;
    if field_num == 0 {
        return Err(PolicyError::InvalidArtifact(
            "invalid protobuf field number 0 in ONNX model".into(),
        ));
    }
    let val = match wire_type {
        0 => PbValue::Varint(read_varint(buf, pos)?),
        1 => {
            if *pos + 8 > buf.len() {
                return Err(PolicyError::InvalidArtifact(
                    "truncated 64-bit protobuf field in ONNX model".into(),
                ));
            }
            *pos += 8;
            PbValue::Fixed
        }
        2 => {
            let length_u64 = read_varint(buf, pos)?;
            let length = usize::try_from(length_u64).map_err(|_| {
                PolicyError::InvalidArtifact("protobuf field length overflows usize".into())
            })?;
            if *pos + length > buf.len() {
                return Err(PolicyError::InvalidArtifact(
                    "truncated length-delimited protobuf field in ONNX model".into(),
                ));
            }
            let sub = &buf[*pos..*pos + length];
            *pos += length;
            PbValue::LenDelimited(sub)
        }
        5 => {
            if *pos + 4 > buf.len() {
                return Err(PolicyError::InvalidArtifact(
                    "truncated 32-bit protobuf field in ONNX model".into(),
                ));
            }
            *pos += 4;
            PbValue::Fixed
        }
        other => {
            return Err(PolicyError::InvalidArtifact(format!(
                "unsupported protobuf wire type {other} in ONNX model"
            )));
        }
    };
    Ok(Some((field_num, wire_type, val)))
}

fn check_tensor_proto(buf: &[u8]) -> Result<(), PolicyError> {
    let mut tensor_name: Option<String> = None;
    let mut has_external_data = false;
    let mut data_location: Option<u64> = None;

    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        match (field_num, wire_type, val) {
            (8, 2, PbValue::LenDelimited(sub)) => {
                tensor_name = Some(String::from_utf8_lossy(sub).into_owned());
            }
            (13, 2, PbValue::LenDelimited(_)) => {
                has_external_data = true;
            }
            (14, 0, PbValue::Varint(loc)) => {
                data_location = Some(loc);
            }
            _ => {}
        }
    }

    let label = tensor_name
        .as_deref()
        .map(|n| format!(" '{n}'"))
        .unwrap_or_default();

    if let Some(loc) = data_location {
        if loc != 0 {
            return Err(PolicyError::ExternalOnnxData(format!(
                "ONNX tensor{label} declares data_location={loc} (EXTERNAL)"
            )));
        }
    }
    if has_external_data {
        return Err(PolicyError::ExternalOnnxData(format!(
            "ONNX tensor{label} declares external_data"
        )));
    }
    Ok(())
}

fn check_sparse_tensor_proto(buf: &[u8]) -> Result<(), PolicyError> {
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if (field_num == 1 || field_num == 2) && wire_type == 2 {
            if let PbValue::LenDelimited(sub) = val {
                check_tensor_proto(sub)?;
            }
        }
    }
    Ok(())
}

fn check_attribute_proto(buf: &[u8], depth: usize) -> Result<(), PolicyError> {
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if wire_type != 2 {
            continue;
        }
        if let PbValue::LenDelimited(sub) = val {
            match field_num {
                5 | 10 => check_tensor_proto(sub)?,
                6 | 11 => check_graph_proto(sub, depth + 1)?,
                22 | 23 => check_sparse_tensor_proto(sub)?,
                _ => {}
            }
        }
    }
    Ok(())
}

fn check_node_proto(buf: &[u8], depth: usize) -> Result<(), PolicyError> {
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if field_num == 5 && wire_type == 2 {
            if let PbValue::LenDelimited(sub) = val {
                check_attribute_proto(sub, depth)?;
            }
        }
    }
    Ok(())
}

fn check_graph_proto(buf: &[u8], depth: usize) -> Result<(), PolicyError> {
    if depth > MAX_ONNX_PROTO_DEPTH {
        return Err(PolicyError::InvalidArtifact(
            "ONNX graph nesting exceeds maximum supported depth".into(),
        ));
    }
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if wire_type != 2 {
            continue;
        }
        if let PbValue::LenDelimited(sub) = val {
            match field_num {
                1 => check_node_proto(sub, depth)?,
                5 => check_tensor_proto(sub)?,
                15 => check_sparse_tensor_proto(sub)?,
                _ => {}
            }
        }
    }
    Ok(())
}

fn check_function_proto(buf: &[u8], depth: usize) -> Result<(), PolicyError> {
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if wire_type != 2 {
            continue;
        }
        if let PbValue::LenDelimited(sub) = val {
            match field_num {
                7 => check_node_proto(sub, depth)?,
                11 => check_attribute_proto(sub, depth)?,
                _ => {}
            }
        }
    }
    Ok(())
}

/// Fail closed if any `TensorProto` in an ONNX `ModelProto` declares external tensor data.
pub fn reject_external_onnx_data(model_bytes: &[u8]) -> Result<(), PolicyError> {
    if model_bytes.is_empty() {
        return Err(PolicyError::InvalidArtifact("ONNX model bytes must be non-empty".into()));
    }
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(model_bytes, &mut pos)? {
        if wire_type != 2 {
            continue;
        }
        if let PbValue::LenDelimited(sub) = val {
            match field_num {
                7 => check_graph_proto(sub, 0)?,
                25 => check_function_proto(sub, 0)?,
                _ => {}
            }
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// ONNX resource budget (checked before tract parses or optimizes the model)
// ---------------------------------------------------------------------------

/// Most nodes in an ONNX graph accepted for the tract backend.
pub const MAX_ONNX_NODES: usize = 512;
/// Most initializer / constant elements (all tensors together) for the tract backend; the
/// same parameter budget as the MLP backend ([`super::mlp::MAX_PARAMS`]).
pub const MAX_ONNX_PARAM_ELEMENTS: u64 = super::mlp::MAX_PARAMS as u64;
/// Most elements in all intermediate tensors of the typed graph (one inference).
pub const MAX_ONNX_ACTIVATION_ELEMENTS: u64 = 1_000_000;
const MAX_ONNX_TENSOR_RANK: usize = 8;

/// Counts from [`onnx_resource_budget`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OnnxBudget {
    pub nodes: usize,
    pub param_elements: u64,
}

fn budget_err(msg: String) -> PolicyError {
    PolicyError::ResourceBudget(msg)
}

/// Element count of one `TensorProto` from its `dims` (field 1, packed or not).
fn tensor_elements(buf: &[u8]) -> Result<u64, PolicyError> {
    let mut dims: Vec<u64> = Vec::new();
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        match (field_num, wire_type, val) {
            (1, 0, PbValue::Varint(d)) => dims.push(d),
            (1, 2, PbValue::LenDelimited(packed)) => {
                let mut p = 0;
                while p < packed.len() {
                    dims.push(read_varint(packed, &mut p)?);
                }
            }
            _ => {}
        }
        if dims.len() > MAX_ONNX_TENSOR_RANK {
            return Err(budget_err(format!("ONNX tensor rank exceeds {MAX_ONNX_TENSOR_RANK}")));
        }
    }
    dims.iter().try_fold(1u64, |acc, &d| acc.checked_mul(d)).ok_or_else(|| budget_err("ONNX tensor element count overflows".into()))
}

fn budget_attribute(buf: &[u8], b: &mut OnnxBudget) -> Result<(), PolicyError> {
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(buf, &mut pos)? {
        if let (2, PbValue::LenDelimited(sub)) = (wire_type, val) {
            match field_num {
                5 | 10 => add_params(b, tensor_elements(sub)?)?,
                6 | 11 => return Err(budget_err("ONNX subgraphs (If / Loop / Scan bodies) are not supported by the device backend".into())),
                22 | 23 => return Err(budget_err("ONNX sparse tensors are not supported by the device backend".into())),
                _ => {}
            }
        }
    }
    Ok(())
}

fn add_params(b: &mut OnnxBudget, n: u64) -> Result<(), PolicyError> {
    b.param_elements = b.param_elements.checked_add(n).ok_or_else(|| budget_err("ONNX parameter count overflows".into()))?;
    if b.param_elements > MAX_ONNX_PARAM_ELEMENTS {
        return Err(budget_err(format!(
            "ONNX initializers hold more than {MAX_ONNX_PARAM_ELEMENTS} elements"
        )));
    }
    Ok(())
}

/// Count nodes and parameter elements of an ONNX `ModelProto` without building it, and
/// refuse models over [`MAX_ONNX_NODES`] / [`MAX_ONNX_PARAM_ELEMENTS`], with subgraphs,
/// sparse tensors or model-local functions.
pub fn onnx_resource_budget(model_bytes: &[u8]) -> Result<OnnxBudget, PolicyError> {
    let mut b = OnnxBudget::default();
    let mut graphs = 0;
    let mut pos = 0;
    while let Some((field_num, wire_type, val)) = next_pb_field(model_bytes, &mut pos)? {
        let (2, PbValue::LenDelimited(sub)) = (wire_type, val) else { continue };
        match field_num {
            7 => {
                graphs += 1;
                let mut gpos = 0;
                while let Some((gf, gw, gv)) = next_pb_field(sub, &mut gpos)? {
                    let (2, PbValue::LenDelimited(gsub)) = (gw, gv) else { continue };
                    match gf {
                        1 => {
                            b.nodes += 1;
                            if b.nodes > MAX_ONNX_NODES {
                                return Err(budget_err(format!("ONNX graph has more than {MAX_ONNX_NODES} nodes")));
                            }
                            let mut npos = 0;
                            while let Some((nf, nw, nv)) = next_pb_field(gsub, &mut npos)? {
                                if let (5, 2, PbValue::LenDelimited(attr)) = (nf, nw, nv) {
                                    budget_attribute(attr, &mut b)?;
                                }
                            }
                        }
                        5 => add_params(&mut b, tensor_elements(gsub)?)?,
                        15 => return Err(budget_err("ONNX sparse initializers are not supported by the device backend".into())),
                        _ => {}
                    }
                }
            }
            25 => return Err(budget_err("ONNX model-local functions are not supported by the device backend".into())),
            _ => {}
        }
    }
    if graphs != 1 {
        return Err(PolicyError::InvalidArtifact(format!("ONNX model must contain exactly one graph, found {graphs}")));
    }
    Ok(b)
}
