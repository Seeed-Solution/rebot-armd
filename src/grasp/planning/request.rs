use super::*;

/// Body of `/api/v1/action/grasp`: `{label, box_norm, frame_id?, ts_ms?, task?, overrides?, tag?, close_torque_nm?}`.
/// The setup is `base`, then the overrides of `task`, then `overrides`.
pub fn parse_grasp(body: &Value, base: &GraspSetup) -> Result<GraspRequest, MotionError> {
    parse_grasp_with_registry(body, base, super::super::plugin::StrategyRegistry::global())
}

pub(crate) fn parse_grasp_with_registry(
    body: &Value,
    base: &GraspSetup,
    registry: &super::super::plugin::StrategyRegistry,
) -> Result<GraspRequest, MotionError> {
    let bad = |m: &str| MotionError::InvalidCommand(m.to_string());
    #[cfg(feature = "ibvs-mask")]
    let point_norm = match body.get("point_norm") {
        None | Some(Value::Null) => None,
        Some(value) => {
            let point: [f64; 2] = serde_json::from_value(value.clone())
                .map_err(|_| bad("point_norm must be [u, v] in [0, 1]"))?;
            if !point.iter().all(|x| (0.0..=1.0).contains(x)) {
                return Err(bad("point_norm must be [u, v] in [0, 1]"));
            }
            body["box_norm"].is_null().then_some(point)
        }
    };
    #[cfg(feature = "ibvs-mask")]
    let selection;
    #[cfg(feature = "ibvs-mask")]
    let selector = if let Some([u, v]) = point_norm {
        selection = serde_json::json!({
            "box_norm": [(u-0.03).max(0.0), (v-0.03).max(0.0), (u+0.03).min(1.0), (v+0.03).min(1.0)],
            "label": if body["label"].is_null() { Value::from("object") } else { body["label"].clone() }
        });
        &selection
    } else { body };
    #[cfg(not(feature = "ibvs-mask"))]
    let selector = body;
    let label = selector.get("label").and_then(Value::as_str).filter(|l| !l.is_empty() && l.len() <= 64)
        .ok_or_else(|| bad("label must be a non-empty string of at most 64 bytes"))?.to_string();
    let b = selector.get("box_norm").and_then(Value::as_array).filter(|b| b.len() == 4)
        .ok_or_else(|| bad("box_norm must be [x0, y0, x1, y1] in [0, 1]"))?;
    let mut box_norm = [0.0; 4];
    for (o, v) in box_norm.iter_mut().zip(b) {
        *o = v.as_f64().filter(|x| (0.0..=1.0).contains(x)).ok_or_else(|| bad("box_norm must be [x0, y0, x1, y1] in [0, 1]"))?;
    }
    if box_norm[2] <= box_norm[0] || box_norm[3] <= box_norm[1] { return Err(bad("box_norm needs x0 < x1 and y0 < y1")); }
    let frame_id = match body.get("frame_id") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_u64().ok_or_else(|| bad("frame_id must be a non-negative integer"))?),
    };
    if body.get("ts_ms").is_some_and(|v| !v.is_null() && !v.is_number()) { return Err(bad("ts_ms must be a number")); }
    let task = match body.get("task") {
        None | Some(Value::Null) => None,
        Some(Value::String(s)) => Some(s.clone()),
        _ => return Err(bad("task must be a string")),
    };
    let mut setup = base.without_tasks();
    let mut requires = TaskRequires::default();
    let mut models = None;
    let mut task_planner = None;
    if let Some(name) = &task {
        let t = base.tasks.get(name).ok_or_else(|| bad(&format!("unknown grasp task: {name}")))?;
        setup = setup.patched_request(&Value::Object(t.overrides.clone()))
            .map_err(|e| MotionError::InvalidCommand(format!("grasp task {name}: {e}")))?;
        requires = t.requires;
        models = t.models.clone();
        task_planner = t.planner;
    }
    let resolved = Planner::resolve_in(body, task.as_deref(), task_planner, registry)?;
    let plugin: Option<std::sync::Arc<dyn super::super::plugin::GraspStrategyPlugin>> =
        match resolved.planner {
            Planner::TopDown | Planner::Adaptive => None,
            #[cfg(feature = "ibvs-mask")]
            Planner::IbvsMask => Some(registry.get(resolved.planner.name()).ok_or_else(|| {
                MotionError::Unsupported(format!(
                    "grasp strategy {:?} is not registered",
                    resolved.planner.name()
                ))
            })?),
        };
    let mut stored_setup = Box::new(setup.clone());
    // the selected task travels with it, so its image-space overrides count as stored camera
    // calibration also when they equal the profile's values (fix10 4)
    if let Some(t) = task.as_ref().and_then(|n| base.tasks.get(n).map(|t| (n, t))) { stored_setup.tasks.insert(t.0.clone(), t.1.clone()); }
    #[cfg(feature = "ibvs-mask")]
    if point_norm.is_some() && !plugin.as_ref().is_some_and(|p| p.policy().supports_point_norm) {
        return Err(bad("point_norm without box_norm requires ibvs_mask"));
    }
    match body.get("overrides") {
        None | Some(Value::Null) => {}
        Some(o) => setup = setup.patched_request(o).map_err(MotionError::InvalidCommand)?,
    }
    let tag = match body.get("tag") {
        None | Some(Value::Null) => None,
        Some(Value::String(s)) if s.len() <= 64 => Some(s.clone()),
        _ => return Err(bad("tag must be a string of at most 64 bytes")),
    };
    let approach = crate::backlash::parse_request(body)?;
    let measurement_ref = crate::grasp::multiview::parse_measurement_ref(body)?;
    let close_torque_nm = match body.get("close_torque_nm") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_f64().map(|n| n as f32).filter(|n| n.is_finite() && *n > 0.0)
            .ok_or_else(|| bad("close_torque_nm must be a positive finite number"))?),
    };
    if measurement_ref.is_some()
        && plugin
            .as_ref()
            .is_some_and(|p| !p.policy().supports_measurement_ref)
    {
        return Err(MotionError::Unsupported(format!(
            "{} does not support measurement_ref",
            resolved.planner.name()
        )));
    }
    Ok(GraspRequest {
        #[cfg(feature = "ibvs-mask")]
        anonymous_click: point_norm.is_some() && body["label"].is_null(),
        #[cfg(feature = "ibvs-mask")]
        point_norm,
        label,
        close_torque_nm,
        box_norm,
        frame_id,
        setup,
        stored_setup,
        tag,
        task,
        requires,
        models,
        planner: resolved.planner,
        planner_source: resolved.source,
        approach,
        measurement_ref,
        view: crate::camera_orientation::CamView::sensor(),
    })
}
