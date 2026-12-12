#include "seg_heads_model.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

#include "mask_geom.h"

namespace yolo {

namespace {

bool valid_tensor(const ma_tensor_t& t, const rv::SegShape* expected = nullptr) {
    return t.data.data && !t.is_physical &&
           rv::valid_seg_buffer(t.shape.dims, t.shape.size, t.size,
                                t.type == MA_TENSOR_TYPE_F32 ? sizeof(float) : 1, expected);
}

rv::SegHeadsInfo resolve(Engine* engine) {
    if (!engine || engine->getInputSize() != 1 || engine->getOutputSize() != rv::kSegHeadsOutputs) return {};
    const ma_tensor_t input = engine->getInput(0);
    const auto& in = input.shape;
    if (!valid_tensor(input) || in.dims[0] != 1) return {};
    const auto type = input.type;
    const bool bytes = type == MA_TENSOR_TYPE_U8 || type == MA_TENSOR_TYPE_S8;
    const bool nchw = in.dims[1] == 3;
    if (!nchw && in.dims[3] != 3) return {};
    if (!bytes && !(nchw && type == MA_TENSOR_TYPE_F32)) return {};
    if (nchw && bytes && !rv::valid_seg_scale(input.quant_param.scale)) return {};
    std::array<rv::ObbTensorSpec, rv::kSegHeadsOutputs> specs{};
    std::array<rv::SegTensorView, rv::kSegHeadsOutputs> views{};
    for (size_t i = 0; i < specs.size(); ++i) {
        const ma_tensor_t t = engine->getOutput(i);
        if (!valid_tensor(t)) return {};
        const auto& s = t.shape;
        if (t.type == MA_TENSOR_TYPE_F32) specs[i].dtype = rv::ObbDataType::FP32;
        if (t.type == MA_TENSOR_TYPE_S8) specs[i].dtype = rv::ObbDataType::INT8;
        specs[i].num_dims = static_cast<int>(s.size);
        std::copy_n(s.dims, 4, specs[i].dims.begin());
        views[i] = {nullptr, t.type == MA_TENSOR_TYPE_S8, t.quant_param.scale, t.quant_param.zero_point};
    }
    const auto info = rv::resolve_seg_heads(specs.data(), specs.size(), nchw ? in.dims[3] : in.dims[2],
                                           nchw ? in.dims[2] : in.dims[1]);
    return rv::valid_seg_outputs(info, views.data()) ? info : rv::SegHeadsInfo{};
}

}  // namespace

SegHeadsModel::SegHeadsModel(Engine* engine)
    : ma::model::Detector(engine, "yolo11_seg_heads", MA_MODEL_TYPE_UNDEFINED), info_(resolve(engine)),
      input_nchw_(input_.shape.dims[1] == 3) {}

bool SegHeadsModel::isValid(Engine* engine) { return resolve(engine).valid; }

void SegHeadsModel::setFrame(const rv::MaskFocus* focus, float cx, float cy, float cw, float ch) {
    if (focus && focus->active) {
        mask_focus_ = *focus;
    } else {
        mask_focus_.active = false;
    }
    content_x_ = cx;
    content_y_ = cy;
    content_w_ = cw;
    content_h_ = ch;
}

ma_err_t SegHeadsModel::preprocess() {
    if (input_img_ == nullptr) return MA_OK;
    const auto t_pre = std::chrono::steady_clock::now();
    if (!info_.valid || input_img_->physical || input_img_->format != MA_PIXEL_FORMAT_RGB888 ||
        input_img_->width == 0 || input_img_->height == 0 || !input_img_->data || p_engine_->getInputSize() != 1) {
        return MA_ENOTSUP;
    }
    // Re-read the live buffer. The detector constructor caches its original input tensor.
    const ma_tensor_t input = p_engine_->getInput(0);
    const rv::SegShape shape = input_nchw_ ? rv::SegShape{1, 3, info_.in_h, info_.in_w}
                                          : rv::SegShape{1, info_.in_h, info_.in_w, 3};
    if (input.type != input_.type || !valid_tensor(input, &shape)) return MA_EINVAL;
    const auto& img = *input_img_;
    const size_t row_bytes = img.size / img.height;
    if (row_bytes < static_cast<size_t>(img.width) * 3 || row_bytes > INT32_MAX) return MA_EINVAL;
    const int stride = static_cast<int>(row_bytes);
    frame_w_ = static_cast<float>(input_img_->width);
    frame_h_ = static_cast<float>(input_img_->height);
    const bool whole = content_w_ <= 0 || content_h_ <= 0;
    geom_ = rv::letterbox_geom(whole ? 0 : content_x_, whole ? 0 : content_y_, whole ? frame_w_ : content_w_,
                               whole ? frame_h_ : content_h_, info_.in_w, info_.in_h);
    if (!input_nchw_) {
        rv::letterbox_rgb(img.data, img.width, img.height, stride, geom_, input.data.u8, info_.in_w, info_.in_h);
        if (input.type == MA_TENSOR_TYPE_S8) {
            for (size_t i = 0; i < static_cast<size_t>(info_.in_w) * info_.in_h * 3; ++i) input.data.u8[i] -= 128;
        }
    } else if (input.type == MA_TENSOR_TYPE_F32) {
        rv::letterbox_rgb_planar_f32(img.data, img.width, img.height, stride, geom_, input.data.f32,
                                     info_.in_w, info_.in_h);
    } else {
        // EngineCVI passes through the FastSAM input multiplier (127). The planar helper
        // takes the real-value step (1/127), also used by adapters that report a step directly.
        const float scale = input.quant_param.scale;
        const float step = scale > 1.0f ? 1.0f / scale : scale;
        const int32_t zp = input.quant_param.zero_point;
        const bool ok = input.type == MA_TENSOR_TYPE_S8
            ? rv::letterbox_rgb_planar_i8(img.data, img.width, img.height, stride, geom_, input.data.s8,
                                         info_.in_w, info_.in_h, step, zp)
            : rv::letterbox_rgb_planar_u8(img.data, img.width, img.height, stride, geom_, input.data.u8,
                                         info_.in_w, info_.in_h, step, zp);
        if (!ok) return MA_EINVAL;
    }
    last_pre_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t_pre).count();
    return MA_OK;
}

ma_err_t SegHeadsModel::postprocess() {
    const auto t_post = std::chrono::steady_clock::now();
    const ma_err_t err = decode();
    last_post_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t_post).count();
    return err;
}

ma_err_t SegHeadsModel::decode() {
    detections_.clear();
    results_.clear();
    last_mask_ms_ = mask_enabled_ ? 0.0f : -1.0f;
    mask_stage_ms_ = {};
    if (!info_.valid || p_engine_->getOutputSize() != rv::kSegHeadsOutputs) return MA_EINVAL;

    const bool int8 = info_.dtype == rv::ObbDataType::INT8;
    std::array<rv::SegTensorView, rv::kSegHeadsOutputs> outs{};
    for (size_t i = 0; i < outs.size(); ++i) {
        const ma_tensor_t t = p_engine_->getOutput(i);
        if (!valid_tensor(t, &info_.shapes[i]) || t.type != (int8 ? MA_TENSOR_TYPE_S8 : MA_TENSOR_TYPE_F32)) return MA_EINVAL;
        outs[i] = {t.data.data, int8, t.quant_param.scale, t.quant_param.zero_point};
    }
    if (!rv::valid_seg_outputs(info_, outs.data())) return MA_EINVAL;
    const float nms = static_cast<float>(threshold_nms_ > 0 ? threshold_nms_ : 0.45);
    const auto kept = rv::seg_nms(
        rv::decode_seg_heads_views(info_, outs.data(), static_cast<float>(threshold_score_), true, &scratch_), nms);
    if (kept.empty()) {
        mask_focus_.active = false;
        return MA_OK;
    }

    std::vector<rv::SegBoxOut> boxes;
    boxes.reserve(kept.size());
    for (const auto& c : kept) boxes.push_back(rv::seg_box_to_frame(c, info_, geom_, frame_w_, frame_h_));

    // decode order: the focused box first, then by score (as SegModel)
    std::vector<size_t> order(kept.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    int focus_idx = -1;
    if (mask_focus_.active) {
        std::vector<rv::FocusCandidate> cands;
        cands.reserve(kept.size());
        for (size_t i = 0; i < kept.size(); ++i) {
            cands.push_back({boxes[i].x, boxes[i].y, boxes[i].w, boxes[i].h, kept[i].score, kept[i].class_id,
                             class_names_ ? class_names_->name(kept[i].class_id)
                                          : rv::ClassNames{}.name(kept[i].class_id)});
        }
        focus_idx = rv::select_focus_box(mask_focus_, cands, content_x_, content_y_, content_w_, content_h_,
                                         frame_w_, frame_h_);
        if (focus_idx > 0) {
            order.erase(order.begin() + focus_idx);
            order.insert(order.begin(), static_cast<size_t>(focus_idx));
        }
    }

    const auto& proto_view = outs[info_.proto];
    const float* proto = int8 ? nullptr : static_cast<const float*>(proto_view.data);
    int cell_budget = info_.proto_w * info_.proto_h;
    int processed = 0;
    // prototype cell -> frame pixels (4 input px per cell, divided by the letterbox scale)
    const float sx = static_cast<float>(info_.in_w) / info_.proto_w / geom_.scale;
    const float sy = static_cast<float>(info_.in_h) / info_.proto_h / geom_.scale;
    float mask_ms = 0;

    for (size_t i : order) {
        const auto& c = kept[i];
        const auto& b = boxes[i];
        const bool focused = focus_idx >= 0 && static_cast<size_t>(focus_idx) == i;
        Detection det;
        det.x = b.x;
        det.y = b.y;
        det.w = b.w;
        det.h = b.h;
        det.confidence = c.score;
        det.class_id = c.class_id;
        det.id = 0;
        const int cells = b.crop_w * b.crop_h;
        if (mask_enabled_ && processed < mask_max_boxes_ && cells > 0 && (focused || cells <= cell_budget)) {
            const auto t0 = rv::MaskClock::now();
            auto stage_start = t0;
            if (processed == 0 && (int8 || proto_copy_enabled_)) {
                const size_t count = static_cast<size_t>(info_.proto_w) * info_.proto_h * rv::kSegCoef;
                if (int8) {
                    proto_buf_.resize(count);
                    for (size_t k = 0; k < count; ++k) proto_buf_[k] = proto_view.dequantize(k);
                    proto = proto_buf_.data();
                } else {
                    proto = rv::mask_proto_for_frame(proto, count, proto_copy_enabled_, proto_buf_);
                }
                rv::finish_mask_stage(stage_start, mask_stage_ms_.proto_copy);
            }
            if (static_cast<size_t>(cells) > mask_buf_.size()) {
                mask_buf_.resize(cells);
                acc_buf_.resize(cells);
            }
            rv::decode_crop_mask(proto, info_.proto_w, info_.proto_h, rv::kSegCoef, c.coef.data(), b.crop_x, b.crop_y,
                                 b.crop_w, b.crop_h, mask_buf_.data(), acc_buf_.data());
            rv::finish_mask_stage(stage_start, mask_stage_ms_.decode);
            const auto cs = rv::mask_cross_section(rv::MaskView{mask_buf_.data(), b.crop_w, b.crop_h, b.crop_w, sx, sy});
            if (cs.ok) {
                det.angle_deg = static_cast<float>(cs.angle_deg);
                det.angle_conf = static_cast<float>(cs.conf);
                det.grasp_width_px = static_cast<float>(cs.width_px);
            }
            rv::finish_mask_stage(stage_start, mask_stage_ms_.cross);
            // the outline before mask_buf_ is reused: crop cells -> input -> letterbox undone -> frame
            det.contour = rv::mask_exterior_contour(mask_buf_.data(), b.crop_w, b.crop_h, b.crop_w, rv::kMaxContourVertices,
                                                   0.7f, acc_buf_.data(), b.crop_w);
            rv::finish_mask_stage(stage_start, mask_stage_ms_.contour);
            rv::contour_to_frame_norm(det.contour, rv::seg_cells_to_frame(info_, geom_, b, frame_w_, frame_h_));
            rv::finish_mask_stage(stage_start, mask_stage_ms_.normalize);
            det.mask_focus = focused;
            mask_ms += std::chrono::duration<float, std::milli>(stage_start - t0).count();
            cell_budget -= cells;
            ++processed;
        }
        detections_.push_back(det);
    }
    std::stable_sort(detections_.begin(), detections_.end(),
                     [](const Detection& a, const Detection& b) { return a.confidence > b.confidence; });
    for (const auto& d : detections_) {
        ma_bbox_t bbox;
        bbox.x = d.x;
        bbox.y = d.y;
        bbox.w = d.w;
        bbox.h = d.h;
        bbox.score = d.confidence;
        bbox.target = d.class_id;
        results_.push_front(bbox);
    }
    mask_focus_.active = false;
    if (mask_enabled_) last_mask_ms_ = mask_ms;
    return MA_OK;
}

}  // namespace yolo
