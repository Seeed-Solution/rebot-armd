#include "seg_heads.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace rv {

namespace {

float sigmoid(float x) { return 1.0f / (1.0f + std::exp(-x)); }

bool finite_box(const SegCandidate& c) {
    return std::isfinite(c.x0) && std::isfinite(c.y0) && std::isfinite(c.x1) && std::isfinite(c.y1);
}

float iou(const SegCandidate& a, const SegCandidate& b) {
    const float iw = std::min(a.x1, b.x1) - std::max(a.x0, b.x0);
    const float ih = std::min(a.y1, b.y1) - std::max(a.y0, b.y0);
    if (iw <= 0 || ih <= 0) return 0;
    const float inter = iw * ih;
    const float ua = (a.x1 - a.x0) * (a.y1 - a.y0) + (b.x1 - b.x0) * (b.y1 - b.y0) - inter;
    return ua > 0 ? inter / ua : 0;
}

}  // namespace

bool valid_seg_buffer(const int32_t* dims, size_t rank, size_t bytes, size_t element_bytes,
                      const SegShape* expected) {
    if (!dims || rank != 4 || (element_bytes != 1 && element_bytes != sizeof(float))) return false;
    size_t count = 1;
    for (size_t i = 0; i < rank; ++i) {
        if (dims[i] <= 0 || (expected && dims[i] != (*expected)[i])) return false;
        if (count > static_cast<size_t>(std::numeric_limits<int>::max()) / dims[i]) return false;
        count *= dims[i];
    }
    return count <= bytes / element_bytes;
}

SegHeadsInfo resolve_seg_heads(const ObbTensorSpec* outputs, size_t num_outputs, int in_w, int in_h) {
    SegHeadsInfo info;
    if (outputs == nullptr || num_outputs != kSegHeadsOutputs || in_w < 32 || in_h < 32 || in_w % 32 || in_h % 32) {
        return info;
    }
    const auto dtype = outputs[0].dtype;
    if (dtype != ObbDataType::FP32 && dtype != ObbDataType::INT8) return info;
    for (size_t i = 0; i < num_outputs; ++i) {
        const ObbTensorSpec& s = outputs[i];
        if (s.dtype != dtype || s.dims[0] != 1 ||
            !valid_seg_buffer(s.dims.data(), s.num_dims, SIZE_MAX, dtype == ObbDataType::FP32 ? sizeof(float) : 1)) return info;
        info.shapes[i] = s.dims;
    }
    info.in_w = in_w;
    info.in_h = in_h;

    // the prototypes: input / 4, 32 channels, the only tensor at that grid
    int proto_count = 0;
    for (size_t i = 0; i < num_outputs; ++i) {
        const ObbTensorSpec& s = outputs[i];
        if (s.dims[2] == in_h / 4 && s.dims[3] == in_w / 4) {
            ++proto_count;
            info.proto = i;
        }
    }
    if (proto_count != 1 || outputs[info.proto].dims[1] != kSegCoef) return info;
    info.proto_h = in_h / 4;
    info.proto_w = in_w / 4;

    const int strides[3] = {8, 16, 32};
    for (int k = 0; k < 3; ++k) {
        const int gh = in_h / strides[k];
        const int gw = in_w / strides[k];
        int n = 0, n_box = 0, n_coef = 0, n_cls = 0;
        for (size_t i = 0; i < num_outputs; ++i) {
            const ObbTensorSpec& s = outputs[i];
            if (s.dims[2] != gh || s.dims[3] != gw) continue;
            ++n;
            if (s.dims[1] == 64) {
                info.box[k] = i;
                ++n_box;
            } else if (s.dims[1] == kSegCoef) {
                info.coef[k] = i;
                ++n_coef;
            } else {
                info.cls[k] = i;
                ++n_cls;
                if (k == 0) info.num_classes = s.dims[1];
                else if (s.dims[1] != info.num_classes) return SegHeadsInfo{};
            }
        }
        if (n != 3 || n_box != 1 || n_coef != 1 || n_cls != 1) return SegHeadsInfo{};
        info.grid_h[k] = gh;
        info.grid_w[k] = gw;
        info.stride[k] = strides[k];
    }
    info.dtype = dtype;
    info.valid = true;
    return info;
}

float dfl16(const float* bins, size_t bin_stride) {
    float mx = bins[0];
    for (int k = 0; k < 16; ++k) {
        const float bin = bins[k * bin_stride];
        if (!std::isfinite(bin)) return std::numeric_limits<float>::quiet_NaN();
        mx = std::max(mx, bin);
    }
    float sum = 0, acc = 0;
    for (int k = 0; k < 16; ++k) {
        const float e = std::exp(bins[k * bin_stride] - mx);
        sum += e;
        acc += e * static_cast<float>(k);
    }
    return acc / sum;
}

float seg_logit(float threshold) {
    const float t = std::min(std::max(threshold, 1e-6f), 1.0f - 1e-6f);
    return std::log(t / (1.0f - t));
}

namespace {

template <bool Int8>
float value_at(const SegTensorView& t, size_t i) {
    if constexpr (Int8) return t.dequantize(i);
    return static_cast<const float*>(t.data)[i];
}

template <bool Int8>
float box_distance(const SegTensorView& box, size_t i, size_t hw) {
    if constexpr (Int8) {
        float bins[16];
        for (size_t j = 0; j < 16; ++j) bins[j] = box.dequantize(i + j * hw);
        return dfl16(bins, 1);
    }
    return dfl16(static_cast<const float*>(box.data) + i, hw);
}

template <bool Int8>
std::vector<SegCandidate> decode_heads(const SegHeadsInfo& info, const SegTensorView* outputs, float conf,
                                       bool prefilter, std::vector<float>* scratch) {
    std::vector<SegCandidate> out;
    const float logit_thr = seg_logit(conf);
    std::vector<float> local;
    std::vector<float>& best = scratch ? *scratch : local;
    std::vector<int> best_cls;

    for (int k = 0; k < 3; ++k) {
        const int gw = info.grid_w[k];
        const size_t hw = static_cast<size_t>(info.grid_h[k]) * gw;
        const auto& box = outputs[info.box[k]];
        const auto& cls = outputs[info.cls[k]];
        const auto& coef = outputs[info.coef[k]];
        if (!box.data || !cls.data || !coef.data) return {};
        const float stride = static_cast<float>(info.stride[k]);

        auto make = [&](size_t idx, float score, int c) {
            SegCandidate cand;
            const float gx = static_cast<float>(idx % gw) + 0.5f;
            const float gy = static_cast<float>(idx / gw) + 0.5f;
            cand.x0 = (gx - box_distance<Int8>(box, idx, hw)) * stride;
            cand.y0 = (gy - box_distance<Int8>(box, 16 * hw + idx, hw)) * stride;
            cand.x1 = (gx + box_distance<Int8>(box, 32 * hw + idx, hw)) * stride;
            cand.y1 = (gy + box_distance<Int8>(box, 48 * hw + idx, hw)) * stride;
            cand.score = score;
            cand.class_id = c;
            for (int j = 0; j < kSegCoef; ++j) cand.coef[j] = value_at<Int8>(coef, j * hw + idx);
            return cand;
        };

        if (prefilter) {
            // plane by plane: sequential reads of each class plane (the outputs are large, the
            // per-cell walk across 80 planes misses the cache on every read)
            best.resize(hw);
            for (size_t i = 0; i < hw; ++i) {
                const float v = value_at<Int8>(cls, i);
                best[i] = (!Int8 && !std::isfinite(v)) ? std::numeric_limits<float>::quiet_NaN() : v;
            }
            best_cls.assign(hw, 0);
            for (int c = 1; c < info.num_classes; ++c) {
                const size_t plane = static_cast<size_t>(c) * hw;
                for (size_t i = 0; i < hw; ++i) {
                    const float v = value_at<Int8>(cls, plane + i);
                    // A corrupt class plane invalidates this cell even if another class scores higher.
                    if (!Int8 && !std::isfinite(v)) {
                        best[i] = std::numeric_limits<float>::quiet_NaN();
                    } else if (v > best[i]) {
                        best[i] = v;
                        best_cls[i] = c;
                    }
                }
            }
            for (size_t i = 0; i < hw; ++i) {
                if (best[i] < logit_thr || (!Int8 && !std::isfinite(best[i]))) continue;
                const float score = sigmoid(best[i]);
                if (!(score >= conf)) continue;
                const auto cand = make(i, score, best_cls[i]);
                if (finite_box(cand)) out.push_back(cand);
            }
        } else {
            for (size_t i = 0; i < hw; ++i) {
                float score = -1;
                int c_best = 0;
                for (int c = 0; c < info.num_classes; ++c) {
                    const float logit = value_at<Int8>(cls, static_cast<size_t>(c) * hw + i);
                    if (!Int8 && !std::isfinite(logit)) {
                        score = -1;
                        break;
                    }
                    const float s = sigmoid(logit);
                    if (s > score) {
                        score = s;
                        c_best = c;
                    }
                }
                if (score < 0) continue;
                // every cell decoded in full, then thresholded
                const SegCandidate cand = make(i, score, c_best);
                if (score >= conf && finite_box(cand)) out.push_back(cand);
            }
        }
    }
    return out;
}

}  // namespace

std::vector<SegCandidate> decode_seg_heads(const SegHeadsInfo& info, const float* const* outputs, float conf,
                                           bool prefilter, std::vector<float>* scratch) {
    if (!info.valid || !outputs) return {};
    std::array<SegTensorView, kSegHeadsOutputs> views{};
    for (size_t i = 0; i < views.size(); ++i) views[i].data = outputs[i];
    return decode_heads<false>(info, views.data(), conf, prefilter, scratch);
}

bool valid_seg_outputs(const SegHeadsInfo& info, const SegTensorView* outputs) {
    if (!info.valid || !outputs) return false;
    const bool int8 = info.dtype == ObbDataType::INT8;
    for (int i = 0; i < kSegHeadsOutputs; ++i) {
        const auto& t = outputs[i];
        if (t.is_int8 != int8 || (int8 && !valid_seg_output_quant(t.scale, t.zero_point))) return false;
    }
    if (!int8) return true;
    // Bound the entire mask dot product, leaving headroom for FP32 rounding.
    const auto bound = [outputs](size_t i) { return seg_output_bound(outputs[i].scale, outputs[i].zero_point); };
    for (size_t i : info.coef) {
        if (bound(info.proto) * bound(i) * kSegCoef > std::numeric_limits<float>::max() / 2.0) return false;
    }
    return true;
}

std::vector<SegCandidate> decode_seg_heads_views(const SegHeadsInfo& info, const SegTensorView* outputs, float conf,
                                                 bool prefilter, std::vector<float>* scratch) {
    if (!valid_seg_outputs(info, outputs)) return {};
    const bool int8 = info.dtype == ObbDataType::INT8;
    return int8 ? decode_heads<true>(info, outputs, conf, prefilter, scratch)
                : decode_heads<false>(info, outputs, conf, prefilter, scratch);
}

std::vector<SegCandidate> seg_nms(std::vector<SegCandidate> cands, float iou_thr, size_t max_nms, size_t max_det) {
    std::stable_sort(cands.begin(), cands.end(),
                     [](const SegCandidate& a, const SegCandidate& b) { return a.score > b.score; });
    if (cands.size() > max_nms) cands.resize(max_nms);
    std::vector<SegCandidate> kept;
    std::vector<char> gone(cands.size(), 0);
    for (size_t i = 0; i < cands.size() && kept.size() < max_det; ++i) {
        if (gone[i]) continue;
        kept.push_back(cands[i]);
        for (size_t j = i + 1; j < cands.size(); ++j) {
            if (!gone[j] && cands[j].class_id == cands[i].class_id && iou(cands[i], cands[j]) > iou_thr) gone[j] = 1;
        }
    }
    return kept;
}

LetterboxGeom letterbox_geom(float content_x, float content_y, float content_w, float content_h, int in_w,
                             int in_h) {
    LetterboxGeom g;
    g.src_x = content_x;
    g.src_y = content_y;
    g.src_w = content_w > 0 ? content_w : static_cast<float>(in_w);
    g.src_h = content_h > 0 ? content_h : static_cast<float>(in_h);
    g.scale = std::min(static_cast<float>(in_w) / g.src_w, static_cast<float>(in_h) / g.src_h);
    g.dst_w = std::min(in_w, static_cast<int>(std::lround(g.src_w * g.scale)));
    g.dst_h = std::min(in_h, static_cast<int>(std::lround(g.src_h * g.scale)));
    g.pad_x = static_cast<int>(std::lround((in_w - g.dst_w) * 0.5 - 0.1));
    g.pad_y = static_cast<int>(std::lround((in_h - g.dst_h) * 0.5 - 0.1));
    return g;
}

void letterbox_rgb(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                   uint8_t* input, int in_w, int in_h, uint8_t pad_value) {
    const size_t row_bytes = static_cast<size_t>(in_w) * 3;
    const int sx0 = static_cast<int>(std::lround(g.src_x));
    const int sy0 = static_cast<int>(std::lround(g.src_y));
    for (int y = 0; y < in_h; ++y) {
        uint8_t* dst = input + y * row_bytes;
        const int cy = y - g.pad_y;
        if (cy < 0 || cy >= g.dst_h) {
            std::memset(dst, pad_value, row_bytes);
            continue;
        }
        const int sy = std::min(frame_h - 1, sy0 + static_cast<int>(cy / g.scale));
        const uint8_t* src = frame + static_cast<size_t>(sy) * stride;
        std::memset(dst, pad_value, static_cast<size_t>(g.pad_x) * 3);
        std::memset(dst + static_cast<size_t>(g.pad_x + g.dst_w) * 3, pad_value,
                    static_cast<size_t>(in_w - g.pad_x - g.dst_w) * 3);
        if (g.scale == 1.0f && sx0 + g.dst_w <= frame_w) {
            std::memcpy(dst + static_cast<size_t>(g.pad_x) * 3, src + static_cast<size_t>(sx0) * 3,
                        static_cast<size_t>(g.dst_w) * 3);
            continue;
        }
        for (int x = 0; x < g.dst_w; ++x) {
            const int sx = std::min(frame_w - 1, sx0 + static_cast<int>(x / g.scale));
            std::memcpy(dst + static_cast<size_t>(g.pad_x + x) * 3, src + static_cast<size_t>(sx) * 3, 3);
        }
    }
}

namespace {

template <typename T, typename Encode>
void letterbox_planar(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                      T* input, int in_w, int in_h, uint8_t pad_value, Encode encode) {
    // A byte lookup keeps normalization and rounding out of the resampling loop.
    std::array<T, 256> lut;
    for (size_t i = 0; i < lut.size(); ++i) lut[i] = encode(static_cast<float>(i) / 255.0f);
    const size_t plane = static_cast<size_t>(in_w) * in_h;
    std::fill_n(input, 3 * plane, lut[pad_value]);
    const int sx0 = static_cast<int>(std::lround(g.src_x)), sy0 = static_cast<int>(std::lround(g.src_y));
    for (int y = 0; y < g.dst_h; ++y) {
        const int sy = std::clamp(sy0 + static_cast<int>(y / g.scale), 0, frame_h - 1);
        const uint8_t* row = frame + static_cast<size_t>(sy) * stride;
        T* dst = input + static_cast<size_t>(y + g.pad_y) * in_w + g.pad_x;
        for (int x = 0; x < g.dst_w; ++x) {
            const int sx = std::clamp(sx0 + static_cast<int>(x / g.scale), 0, frame_w - 1);
            const uint8_t* rgb = row + sx * 3;
            dst[x] = lut[rgb[0]];
            dst[plane + x] = lut[rgb[1]];
            dst[2 * plane + x] = lut[rgb[2]];
        }
    }
}

template <typename T>
bool letterbox_quantized(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                         T* input, int in_w, int in_h, float scale, int32_t zero_point, uint8_t pad_value) {
    if (!valid_seg_scale(scale)) return false;
    letterbox_planar(frame, frame_w, frame_h, stride, g, input, in_w, in_h, pad_value, [=](float v) {
        const float q = std::round(v / scale + static_cast<float>(zero_point));
        return static_cast<T>(std::clamp(q, static_cast<float>(std::numeric_limits<T>::min()),
                                         static_cast<float>(std::numeric_limits<T>::max())));
    });
    return true;
}

}  // namespace

void letterbox_rgb_planar_f32(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                              float* input, int in_w, int in_h, uint8_t pad_value) {
    letterbox_planar(frame, frame_w, frame_h, stride, g, input, in_w, in_h, pad_value, [](float v) { return v; });
}

bool letterbox_rgb_planar_i8(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                             int8_t* input, int in_w, int in_h, float scale, int32_t zero_point, uint8_t pad_value) {
    return letterbox_quantized(frame, frame_w, frame_h, stride, g, input, in_w, in_h, scale, zero_point, pad_value);
}

bool letterbox_rgb_planar_u8(const uint8_t* frame, int frame_w, int frame_h, int stride, const LetterboxGeom& g,
                             uint8_t* input, int in_w, int in_h, float scale, int32_t zero_point, uint8_t pad_value) {
    return letterbox_quantized(frame, frame_w, frame_h, stride, g, input, in_w, in_h, scale, zero_point, pad_value);
}

SegBoxOut seg_box_to_frame(const SegCandidate& c, const SegHeadsInfo& info, const LetterboxGeom& g, float frame_w,
                           float frame_h) {
    if (!finite_box(c)) return {};
    SegBoxOut o;
    const float lx = static_cast<float>(g.pad_x), ly = static_cast<float>(g.pad_y);
    const float hx = lx + static_cast<float>(g.dst_w), hy = ly + static_cast<float>(g.dst_h);
    const float x0 = std::min(std::max(c.x0, lx), hx), x1 = std::min(std::max(c.x1, lx), hx);
    const float y0 = std::min(std::max(c.y0, ly), hy), y1 = std::min(std::max(c.y1, ly), hy);
    const float fw = frame_w > 0 ? frame_w : 1.0f, fh = frame_h > 0 ? frame_h : 1.0f;
    const float s = g.scale > 0 ? g.scale : 1.0f;
    const float fx0 = (x0 - lx) / s + g.src_x, fx1 = (x1 - lx) / s + g.src_x;
    const float fy0 = (y0 - ly) / s + g.src_y, fy1 = (y1 - ly) / s + g.src_y;
    o.x = (fx0 + fx1) * 0.5f / fw;
    o.y = (fy0 + fy1) * 0.5f / fh;
    o.w = (fx1 - fx0) / fw;
    o.h = (fy1 - fy0) / fh;
    if (info.in_w > 0 && info.in_h > 0) {
        const float px = static_cast<float>(info.proto_w) / info.in_w, py = static_cast<float>(info.proto_h) / info.in_h;
        const int cx0 = std::max(0, static_cast<int>(std::floor(x0 * px)));
        const int cy0 = std::max(0, static_cast<int>(std::floor(y0 * py)));
        const int cx1 = std::min(info.proto_w, static_cast<int>(std::ceil(x1 * px)));
        const int cy1 = std::min(info.proto_h, static_cast<int>(std::ceil(y1 * py)));
        o.crop_x = cx0;
        o.crop_y = cy0;
        o.crop_w = std::max(0, cx1 - cx0);
        o.crop_h = std::max(0, cy1 - cy0);
    }
    return o;
}

CellToFrame seg_cells_to_frame(const SegHeadsInfo& info, const LetterboxGeom& g, const SegBoxOut& b, float frame_w,
                               float frame_h) {
    CellToFrame t;
    t.cell_w = info.proto_w > 0 ? static_cast<float>(info.in_w) / info.proto_w : 4.0f;
    t.cell_h = info.proto_h > 0 ? static_cast<float>(info.in_h) / info.proto_h : 4.0f;
    t.crop_x = b.crop_x;
    t.crop_y = b.crop_y;
    t.pad_x = static_cast<float>(g.pad_x);
    t.pad_y = static_cast<float>(g.pad_y);
    t.scale = g.scale;
    t.src_x = g.src_x;
    t.src_y = g.src_y;
    t.frame_w = frame_w;
    t.frame_h = frame_h;
    return t;
}

}  // namespace rv
