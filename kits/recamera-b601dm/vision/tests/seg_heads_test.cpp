// Host tests of the 10-output YOLO11-seg and FastSAM-s decoder (main/seg_heads.*).
//
//   seg_heads_test [TENSOR_DIR]
//
// TENSOR_DIR: the device output tensors of yolo11n_seg_384x640_cv181x_int8_fuse.cvimodel on
// real_0 (real_0_dev_{box,cls,mask}_stride_{8,16,32}.bin, real_0_dev_proto.bin; FP32 NCHW, 5.5 MB,
// not in git). CMake passes SEG384_TENSOR_DIR (-D or env); without it the real-tensor checks are
// skipped and the synthetic ones still run.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "mask_geom.h"
#include "obb_geom.h"
#include "seg_heads.h"

using namespace rv;

static int g_fail = 0;
#define CHECK(c)                                                     \
    do {                                                             \
        if (!(c)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            ++g_fail;                                                \
        }                                                            \
    } while (0)

static ObbTensorSpec spec(int c, int h, int w, ObbDataType t = ObbDataType::FP32) {
    ObbTensorSpec s;
    s.dtype = t;
    s.num_dims = 4;
    s.dims = {1, c, h, w};
    return s;
}

// output order of the cvimodel (model_tool --info, outputs 129..138)
static std::vector<ObbTensorSpec> seg384_specs() {
    return {spec(80, 12, 20), spec(32, 12, 20), spec(64, 12, 20), spec(80, 24, 40), spec(32, 24, 40),
            spec(64, 24, 40), spec(80, 48, 80), spec(32, 96, 160), spec(32, 48, 80), spec(64, 48, 80)};
}

static std::vector<ObbTensorSpec> fastsam_specs(int side, ObbDataType dtype) {
    std::vector<ObbTensorSpec> s;
    for (int g : {side / 8, side / 16, side / 32}) {
        for (int c : {64, 1, kSegCoef}) s.push_back(spec(c, g, g, dtype));
    }
    s.push_back(spec(kSegCoef, side / 4, side / 4, dtype));
    return s;
}

static void test_live_tensor_bounds() {
    const auto specs = seg384_specs();
    const auto info = resolve_seg_heads(specs.data(), specs.size(), 640, 384);
    auto check = [](const SegShape& dims) {
        const size_t n = static_cast<size_t>(dims[1]) * dims[2] * dims[3];
        for (size_t step : {size_t{1}, sizeof(float)}) {
            CHECK(valid_seg_buffer(dims.data(), 4, n * step, step, &dims));
            CHECK(!valid_seg_buffer(dims.data(), 4, n * step - 1, step, &dims));
            CHECK(!valid_seg_buffer(dims.data(), 3, n * step, step, &dims));
            auto changed = dims;
            std::swap(changed[2], changed[3]);
            CHECK(!valid_seg_buffer(changed.data(), 4, n * step, step, &dims));
        }
    };
    check({1, 3, 384, 640});
    check({1, 384, 640, 3});
    for (size_t i = 0; i < specs.size(); ++i) {
        CHECK(info.shapes[i] == specs[i].dims);
        check(info.shapes[i]);
    }
    for (int dim : {0, -1, INT32_MAX}) {
        const SegShape bad{1, 32, dim, dim};
        CHECK(!valid_seg_buffer(bad.data(), 4, SIZE_MAX, 4));
    }
}

static void test_layout() {
    const auto s = seg384_specs();
    const SegHeadsInfo info = resolve_seg_heads(s.data(), s.size(), 640, 384);
    CHECK(info.valid && info.dtype == ObbDataType::FP32);
    CHECK(info.num_classes == 80);
    CHECK(info.proto == 7 && info.proto_w == 160 && info.proto_h == 96);
    CHECK(info.box[0] == 9 && info.cls[0] == 6 && info.coef[0] == 8);
    CHECK(info.box[1] == 5 && info.cls[1] == 3 && info.coef[1] == 4);
    CHECK(info.box[2] == 2 && info.cls[2] == 0 && info.coef[2] == 1);
    CHECK(info.stride[0] == 8 && info.grid_w[0] == 80 && info.grid_h[0] == 48);
    CHECK(info.stride[2] == 32 && info.grid_w[2] == 20 && info.grid_h[2] == 12);

    // 640x640 variant, other order
    std::vector<ObbTensorSpec> sq = {spec(32, 160, 160), spec(64, 80, 80), spec(3, 80, 80), spec(32, 80, 80),
                                     spec(64, 40, 40), spec(3, 40, 40), spec(32, 40, 40), spec(64, 20, 20),
                                     spec(3, 20, 20), spec(32, 20, 20)};
    const SegHeadsInfo sqi = resolve_seg_heads(sq.data(), sq.size(), 640, 640);
    CHECK(sqi.valid && sqi.num_classes == 3 && sqi.proto == 0);

    // the other layouts are not taken as segment heads
    auto bad = s;
    bad[0].dtype = ObbDataType::INT8;
    CHECK(!resolve_seg_heads(bad.data(), bad.size(), 640, 384).valid);
    CHECK(!resolve_seg_heads(s.data(), 9, 640, 384).valid);
    CHECK(!resolve_seg_heads(s.data(), s.size(), 640, 640).valid);  // grids do not match the input
    bad = s;
    bad[0] = spec(32, 12, 20);  // 32 classes: class and coefficient tensors are ambiguous
    CHECK(!resolve_seg_heads(bad.data(), bad.size(), 640, 384).valid);
    // official 2-output seg [1,116,8400,1] + [1,32,160,160]
    const std::vector<ObbTensorSpec> off = {spec(116, 8400, 1), spec(32, 160, 160)};
    CHECK(!resolve_seg_heads(off.data(), off.size(), 640, 640).valid);
    // OBB Layout B (9 outputs: box 64, cls 15, angle 1 per scale) stays OBB; the seg heads are not OBB
    std::vector<ObbTensorSpec> obb;
    for (int g : {80, 40, 20}) {
        obb.push_back(spec(64, g, g));
        obb.push_back(spec(15, g, g));
        obb.push_back(spec(1, g, g));
    }
    CHECK(resolve_obb_layout_b(obb.data(), obb.size()).valid);
    CHECK(!resolve_seg_heads(obb.data(), obb.size(), 640, 640).valid);
    CHECK(!resolve_obb_layout_b(s.data(), s.size()).valid);
    CHECK(!resolve_obb_layout_b(s.data(), 9).valid);

    CHECK(valid_seg_scale(127.0f) && valid_seg_scale(1.0f / 127.0f));
    for (float scale : {0.0f, -1.0f, INFINITY, NAN}) CHECK(!valid_seg_scale(scale));
    for (int side : {320, 512}) {
        for (auto dtype : {ObbDataType::FP32, ObbDataType::INT8}) {
            auto fs = fastsam_specs(side, dtype);
            const auto f = resolve_seg_heads(fs.data(), fs.size(), side, side);
            CHECK(f.valid && f.dtype == dtype && f.num_classes == 1);
            CHECK(f.proto == 9 && f.proto_w == side / 4 && f.proto_h == side / 4);
            fs.back().dtype = dtype == ObbDataType::INT8 ? ObbDataType::FP32 : ObbDataType::INT8;
            CHECK(!resolve_seg_heads(fs.data(), fs.size(), side, side).valid);
        }
    }
}

static void test_dfl_logit() {
    float bins[16] = {};
    bins[5] = 50.0f;
    CHECK(std::fabs(dfl16(bins, 1) - 5.0f) < 1e-4f);
    float flat[16] = {};
    CHECK(std::fabs(dfl16(flat, 1) - 7.5f) < 1e-4f);
    CHECK(std::fabs(seg_logit(0.5f)) < 1e-6f);
    CHECK(std::fabs(seg_logit(0.25f) - std::log(1.0f / 3.0f)) < 1e-6f);
}

static bool same(const std::vector<SegCandidate>& a, const std::vector<SegCandidate>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].class_id != b[i].class_id || a[i].score != b[i].score || a[i].x0 != b[i].x0 || a[i].y0 != b[i].y0 ||
            a[i].x1 != b[i].x1 || a[i].y1 != b[i].y1 || a[i].coef != b[i].coef) {
            return false;
        }
    }
    return true;
}

static void test_int8_decode() {
    const auto specs = fastsam_specs(320, ObbDataType::INT8);
    const auto info = resolve_seg_heads(specs.data(), specs.size(), 320, 320);
    const auto floats = fastsam_specs(320, ObbDataType::FP32);
    const auto fp_info = resolve_seg_heads(floats.data(), floats.size(), 320, 320);
    std::array<std::vector<int8_t>, kSegHeadsOutputs> quant;
    std::array<std::vector<float>, kSegHeadsOutputs> real;
    std::array<SegTensorView, kSegHeadsOutputs> views, fp_views;
    std::array<const float*, kSegHeadsOutputs> ptrs;
    for (int t = 0; t < kSegHeadsOutputs; ++t) {
        const auto& d = specs[t].dims;
        const int count = d[1] * d[2] * d[3];
        const float scale = 0.025f * (t + 1);
        const int zp = 2 * t - 9;
        quant[t].resize(count);
        real[t].resize(count);
        for (int i = 0; i < count; ++i) {
            // One high class logit per scale. All four DFL sides and coefficients vary by channel.
            const int q = d[1] == 1 ? (i == t ? 36 : -42) : (i * 13 + t) % 123 - 61;
            quant[t][i] = static_cast<int8_t>(q);
            real[t][i] = (q - zp) * scale;
        }
        views[t] = {quant[t].data(), true, scale, zp};
        ptrs[t] = real[t].data();
        fp_views[t] = {ptrs[t], false};
    }
    const auto ref = decode_seg_heads(fp_info, ptrs.data(), 0.5f, false);
    CHECK(ref.size() == 3);
    std::vector<float> scratch;
    for (bool prefilter : {true, false}) {
        CHECK(same(ref, decode_seg_heads_views(info, views.data(), 0.5f, prefilter, &scratch)));
        CHECK(same(ref, decode_seg_heads_views(fp_info, fp_views.data(), 0.5f, prefilter, &scratch)));
    }
    const float max = std::numeric_limits<float>::max();
    CHECK(valid_seg_output_quant(max / 128, 0));
    CHECK(!valid_seg_output_quant(max / 128, 1));
    CHECK(!valid_seg_output_quant(max / 128, -2));
    CHECK(valid_seg_output_quant(0.1f, -128) && valid_seg_output_quant(0.1f, 127));
    for (size_t idx : {info.box[0], info.cls[1], info.coef[2], info.proto}) {
        auto bad = views;
        for (float scale : {max, 0.0f, -1.0f, INFINITY, NAN}) {
            bad[idx].scale = scale;
            CHECK(decode_seg_heads_views(info, bad.data(), 0.5f).empty());
        }
        bad[idx].scale = views[idx].scale;
        for (int zp : {-129, 128, INT32_MIN, INT32_MAX}) {
            bad[idx].zero_point = zp;
            CHECK(decode_seg_heads_views(info, bad.data(), 0.5f).empty());
        }
    }
    // Each tensor fits alone. Reject a product or a channel sum that would overflow.
    for (auto idx : info.coef) {
        auto bad = views;
        bad[info.proto].scale = 1e20f;
        for (float scale : {1e20f, 1e13f}) {
            bad[idx].scale = scale;
            CHECK(valid_seg_output_quant(scale, bad[idx].zero_point));
            CHECK(!valid_seg_outputs(info, bad.data()));
            CHECK(decode_seg_heads_views(info, bad.data(), 0.5f).empty());
        }
        bad[idx].scale = 1.0f;
        CHECK(valid_seg_outputs(info, bad.data()));
    }
    // FP32 tensors bypass quantization checks. A non-finite DFL bin invalidates only its box.
    real[info.box[0]][info.cls[0]] = INFINITY;
    for (bool prefilter : {true, false}) {
        const auto kept = decode_seg_heads_views(fp_info, fp_views.data(), 0.5f, prefilter);
        CHECK(kept.size() == 2);
        CHECK(same({ref[1], ref[2]}, kept));
    }
}

struct Tensors {
    SegHeadsInfo info;
    std::vector<std::vector<float>> data;  // by output index
    std::vector<const float*> ptrs;
};

static Tensors synthetic(unsigned seed) {
    Tensors t;
    const auto s = seg384_specs();
    t.info = resolve_seg_heads(s.data(), s.size(), 640, 384);
    std::mt19937 rng(seed);
    std::normal_distribution<float> n(-6.0f, 2.0f);  // class logits mostly low, some cells above 0.25
    std::normal_distribution<float> u(0.0f, 2.0f);
    t.data.resize(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        t.data[i].resize(static_cast<size_t>(s[i].dims[1]) * s[i].dims[2] * s[i].dims[3]);
        const bool cls = s[i].dims[1] == 80;
        for (float& v : t.data[i]) v = cls ? n(rng) : u(rng);
    }
    for (auto& d : t.data) t.ptrs.push_back(d.data());
    return t;
}

static void test_nonfinite_cells() {
    auto t = synthetic(10);
    const auto& info = t.info;
    for (auto i : info.cls) std::fill(t.data[i].begin(), t.data[i].end(), -5.0f);
    auto& cls = t.data[info.cls[0]];
    auto& box = t.data[info.box[0]];
    const size_t plane = static_cast<size_t>(info.grid_h[0]) * info.grid_w[0];
    cls[0] = cls[1] = 3.0f;
    const auto ref = decode_seg_heads(info, t.ptrs.data(), 0.5f);
    CHECK(ref.size() == 2);
    if (ref.size() != 2) return;
    for (auto* field : {&cls[0], &cls[plane], &box[0], &box[63 * plane]}) {
        const float saved = *field;
        for (float bad : {NAN, INFINITY, -INFINITY}) {
            *field = bad;
            for (bool prefilter : {true, false}) {
                CHECK(same({ref[1]}, decode_seg_heads(info, t.ptrs.data(), 0.5f, prefilter)));
            }
        }
        *field = saved;
    }
}

static void test_prefilter_synthetic() {
    for (unsigned seed : {1u, 2u, 3u}) {
        const Tensors t = synthetic(seed);
        for (float conf : {0.1f, 0.25f, 0.5f}) {
            const auto a = decode_seg_heads(t.info, t.ptrs.data(), conf, true);
            const auto b = decode_seg_heads(t.info, t.ptrs.data(), conf, false);
            CHECK(!a.empty());
            CHECK(same(a, b));
            CHECK(same(seg_nms(a, 0.45f), seg_nms(b, 0.45f)));
        }
    }
}

static void test_letterbox() {
    // the 640x640 camera frame: 16:9 content 640x360 at y=140 -> rows 12..371 of 640x384
    const LetterboxGeom g = letterbox_geom(0, 140, 640, 360, 640, 384);
    CHECK(g.scale == 1.0f && g.pad_x == 0 && g.pad_y == 12 && g.dst_w == 640 && g.dst_h == 360);
    // Ultralytics LetterBox for a 1920x1080 image: 640x360, 12 rows top and bottom
    const LetterboxGeom g2 = letterbox_geom(0, 0, 1920, 1080, 640, 384);
    CHECK(std::fabs(g2.scale - 1.0f / 3.0f) < 1e-6f && g2.pad_y == 12 && g2.dst_h == 360);

    const int fw = 640, fh = 640, stride = fw * 3 + 8;
    std::vector<uint8_t> frame(static_cast<size_t>(stride) * fh);
    for (int y = 0; y < fh; ++y)
        for (int x = 0; x < fw; ++x)
            for (int c = 0; c < 3; ++c) frame[static_cast<size_t>(y) * stride + x * 3 + c] = static_cast<uint8_t>(y + x + c);
    std::vector<uint8_t> in(640 * 384 * 3, 0);
    letterbox_rgb(frame.data(), fw, fh, stride, g, in.data(), 640, 384);
    CHECK(in[0] == 114 && in[(11 * 640 + 639) * 3 + 2] == 114 && in[(372 * 640) * 3] == 114 &&
          in[(383 * 640 + 639) * 3 + 2] == 114);
    bool rows_ok = true;
    for (int y = 12; y < 372; ++y)
        rows_ok = rows_ok && std::memcmp(&in[static_cast<size_t>(y) * 640 * 3],
                                         &frame[static_cast<size_t>(y - 12 + 140) * stride], 640 * 3) == 0;
    CHECK(rows_ok);
    // nearest-neighbour path (content 1280x720 of a larger frame, scale 0.5)
    const int bw = 1280, bh = 720, bs = bw * 3;
    std::vector<uint8_t> big(static_cast<size_t>(bs) * bh);
    for (int y = 0; y < bh; ++y)
        for (int x = 0; x < bw; ++x) big[static_cast<size_t>(y) * bs + x * 3] = static_cast<uint8_t>(x / 2);
    const LetterboxGeom g3 = letterbox_geom(0, 0, bw, bh, 640, 384);
    letterbox_rgb(big.data(), bw, bh, bs, g3, in.data(), 640, 384);
    CHECK(g3.pad_y == 12 && in[(100 * 640 + 300) * 3] == static_cast<uint8_t>(300));

    // box mapping: input pixels -> frame-normalised, clipped to the content band
    const auto s = seg384_specs();
    const SegHeadsInfo info = resolve_seg_heads(s.data(), s.size(), 640, 384);
    SegCandidate c;
    c.x0 = 10;
    c.y0 = 2;  // above the content band (row 12): clipped
    c.x1 = 170;
    c.y1 = 112;
    const SegBoxOut o = seg_box_to_frame(c, info, g, 640, 640);
    CHECK(std::fabs(o.x - 90.0f / 640) < 1e-6f && std::fabs(o.w - 160.0f / 640) < 1e-6f);
    CHECK(std::fabs(o.y - (140 + 50.0f) / 640) < 1e-6f && std::fabs(o.h - 100.0f / 640) < 1e-6f);
    CHECK(o.crop_x == 2 && o.crop_y == 3 && o.crop_w == 41 && o.crop_h == 25);
    for (float x : {NAN, INFINITY, -INFINITY}) {
        c.x0 = x;
        const auto invalid = seg_box_to_frame(c, info, g, 640, 640);
        CHECK(invalid.crop_w == 0 && invalid.crop_h == 0 && invalid.w == 0 && invalid.h == 0);
    }
}

static void test_planar_letterbox() {
    // Crop at (1,1), stride includes row padding. A half-size 4x2 crop fills the middle of 2x3.
    uint8_t frame[3 * 19] = {};
    const uint8_t row[] = {0, 128, 255, 9, 9, 9, 255, 64, 1, 8, 8, 8};
    std::memcpy(frame + 19 + 3, row, sizeof(row));
    const auto g = letterbox_geom(1, 1, 4, 2, 2, 3);
    const int plane = 6;
    float fp[3 * plane];
    int8_t q[3 * plane];
    letterbox_rgb_planar_f32(frame, 5, 3, 19, g, fp, 2, 3);
    CHECK(letterbox_rgb_planar_i8(frame, 5, 3, 19, g, q, 2, 3, 1.0f / 127, 0));
    const int pixels[] = {114, 114, 0, 255, 114, 114, 114, 114, 128, 64, 114, 114, 114, 114, 255, 1, 114, 114};
    for (int i = 0; i < 3 * plane; ++i) {
        CHECK(std::abs(fp[i] - pixels[i] / 255.0f) < 1e-6f);
        CHECK(q[i] == std::lround(pixels[i] * 127.0 / 255.0));
    }
    CHECK(letterbox_rgb_planar_i8(frame, 5, 3, 19, g, q, 2, 3, 1.0f / 500, -140));
    CHECK(q[2] == -128 && q[3] == 127 && q[0] == 84);
    uint8_t u[3 * plane];
    CHECK(letterbox_rgb_planar_u8(frame, 5, 3, 19, g, u, 2, 3, 1.0f / 255, 10));
    CHECK(u[2] == 10 && u[3] == 255 && u[0] == 124 && u[plane + 2] == 138);
    CHECK(!letterbox_rgb_planar_i8(frame, 5, 3, 19, g, q, 2, 3, 0, 0));
}

static bool load(const std::string& path, std::vector<float>& out, size_t count) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.resize(count);
    f.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(count * sizeof(float)));
    return static_cast<size_t>(f.gcount()) == count * sizeof(float);
}

static float iou(const SegCandidate& a, const float* b) {
    const float iw = std::fmin(a.x1, b[2]) - std::fmax(a.x0, b[0]);
    const float ih = std::fmin(a.y1, b[3]) - std::fmax(a.y0, b[1]);
    if (iw <= 0 || ih <= 0) return 0;
    const float i = iw * ih;
    return i / ((a.x1 - a.x0) * (a.y1 - a.y0) + (b[2] - b[0]) * (b[3] - b[1]) - i);
}

static void test_real(const std::string& dir) {
    Tensors t;
    const auto s = seg384_specs();
    t.info = resolve_seg_heads(s.data(), s.size(), 640, 384);
    const char* names[10] = {"cls_stride_32", "mask_stride_32", "box_stride_32", "cls_stride_16", "mask_stride_16",
                             "box_stride_16", "cls_stride_8",  "proto",          "mask_stride_8", "box_stride_8"};
    t.data.resize(10);
    for (size_t i = 0; i < 10; ++i) {
        const size_t n = static_cast<size_t>(s[i].dims[1]) * s[i].dims[2] * s[i].dims[3];
        if (!load(dir + "/real_0_dev_" + names[i] + ".bin", t.data[i], n)) {
            std::printf("FAIL cannot read %s/real_0_dev_%s.bin\n", dir.c_str(), names[i]);
            ++g_fail;
            return;
        }
        t.ptrs.push_back(t.data[i].data());
    }

    const auto t0 = std::chrono::steady_clock::now();
    std::vector<float> scratch;
    std::vector<SegCandidate> pre;
    for (int r = 0; r < 20; ++r) pre = decode_seg_heads(t.info, t.ptrs.data(), 0.25f, true, &scratch);
    const auto t1 = std::chrono::steady_clock::now();
    std::vector<SegCandidate> full;
    for (int r = 0; r < 20; ++r) full = decode_seg_heads(t.info, t.ptrs.data(), 0.25f, false);
    const auto t2 = std::chrono::steady_clock::now();
    std::printf("real_0: %zu candidates >= 0.25; host decode prefilter %.3f ms, full %.3f ms (mean of 20)\n",
                pre.size(), std::chrono::duration<double, std::milli>(t1 - t0).count() / 20,
                std::chrono::duration<double, std::milli>(t2 - t1).count() / 20);
    CHECK(same(pre, full));
    for (float conf : {0.1f, 0.4f, 0.5f}) {
        CHECK(same(decode_seg_heads(t.info, t.ptrs.data(), conf, true),
                   decode_seg_heads(t.info, t.ptrs.data(), conf, false)));
    }

    const auto kept = seg_nms(pre, 0.45f);
    const LetterboxGeom g = letterbox_geom(0, 140, 640, 360, 640, 384);
    for (const auto& k : kept) {
        const SegBoxOut o = seg_box_to_frame(k, t.info, g, 640, 640);
        std::vector<uint8_t> m(static_cast<size_t>(o.crop_w) * o.crop_h);
        decode_crop_mask(t.data[t.info.proto].data(), 160, 96, 32, k.coef.data(), o.crop_x, o.crop_y, o.crop_w,
                         o.crop_h, m.data());
        int px = 0;
        for (uint8_t v : m) px += v;
        const auto cs = mask_cross_section(MaskView{m.data(), o.crop_w, o.crop_h, o.crop_w, 4.0f, 4.0f});
        std::printf("  class %d score %.4f input box [%.1f %.1f %.1f %.1f] frame-norm c(%.4f %.4f) wh(%.4f %.4f) "
                    "mask %d/%d px angle %.2f conf %.3f width %.1f\n",
                    k.class_id, k.score, k.x0, k.y0, k.x1, k.y1, o.x, o.y, o.w, o.h, px, o.crop_w * o.crop_h,
                    cs.angle_deg, cs.conf, cs.width_px);
    }
    // the objects of the official 640x640 model on this image: cup and keyboard
    const float cup[4] = {10.5f, 119.8f, 167.8f, 285.4f};
    const float keyboard[4] = {330.9f, 203.3f, 638.8f, 369.3f};
    // the clear jar (image x 640..1040, y 516..900 of 1920x1080); a model output: the FP32 ONNX
    // export gives cup 0.43 on the same cell (stride 16, row 15, col 18), see REPORT
    const float jar[4] = {213.6f, 184.0f, 347.0f, 312.2f};
    int n_cup = 0, n_kb = 0, n_jar = 0;
    for (const auto& k : kept) {
        if (k.class_id == 41 && iou(k, cup) > 0.95f && k.score > 0.75f) ++n_cup;
        if (k.class_id == 66 && iou(k, keyboard) > 0.95f && k.score > 0.5f) ++n_kb;
        if (k.class_id == 41 && iou(k, jar) > 0.95f) ++n_jar;
    }
    CHECK(kept.size() == 3);
    CHECK(n_cup == 1 && n_kb == 1 && n_jar == 1);
    CHECK(kept.size() == 3 && kept[0].class_id == 41 && kept[0].score > kept[1].score);
    // at conf 0.45 the jar (0.40) is gone and the official objects stay
    const auto k45 = seg_nms(decode_seg_heads(t.info, t.ptrs.data(), 0.45f, true), 0.45f);
    CHECK(k45.size() == 2 && k45[0].class_id == 41 && k45[1].class_id == 66);
}

// seg384: a box's mask crop maps through seg_cells_to_frame like its box through seg_box_to_frame
static void test_seg384_contour_mapping() {
    const LetterboxGeom g = letterbox_geom(0, 140, 640, 360, 640, 384);
    SegHeadsInfo info;
    info.in_w = 640;
    info.in_h = 384;
    info.proto_w = 160;
    info.proto_h = 96;
    SegCandidate c;
    c.x0 = 100;
    c.y0 = 52;
    c.x1 = 200;
    c.y1 = 112;
    const SegBoxOut b = seg_box_to_frame(c, info, g, 640, 640);
    Contour corners = {{0, 0}, {static_cast<float>(b.crop_w), 0}, {static_cast<float>(b.crop_w), static_cast<float>(b.crop_h)}};
    contour_to_frame_norm(corners, seg_cells_to_frame(info, g, b, 640, 640));
    // crop cells are whole cells around the box: x 100..200 -> cells 25..50, y 52..112 -> 13..28
    CHECK(std::abs(corners[0][0] - 100.0f / 640) < 1e-6 && std::abs(corners[0][1] - (52.0f - 12 + 140) / 640) < 1e-6);
    CHECK(std::abs(corners[2][0] - 200.0f / 640) < 1e-6 && std::abs(corners[2][1] - (112.0f - 12 + 140) / 640) < 1e-6);
    // the box centre (frame-normalised) lies inside the mapped crop
    CHECK(b.y > corners[0][1] && b.y < corners[2][1]);
}

int main(int argc, char** argv) {
    test_seg384_contour_mapping();
    test_layout();
    test_live_tensor_bounds();
    test_nonfinite_cells();
    test_dfl_logit();
    test_prefilter_synthetic();
    test_int8_decode();
    test_letterbox();
    test_planar_letterbox();
    if (argc > 1 && argv[1][0] != '\0') {
        test_real(argv[1]);
    } else {
        std::printf("SKIP real-tensor checks (no SEG384_TENSOR_DIR)\n");
    }
    if (g_fail) {
        std::printf("%d check(s) failed\n", g_fail);
        return 1;
    }
    std::printf("seg_heads_test: all checks passed\n");
    return 0;
}
