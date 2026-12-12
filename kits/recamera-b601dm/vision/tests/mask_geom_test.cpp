#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <map>

#include "json.hpp"
#include "mask_geom.h"

using json = nlohmann::json;
using namespace rv;

static int g_fail = 0;
#define CHECK(c)                                                             \
    do {                                                                     \
        if (!(c)) {                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);         \
            ++g_fail;                                                        \
        }                                                                    \
    } while (0)

#define CHECK_MSG(c, msg)                                                   \
    do {                                                                     \
        if (!(c)) {                                                          \
            std::printf("FAIL %s:%d: %s (%s)\n", __FILE__, __LINE__, #c,     \
                        (msg));                                              \
            ++g_fail;                                                        \
        }                                                                    \
    } while (0)

static std::string find_vectors_path() {
#ifdef TEST_DATA_DIR
    std::string p = std::string(TEST_DATA_DIR) + "/cross_section_vectors.json";
    std::ifstream f(p);
    if (f.good()) return p;
#endif
    const char* candidates[] = {
        "kits/recamera-b601dm/vision/tests/data/cross_section_vectors.json",
        "data/cross_section_vectors.json",
        "../kits/recamera-b601dm/vision/tests/data/cross_section_vectors.json",
        "../../kits/recamera-b601dm/vision/tests/data/cross_section_vectors.json",
        "../../../kits/recamera-b601dm/vision/tests/data/cross_section_vectors.json",
    };
    for (const char* c : candidates) {
        std::ifstream fc(c);
        if (fc.good()) return c;
    }
    return "";
}

struct TestCase {
    std::string name;
    double scale_x{1.0};
    double scale_y{1.0};
    bool has_expected_angle{false};
    double expected_angle_deg{0.0};
    bool has_expected_width{false};
    double expected_width_px{0.0};
    bool has_expected_conf{false};
    double expected_conf{0.0};
    double angle_tol{0.5};
    double width_tol{1.5};
    double conf_min{0.0};
    double conf_max{1.0};
    bool has_conf_min{false};
    bool has_conf_max{false};
    bool snap_centroid{false};
    std::vector<double> xs;
    std::vector<double> ys;
};

static std::map<std::string, TestCase> load_vectors() {
    std::string path = find_vectors_path();
    CHECK_MSG(!path.empty(), "Could not locate cross_section_vectors.json");
    std::map<std::string, TestCase> cases;
    if (path.empty()) return cases;

    std::ifstream f(path);
    CHECK_MSG(f.is_open(), "Could not open cross_section_vectors.json");
    if (!f.is_open()) return cases;

    json j;
    f >> j;
    for (const auto& item : j) {
        TestCase tc;
        tc.name = item["name"].get<std::string>();
        tc.scale_x = item.value("scale_x", 1.0);
        tc.scale_y = item.value("scale_y", 1.0);
        if (item.contains("expected_angle_deg") && !item["expected_angle_deg"].is_null()) {
            tc.has_expected_angle = true;
            tc.expected_angle_deg = item["expected_angle_deg"].get<double>();
        }
        if (item.contains("expected_width_px") && !item["expected_width_px"].is_null()) {
            tc.has_expected_width = true;
            tc.expected_width_px = item["expected_width_px"].get<double>();
        }
        if (item.contains("expected_conf") && !item["expected_conf"].is_null()) {
            tc.has_expected_conf = true;
            tc.expected_conf = item["expected_conf"].get<double>();
        }
        tc.angle_tol = item.value("angle_tol", 0.5);
        tc.width_tol = item.value("width_tol", 1.5);
        if (item.contains("conf_min")) {
            tc.has_conf_min = true;
            tc.conf_min = item["conf_min"].get<double>();
        }
        if (item.contains("conf_max")) {
            tc.has_conf_max = true;
            tc.conf_max = item["conf_max"].get<double>();
        }
        tc.snap_centroid = item.value("snap_centroid", false);

        for (const auto& pt : item["points"]) {
            tc.xs.push_back(pt[0].get<double>());
            tc.ys.push_back(pt[1].get<double>());
        }
        cases[tc.name] = tc;
    }
    return cases;
}

static double angle_err(double a, double b) {
    double diff = std::fmod(a - b + 90.0, 180.0);
    if (diff < 0.0) diff += 180.0;
    return std::abs(diff - 90.0);
}

static void test_min_area_obb() {
    // Unordered corners, an interior point, a collinear edge point and a duplicate.
    const double xs[] = {8, 0, 4, 0, 8, 3, 8};
    const double ys[] = {3, 0, 0, 3, 0, 1, 3};
    const auto axis = mask_min_area_obb(xs, ys, 7);
    CHECK(axis.ok && axis.angle_deg == 0 && axis.width_px == 4 && axis.length_px == 9 && axis.area_px2 == 24);
    CHECK(!mask_min_area_obb(xs, xs, 7).ok);
    CHECK(!mask_min_area_obb(xs, ys, 2).ok);
    CHECK(!mask_min_area_obb(nullptr, ys, 7).ok);

    // All three edge-aligned rectangles of an equilateral triangle have the same area.
    // With one edge at 10 degrees, the 70-degree major axis gives the smallest grasp rotation.
    const double tilt = 10 * std::acos(-1.0) / 180.0;
    const double tx[] = {0, 4 * std::cos(tilt), 4 * std::cos(tilt + std::acos(-1.0) / 3)};
    const double ty[] = {0, 4 * std::sin(tilt), 4 * std::sin(tilt + std::acos(-1.0) / 3)};
    const auto triangle = mask_min_area_obb(tx, ty, 3);
    CHECK(triangle.ok && angle_err(triangle.angle_deg, 70) < 1e-8);

    // A rectangle rotated in frame pixels, sampled on anisotropic, reflected axes.
    const double theta = -27.0 * std::acos(-1.0) / 180.0;
    const double c = std::cos(theta), s = std::sin(theta);
    double rx[4], ry[4];
    for (int i = 0; i < 4; ++i) {
        const double a = (i & 1) ? 42 : 0, b = (i & 2) ? 11 : 0;
        rx[i] = (100 + a * c - b * s) / 2;
        ry[i] = (200 + a * s + b * c) / -3;
    }
    const auto rotated = mask_min_area_obb(rx, ry, 4, 2, -3);
    CHECK(rotated.ok && angle_err(rotated.angle_deg, -27) < 1e-8);
    CHECK(std::abs(rotated.area_px2 - 42 * 11) < 1e-8);
    CHECK(std::abs(rotated.length_px - (42 + 2 * std::abs(c) + 3 * std::abs(s))) < 1e-8);
    CHECK(std::abs(rotated.width_px - (11 + 2 * std::abs(s) + 3 * std::abs(c))) < 1e-8);

    // Raster diamond with nonzero stride padding. Its PCA axis is undefined.
    const int side = 41, stride = side + 3;
    std::vector<uint8_t> diamond(side * stride, 1);
    for (int y = 0; y < side; ++y)
        for (int x = 0; x < side; ++x)
            diamond[y * stride + x] = std::abs(x - 20) + std::abs(y - 20) <= 20;
    const MaskView mask{diamond.data(), side, side, stride, 1, 1};
    const auto square = mask_min_area_obb(mask);
    CHECK(square.ok && std::abs(std::abs(square.angle_deg) - 45) < 2);
    CHECK(std::abs(square.width_px - 21 * std::sqrt(2.0)) < 1e-8);
    CHECK(std::abs(square.length_px - square.width_px) < 1e-8);
    for (const auto& scales : {std::pair{0.f, 1.f}, std::pair{1.f, 0.f}, std::pair{0.f, 0.f}}) {
        const auto zero = mask_min_area_obb(MaskView{diamond.data(), side, side, stride, scales.first, scales.second});
        CHECK(zero.ok && zero.width_px == square.width_px && zero.length_px == square.length_px);
        CHECK(zero.angle_deg == square.angle_deg && zero.area_px2 == square.area_px2);
    }
    CHECK(mask_moments(mask).conf == 0);
    const auto cs = mask_cross_section(mask);
    CHECK(cs.ok && angle_err(cs.angle_deg, square.angle_deg) < 2);
}

static void test_all_cases_execute_and_produce_valid_outputs(const std::map<std::string, TestCase>& cases) {
    for (const auto& kv : cases) {
        const auto& c = kv.second;
        Moments mo = mask_moments(c.xs.data(), c.ys.data(), c.xs.size(), c.scale_x, c.scale_y);
        CHECK_MSG(mo.angle_deg >= -90.0 && mo.angle_deg < 90.0, c.name.c_str());
        CHECK_MSG(mo.conf >= 0.0 && mo.conf <= 1.0, c.name.c_str());

        CrossSection cs = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);
        CHECK_MSG(cs.ok, c.name.c_str());
        CHECK_MSG(cs.angle_deg >= -90.0 && cs.angle_deg < 90.0, c.name.c_str());
        CHECK_MSG(cs.conf >= 0.0 && cs.conf <= 1.0, c.name.c_str());
        CHECK_MSG(cs.width_px >= 0.0, c.name.c_str());

        if (c.has_expected_angle) {
            double err = angle_err(cs.angle_deg, c.expected_angle_deg);
            CHECK_MSG(err <= c.angle_tol, (c.name + " angle mismatch").c_str());
        }
        if (c.has_expected_width) {
            CHECK_MSG(std::abs(cs.width_px - c.expected_width_px) <= c.width_tol,
                      (c.name + " width mismatch").c_str());
        }
        if (c.has_conf_min) {
            CHECK_MSG(cs.conf >= c.conf_min, (c.name + " conf < conf_min").c_str());
        }
        if (c.has_conf_max) {
            CHECK_MSG(cs.conf <= c.conf_max, (c.name + " conf > conf_max").c_str());
        }
        if (c.has_expected_conf && !c.has_conf_min && !c.has_conf_max) {
            CHECK_MSG(std::abs(cs.conf - c.expected_conf) <= 0.01,
                      (c.name + " conf mismatch").c_str());
        }
    }
}

static void test_rect_angles_and_widths(const std::map<std::string, TestCase>& cases) {
    struct RectExpectation {
        const char* name;
        double expected_angle;
    };
    const RectExpectation rects[] = {
        {"rect_0", 0.0},
        {"rect_30", 30.0},
        {"rect_75", 75.0},
    };
    for (const auto& r : rects) {
        auto it = cases.find(r.name);
        CHECK_MSG(it != cases.end(), r.name);
        if (it == cases.end()) continue;
        const auto& c = it->second;
        CrossSection cs = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);

        double err = angle_err(cs.angle_deg, r.expected_angle);
        CHECK_MSG(err <= 0.5, (std::string(r.name) + " angle error > 0.5").c_str());
        CHECK_MSG(std::abs(cs.width_px - 20.0) <= 1.5, (std::string(r.name) + " width outside 20+-1.5").c_str());
        CHECK_MSG(cs.conf >= 0.45 && cs.conf <= 0.65, (std::string(r.name) + " conf outside [0.45, 0.65]").c_str());
    }
}

static void test_stretched_rect_matches_unstretched(const std::map<std::string, TestCase>& cases) {
    auto it0 = cases.find("rect_0");
    auto it_str = cases.find("rect_stretched");
    CHECK(it0 != cases.end() && it_str != cases.end());
    if (it0 == cases.end() || it_str == cases.end()) return;

    const auto& c0 = it0->second;
    const auto& cs_str = it_str->second;

    CrossSection res0 = mask_cross_section(c0.xs.data(), c0.ys.data(), c0.xs.size(), 5, 8.0, c0.scale_x, c0.scale_y);
    CrossSection res_str = mask_cross_section(cs_str.xs.data(), cs_str.ys.data(), cs_str.xs.size(), 5, 8.0, cs_str.scale_x, cs_str.scale_y);

    CHECK(res0.ok && res_str.ok);
    // a resampled mask differs from the original only by discretisation
    auto ang_diff = [](double a, double b) { return std::abs(std::fmod(a - b + 270.0, 180.0) - 90.0); };
    CHECK(ang_diff(res_str.angle_deg, res0.angle_deg) <= 0.5);
    CHECK(std::abs(res_str.conf - res0.conf) <= 0.03);
    CHECK(std::abs(res_str.width_px - res0.width_px) <= 1.0);

    Moments mo0 = mask_moments(c0.xs.data(), c0.ys.data(), c0.xs.size(), c0.scale_x, c0.scale_y);
    Moments mo_str = mask_moments(cs_str.xs.data(), cs_str.ys.data(), cs_str.xs.size(), cs_str.scale_x, cs_str.scale_y);
    CHECK(ang_diff(mo_str.angle_deg, mo0.angle_deg) <= 0.5);
    CHECK(std::abs(mo_str.conf - mo0.conf) <= 0.03);
}

static void test_disc_confidence_low(const std::map<std::string, TestCase>& cases) {
    auto it = cases.find("disc");
    CHECK(it != cases.end());
    if (it == cases.end()) return;
    const auto& c = it->second;

    CrossSection cs = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);
    CHECK(cs.conf < 0.1);
    CHECK(std::abs(cs.width_px - 40.0) <= 2.0);
}

static void test_square_geometry(const std::map<std::string, TestCase>& cases) {
    auto it = cases.find("square");
    CHECK(it != cases.end());
    if (it == cases.end()) return;
    const auto& c = it->second;

    CrossSection cs = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);
    CHECK(std::abs(cs.width_px - 40.0) <= 1.0);
    CHECK(cs.conf < 0.35);
}

static void test_ring_and_l_shape_snap_centroid(const std::map<std::string, TestCase>& cases) {
    const char* names[] = {"ring", "l_shape"};
    for (const char* name : names) {
        auto it = cases.find(name);
        CHECK(it != cases.end());
        if (it == cases.end()) continue;
        const auto& c = it->second;

        // Verify un-snapped mean centroid is outside mask
        double sum_px = 0.0, sum_py = 0.0;
        for (size_t i = 0; i < c.xs.size(); ++i) {
            sum_px += c.xs[i] * c.scale_x;
            sum_py += c.ys[i] * c.scale_y;
        }
        double gx_mean = sum_px / static_cast<double>(c.xs.size());
        double gy_mean = sum_py / static_cast<double>(c.xs.size());
        int qx = static_cast<int>(std::nearbyint(gx_mean / c.scale_x));
        int qy = static_cast<int>(std::nearbyint(gy_mean / c.scale_y));

        bool found = false;
        for (size_t i = 0; i < c.xs.size(); ++i) {
            if (static_cast<int>(std::nearbyint(c.xs[i])) == qx &&
                static_cast<int>(std::nearbyint(c.ys[i])) == qy) {
                found = true;
                break;
            }
        }
        CHECK_MSG(!found, (std::string(name) + " expected centroid outside mask").c_str());

        CrossSection cs = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);
        CHECK(cs.ok);
        CHECK(cs.angle_deg >= -90.0 && cs.angle_deg < 90.0);
        CHECK(cs.conf >= 0.0 && cs.conf <= 1.0);
        CHECK(cs.width_px > 0.0);
    }
}

static void test_mask_view_equivalence(const std::map<std::string, TestCase>& cases) {
    const char* test_names[] = {"rect_0", "rect_30", "square", "disc"};
    for (const char* name : test_names) {
        auto it = cases.find(name);
        CHECK(it != cases.end());
        if (it == cases.end()) continue;
        const auto& c = it->second;

        // Find bounding box to create a compact MaskView bitmap
        double min_x = c.xs[0], max_x = c.xs[0];
        double min_y = c.ys[0], max_y = c.ys[0];
        for (size_t i = 1; i < c.xs.size(); ++i) {
            if (c.xs[i] < min_x) min_x = c.xs[i];
            if (c.xs[i] > max_x) max_x = c.xs[i];
            if (c.ys[i] < min_y) min_y = c.ys[i];
            if (c.ys[i] > max_y) max_y = c.ys[i];
        }
        const int offset_x = -static_cast<int>(std::floor(min_x));
        const int offset_y = -static_cast<int>(std::floor(min_y));
        const int w = static_cast<int>(std::ceil(max_x)) + offset_x + 1;
        const int h = static_cast<int>(std::ceil(max_y)) + offset_y + 1;

        std::vector<uint8_t> bitmap(w * h, 0);
        for (size_t i = 0; i < c.xs.size(); ++i) {
            int bx = static_cast<int>(std::nearbyint(c.xs[i])) + offset_x;
            int by = static_cast<int>(std::nearbyint(c.ys[i])) + offset_y;
            if (bx >= 0 && bx < w && by >= 0 && by < h) {
                bitmap[by * w + bx] = 1;
            }
        }

        MaskView view;
        view.m = bitmap.data();
        view.w = w;
        view.h = h;
        view.stride = w;
        view.scale_x = static_cast<float>(c.scale_x);
        view.scale_y = static_cast<float>(c.scale_y);

        CrossSection cs_pts = mask_cross_section(c.xs.data(), c.ys.data(), c.xs.size(), 5, 8.0, c.scale_x, c.scale_y);
        CrossSection cs_view = mask_cross_section(view, 5, 8.0);
        CHECK_MSG(cs_view.ok == cs_pts.ok, name);
        CHECK_MSG(cs_view.angle_deg == cs_pts.angle_deg, name);
        CHECK_MSG(cs_view.conf == cs_pts.conf, name);
        CHECK_MSG(cs_view.width_px == cs_pts.width_px, name);

        Moments mo_pts = mask_moments(c.xs.data(), c.ys.data(), c.xs.size(), c.scale_x, c.scale_y);
        Moments mo_view = mask_moments(view);
        CHECK_MSG(mo_view.angle_deg == mo_pts.angle_deg, name);
        CHECK_MSG(mo_view.conf == mo_pts.conf, name);
    }
}

static void test_empty_and_null() {
    Moments mo0 = mask_moments(nullptr, nullptr, 0);
    CHECK(mo0.angle_deg == 0.0 && mo0.conf == 0.0);

    CrossSection cs0 = mask_cross_section(nullptr, nullptr, 0);
    CHECK(!cs0.ok && cs0.angle_deg == 0.0 && cs0.conf == 0.0 && cs0.width_px == 0.0);

    MaskView null_view{nullptr, 0, 0, 0, 1.0f, 1.0f};
    Moments mo_null = mask_moments(null_view);
    CHECK(mo_null.angle_deg == 0.0 && mo_null.conf == 0.0);

    CrossSection cs_null = mask_cross_section(null_view);
    CHECK(!cs_null.ok && cs_null.angle_deg == 0.0 && cs_null.conf == 0.0 && cs_null.width_px == 0.0);
}

static double contour_area(const Contour& c) {
    double a = 0;
    for (size_t i = 0; i < c.size(); ++i) {
        const auto& p = c[i];
        const auto& q = c[(i + 1) % c.size()];
        a += static_cast<double>(p[0]) * q[1] - static_cast<double>(q[0]) * p[1];
    }
    return std::abs(a) * 0.5;
}

static void test_contour_trace() {
    // an L shape (3x3 block + 1x2 tail) and a separate cell: the largest component, corners only
    const int w = 6, h = 5;
    std::vector<uint8_t> m(w * h, 0);
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x) m[y * w + x] = 1;
    m[3 * w] = 1;
    m[4 * w] = 1;
    m[4 * w + 5] = 255;
    Contour c = mask_exterior_contour(m.data(), w, h, w, kMaxContourVertices, 0.01f);
    // without logits: the midpoints of the boundary cell edges (corners cut by half a cell)
    const Contour want = {{0.5f, 0}, {2.5f, 0}, {3, 0.5f}, {3, 2.5f}, {2.5f, 3}, {1.5f, 3}, {1, 3.5f}, {1, 4.5f},
                          {0.5f, 5}, {0, 4.5f}, {0, 0.5f}};
    CHECK(c == want);
    if (!(c == want)) for (auto& p : c) std::printf("  (%g, %g)\n", p[0], p[1]);
    // stride larger than the width
    std::vector<uint8_t> padded(w * 2 * h, 7);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) padded[y * w * 2 + x] = m[y * w + x];
    CHECK(mask_exterior_contour(padded.data(), w, h, w * 2, kMaxContourVertices, 0.01f) == want);
    // absent masks
    std::vector<uint8_t> empty(16, 0);
    CHECK(mask_exterior_contour(empty.data(), 4, 4, 4).empty());
    CHECK(mask_exterior_contour(nullptr, 4, 4, 4).empty());
    CHECK(mask_exterior_contour(empty.data(), 0, 4, 4).empty());
}

static void test_contour_logits() {
    // a straight edge: logit = 10.3 - x at cell centres x + 0.5 -> the 0.5 level at x = 10.3,
    // where the binary cells alone put the edge at 10 or 11
    const int w = 20, h = 8;
    std::vector<float> lg(w * h);
    std::vector<uint8_t> m(w * h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            lg[y * w + x] = 10.3f - (x + 0.5f);
            m[y * w + x] = lg[y * w + x] > 0;
        }
    Contour c = mask_exterior_contour(m.data(), w, h, w, kMaxContourVertices, 0.7f, lg.data(), w);
    float xmax = 0;
    for (const auto& p : c) xmax = std::max(xmax, p[0]);
    CHECK(std::abs(xmax - 10.3f) < 1e-4f);
    Contour cb = mask_exterior_contour(m.data(), w, h, w);
    float xb = 0;
    for (const auto& p : cb) xb = std::max(xb, p[0]);
    CHECK(xb == 10.0f);
    // a disk of radius 20.3 cells (logit = signed distance): area and extent of the 0.5 level
    const int n = 50;
    std::vector<float> dl(n * n);
    std::vector<uint8_t> dm(n * n);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const float r = std::hypot(x + 0.5f - 25.0f, y + 0.5f - 25.0f);
            dl[y * n + x] = 20.3f - r;
            dm[y * n + x] = dl[y * n + x] > 0;
        }
    Contour d = mask_exterior_contour(dm.data(), n, n, n, 1000, 0.05f, dl.data(), n);
    float x0 = 1e9f, x1 = -1e9f;
    for (const auto& p : d) {
        x0 = std::min(x0, p[0]);
        x1 = std::max(x1, p[0]);
    }
    CHECK(std::abs((x1 - x0) - 40.6f) < 0.1f);
    CHECK(std::abs(contour_area(d) - M_PI * 20.3 * 20.3) < 0.01 * M_PI * 20.3 * 20.3);
}

static void test_contour_bounded() {
    // a noisy disk on a 160x160 grid: the staircase outline is simplified to <= 128 vertices
    const int n = 160;
    std::vector<uint8_t> m(n * n, 0);
    unsigned seed = 12345;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            seed = seed * 1103515245u + 12345u;
            const double r = std::hypot(x - 80.0, y - 80.0) + ((seed >> 16) % 3) - 1.0;
            m[y * n + x] = r < 70.0;
        }
    Contour c = mask_exterior_contour(m.data(), n, n, n);
    CHECK(c.size() >= 8 && c.size() <= static_cast<size_t>(kMaxContourVertices));
    CHECK(std::abs(contour_area(c) - M_PI * 70 * 70) < 0.05 * M_PI * 70 * 70);
    Contour c16 = mask_exterior_contour(m.data(), n, n, n, 16);
    CHECK(c16.size() <= 16 && c16.size() >= 4);
}

static void bbox(const Contour& c, float& x0, float& y0, float& x1, float& y1) {
    x0 = y0 = 1e9f;
    x1 = y1 = -1e9f;
    for (const auto& p : c) {
        x0 = std::min(x0, p[0]);
        y0 = std::min(y0, p[1]);
        x1 = std::max(x1, p[0]);
        y1 = std::max(y1, p[1]);
    }
}

static void test_contour_comb_and_worst_case() {
    // a 160 x 15 comb: a 3-row spine, 1-cell teeth every 2 columns; the outline has 4 corners per
    // tooth (> 128): reduced to the cap, never collapsed
    const int w = 160, h = 15;
    std::vector<uint8_t> m(w * h, 0);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) m[y * w + x] = (y < 3 || x % 2 == 0);
    Contour c = mask_exterior_contour(m.data(), w, h, w);
    const Contour uncapped = mask_exterior_contour(m.data(), w, h, w, 2048);
    CHECK(uncapped.size() > kMaxContourVertices);
    CHECK(c.size() == kMaxContourVertices);
    for (size_t k = 0; k < c.size(); ++k) CHECK(c[k] == uncapped[k * uncapped.size() / c.size()]);
    float x0, y0, x1, y1;
    bbox(c, x0, y0, x1, y1);
    CHECK(x0 <= 0.5f && y0 <= 0.5f && x1 >= 158 && y1 >= 14);
    CHECK(contour_area(c) > 0.3 * w * 3);
    // worst case on a 160 x 160 crop: a comb with 1-cell teeth on both sides of every other row
    // (tens of thousands of boundary corners); bounded time
    const int n = 160;
    std::vector<uint8_t> g(n * n, 0);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) g[y * n + x] = (x == 0 || (y % 2 == 0 && x % 2 == 0) || (y % 4 == 0));
    const auto t0 = std::chrono::steady_clock::now();
    Contour d;
    for (int r = 0; r < 10; ++r) d = mask_exterior_contour(g.data(), n, n, n);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 10;
    std::printf("worst-case contour: %zu vertices, %.2f ms per call (host)\n", d.size(), ms);
    CHECK(d.size() >= 3 && d.size() <= static_cast<size_t>(kMaxContourVertices));
    CHECK(ms < 20.0);
    // degenerate shapes keep at least 3 vertices: one cell, a 1-cell line
    std::vector<uint8_t> one(1, 1);
    const size_t n1 = mask_exterior_contour(one.data(), 1, 1, 1).size();
    CHECK(n1 >= 3 && n1 <= 4);
    std::vector<uint8_t> line(200, 1);
    Contour ln = mask_exterior_contour(line.data(), 200, 1, 200);
    float lx0, ly0, lx1, ly1;
    bbox(ln, lx0, ly0, lx1, ly1);
    CHECK(ln.size() >= 3 && ln.size() <= 6 && lx1 - lx0 >= 199);
}

static void test_contour_mapping() {
    // 640-square model: crop at cell (10, 40), 4 input px per cell, frame = input
    Contour c = {{0, 0}, {2, 0}, {2, 3}};
    CellToFrame t;
    t.crop_x = 10;
    t.crop_y = 40;
    contour_to_frame_norm(c, t);
    CHECK(std::abs(c[0][0] - 40.0f / 640) < 1e-6 && std::abs(c[0][1] - 160.0f / 640) < 1e-6);
    CHECK(std::abs(c[2][0] - 48.0f / 640) < 1e-6 && std::abs(c[2][1] - 172.0f / 640) < 1e-6);
    // seg384: 640x384 input, the 640x360 content of a 640x640 frame at y 140, 12 rows of padding
    Contour d = {{0, 3}, {1, 93}};
    CellToFrame s;
    s.crop_x = 5;
    s.crop_y = 0;
    s.pad_y = 12;
    s.src_y = 140;
    contour_to_frame_norm(d, s);
    // input y 12 -> content row 0 -> frame row 140; input y 372 -> content 360 -> frame 500
    CHECK(std::abs(d[0][0] - 20.0f / 640) < 1e-6 && std::abs(d[0][1] - 140.0f / 640) < 1e-6);
    CHECK(std::abs(d[1][1] - 500.0f / 640) < 1e-6);
    // a scaled letterbox: input = (frame - src) * 0.5 + pad
    Contour e = {{10, 10}};
    CellToFrame k;
    k.scale = 0.5f;
    k.pad_x = 8;
    k.src_x = 100;
    k.frame_w = 1280;
    k.frame_h = 720;
    contour_to_frame_norm(e, k);
    CHECK(std::abs(e[0][0] - ((40.0f - 8) / 0.5f + 100) / 1280) < 1e-6 && std::abs(e[0][1] - (40.0f / 0.5f) / 720) < 1e-6);
}

static void test_cross_section_raster_golden() {
    // Baseline outputs for a padded mask with gaps within rows and an empty row.
    const uint8_t mask[] = {
        0, 1, 0, 1, 0, 1, 7, 7,
        0, 0, 0, 0, 0, 0, 7, 7,
        1, 1, 0, 1, 1, 0, 7, 7,
        1, 0, 0, 0, 1, 1, 7, 7,
        0, 0, 1, 0, 1, 0, 7, 7,
    };
    const struct {
        float sx;
        double band;
        CrossSection expected;
    } cases[] = {
        {3.25f, 0.25, {-90.0, 0.0, 0.0, true}},
        {3.25f, 8.0, {85.0, 0.387, 16.97, true}},
        {-3.25f, 0.25, {85.0, 0.0, -2.85, true}},
        {-3.25f, 8.0, {-90.0, 0.584, 9.75, true}},
    };
    for (const auto& c : cases) {
        const auto actual = mask_cross_section(MaskView{mask, 6, 5, 8, c.sx, 4.5f}, 7, c.band);
        CHECK(actual.ok == c.expected.ok);
        CHECK(actual.angle_deg == c.expected.angle_deg);
        CHECK(actual.conf == c.expected.conf);
        CHECK(actual.width_px == c.expected.width_px);
    }

    // At theta=0 both outside rows sit exactly on a band edge and give the extrema.
    const uint8_t band_edges[] = {1, 0, 1, 0, 1, 0, 1, 0, 1};
    const auto edge = mask_cross_section(MaskView{band_edges, 3, 3, 3, 1, 1}, 180, 2.0);
    CHECK(edge.ok && edge.angle_deg == -90.0 && edge.width_px == 3.0 && edge.conf == 0.0);
}

int main() {
    std::printf("Running mask_geom tests...\n");
    test_min_area_obb();
    test_cross_section_raster_golden();
    test_contour_trace();
    test_contour_logits();
    test_contour_bounded();
    test_contour_comb_and_worst_case();
    test_contour_mapping();
    auto cases = load_vectors();
    CHECK_MSG(!cases.empty(), "No test vector cases loaded");

    test_all_cases_execute_and_produce_valid_outputs(cases);
    test_rect_angles_and_widths(cases);
    test_stretched_rect_matches_unstretched(cases);
    test_disc_confidence_low(cases);
    test_square_geometry(cases);
    test_ring_and_l_shape_snap_centroid(cases);
    test_mask_view_equivalence(cases);
    test_empty_and_null();

    if (g_fail == 0) {
        std::printf("All mask_geom tests passed!\n");
        return 0;
    } else {
        std::printf("%d mask_geom tests failed!\n", g_fail);
        return 1;
    }
}
