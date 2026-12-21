// EN: Tests of the screen corner detection on synthetic frames, on a PC. Run: test/native/run.sh
// IT: Prove del rilevamento degli angoli dello schermo su immagini sintetiche, su PC.
//
// A pinhole camera with the OV2640 field of view looks at a 16:9 screen. The frame is drawn with
// anti-aliasing, blur and noise. The last tests pass the corners through the firmware's own tracker and
// perspective code and compare the cursor with the point really aimed at.

#include <Arduino.h>
#include <chrono>
#include <cstdio>
#include <random>
#include <vector>

#include "OpenFIREScreenQuad.h"
#include "OpenFIRE_Square_Advanced.h"
#include "OpenFIRE_Perspective_Advanced.h"

namespace {
constexpr int W = 320, H = 240;
const CameraProfile& PROFILE = OpenFIRE_CameraProfiles::OmniVision_OV2640;
const double FOCAL = PROFILE.lensFocalRatio * W / 2.0;   // pixels

enum Picture { White, Dark, Game };

struct Scene {
    double distance = 2.5, side = 0.0, up = 0.0;        // eye position from the screen centre, metres
    double aimX = 0.5, aimY = 0.5, roll = 0.0;          // aimed point (0..1 of the screen), degrees
    double width = 1.218, height = 0.685;               // 55 inch
    double border = 0.02;                               // of the width, 0 = none
    Picture picture = Game;
    double screenLevel = 220, room = 14, noise = 4, blur = 0.7;
    bool lamp = false, window = false;
    unsigned seed = 1;
};

struct V { double x, y, z; };
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
V unit(V a) { const double n = std::sqrt(dot(a, a)); return {a.x / n, a.y / n, a.z / n}; }

struct Camera {
    V eye, right, down, forward;
    explicit Camera(const Scene& s) {
        eye = {s.side, s.up, -s.distance};               // x right, y down, screen at z = 0
        const V target = {(s.aimX - 0.5) * s.width, (s.aimY - 0.5) * s.height, 0};
        forward = unit(target - eye);
        const V r = unit(cross({0, 1, 0}, forward)), d = cross(forward, r);
        const double c = std::cos(s.roll * M_PI / 180), n = std::sin(s.roll * M_PI / 180);
        right = {r.x * c + d.x * n, r.y * c + d.y * n, r.z * c + d.z * n};
        down = {d.x * c - r.x * n, d.y * c - r.y * n, d.z * c - r.z * n};
    }
    void project(double u, double v, const Scene& s, double& x, double& y) const {
        const V p = V{(u - 0.5) * s.width, (v - 0.5) * s.height, 0} - eye;
        const double z = dot(p, forward);
        x = (W - 1) / 2.0 + FOCAL * dot(p, right) / z;
        y = (H - 1) / 2.0 + FOCAL * dot(p, down) / z;
    }
    // Screen coordinates (0..1) hit by a pixel; false when it looks away.
    bool cast(double x, double y, const Scene& s, double& u, double& v) const {
        const double a = (x - (W - 1) / 2.0) / FOCAL, b = (y - (H - 1) / 2.0) / FOCAL;
        const V d = {forward.x + right.x * a + down.x * b, forward.y + right.y * a + down.y * b,
                     forward.z + right.z * a + down.z * b};
        if (d.z <= 1e-9) return false;
        const double t = -eye.z / d.z;
        u = (eye.x + d.x * t) / s.width + 0.5;
        v = (eye.y + d.y * t) / s.height + 0.5;
        return true;
    }
};

double light(const Scene& s, double u, double v) {
    if (u >= 0 && u <= 1 && v >= 0 && v <= 1) {
        const double bv = s.border * s.width / s.height;
        if (s.border > 0 && (u < s.border || u > 1 - s.border || v < bv || v > 1 - bv)) return s.screenLevel;
        if (s.picture == White) return s.screenLevel;
        if (s.picture == Dark) return s.room + 4;
        const int cell = ((int)(u * 9) * 7 + (int)(v * 6) * 13 + (int)s.seed) % 5;   // patches, some black
        return s.room + cell * s.screenLevel / 6;
    }
    if (s.lamp && std::hypot((u - 1.35) * s.width, (v - 0.1) * s.height) < 0.09) return 255;
    if (s.window && u > -0.75 && u < -0.45 && v > -0.3 && v < 0.5) return 200;
    return s.room;
}

std::vector<uint8_t> render(const Scene& s, const Camera& camera) {
    std::vector<double> image(W * H), soft(W * H);
    constexpr int N = 4;
    for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
        double sum = 0;
        for (int j = 0; j < N; ++j) for (int i = 0; i < N; ++i) {
            double u, v;
            sum += camera.cast(x + (i + 0.5) / N - 0.5, y + (j + 0.5) / N - 0.5, s, u, v) ? light(s, u, v) : s.room;
        }
        image[y * W + x] = sum / (N * N);
    }
    double kernel[7], total = 0;
    for (int i = 0; i < 7; ++i) total += kernel[i] = std::exp(-(i - 3) * (i - 3) / (2 * s.blur * s.blur));
    auto pass = [&](const std::vector<double>& in, std::vector<double>& out, int dx, int dy) {
        for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) {
            double sum = 0;
            for (int i = 0; i < 7; ++i)
                sum += kernel[i] * in[std::clamp(y + dy * (i - 3), 0, H - 1) * W + std::clamp(x + dx * (i - 3), 0, W - 1)];
            out[y * W + x] = sum / total;
        }
    };
    pass(image, soft, 1, 0);
    pass(soft, image, 0, 1);
    std::mt19937 random(s.seed);
    std::normal_distribution<double> noise(0, s.noise);
    std::vector<uint8_t> frame(W * H);
    for (int i = 0; i < W * H; ++i) frame[i] = (uint8_t)std::clamp(image[i] + noise(random), 0.0, 255.0);
    return frame;
}

int failures = 0;
OpenFIREScreenQuad finder;

// Largest distance of a found corner from the nearest true one.
double cornerError(const OpenFIREScreenQuad::Result& r, const Scene& s, const Camera& c) {
    double worst = 0;
    for (int i = 0; i < r.count; ++i) {
        double best = 1e9;
        for (int k = 0; k < 4; ++k) {
            double x, y;
            c.project(k & 1, k >> 1, s, x, y);
            best = std::min(best, std::hypot(x - r.x[i], y - r.y[i]));
        }
        worst = std::max(worst, best);
    }
    return worst;
}

void check(const char* name, Scene s, int wanted, double allowed) {
    double worst = 0;
    int bad = 0, low = 4;
    for (unsigned seed = 1; seed <= 10; ++seed) {
        s.seed = seed;
        const Camera camera(s);
        OpenFIREScreenQuad::Result r;
        finder.detect(render(s, camera).data(), r);
        const double error = cornerError(r, s, camera);
        if (seed == 1 && s.screenLevel > 100 && s.aimX < 1) {   // the scene itself must be as described
            int visible = 0;
            for (int k = 0; k < 4; ++k) {
                double x, y;
                camera.project(k & 1, k >> 1, s, x, y);
                visible += x > 0 && x < W - 1 && y > 0 && y < H - 1;
            }
            if (visible != wanted) { printf("scene shows %d corners: ", visible); ++bad; }
        }
        if (r.count != wanted || error > allowed) ++bad;
        low = std::min<int>(low, r.count);
        worst = std::max(worst, error);
    }
    if (bad) ++failures;
    printf("%-4s %-46s corners %d (wanted %d), worst error %.2f px, bad frames %d/10\n",
           bad ? "FAIL" : "ok", name, low, wanted, worst, bad);
}

// Corner list as the camera backend hands it over (mirrored X, 1/16 pixel), see ReadOV2640Basic.
void hand(const OpenFIREScreenQuad::Result& r, int* px, int* py, unsigned& seen) {
    seen = 0;
    for (int i = 0; i < r.count; ++i) {
        px[i] = PROFILE.camMaxX - (int)lround((r.x[i] + 0.5) * PROFILE.camResX / W);
        py[i] = (int)lround((r.y[i] + 0.5) * PROFILE.camResY / H);
        seen |= 1U << i;
    }
}

// Random poses, partly out of view: a missing corner is acceptable now and then, a wrong one is not.
void sweep() {
    std::mt19937 random(7);
    auto between = [&](double a, double b) { return a + (b - a) * (random() / 4294967296.0); };
    constexpr int COUNT = 400;
    int wrong = 0, complete = 0, missed = 0;
    for (int i = 0; i < COUNT; ++i) {
        Scene s;
        s.distance = between(1.4, 4.0);
        s.side = between(-1.2, 1.2);
        s.up = between(-0.5, 0.5);
        s.aimX = between(-0.2, 1.2);
        s.aimY = between(-0.2, 1.2);
        s.roll = between(-40, 40);
        s.picture = (Picture)(random() % 3);
        s.lamp = random() % 2;
        s.seed = i;
        const Camera camera(s);
        OpenFIREScreenQuad::Result r;
        finder.detect(render(s, camera).data(), r);
        int visible = 0;
        for (int k = 0; k < 4; ++k) {
            double x, y;
            camera.project(k & 1, k >> 1, s, x, y);
            visible += x > 6 && x < W - 7 && y > 6 && y < H - 7;
        }
        if (cornerError(r, s, camera) > 1.5) ++wrong;
        if (visible == 4) { ++complete; missed += r.count < 4; }
    }
    const bool bad = wrong > 0 || missed * 50 > complete;
    if (bad) ++failures;
    printf("%-4s random poses: %d frames, %d with a wrong corner; all four in view %d, not all found %d\n",
           bad ? "FAIL" : "ok", COUNT, wrong, complete, missed);
}

void cursor(const char* name, Scene s, double allowed) {
    // The cursor sweeps the screen slowly, as the tracker expects continuity after its first lock.
    OpenFIRE_Square square;
    OpenFIRE_Perspective perspective;
    square.configure(PROFILE);
    square.setWideLayout(true);
    perspective.configure(PROFILE);
    perspective.source(PROFILE.mouseResX / 2.0f, PROFILE.mouseResY / 2.0f);
    perspective.deinit(0);
    double worst = 0, sum = 0;
    int count = 0, lost = 0;
    constexpr int STEPS = 60;
    for (int i = 0; i < STEPS; ++i) {
        const double t = 2 * M_PI * i / STEPS;
        s.aimX = 0.5 + 0.42 * std::sin(t);
        s.aimY = 0.5 + 0.40 * std::sin(2 * t);
        s.seed = 1 + i;
        const Camera camera(s);
        OpenFIREScreenQuad::Result r;
        finder.detect(render(s, camera).data(), r);
        int px[4] = {}, py[4] = {};
        unsigned seen = 0;
        hand(r, px, py, seen);
        square.begin(px, py, seen);
        if (!square.updatedThisFrame()) { ++lost; continue; }
        perspective.warp(square.X(0), square.Y(0), square.X(1), square.Y(1),
                         square.X(2), square.Y(2), square.X(3), square.Y(3),
                         0, 0, res_x, 0, 0, res_y, res_x, res_y);
        const double error = std::hypot((perspective.getX() / (double)res_x - s.aimX) * s.width,
                                        (perspective.getY() / (double)res_y - s.aimY) * s.height) * 1000;
        worst = std::max(worst, error);
        sum += error;
        ++count;
    }
    const bool bad = lost > 0 || worst > allowed;
    if (bad) ++failures;
    printf("%-4s cursor: %-38s mean %.1f mm, worst %.1f mm, lost frames %d/%d\n",
           bad ? "FAIL" : "ok", name, count ? sum / count : 0, worst, lost, STEPS);
}
}

int main() {
    if (!finder.begin(W, H)) return 2;
    Scene s;
    check("game picture with border", s, 4, 0.5);
    { Scene t = s; t.picture = Dark; check("black picture with border", t, 4, 0.5); }
    { Scene t = s; t.picture = White; t.border = 0; check("bright picture, no border", t, 4, 0.5); }
    { Scene t = s; t.roll = 25; check("gun rolled 25 degrees", t, 4, 0.5); }
    { Scene t = s; t.roll = -80; check("gun rolled 80 degrees", t, 4, 0.5); }
    { Scene t = s; t.side = 1.6; t.up = -0.4; check("from the side", t, 4, 0.6); }
    { Scene t = s; t.distance = 4; check("4 m away", t, 4, 0.6); }
    { Scene t = s; t.lamp = t.window = true; check("lamp and window in view", t, 4, 0.5); }
    { Scene t = s; t.room = 60; t.noise = 8; check("bright room, noisy", t, 4, 0.7); }
    { Scene t = s; t.screenLevel = 110; check("dim screen", t, 4, 0.7); }
    { Scene t = s; t.distance = 1.5; t.aimX = 0.0; t.aimY = 0.5; check("close, right side out of view", t, 2, 0.6); }
    { Scene t = s; t.distance = 2.3; t.aimX = 0.05; t.aimY = 0.05; t.roll = 25; check("close, one corner out of view", t, 3, 0.6); }
    { Scene t = s; t.aimX = 3.5; check("aimed away from the screen", t, 0, 0); }
    { Scene t = s; t.screenLevel = 14; t.border = 0; t.picture = White; check("screen off", t, 0, 0); }
    sweep();
    cursor("2.5 m", s, 8);
    { Scene t = s; t.picture = Dark; cursor("2.5 m, black picture", t, 8); }
    { Scene t = s; t.side = 1.0; t.up = 0.3; t.roll = 10; cursor("from the side, rolled", t, 10); }
    { Scene t = s; t.distance = 1.8; cursor("1.8 m, corners leave the view", t, 12); }

    const std::vector<uint8_t> frame = render(s, Camera(s));
    OpenFIREScreenQuad::Result r;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 1000; ++i) finder.detect(frame.data(), r);
    printf("%.3f ms per frame on this PC\n",
           std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / 1000);
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
