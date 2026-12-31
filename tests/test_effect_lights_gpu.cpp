// Synthetic receiver, no game data. Run with a Vulkan-capable SDL video driver.
#include "b3gfx/b3gfx.h"
#include "b3gfx/effect_lights.h"
#include <SDL3/SDL.h>
#include <cstdio>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
using namespace b3gfx;
static bool check(int aa) {
    Options o;
    o.driver = "vulkan";
    o.msaa = aa;
    SDL_Window* hidden = nullptr;
    std::string err;
    auto d = create_headless(o, &err, &hidden);
    if (!d) {
        std::fprintf(stderr, "create: %s\n", err.c_str());
        return false;
    }
    Vertex v[4]{};
    for (int k = 0; k < 4; ++k) {
        v[k].pos[0] = (k & 1) ? 1.f : -1.f;
        v[k].pos[1] = (k & 2) ? 1.f : -1.f;
        v[k].pos[2] = .5f;
        v[k].normal[2] = 1.f;
        v[k].rgba = 0xff303030;
    }
    const std::uint32_t ix[6] = {0, 1, 2, 2, 1, 3};
    DrawItem it;
    it.vertices = d->create_vertex_buffer(v, 4);
    it.indices = d->create_index_buffer(ix, 6);
    it.index_count = 6;
    it.textured = false;
    FrameParams fp{};
    for (int i = 0; i < 16; ++i) fp.view_proj[i] = i % 5 == 0 ? 1 : 0;
    fp.eye[2] = 3;
    fp.present_scale = 255.f / 128.f;
    auto measure = [&](int test, int jet = 0, int channel = 0) {
        auto scene = std::make_shared<EffectLights>();
        LightGroup g{};
        // Screen footprint x in [-1,1]. x=1.35 is beyond the right edge.
        g.lamp[0][0] = test == 2 ? 1.35f : 0.f;
        g.lamp[0][2] = test == 5 ? 5.15f : 1.55f;
        g.lamp[0][3] = test == 7 ? .5f : 1.f;
        g.axis[0][2] = test == 6 ? 1.f : -1.f;
        if (jet) {
            // A vertical wall normal to +Z. Position the car at its side; the
            // exhaust points along X, with a second case turning away.
            g.tint[3] = float(jet);
            if (jet == 3) g.tint[1] = 1.f;
            g.centre[3] = .92f;
            g.centre[2] = 2.f;
            g.side[2] = 1.f;
            if (test == 5) g.lamp[0][2] = 5.25f;
            if (test == 9 || test == 10) g.lamp[0][2] = 2.95f;
            if (test == 10 || test == 11) {
                g.side[0] = 1;
                g.side[2] = 0;
            }
            if (test == 11) g.lamp[0][2] = 1.f;
            if (test == 12) g.lamp[0][3] = 0;
            if (test == 9) {
                g.axis[0][0] = 1.f;
                g.axis[0][2] = 0;
            }
        }
        if (test == 3) {
            // A triangle across the segment but not the camera buffer
            g.meta[0] = 1;
            g.tris[0][0][0] = -3;
            g.tris[0][0][1] = -2;
            g.tris[0][0][2] = 1.05f;
            g.tris[0][1][0] = 6;
            g.tris[0][2][0] = 3;
            g.tris[0][2][1] = 6;
        }
        if (test == 4) {
            g.meta[1] = 1;
            g.cars[0][0][2] = 1.05f;
            for (int j = 0; j < 3; ++j) {
                g.cars[0][j + 1][j] = 1;
                g.cars[0][j + 1][3] = j == 2 ? .12f : 1.5f;
            }
        }
        if (test) {
            scene->groups.push_back(g);
            fp.effect_lights = scene;
        } else
            fp.effect_lights.reset();
        std::vector<std::uint8_t> pixels;
        if (!d->draw_offscreen(256, 256, fp, {it}, pixels) || pixels.size() != 256 * 256 * 4) return -1;
        return int(pixels[4 * (128 * 256 + 128) + channel]);
    };
    auto blue = [&](int t) { return measure(t, 1, 2); };
    int off = blue(0), on = blue(1), external = blue(2), triangle = blue(3), box = blue(4), faraway = blue(5), reversed = blue(6),
        half = blue(7), sidewall = blue(9), pastpool = blue(10), close = blue(11), zero = blue(12);
    int ruby = measure(1, 2, 0), rubyB = measure(1, 2, 2), green = measure(1, 3, 1), greenB = measure(1, 3, 2);
    bool boost = off > 0 && on > half && half > off && external > off && triangle == off && box == off && faraway == off &&
                 reversed == off && sidewall > off && pastpool == off && close > off && zero == off && ruby > rubyB && green > off &&
                 greenB == off;
    std::printf("BOOST_GPU samples=%d baseline=%d light=%d outside=%d triangle=%d car=%d far=%d reversed=%d half=%d sidewall=%d "
                "pastpool=%d close=%d zero=%d red=%d redB=%d green=%d greenB=%d result=%s\n",
                d->msaa(), off, on, external, triangle, box, faraway, reversed, half, sidewall, pastpool, close, zero, ruby, rubyB,
                green, greenB, boost ? "PASS" : "FAIL");
    bool ok = boost;
    d.reset();
    if (hidden) SDL_DestroyWindow(hidden);
    return ok;
}
int main() {
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::fprintf(stderr, "%s\n", SDL_GetError());
        return 2;
    }
    bool ok = check(4);
    ok = check(1) && ok;
    SDL_Quit();
    return ok ? 0 : 1;
}
