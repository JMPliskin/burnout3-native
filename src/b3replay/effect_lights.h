// Local lights for the current view. Use the same sources as the visible effects.
#pragma once

#include "b3gfx/effect_lights.h"
#include "capture.h"
#include "trackrays.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace b3replay::effect_light {
inline float distance2(const float* a, const float* b) {
    float x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
    return x * x + y * y + z * z;
}
inline void transform(const Mat34& m, const float* p, float* out, bool point) {
    for (int j = 0; j < 3; ++j) out[j] = (point ? m.r[3][j] : 0.f) + m.r[0][j] * p[0] + m.r[1][j] * p[1] + m.r[2][j] * p[2];
}
// The route already maintains a world-space 4 m acceleration grid for the orbit camera.
// Filter against the combined light volume, including triangles outside the viewport.
inline void walls(const TrackRays* grid, b3gfx::LightGroup& group, float radius) {
    if (!grid || grid->empty()) return;
    auto& a = group.lamp[0];
    const float* b = group.lamp[1][3] > 0 ? group.lamp[1] : a;
    const auto cell = [](float x) { return int(std::floor(x / TrackRays::kCell)); };
    std::vector<std::uint32_t> ids;
    for (int z = cell(std::min(a[2], b[2]) - radius); z <= cell(std::max(a[2], b[2]) + radius); ++z)
        for (int x = cell(std::min(a[0], b[0]) - radius); x <= cell(std::max(a[0], b[0]) + radius); ++x)
            if (const auto* c = grid->light_cell(x, z)) ids.insert(ids.end(), c->begin(), c->end());
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    std::vector<std::pair<float, std::uint32_t>> cand;
    for (auto id : ids) {
        const auto* v = grid->tri(id).v;
        float da = 0, db = 0;
        for (int k = 0; k < 3; ++k) {
            float lo = std::min({v[k], v[k + 3], v[k + 6]}), hi = std::max({v[k], v[k + 3], v[k + 6]});
            float x = a[k] - std::clamp(a[k], lo, hi), y = b[k] - std::clamp(b[k], lo, hi);
            da += x * x;
            db += y * y;
        }
        const float cutoff = radius * radius;
        if (std::min(da, db) < cutoff) cand.emplace_back(std::min(da, db), id);
    }
    const auto n = std::min<std::size_t>(64, cand.size());
    if (n < cand.size()) std::partial_sort(cand.begin(), cand.begin() + n, cand.end());
    group.meta[0] = float(n);
    for (std::size_t i = 0; i < n; ++i) {
        const float* v = grid->tri(cand[i].second).v;
        for (int k = 0; k < 3; ++k) {
            group.tris[i][0][k] = v[k];
            group.tris[i][1][k] = v[k + 3] - v[k];
            group.tris[i][2][k] = v[k + 6] - v[k];
        }
    }
}
inline void blockers_for(const Frame& f, const Vehicle* owner, b3gfx::LightGroup& group, float radius) {
    int count = 0;
    for (const auto& v : f.vehicles) {
        if ((owner && v.id == owner->id) || v.gone >= 0 || (owner && v.kind == VehicleKind::kCrashed)) continue;
        const auto& s = v.shadow;
        float size[3], mid[3];
        bool ok = true;
        for (int k = 0; k < 3; ++k) {
            size[k] = .5f * (s.sup[k] - s.inf[k]);
            mid[k] = .5f * (s.sup[k] + s.inf[k]);
            ok = ok && size[k] > .05f && size[k] < 12.f;
        }
        if (!ok) continue;
        auto& box = group.cars[count];
        transform(v.main, mid, box[0], true);
        const float reach = radius + std::sqrt(size[0] * size[0] + size[1] * size[1] + size[2] * size[2]);
        if (!(distance2(box[0], group.lamp[0]) < reach * reach)) continue;
        for (int k = 0; k < 3; ++k) {
            for (int j = 0; j < 3; ++j) box[k + 1][j] = v.main.r[k][j];
            box[k + 1][3] = size[k] * (k == 1 ? .72f : .88f); // inset to avoid shading the receiver itself
        }
        if (++count == 8) break;
    }
    group.meta[1] = float(count);
}

namespace boost {
struct Jet {
    float pos[3]{}, dir[3]{};
};
inline bool nozzle(const Vehicle& v, const CoronaTables::Exhaust& e, float offset, Jet& jet) {
    // Same two damaged body zones and remaining identity weight as Coronas::boost.
    const auto& a = v.corona.zone[e.a & 7];
    const auto& b = v.corona.zone[e.b & 7];
    Mat34 mix;
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 3; ++k) mix.r[r][k] = e.u * a.r[r][k] + e.v * b.r[r][k] + (r == k ? 1.f - e.u - e.v : 0.f);
    float p[3], d[3];
    transform(mix, e.pos, p, true);
    transform(mix, e.dir, d, false);
    transform(v.main, p, jet.pos, true);
    transform(v.main, d, jet.dir, false);
    float len = 0;
    for (float q : jet.dir) len += q * q;
    if (!(len > .01f && len < 4.f)) return false;
    for (int k = 0; k < 3; ++k) {
        jet.dir[k] /= std::sqrt(len);
        jet.pos[k] += offset * jet.dir[k];
    }
    return distance2(jet.pos, v.main.r[3]) < 144.f;
}
inline void gather(const Frame& f, std::shared_ptr<b3gfx::EffectLights>& scene, const TrackRays* grid, bool wet,
                   const std::int64_t flame[2]) {
    const auto& ci = f.fx.coronas;
    if (!f.fx.effects_on || !ci.valid || !ci.cars_on || !ci.k || !f.cam.valid) return;
    const auto& k = *ci.k;
    struct Cand {
        const Vehicle* v;
        float dist;
    };
    std::vector<Cand> candidates;
    for (const auto& v : f.vehicles) {
        if (v.kind != VehicleKind::kRaceCar || v.gone >= 0 || !v.corona.valid || !v.corona_tables) continue;
        float bt = v.corona.boost;
        if (!(bt > .0001f && std::isfinite(bt)) || v.corona_tables->exhaust.empty()) continue;
        if (!(k.boost_size[int(v.corona.red_boost)] * std::max(bt, 1.f) > k.boost_min)) continue;
        const float d = distance2(f.cam.m.r[3], v.main.r[3]);
        if (d < 48.f * 48.f) candidates.push_back({&v, std::sqrt(d)});
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](auto a, auto b) { return (a.v->player >= 0) != (b.v->player >= 0) ? a.v->player >= 0 : a.dist < b.dist; });
    unsigned budget = 8;
    for (const auto& c : candidates) {
        const auto& v = *c.v;
        const auto& tbl = *v.corona_tables;
        Jet jets[8]{};
        int count = 0;
        const float off = std::clamp(k.boost_k[3], 0.f, .65f);
        for (const auto& e : tbl.exhaust) {
            Jet j;
            if (!nozzle(v, e, off, j)) continue;
            bool dup = false;
            for (int m = 0; m < count; ++m)
                if (distance2(j.pos, jets[m].pos) < .08f * .08f) dup = true;
            if (!dup) jets[count++] = j;
            if (count == 8) break;
        }
        if (!count) continue;
        const int pl = v.player;
        const auto custom = pl >= 0 && pl < 2 ? flame[pl] : -1;
        const float fade = std::clamp((48.f - c.dist) / 12.f, 0.f, 1.f);
        // Current boost only. Limit total light on vehicles with many exhaust tips.
        const float strength = std::min(v.corona.boost, 1.45f) * fade * std::min(1.f, 2.f / float(count));
        for (int first = 0; first < count; first += 2) {
            b3gfx::LightGroup g{};
            for (int j = 0; j < 2 && j + first < count; ++j) {
                for (int n = 0; n < 3; ++n) {
                    g.lamp[j][n] = jets[first + j].pos[n];
                    g.axis[j][n] = jets[first + j].dir[n];
                }
                g.lamp[j][3] = strength;
            }
            for (int n = 0; n < 3; ++n) {
                g.centre[n] = v.main.r[3][n];
                g.side[n] = v.main.r[0][n];
                if (custom >= 0) g.tint[n] = float((custom >> (16 - 8 * n)) & 255) / 255.f;
            }
            g.tint[3] = custom >= 0 ? 3.f : v.corona.red_boost ? 2.f : 1.f;
            if (custom == 0) continue;
            const float width = .5f * (v.shadow.sup[0] - v.shadow.inf[0]);
            g.centre[3] = (width > .45f && width < 2.f) ? width : .93f;
            g.meta[2] = wet ? 1.f : 0.f;
            walls(grid, g, 4.65f);
            blockers_for(f, &v, g, 5.6f);
            if (!scene) scene = std::make_shared<b3gfx::EffectLights>();
            scene->groups.push_back(g);
            if (!--budget) return;
        }
    }
}
} // namespace boost

} // namespace b3replay::effect_light
