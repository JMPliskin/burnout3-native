// Fragment uniforms for the optional lighting of nearby surfaces. Keep in step with effect_light.frag.
#pragma once

#include <vector>

namespace b3gfx {
struct LightGroup {
    float lamp[2][4];        // positions and strength, or the bounds of a group
    float axis[2][4];        // exhaust directions
    float meta[4];           // triangle and box counts, wetness, reserved
    float tris[64][3][4];    // vertex, edge 1 and edge 2
    float cars[8][4][4];     // centre and three orientation vectors with half extents
    float tint[4];           // custom RGB, kind (1 blue, 2 red, 3 custom)
    float centre[4];         // vehicle centre and half width
    float side[4];           // vehicle lateral vector
};
static_assert(sizeof(LightGroup) == 3712);

struct EffectLights {
    std::vector<LightGroup> groups;
};
}  // namespace b3gfx
