#include "material.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace Liquid
{
    std::span<const Parameter> parameters()
    {
        static constexpr Parameter values[]{
            { "gravity", "x", &Material::gravity, 0, 5 },
            { "density", "kg/l", &Material::density, .05f, 5 },
            { "drag", "/s", &Material::drag, 0, 20 },
            { "spread", "deg", &Material::spread, 0, 180 },
            { "viscosity", "", &Material::viscosity, 0, 1 },
            { "tension", "", &Material::tension, 0, 1 },
            { "adhesion", "", &Material::adhesion, 0, 1 },
            { "deformation", "", &Material::deformation, 0, 1 },
            { "breakup", "", &Material::breakup, 0, 1 },
            { "splash", "", &Material::splash, 0, 1 },
            { "minRadius", "mm", &Material::minRadius, .1f, 50 },
            { "maxRadius", "mm", &Material::maxRadius, .1f, 50 },
            { "lifetime", "s", &Material::lifetime, .05f, 30 },
            { "opacity", "", &Material::opacity, 0, 1 },
            { "gloss", "", &Material::gloss, 0, 1 },
            { "emission", "", &Material::emission, 0, 1 },
            { "wetness", "", &Material::wetness, 0, 1 },
            { "dryTime", "s", &Material::dryTime, Material::minDryTime, Material::maxDryTime },
            { "flowSpeed", "m/s", &Material::flowSpeed, 0, 2 },
            { "flowLength", "m", &Material::flowLength, 0, 3 },
            { "layerLife", "s", &Material::layerLife, .05f, 60 },
            { "layerIntensity", "", &Material::layerIntensity, 0, 1 },
        };
        return values;
    }

    bool Material::valid() const
    {
        for (int i = 0; i < 3; ++i)
            if (!(color[i] >= 0 && color[i] <= 1))
                return false;
        return minRadius <= maxRadius && std::ranges::all_of(parameters(), [this](const Parameter& p) {
            const float value = this->*p.member;
            return value >= p.min && value <= p.max;
        });
    }

    Material Material::blend(const Material& other, float fraction) const
    {
        Material result = *this;
        for (const Parameter& p : parameters())
            result.*p.member = std::lerp(this->*p.member, other.*p.member, fraction);
        // Blend the displayed tints in linear light. Weight the colour by
        // opacity so a clear component dilutes the pigment without dyeing it.
        const auto linear = [](float x) { return x <= .04045f ? x / 12.92f : std::pow((x + .055f) / 1.055f, 2.4f); };
        const auto srgb = [](float x) { return x <= .0031308f ? 12.92f * x : 1.055f * std::pow(x, 1 / 2.4f) - .055f; };
        const float weight = result.opacity > 0 ? fraction * other.opacity / result.opacity : fraction;
        for (int i = 0; i < 3; ++i)
            if (color[i] != other.color[i])
                result.color[i]
                    = std::clamp(srgb(std::lerp(linear(color[i]), linear(other.color[i]), weight)), 0.f, 1.f);
        return result;
    }

    std::optional<Material> profile(std::string_view name)
    {
        // Start from the same reference material so optical comparisons preserve motion.
        Material m;
        if (name == "viscous")
        {
            m.viscosity = .79f;
            m.breakup = .3f;
            m.tension = .52f;
            m.adhesion = .62f;
            m.splash = .64f;
            m.flowSpeed = .18f;
            m.flowLength = .34f;
            m.minRadius = 6;
            m.maxRadius = 21;
            m.spread = 25;
        }
        else if (name == "oil")
        {
            m.density = .85f;
            m.color.set(.66f, .37f, .09f);
            m.opacity = .8f;
            m.viscosity = .45f;
            m.adhesion = .78f;
            m.breakup = .46f;
            m.splash = .72f;
            m.gloss = .94f;
            m.wetness = 1;
            m.flowSpeed = .39f;
            m.flowLength = 1.1f;
            m.dryTime = 26;
        }
        else if (name == "slime")
        {
            m.color.set(.43f, .78f, .15f);
            m.viscosity = .92f;
            m.adhesion = .85f;
            m.tension = .16f;
            m.deformation = 1;
            m.breakup = .16f;
            m.splash = .48f;
            m.spread = 18;
            m.flowSpeed = .12f;
            m.flowLength = .48f;
            m.minRadius = 8;
            m.maxRadius = 24;
        }
        else if (name == "opaque")
            m.opacity = 1;
        else if (name == "luminous")
        {
            m.color.set(.12f, .95f, .72f);
            m.emission = .92f;
        }
        else if (name != "water")
            return std::nullopt;
        return m;
    }
}
