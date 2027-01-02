#ifndef OPENMW_COMPONENTS_LIQUID_MATERIAL_H
#define OPENMW_COMPONENTS_LIQUID_MATERIAL_H

#include <optional>
#include <span>
#include <string_view>

#include <osg/Vec3f>

namespace Liquid
{
    // Dimensionless artistic coefficients except where noted. A source snapshots
    // this once, and shares the immutable description with all of its descendants.
    struct Material
    {
        static constexpr float minDryTime = .1f, maxDryTime = 600.f;
        static constexpr float minEvaporationRate = .05f, maxEvaporationRate = 20.f;
        float gravity = 1.f;
        float drag = .12f; // 1/s
        float spread = 35.f; // full cone, degrees
        float viscosity = .1f;
        float tension = .5f;
        float adhesion = .42f;
        float deformation = .75f;
        float breakup = .72f;
        float splash = .9f;
        float minRadius = 2.f, maxRadius = 14.f; // mm
        float lifetime = 4.f;
        osg::Vec3f color{ .25f, .66f, .8f };
        float opacity = .68f;
        float gloss = .85f;
        float emission = 0.f;
        float wetness = .86f;
        float dryTime = 12.f;
        float flowSpeed = .52f; // m/s
        float flowLength = .56f; // m
        float layerLife = 2.f;
        float layerIntensity = .9f;
        float density = 1.f; // kg per litre
        unsigned mixGroup = 0; // zero keeps distinct materials separate

        bool valid() const;
        Material blend(const Material& other, float fraction) const;
        bool operator==(const Material&) const = default;
    };

    struct Parameter
    {
        std::string_view name, unit;
        float Material::*member;
        float min, max;
    };

    std::span<const Parameter> parameters();
    std::optional<Material> profile(std::string_view name);
}

#endif
