#ifndef OPENMW_MWRENDER_LIQUIDCOLLECTOR_H
#define OPENMW_MWRENDER_LIQUIDCOLLECTOR_H

#include <components/liquid/projection.hpp>

namespace MWRender
{
    // Constructed only during publication. Neither the simulation nor its
    // projections retain a Ptr, a scene node or a collision shape.
    class LiquidCollector final : public Liquid::Collector
    {
    public:
        explicit LiquidCollector(const Liquid::Scene& scene)
            : mScene(scene)
        {
        }
        void collect(Liquid::Area& area) override;
        unsigned limits = 0, probes = 0;

    private:
        const Liquid::Scene& mScene;
    };
}
#endif
