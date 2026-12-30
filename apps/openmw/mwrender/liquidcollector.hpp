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
        LiquidCollector(Liquid::Simulation& sim, const Liquid::Scene& scene)
            : mSim(sim)
            , mScene(scene)
        {
        }
        void collect(Liquid::Area& area) override;
        unsigned meshes = 0, grids = 0, limits = 0, probes = 0;

    private:
        Liquid::Simulation& mSim;
        const Liquid::Scene& mScene;
    };
}
#endif
