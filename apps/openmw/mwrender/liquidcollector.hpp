#ifndef OPENMW_MWRENDER_LIQUIDCOLLECTOR_H
#define OPENMW_MWRENDER_LIQUIDCOLLECTOR_H

#include <components/liquid/projection.hpp>

namespace MWBase
{
    class World;
}

namespace MWPhysics
{
    class RayCastingResult;
}

namespace MWRender
{
    Liquid::Hit liquidSceneryContact(const MWPhysics::RayCastingResult& raw, const MWBase::World& world);
    std::optional<Liquid::SupportPose> liquidSupportPose(const Liquid::Hit& hit);

    // Constructed only during publication. Neither the simulation nor its
    // projections retain a Ptr, a scene node or a collision shape.
    class LiquidCollector final : public Liquid::Collector
    {
    public:
        LiquidCollector(const Liquid::Scene& scene, const Liquid::QueryBudget& used)
            : mScene(scene)
            , mBudget(used)
        {
        }
        void collect(Liquid::Area& area) override;
        unsigned limits = 0, probes = 0, jointRays = 0;

    private:
        const Liquid::Scene& mScene;
        Liquid::QueryBudget mBudget;
    };
}
#endif
