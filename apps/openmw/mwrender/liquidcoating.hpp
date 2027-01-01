#ifndef OPENMW_MWRENDER_LIQUIDCOATING_H
#define OPENMW_MWRENDER_LIQUIDCOATING_H

#include <components/liquid/simulation.hpp>
#include <osg/Node>

namespace MWRender
{
    class ActorAnimation;
    struct LimbSeveringGeometry;

    // Borrowed only for one traversal. A region identifies one moving
    // piece even when every fragment still has the same world reference.
    struct LiquidRegions
    {
        explicit LiquidRegions(const ActorAnimation* owner);
        unsigned at(const osg::NodePath& path) const;
        unsigned previous(unsigned region, unsigned newCuts) const;
        const ActorAnimation* actor;
        const LimbSeveringGeometry* body;
        const osg::Node* head;
    };

    // One bounded, temporary footprint. Rigid items and doors have no
    // skeleton. Their visible triangles follow the same sampled node paths.
    std::shared_ptr<Liquid::FilmBinding> bindLiquidFilm(
        osg::Node& root, const ActorAnimation* actor, const Liquid::Hit& hit, float radius);
}

#endif
