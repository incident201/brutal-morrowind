#include "liquidtargets.hpp"

#include <algorithm>
#include <cmath>

#include <osg/Geometry>
#include <osg/Switch>
#include <osg/TriangleFunctor>

#include <components/misc/constants.hpp>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>

#include "liquiddiagnostics.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        constexpr float meter = Constants::UnitsPerMeter;

        // Transform directions relative to the part's translation. At the
        // edge of a large world even 1 cm can be less than a float ULP.
        struct Faces
        {
            std::vector<Triangle>* output;
            unsigned limit;
            osg::Matrixf rotationScale;
            void operator()(const Vec& a, const Vec& b, const Vec& c, bool = false)
            {
                if (output->size() == limit)
                    return;
                const auto transform = [&](const Vec& v) { return osg::Matrixf::transform3x3(v, rotationScale); };
                output->push_back({ transform(a), transform(b), transform(c) });
            }
        };
    }

    LiquidTargets::LiquidTargets()
    {
        mParts.reserve(maxParts);
        mFaces.reserve(maxFaces);
        mBlocks.reserve(maxFaces / trianglesPerBlock + maxParts);
    }

    void LiquidTargets::reset()
    {
        for (unsigned i = 0; i < mTargetCount; ++i)
            mTargets[i].root = nullptr;
        mRegionCount = mTargetCount = 0;
        mParts.clear();
        mFaces.clear();
        mBlocks.clear();
    }

    void LiquidTargets::gather(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
        const osg::BoundingBox& box, LiquidCosts& costs)
    {
        for (unsigned i = 0; i < mRegionCount; ++i)
            if (mRegions[i].contains(box._min) && mRegions[i].contains(box._max))
                return;
        if (mRegionCount == mRegions.size())
        {
            ++costs.poseLimit;
            return;
        }
        // Query a little beyond each reusable region so that a sleeve or
        // shield extending beyond a movement hull can be hit first.
        const Vec reach = Vec(1, 1, 1) * (.75f * meter);
        const osg::BoundingBox region(box._min - reach, box._max + reach);
        mRegions[mRegionCount++] = region;
        bool truncated = false;
        std::array<MWPhysics::RayCastingInterface::ActorCandidate, 12> storage;
        const auto candidates = world.queryActorBounds(region._min - reach, region._max + reach, storage, truncated);
        ++costs.poseQueries;
        costs.poseLimit += truncated;
        for (const auto& candidate : candidates)
        {
            const auto& actor = candidate.actor;
            const auto* node = actor.getRefData().getBaseNode();
            if (!node || !node->getNodeMask())
                continue;
            const auto targets = std::span(mTargets).first(mTargetCount);
            if (std::ranges::find(targets, node, &Target::root) != targets.end())
                continue;
            if (mTargetCount == mTargets.size())
            {
                ++costs.poseLimit;
                break;
            }
            const auto ref = actor.getCellRef().getRefNum();
            const auto id = (Id(static_cast<std::uint32_t>(ref.mContentFile)) << 32) | ref.mIndex;
            mTargets[mTargetCount++]
                = { node, id, candidate.ragdoll ? Surface::Ragdoll : Surface::Actor, actor == player };
        }
    }

    void LiquidTargets::visit(const osg::Node& node, const osg::Matrixd& matrix, LiquidCosts& costs)
    {
        if (costs.poseNodes >= 4096 || mParts.size() == maxParts)
        {
            ++costs.poseLimit;
            return;
        }
        ++costs.poseNodes;
        if (!(node.getNodeMask() & (Mask_Actor | Mask_Player | Mask_ActorPickOnly | Mask_Object | Mask_Scene)))
            return;
        if (const auto* drawable = node.asDrawable())
        {
            const auto& box = drawable->getBoundingBox();
            if (!box.valid())
                return;
            mParts.push_back({ drawable, matrix, SceneUtil::BatchStateUtil::transformBoundingBox(box, matrix) });
            return;
        }
        const auto* group = node.asGroup();
        if (!group || !group->getNumChildren())
            return;
        const auto* sw = node.asSwitch();
        const auto descend = [&](const osg::Matrixd& local) {
            for (unsigned i = 0; i < group->getNumChildren(); ++i)
            {
                if (costs.poseNodes >= 4096 || mParts.size() == maxParts)
                {
                    ++costs.poseLimit;
                    break;
                }
                if (!sw || sw->getValue(i))
                    visit(*group->getChild(i), local, costs);
            }
        };
        // A rig contains many plain groups, leaves and disabled branches.
        // Only a transform can change the matrix passed to its children.
        if (const auto* t = node.asTransform())
        {
            auto local = matrix;
            t->computeLocalToWorldMatrix(local, nullptr);
            descend(local);
        }
        else
            descend(matrix);
    }

    void LiquidTargets::prepare(Part& part, LiquidCosts& costs)
    {
        const auto* drawable = part.drawable;
        part.drawable = nullptr;
        const auto* geometry = drawable->asGeometry();
        if (const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(drawable))
            geometry = rig->getSourceGeometry().get();
        else if (const auto* morph = dynamic_cast<const SceneUtil::MorphGeometry*>(drawable))
            geometry = morph->getLastMorphedGeometry();
        if (!geometry)
            return;
        unsigned remaining = maxFaces - mFaces.size();
        if (geometry->getNumPrimitiveSets() > 64)
        {
            ++costs.poseLimit;
            return;
        }
        for (const auto& set : geometry->getPrimitiveSetList())
        {
            const unsigned upper = set->getNumIndices() / (set->getMode() == GL_TRIANGLES ? 3 : 1);
            if (upper > remaining)
            {
                ++costs.poseLimit;
                return;
            }
            remaining -= upper;
        }
        // PrimitiveFunctor follows the rendered skin and morph buffers. A
        // source mesh's bind-pose vertex array is not a valid contact surface.
        osg::TriangleFunctor<Faces> sink;
        sink.output = &mFaces;
        sink.limit = maxFaces;
        sink.rotationScale = part.matrix;
        part.first = mFaces.size();
        drawable->accept(sink);
        part.count = mFaces.size() - part.first;
        part.firstBlock = mBlocks.size();
        appendBlockBounds(std::span(mFaces).subspan(part.first), mBlocks);
        part.blockCount = mBlocks.size() - part.firstBlock;
        costs.poseFaces += part.count;
    }

    void LiquidTargets::intersect(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
        const Vec& from, const Vec& to, float size, bool ignorePlayer, Hit& hit, LiquidCosts& costs)
    {
        // The scenery sweep already cut the segment off at the first blocker.
        const Vec delta = to - from;
        const float length2 = delta.length2();
        if (length2 < 1e-8f || hit.surface == Surface::Invalid || hit.surface == Surface::Budget)
            return;
        float fraction = hit.surface == Surface::None
            ? 1.f
            : std::clamp(((hit.point + hit.normal * size - from) * delta) / length2, 0.f, 1.f);
        if (fraction <= 0)
            return;
        const auto box = sweptBox(from, from + delta * fraction, size + .05f);
        gather(world, player, box, costs);
        bool collided = false;
        for (auto& target : std::span(mTargets).first(mTargetCount))
        {
            if (target.player && ignorePlayer)
                continue;
            if (!target.prepared)
            {
                // A post-simulation ragdoll can lie outside an old skeletal
                // cull bound. Always derive its extent from the posed pieces.
                if (target.type != Surface::Ragdoll && target.root->isCullingActive())
                {
                    const auto& sphere = target.root->getBound();
                    float distance2 = 0;
                    for (int i = 0; i < 3; ++i)
                    {
                        const float c = sphere.center()[i];
                        const float d = c - std::clamp(c, box._min[i], box._max[i]);
                        distance2 += d * d;
                    }
                    if (sphere.valid() && distance2 > sphere.radius2())
                        continue;
                }
                target.first = mParts.size();
                visit(*target.root, osg::Matrixd::identity(), costs);
                target.count = mParts.size() - target.first;
                for (const auto& part : std::span(mParts).subspan(target.first))
                    target.bounds.expandBy(part.bounds);
                target.prepared = true;
            }
            if (!target.bounds.intersects(box))
                continue;
            for (auto& part : std::span(mParts).subspan(target.first, target.count))
            {
                if (!box.intersects(part.bounds))
                    continue;
                if (part.drawable)
                    prepare(part, costs);
                else
                    ++costs.poseReused;
                if (!part.count)
                    continue;
                if (costs.poseCandidates + part.count > 262144)
                {
                    ++costs.poseLimit;
                    return;
                }
                costs.poseCandidates += part.count;
                const auto faces = std::span(mFaces).subspan(part.first, part.count);
                const auto blocks = std::span(mBlocks).subspan(part.firstBlock, part.blockCount);
                const auto origin = part.matrix.getTrans();
                const Vec start = osg::Vec3d(from) - origin;
                const auto contact = intersectMesh(faces, start, start + delta, size, blocks, &costs.poseChecks);
                if (contact && contact->fraction <= fraction)
                {
                    fraction = contact->fraction;
                    hit = { target.type, Vec(origin + osg::Vec3d(contact->point)), contact->normal, target.id };
                    collided = true;
                }
            }
        }
        costs.poseHits += collided;
    }
}
