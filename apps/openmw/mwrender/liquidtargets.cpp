#include "liquidtargets.hpp"

#include <algorithm>
#include <cmath>

#include <osg/Geometry>
#include <osg/Switch>
#include <osg/TriangleFunctor>
#include <osg/TriangleIndexFunctor>

#include <components/esm/util.hpp>
#include <components/misc/constants.hpp>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/batchstream.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "actoranimation.hpp"
#include "cutsurface.hpp"
#include "liquidcoating.hpp"
#include "liquiddiagnostics.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr unsigned cachedVertices = 16384;

        Id receiver(const MWWorld::ConstPtr& ptr)
        {
            const auto ref = ptr.getCellRef().getRefNum();
            return (Id(static_cast<std::uint32_t>(ref.mContentFile)) << 32) | ref.mIndex;
        }

        float distanceSquared(const Vec& point, const osg::BoundingBox& box)
        {
            float distance2 = 0;
            for (int i = 0; i < 3; ++i)
            {
                const float c = point[i];
                const float d = c - std::clamp(c, box._min[i], box._max[i]);
                distance2 += d * d;
            }
            return distance2;
        }

        bool near(const osg::BoundingSphere& sphere, const osg::BoundingBox& box)
        {
            return !sphere.valid() || distanceSquared(sphere.center(), box) <= sphere.radius2();
        }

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
        struct IndexedFaces
        {
            const Vec* vertices;
            std::size_t vertexCount;
            std::vector<Triangle>* output;
            unsigned limit;
            const osg::Matrixf* transform = nullptr;
            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (output->size() == limit || a >= vertexCount || b >= vertexCount || c >= vertexCount)
                    return;
                if (transform)
                {
                    const auto& m = *transform;
                    output->push_back({ vertices[a] * m, vertices[b] * m, vertices[c] * m });
                }
                else
                    output->push_back({ vertices[a], vertices[b], vertices[c] });
            }
        };

        const osg::BoundingBox& tightDrawableBounds(const osg::Drawable& drawable)
        {
            if (const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(&drawable))
                if (const auto& tight = rig->getTightBoundingBox(); tight.valid())
                    return tight;
            return drawable.getBoundingBox();
        }
    }

    LiquidTargets::LiquidTargets()
    {
        mParts.reserve(maxParts);
        mFaces.reserve(maxFaces);
        mBlocks.reserve(maxFaces / trianglesPerBlock + maxParts);
        mHistory.reserve(maxParts);
        mOldFaces.reserve(maxFaces);
        mOldBlocks.reserve(maxFaces / trianglesPerBlock + maxParts);
        mVertexScratch.reserve(cachedVertices);
        mSkinScratch.reserve(cachedVertices);
        mPath.reserve(64);
    }

    void LiquidTargets::measure(BufferUsage& bytes) const
    {
        bytes.add(false, mParts, mFaces, mBlocks, mHistory, mOldFaces, mOldBlocks, mVertexScratch, mSkinScratch, mPath);
        for (const auto& entry : mResting)
            bytes.add(false, entry.parts);
    }

    void LiquidTargets::forget()
    {
        mHistory.clear();
        mOldFaces.clear();
        mOldBlocks.clear();
        for (auto& entry : mResting)
        {
            entry.skeleton = nullptr;
            entry.parts.clear();
        }
    }

    void LiquidTargets::finishFrame()
    {
        mHistory.clear();
        mOldFaces.clear();
        mOldBlocks.clear();
        for (auto& target : std::span(mTargets).first(mTargetCount))
        {
            for (auto& part : std::span(mParts).subspan(target.first, target.count))
                if (part.tracked)
                    mHistory.push_back({ target.id, part.key, part.matrix.getTrans(), part.first, part.count,
                        part.firstBlock, part.blockCount, part.bounds });
            target.root = nullptr;
            target.split = nullptr;
            target.sleeping = nullptr;
        }
        if (!mHistory.empty())
        {
            mFaces.swap(mOldFaces);
            mBlocks.swap(mOldBlocks);
        }
        for (auto& item : std::span(mItems).first(mItemCount))
            item = {};
        mItemCount = mItemRegionCount = 0;
        mRegionCount = mTargetCount = 0;
        mParts.clear();
        mPath.clear();
        mFaces.clear();
        mBlocks.clear();
    }

    std::span<const MWWorld::ConstPtr> LiquidTargets::looseItems(
        const MWBase::World& world, const osg::BoundingBox& box, LiquidCosts& costs)
    {
        // Keep Jolt's rigid shapes if the next sweep cannot afford to
        // test a full set of cached meshes. Actors never use this fallback.
        if (costs.poseCandidates > maxCandidates - maxFaces)
            return {};
        const auto found = [&]() { return std::span(mItems).first(mItemCount); };
        for (const auto& region : std::span(mItemRegions).first(mItemRegionCount))
            if (region.contains(box._min) && region.contains(box._max))
                return found();
        if (mItemRegionCount == mItemRegions.size())
        {
            ++costs.poseLimit;
            return found();
        }

        // Most inventory items have no Jolt body until the first impulse.
        // Restrict the read-only search to cells along the bulk trajectory.
        // Only bulk sweeps and the explicit point-burst pick request it.
        ++costs.itemQueries;
        float margin = .35f * meter;
        constexpr float maxPivot = 2 * meter;
        const Vec padding = Vec(1, 1, 1) * (maxPivot + margin);
        const osg::BoundingBox pivots(box._min - padding, box._max + padding);
        for (const auto* cell : world.getActiveCells())
        {
            if (cell->getCell()->isExterior())
            {
                const auto location = cell->getCell()->getExteriorCellLocation();
                const auto p = ESM::indexToPosition(location);
                const auto width = ESM::getCellSize(location.mWorldspace);
                if (p.x() > pivots.xMax() || p.y() > pivots.yMax() || p.x() + width < pivots.xMin()
                    || p.y() + width < pivots.yMin())
                    continue;
            }
            if (costs.itemCandidates == maxItems || mTargetCount == mTargets.size())
                break;
            cell->forEachConst([&](const MWWorld::ConstPtr& item) {
                const auto& data = item.getRefData();
                if (!pivots.contains(data.getPosition().asVec3()) || !data.isEnabled() || !item.getClass().isItem(item))
                    return true;
                const auto* node = data.getBaseNode();
                if (!node || !node->getNodeMask())
                    return true;
                const auto& bounds = node->getBound();
                const float distance2 = distanceSquared(bounds.center(), box);
                if (bounds.valid() && distance2 > bounds.radius2())
                {
                    // The padding is only for reusing the search. Spending
                    // mesh slots on it can hide the actual target on a shelf.
                    // Expanding a box by h can approach an omitted sphere by
                    // at most sqrt(3)*h, so half the gap is safe on all axes.
                    const float reach = bounds.radius() + 2 * margin;
                    if (distance2 < reach * reach)
                        margin = .5f * (std::sqrt(distance2) - bounds.radius());
                    return true;
                }
                if (std::ranges::find(found(), item) != found().end())
                    return true;
                if (costs.itemCandidates == maxItems || mTargetCount == mTargets.size())
                {
                    ++costs.poseLimit;
                    return false;
                }
                ++costs.itemCandidates;
                // Only suppress a rigid shape after all its nearby geometry
                // is usable. At the mesh budget a skipped item must still
                // stop the liquid in the same scenery cast.
                const auto before = costs.poseLimit;
                const auto first = mFaces.size();
                Target target{ node, receiver(item), Surface::Prop, false };
                prepare(target, costs);
                for (auto& part : std::span(mParts).subspan(target.first, target.count))
                    prepare(target, part, costs);
                if (costs.poseLimit == before && mFaces.size() > first)
                {
                    mItems[mItemCount++] = item;
                    mTargets[mTargetCount++] = target;
                }
                return true;
            });
        }
        // Round towards the query at large exterior coordinates.
        auto& cached = mItemRegions[mItemRegionCount++];
        for (int i = 0; i < 3; ++i)
        {
            cached._min[i] = std::nextafter(box._min[i] - margin, box._min[i]);
            cached._max[i] = std::nextafter(box._max[i] + margin, box._max[i]);
        }
        return found();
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
        const Vec pad = Vec(1, 1, 1) * (.45f * meter);
        const Vec reach = Vec(1, 1, 1) * (.55f * meter);
        const osg::BoundingBox region(box._min - pad, box._max + pad);
        mRegions[mRegionCount++] = region;
        bool truncated = false;
        std::array<MWPhysics::RayCastingInterface::ActorCandidate, 64> storage;
        const auto candidates = world.queryActorBounds(region._min - reach, region._max + reach, storage, truncated);
        ++costs.poseQueries;
        costs.poseLimit += truncated;
        costs.crowdLimit += truncated;
        const Vec hullMargin = Vec(1, 1, 1) * (.35f * meter);
        for (const auto& candidate : candidates)
        {
            // A broad-phase margin can contain several more layers of
            // ragdolls. Keep only the ones whose padded hull reaches the
            // cached region. Another region will query its own neighbours.
            osg::BoundingBox hull;
            if (candidate.ragdoll && candidate.bounds.valid())
            {
                hull.set(candidate.bounds._min - hullMargin, candidate.bounds._max + hullMargin);
                if (!hull.intersects(region))
                    continue;
            }
            const auto& actor = candidate.actor;
            const auto* node = actor.getRefData().getBaseNode();
            if (!node || !node->getNodeMask())
                continue;
            const auto targets = std::span(mTargets).first(mTargetCount);
            if (auto it = std::ranges::find(targets, node, &Target::root); it != targets.end())
            {
                if (hull.valid())
                    it->hullBounds.expandBy(hull);
                continue;
            }
            if (mTargetCount == mTargets.size())
            {
                ++costs.poseLimit;
                break;
            }
            const ActorAnimation* split = nullptr;
            const ActorAnimation* sleeping = nullptr;
            if (candidate.ragdoll)
            {
                const auto* animation
                    = dynamic_cast<const ActorAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(actor));
                if (animation && animation->getAlpha() <= 0)
                    continue;
                if (animation && animation->requiresActiveRagdollBounds())
                    split = animation;
                else if (animation && animation->isRagdollAsleep() && animation->getSkeleton())
                    sleeping = animation;
            }
            auto& target = mTargets[mTargetCount++];
            target = { node, receiver(actor), candidate.ragdoll ? Surface::Ragdoll : Surface::Actor, actor == player,
                split };
            target.hullBounds = hull;
            if (sleeping)
            {
                target.sleeping = sleeping;
                const auto* skeleton = sleeping->getSkeleton();
                const auto& last = mResting[target.id % mResting.size()];
                // This is a conservative culling hint only. The intersection
                // still uses this frame's meshes, never a frozen collider.
                if (last.skeleton.get() == skeleton && last.pose == skeleton->getPoseVersion()
                    && last.structure == skeleton->getStructureVersion() && last.cull == skeleton->getCullCacheVersion())
                {
                    osg::Matrixd local;
                    node->computeLocalToWorldMatrix(local, nullptr);
                    if (last.matrix == local)
                        target.bounds = last.bounds;
                }
            }
        }
    }

    void LiquidTargets::visit(const osg::Node& node, const osg::Matrixd& matrix, LiquidCosts& costs,
        const LiquidRegions& regions, std::uintptr_t branch)
    {
        if (costs.poseNodes >= maxNodes || mParts.size() == maxParts)
        {
            ++costs.poseLimit;
            return;
        }
        ++costs.poseNodes;
        // Batched rigid objects keep their source mesh under the same
        // pick-only mask used by the grab and melee intersection visitors.
        if (!(node.getNodeMask()
                & (Mask_Actor | Mask_Player | Mask_ActorPickOnly | Mask_Object | Mask_ObjectPickOnly | Mask_Static
                    | Mask_Scene)))
            return;
        // A shared mesh may occur on both arms. Never interpolate a sweep
        // between different branches, including a replacement after a cut.
        branch = (branch * 1000003u) ^ reinterpret_cast<std::uintptr_t>(&node);
        if (const auto* drawable = node.asDrawable())
        {
            const auto& box = tightDrawableBounds(*drawable);
            if (!box.valid() || (regions.actor && !regions.actor->isVisibleForIntersection(mPath)))
                return;
            mParts.push_back({ drawable, matrix, SceneUtil::BatchStateUtil::transformBoundingBox(box, matrix), branch,
                regions.at(mPath) });
            return;
        }
        const auto* group = node.asGroup();
        if (!group || !group->getNumChildren())
            return;
        if (!regions.actor && group->isCullingActive() && !group->getBound().valid())
            return;
        const auto* sw = node.asSwitch();
        if (regions.actor)
            mPath.push_back(const_cast<osg::Node*>(&node));
        const auto descend = [&](const osg::Matrixd& local) {
            for (unsigned i = 0; i < group->getNumChildren(); ++i)
            {
                if (costs.poseNodes >= maxNodes || mParts.size() == maxParts)
                {
                    ++costs.poseLimit;
                    break;
                }
                if (!sw || sw->getValue(i))
                    visit(*group->getChild(i), local, costs, regions, branch);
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
        if (regions.actor)
            mPath.pop_back();
    }

    bool LiquidTargets::reuseParts(Target& target, LiquidCosts& costs)
    {
        // gather() matched the pose, structure, visibility revision and root matrix.
        // Another body may have claimed this direct-mapped slot since then.
        const auto& last = mResting[target.id % mResting.size()];
        if (last.parts.empty() || last.parts.size() > maxParts - mParts.size()
            || last.skeleton.get() != target.sleeping->getSkeleton())
            return false;
        for (std::size_t i = 0; i < last.parts.size(); ++i)
        {
            const auto& part = last.parts[i];
            const auto* node = part.source.get();
            if (!node || !node->getNumParents() || node->getNodeMask() != part.mask
                || tightDrawableBounds(*node) != part.local)
            {
                mParts.resize(target.first);
                return false;
            }
            mParts.push_back({ node, part.matrix, part.bounds, part.key, 0, 0, 0, 0, 0, static_cast<int>(i) });
        }
        target.count = mParts.size() - target.first;
        target.prepared = true;
        costs.restingParts += target.count;
        return true;
    }

    void LiquidTargets::prepare(Target& target, LiquidCosts& costs)
    {
        target.first = mParts.size();
        if (target.sleeping && target.bounds.valid() && reuseParts(target, costs))
            return;
        const unsigned before = costs.poseLimit;
        visit(*target.root, osg::Matrixd::identity(), costs, LiquidRegions(target.split));
        target.count = mParts.size() - target.first;
        target.bounds.init();
        for (const auto& part : std::span(mParts).subspan(target.first))
            target.bounds.expandBy(part.bounds);
        target.prepared = true;
        if (target.sleeping && target.count && costs.poseLimit == before)
        {
            auto& last = mResting[target.id % mResting.size()];
            const auto* skeleton = target.sleeping->getSkeleton();
            last.skeleton = skeleton;
            last.pose = skeleton->getPoseVersion();
            last.structure = skeleton->getStructureVersion();
            last.cull = skeleton->getCullCacheVersion();
            last.matrix.makeIdentity();
            target.root->asTransform()->computeLocalToWorldMatrix(last.matrix, nullptr);
            last.bounds = target.bounds;
            last.parts.clear();
            if (target.count <= maxRestingParts && !skeleton->getActive())
            {
                last.parts.reserve(target.count);
                auto parts = std::span(mParts).subspan(target.first, target.count);
                for (std::size_t i = 0; i < parts.size(); ++i)
                {
                    auto& part = parts[i];
                    part.restingIndex = static_cast<int>(i);
                    last.parts.push_back({ part.drawable, part.matrix, part.bounds,
                        tightDrawableBounds(*part.drawable), part.key, part.drawable->getNodeMask() });
                }
            }
        }
    }

    void LiquidTargets::prepare(Target& target, Part& part, LiquidCosts& costs)
    {
        const auto* drawable = part.drawable;
        part.drawable = nullptr;
        const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(drawable);
        const auto* morph = !rig ? dynamic_cast<const SceneUtil::MorphGeometry*>(drawable) : nullptr;
        const auto* geometry = rig ? rig->getSourceGeometry().get()
            : morph                ? morph->getLastMorphedGeometry()
                                   : drawable->asGeometry();
        if (!geometry)
            return;
        unsigned remaining = maxFaces - mFaces.size();
        unsigned indices = 0;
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
            indices += set->getNumIndices();
        }
        part.first = mFaces.size();
        bool gathered = false;
        if (rig || morph || (drawable->asGeometry() && !dynamic_cast<const CutSurface*>(drawable)))
        {
            const osg::Vec3f* vertsPtr = nullptr;
            std::size_t vertCount = 0;
            osg::Matrixf localToRig;
            SceneUtil::BatchReadGuard guard;
            bool ok = false;
            if (rig)
            {
                // Re-evaluating an expired skin stream can require the entire
                // source array. Rig influence indices are 16-bit.
                const auto* source = geometry->getVertexArray();
                if (source && source->getNumElements() > 65536)
                {
                    ++costs.poseLimit;
                    return;
                }
                ok = rig->readSkinnedPositions(vertsPtr, vertCount, localToRig, mSkinScratch, guard);
            }
            else if (const auto* arr = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
                arr && !arr->empty())
            {
                vertsPtr = arr->asVector().data();
                vertCount = arr->size();
                ok = true;
            }
            if (ok && vertsPtr && vertCount)
            {
                // A few faces may use high indices in a large shared array.
                // In that case transform only the referenced corners. Neither
                // the allocation nor the work should scale with unused vertices.
                const bool cache = vertCount <= std::min(cachedVertices, indices);
                osg::TriangleIndexFunctor<IndexedFaces> sink;
                osg::Matrixf transform(part.matrix);
                transform.setTrans(0.f, 0.f, 0.f);
                const bool local = !localToRig.isIdentity();
                if (local)
                    transform.preMult(localToRig);
                if (cache)
                {
                    mVertexScratch.resize(vertCount);
                    if (!local)
                    {
                        for (std::size_t i = 0; i < vertCount; ++i)
                            mVertexScratch[i] = osg::Matrixf::transform3x3(vertsPtr[i], transform);
                    }
                    else
                    {
                        for (std::size_t i = 0; i < vertCount; ++i)
                            mVertexScratch[i] = vertsPtr[i] * transform;
                    }
                    sink.vertices = mVertexScratch.data();
                }
                else
                {
                    sink.vertices = vertsPtr;
                    sink.transform = &transform;
                }
                sink.vertexCount = vertCount;
                sink.output = &mFaces;
                sink.limit = maxFaces;
                geometry->accept(sink);
                gathered = true;
            }
        }
        if (!gathered)
        {
            // PrimitiveFunctor follows the rendered skin and morph buffers. A
            // source mesh's bind-pose vertex array is not a valid contact surface.
            osg::TriangleFunctor<Faces> sink;
            sink.output = &mFaces;
            sink.limit = maxFaces;
            sink.rotationScale = part.matrix;
            drawable->accept(sink);
        }
        part.count = mFaces.size() - part.first;
        part.firstBlock = mBlocks.size();
        appendBlockBounds(std::span(mFaces).subspan(part.first), mBlocks);
        part.blockCount = mBlocks.size() - part.firstBlock;
        if (part.blockCount)
        {
            // Influence bounds can enclose an entire skeleton for a small
            // sleeve. Use the actual triangles for all subsequent queries.
            osg::BoundingBox local;
            for (const auto& block : std::span(mBlocks).subspan(part.firstBlock))
                local.expandBy(block);
            const auto origin = part.matrix.getTrans();
            part.bounds.set(Vec(origin + local._min), Vec(origin + local._max));
            if (target.sleeping && part.restingIndex >= 0)
            {
                auto& last = mResting[target.id % mResting.size()];
                const auto index = static_cast<std::size_t>(part.restingIndex);
                if (last.skeleton.get() == target.sleeping->getSkeleton() && index < last.parts.size()
                    && last.parts[index].source.get() == drawable)
                    last.parts[index].bounds = part.bounds;
            }
        }
        costs.poseFaces += part.count;
    }

    void LiquidTargets::intersect(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
        const Vec& from, const Vec& to, float size, bool ignorePlayer, const Sweep& sweep, SweepHit& hit,
        LiquidCosts& costs)
    {
        const Vec delta = to - from;
        const float length2 = delta.length2();
        const bool moving = sweep.dt > 0;
        if ((size <= 0 && length2 < 1e-8f) || hit.surface == Surface::Invalid || hit.surface == Surface::Budget)
            return;
        // A scenery hit limits the search, even if a moving target behind
        // it was closer to the sphere during the previous animation pose.
        float fraction = hit.fraction >= 0 ? hit.fraction
            : hit.surface == Surface::None
            ? 1.f
            : std::clamp(((hit.point + hit.normal * size - from) * delta) / std::max(1e-10f, length2), 0.f, 1.f);
        if (fraction <= 0)
            return;
        const float reach = size * sweep.shape.bound() + .05f;
        const auto narrow = sweptBox(from, from + delta * fraction, reach);
        const auto box = moving ? sweptBox(from, from + delta * fraction, reach + motionReach(sweep.dt)) : narrow;
        gather(world, player, box, costs);
        bool collided = false;
        for (auto& target : std::span(mTargets).first(mTargetCount))
        {
            if ((target.player && ignorePlayer) || (target.type == Surface::Prop && !moving && !sweep.pickItems)
                || std::ranges::find(sweep.ignored, target.id) != sweep.ignored.end())
                continue;
            const bool resting = target.sleeping != nullptr;
            const auto& queryBox = resting ? narrow : box;
            if (!target.prepared)
            {
                if (target.bounds.valid() && !target.bounds.intersects(queryBox))
                {
                    ++costs.sleepCulls;
                    continue;
                }
                if (target.type == Surface::Ragdoll && target.hullBounds.valid()
                    && !target.hullBounds.intersects(queryBox))
                {
                    ++costs.boundsCulls;
                    continue;
                }
                // A post-simulation ragdoll can lie outside an old skeletal
                // cull bound. Always derive its extent from the posed pieces.
                if (target.type != Surface::Ragdoll && target.root->isCullingActive()
                    && !near(target.root->getBound(), queryBox))
                    continue;
                prepare(target, costs);
            }
            if (!target.bounds.intersects(queryBox))
                continue;
            for (auto& part : std::span(mParts).subspan(target.first, target.count))
            {
                if (!queryBox.intersects(part.bounds))
                    continue;
                if (part.drawable)
                    prepare(target, part, costs);
                else
                    ++costs.poseReused;
                if (!part.count)
                    continue;
                auto previous = mHistory.end();
                if (moving && !resting)
                {
                    part.tracked = true;
                    previous = std::ranges::find_if(mHistory, [&](const Previous& p) {
                        return p.owner == target.id && p.key == part.key && p.count == part.count;
                    });
                }
                // Do not charge the entire mesh against the triangle budget
                // when only the speculative motion margin touched it.
                auto bounds = part.bounds;
                if (previous != mHistory.end())
                    bounds.expandBy(previous->bounds);
                if (!bounds.intersects(narrow))
                {
                    ++costs.boundsCulls;
                    continue;
                }
                if (costs.poseCandidates + part.count > maxCandidates)
                {
                    ++costs.poseLimit;
                    continue;
                }
                costs.poseCandidates += part.count;
                const auto faces = std::span(mFaces).subspan(part.first, part.count);
                const auto blocks = std::span(mBlocks).subspan(part.firstBlock, part.blockCount);
                const auto origin = part.matrix.getTrans();
                const Vec start = osg::Vec3d(from) - origin;
                std::optional<Intersection> contact;
                if (previous != mHistory.end())
                {
                    const MeshPose old{ std::span(mOldFaces).subspan(previous->first, previous->count),
                        std::span(mOldBlocks).subspan(previous->firstBlock, previous->blockCount) };
                    contact = intersectMovingMesh(old, { faces, blocks }, previous->origin - origin, start,
                        start + delta, size, sweep, &costs.poseChecks);
                    ++costs.movingParts;
                }
                else
                    contact = intersectMesh(faces, start, start + delta, size, blocks, &costs.poseChecks, sweep.shape);
                if (contact && contact->fraction <= fraction)
                {
                    fraction = contact->fraction;
                    hit = { { target.type, Vec(origin + osg::Vec3d(contact->point)), contact->normal, target.id,
                                part.region },
                        contact->velocity, 0, moving ? fraction : -1.f };
                    collided = true;
                }
            }
        }
        costs.poseHits += collided;
    }
}
