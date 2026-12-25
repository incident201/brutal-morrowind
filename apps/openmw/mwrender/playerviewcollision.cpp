#include "playerviewcollision.hpp"

#include "../mwphysics/raycasting.hpp"
#include "decapitation.hpp"
#include "npcanimation.hpp"
#include <Jolt/Geometry/ClosestPoint.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollideSphereVsTriangles.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <components/misc/convert.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <tuple>
#include <utility>

namespace MWRender
{
    namespace
    {
        bool resolveNodePath(osg::Node* leaf, const osg::Node* requiredAncestor, osg::NodePath& outPath)
        {
            outPath.clear();
            if (!leaf)
                return false;
            bool singleParentChain = true;
            bool foundRequired = (requiredAncestor == nullptr);
            osg::Node* cur = leaf;
            while (cur)
            {
                outPath.push_back(cur);
                if (cur == requiredAncestor)
                    foundRequired = true;
                const unsigned int np = cur->getNumParents();
                if (np == 0)
                    break;
                if (np > 1)
                {
                    singleParentChain = false;
                    break;
                }
                cur = cur->getParent(0);
            }
            if (singleParentChain)
            {
                if (!foundRequired)
                {
                    outPath.clear();
                    return false;
                }
                std::reverse(outPath.begin(), outPath.end());
                return true;
            }
            outPath.clear();
            const auto paths = leaf->getParentalNodePaths();
            for (const auto& candidate : paths)
            {
                if (!requiredAncestor
                    || std::find(candidate.begin(), candidate.end(), requiredAncestor) != candidate.end())
                {
                    outPath = candidate;
                    return true;
                }
            }
            return false;
        }
    }

    void PlayerViewCollision::resetPose()
    {
        mPreviousShift = {};
        for (auto& attachment : mParts)
        {
            // The next full rig has new drawables and skin bindings. Only
            // the last set of hulls per slot can survive a view transition.
            attachment.mSource = nullptr;
            attachment.mSkins.clear();
        }
    }

    void PlayerViewCollision::updateParts(const NpcAnimation& player)
    {
        const DecapitationGeometry::BoneWorld bones
            = [&player](std::string_view name) { return player.getBoneWorldMatrix(name); };
        for (int slot = 0; slot < ESM::PRT_Count; ++slot)
        {
            const auto* part = player.getPart(static_cast<ESM::PartReferenceType>(slot));
            osg::Node* node = part ? part->getNode().get() : nullptr;
            auto& attachment = mParts[slot];
            if (!node || !node->getNodeMask())
            {
                attachment.mSource = nullptr;
                attachment.mPieces.clear();
                attachment.mSkins.clear();
                continue;
            }
            std::optional<osg::Matrixd> cachedSlotWorld;
            bool slotWorldResolved = false;
            const auto frame = [&](const std::string& bone) -> std::optional<osg::Matrixd> {
                if (!bone.empty())
                    return bones(bone);
                if (!slotWorldResolved)
                {
                    slotWorldResolved = true;
                    if (resolveNodePath(node, nullptr, mScratchPath))
                        cachedSlotWorld = SceneUtil::computeLocalToWorldUnmasked(mScratchPath);
                }
                return cachedSlotWorld;
            };
            if (node != attachment.mSource.get())
            {
                // Capture each attachment only once. A seamless body may span
                // many joints, so split the visible skin by its own weights.
                // A rigid grip stays together even on a mirrored mount.
                attachment.mSource = node;
                auto previous = std::exchange(attachment.mPieces, {});
                attachment.mSkins.clear();
                std::vector<DecapitationGeometry::Snapshot> snapshots;
                DecapitationGeometry::SnapshotVisitor visitor(snapshots, bones, osg::Matrixf(), false);
                visitor.setNodeMaskOverride(0u);
                visitor.snapshot(node);
                std::map<std::string, std::vector<osg::Vec3f>> groups;
                for (const auto& snapshot : snapshots)
                {
                    auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(snapshot.sourceDrawable.get());
                    if (rig && rig->getInfluencingBoneNames().size() > 1)
                    {
                        osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> faces;
                        snapshot.geometry->accept(faces);
                        auto& skin = attachment.mSkins.emplace_back();
                        skin.mRig = rig;
                        skin.mFaces = std::move(faces.triangles);
                    }
                    if (rig && slot != ESM::PRT_Weapon && slot != ESM::PRT_Shield)
                    {
                        for (const auto& vertex : rig->collectDominantBoneVertices(snapshot.sourcePath, bones))
                            groups[vertex.mBoneName].push_back(vertex.mPosition);
                    }
                    else if (const auto* vertices
                        = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray()))
                    {
                        auto& group = groups[{}];
                        group.insert(group.end(), vertices->begin(), vertices->end());
                    }
                }
                for (const auto& [name, vertices] : groups)
                {
                    const auto initial = frame(name);
                    if (!initial || vertices.size() < 4)
                        continue;
                    JPH::Array<JPH::Vec3> points;
                    points.reserve(vertices.size());
                    for (const auto& vertex : vertices)
                    {
                        const auto p = osg::Vec3d(vertex) - initial->getTrans();
                        if (std::isfinite(p.length2()))
                            points.emplace_back(float(p.x()), float(p.y()), float(p.z()));
                    }
                    if (points.size() < 4)
                        continue;
                    // Even identical equipment can deform with the pose. Compare
                    // the actual inputs in the same frame used by the camera
                    // query, allowing for world-space float roundoff. Keep the
                    // original reference pose so errors cannot accumulate.
                    const auto cached = std::find_if(previous.begin(), previous.end(),
                        [&](const Piece& piece) { return piece.mBone == name; });
                    if (cached != previous.end() && cached->mPoints.size() == points.size())
                    {
                        const auto rotation
                            = Misc::Convert::toJolt((cached->mInitialInverse * *initial).getRotate()).Normalized();
                        constexpr float tolerance = .02f;
                        if (std::equal(points.begin(), points.end(), cached->mPoints.begin(),
                                [&](JPH::Vec3Arg point, JPH::Vec3Arg old) {
                                    return point.IsClose(rotation * old, tolerance * tolerance);
                                }))
                        {
                            attachment.mPieces.push_back(std::move(*cached));
                            continue;
                        }
                    }
                    const auto hull = JPH::ConvexHullShapeSettings(points, .15f).Create();
                    if (hull.HasError())
                        continue;
                    auto& piece = attachment.mPieces.emplace_back();
                    piece.mInitialInverse = osg::Matrixd::inverse(*initial);
                    piece.mBone = name;
                    piece.mPoints = std::move(points);
                    piece.mShape.mShape = hull.Get();
                }
            }
            // Update rigid piece world bounds first; skinned cross-joint geometry is snapshotted
            // lazily in resolve() only for attachments near the camera eye.
            for (auto& skin : attachment.mSkins)
            {
                skin.mVertices.clear();
                skin.mBounds.SetEmpty();
            }
            for (auto& piece : attachment.mPieces)
            {
                piece.mBounds.SetEmpty();
                const auto current = frame(piece.mBone);
                if (!current)
                    continue;
                const auto rotation = (piece.mInitialInverse * *current).getRotate();
                const auto origin = current->getTrans();
                piece.mShape.SetWorldTransform(JPH::RVec3(origin.x(), origin.y(), origin.z()),
                    Misc::Convert::toJolt(rotation).Normalized(), JPH::Vec3::sReplicate(1.f));
                piece.mBounds = piece.mShape.GetWorldSpaceBounds();
            }
        }
    }

    PlayerViewGaze PlayerViewGaze::fromHead(const osg::Vec3d& neck, const osg::Quat& eyes, double minDroop,
        double recovery, const osg::Quat& standing)
    {
        const double pitch = std::min(-minDroop, osg::DegreesToRadians(MaxUpPitch));
        // Clearance follows the same orientation blend as the rendered
        // view. At the end of recovery the head no longer steers the eyes.
        osg::Quat view;
        view.slerp(recovery, osg::Quat(pitch, osg::Vec3d(1., 0., 0.)) * eyes, standing);
        return { neck, view * osg::Vec3d(0., 1., 0.) };
    }

    osg::Vec3d PlayerViewGaze::correction(const osg::Vec3d& eye) const
    {
        // Shortest displacement to the side of the forbidden cone. A zero
        // direction means this skeleton has no neck to exclude.
        const auto offset = mNeck - eye;
        const double forward = mHighestForward * offset;
        if (forward <= 0.)
            return {};
        auto lateral = offset - mHighestForward * forward;
        const double length = lateral.normalize();
        static const double along = std::sin(osg::DegreesToRadians(MinNeckAngle));
        static const double across = std::cos(osg::DegreesToRadians(MinNeckAngle));
        const double inside = forward * along - length * across;
        if (inside <= 0.)
            return {};
        if (length < .001)
            return mHighestForward * (forward + .02);
        return (mHighestForward * along - lateral * across) * (inside + .02);
    }

    JPH::Vec3 PlayerViewSkin::escapeFromInside(JPH::Vec3Arg eye, float radius) const
    {
        if (mVertices.empty() || !mBounds.Contains(eye))
            return JPH::Vec3::sZero();

        // A second impact during get-up can carry the eye all the way
        // through a skinned cuirass between two spine hulls. A triangle
        // contact alone misses the interior once the near plane fits inside.
        // Use the winding of the posed surface, also for mirrored equipment.
        double halfAngle = 0.;
        float nearest = std::numeric_limits<float>::max();
        auto exit = JPH::Vec3::sZero();
        for (const auto& face : mFaces)
        {
            if (std::max({ face[0], face[1], face[2] }) >= mVertices.size())
                continue;
            const auto a = mVertices[face[0]] - eye;
            const auto b = mVertices[face[1]] - eye;
            const auto c = mVertices[face[2]] - eye;
            if ((b - a).Cross(c - a).IsNearZero())
                continue;
            const double la = a.Length(), lb = b.Length(), lc = c.Length();
            halfAngle += std::atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
            JPH::uint32 feature;
            const auto delta = JPH::ClosestPoint::GetClosestPointOnTriangle(a, b, c, feature);
            if (delta.LengthSq() < nearest)
            {
                nearest = delta.LengthSq();
                exit = delta;
            }
        }
        if (std::abs(halfAngle) <= osg::PI)
            return JPH::Vec3::sZero();
        return exit + exit.NormalizedOr(JPH::Vec3::sZero()) * (radius + .015f);
    }

    osg::Vec3d PlayerViewCollision::resolve(const NpcAnimation& player, const osg::Vec3d& eye, float radius,
        const MWPhysics::RayCastingInterface& world, int mask, const PlayerViewGaze& gaze)
    {
        updateParts(player);
        const DecapitationGeometry::BoneWorld bones
            = [&player](std::string_view name) { return player.getBoneWorldMatrix(name); };
        const JPH::Vec3 eyeJolt(float(eye.x()), float(eye.y()), float(eye.z()));
        const osg::Vec3d initialGaze = gaze.correction(eye);
        const double initialGazeError = initialGaze.length2();
        const double initialGazeLen = std::isfinite(initialGazeError) ? std::sqrt(initialGazeError) : 0.0;
        const double searchReach
            = std::max(48.0, double(radius) * 6.0 + mPreviousShift.length() + initialGazeLen + 24.0);
        const float searchReach2 = static_cast<float>(searchReach * searchReach);
        for (int slot = 0; slot < ESM::PRT_Count; ++slot)
        {
            auto& attachment = mParts[slot];
            osg::Node* node = attachment.mSource.get();
            if (!node || attachment.mSkins.empty())
                continue;
            JPH::AABox coarseBounds;
            for (const auto& piece : attachment.mPieces)
                if (piece.mBounds.IsValid())
                    coarseBounds.Encapsulate(piece.mBounds);
            if (coarseBounds.IsValid())
            {
                if (coarseBounds.GetSqDistanceTo(eyeJolt) > searchReach2)
                    continue;
            }
            else
            {
                const osg::BoundingSphere& localSphere = node->getBound();
                if (localSphere.valid() && resolveNodePath(node, nullptr, mScratchPath))
                {
                    const osg::Matrixd localToWorld = SceneUtil::computeLocalToWorldUnmasked(mScratchPath);
                    const osg::Vec3d center = osg::Vec3d(localSphere.center()) * localToWorld;
                    const double scale = std::max({ localToWorld.getScale().x(), localToWorld.getScale().y(),
                        localToWorld.getScale().z(), 1.0 });
                    const double boundRadius = double(localSphere.radius()) * scale;
                    const double maxDist = boundRadius + searchReach;
                    if ((center - eye).length2() > maxDist * maxDist)
                        continue;
                }
            }
            // A triangle spanning two bones moves between their hulls.
            // Query the current skinned positions without copying materials
            // or building a mesh shape every frame.
            for (auto& skin : attachment.mSkins)
            {
                auto* rig = skin.mRig.get();
                if (!rig)
                    continue;
                if (!resolveNodePath(rig, node, mScratchPath))
                    continue;
                const auto posed = rig->snapshotWorldGeometry(mScratchPath, bones, true);
                const auto* positions = posed ? dynamic_cast<const osg::Vec3Array*>(posed->getVertexArray()) : nullptr;
                if (!positions)
                    continue;
                skin.mVertices.reserve(positions->size());
                for (const auto& position : *positions)
                {
                    const auto vertex = Misc::Convert::toJolt<JPH::Vec3>(position);
                    skin.mVertices.push_back(vertex);
                    skin.mBounds.Encapsulate(vertex);
                }
            }
        }
        JPH::SphereShape camera(radius);
        camera.SetEmbedded();
        JPH::CollideShapeSettings settings;
        settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
        const auto penetration = [&](const osg::Vec3d& point) {
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
            const JPH::RVec3 origin(point.x(), point.y(), point.z());
            const JPH::Vec3 originF(origin);
            const float radiusSq = radius * radius;
            std::optional<JPH::CollideSphereVsTriangles> triangles;
            for (const auto& attachment : mParts)
            {
                for (const auto& piece : attachment.mPieces)
                {
                    if (piece.mBounds.GetSqDistanceTo(originF) < radiusSq)
                        piece.mShape.CollideShape(&camera, JPH::Vec3::sReplicate(1.f),
                            JPH::RMat44::sTranslation(origin), settings, origin, hits);
                }
                // Skin across a joint may protrude between both rigid hulls.
                // Reuse the topology, and reject entire distant skins at once.
                for (const auto& skin : attachment.mSkins)
                {
                    if (skin.mVertices.empty() || skin.mBounds.GetSqDistanceTo(originF) >= radiusSq)
                        continue;
                    if (!triangles)
                        triangles.emplace(&camera, JPH::Vec3::sReplicate(1.f), JPH::Vec3::sReplicate(1.f),
                            JPH::Mat44::sTranslation(originF), JPH::Mat44::sIdentity(), JPH::SubShapeID{}, settings,
                            hits);
                    const auto& v = skin.mVertices;
                    for (const auto& face : skin.mFaces)
                        if (std::max({ face[0], face[1], face[2] }) < v.size())
                            triangles->Collide(v[face[0]], v[face[1]], v[face[2]], 7, {});
                }
            }
            if (!hits.HadHit() || hits.mHit.mPenetrationDepth <= 0.f)
            {
                // Only test solid interiors for otherwise clear candidates.
                for (const auto& attachment : mParts)
                    for (const auto& skin : attachment.mSkins)
                    {
                        const auto escape = skin.escapeFromInside(JPH::Vec3(origin), radius);
                        if (!escape.IsNearZero())
                            return osg::Vec3d(Misc::Convert::toOsg(escape));
                    }
                // A loose prop can enter the near plane between frames.
                const auto hit = world.castSphere(point, point, radius, mask);
                if (hit.mHit)
                    return osg::Vec3d(hit.mHitPos) + osg::Vec3d(hit.mHitNormal) * (radius + .02) - point;
                return osg::Vec3d();
            }
            const auto displacement
                = -hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()) * (hits.mHit.mPenetrationDepth + .015f);
            return osg::Vec3d(Misc::Convert::toOsg(displacement));
        };
        const osg::Vec3d first = penetration(eye);
        if (!std::isfinite(first.length2()) || !std::isfinite(initialGazeError)
            || (first.length2() == 0. && initialGazeError == 0.))
        {
            mPreviousShift = {};
            return eye;
        }

        // Retract when the hand closes on the face. Keep the eye on its side
        // of any wall, including the floor on a sloping landing.
        osg::Vec3d best = eye;
        double bestDepth = first.length2();
        double bestGazeError = initialGazeError;
        double bestCost = 0.;
        const auto fit = [&](osg::Vec3d delta, bool correctGaze = false) {
            osg::Vec3d center = eye;
            for (int pass = 0; pass < 10; ++pass)
            {
                if (!std::isfinite(delta.x()) || !std::isfinite(delta.y()) || !std::isfinite(delta.z()))
                    return;
                const osg::Vec3d target = center + delta;
                const auto hit = world.castSphere(center, target, radius, mask);
                center = hit.mHit ? osg::Vec3d(hit.mHitPos) + osg::Vec3d(hit.mHitNormal) * (radius + .02) : target;
                delta = penetration(center);
                const double depth = delta.length2();
                if (!std::isfinite(depth))
                    return;
                const osg::Vec3d shift = center - eye;
                const double cost = shift.length2() + (shift - mPreviousShift).length2();
                const auto correction = gaze.correction(center);
                const double gazeError = correction.length2();
                if (!std::isfinite(gazeError))
                    return;
                // Solid clearance is mandatory. Among equally clear positions,
                // preserve the line of sight, then minimize eye travel.
                if (std::tie(depth, gazeError, cost) < std::tie(bestDepth, bestGazeError, bestCost))
                {
                    best = center;
                    bestDepth = depth;
                    bestGazeError = gazeError;
                    bestCost = cost;
                }
                if (depth == 0.)
                {
                    if (!correctGaze || gazeError == 0.)
                        return;
                    delta = correction;
                }
                if (hit.mHit)
                {
                    const osg::Vec3d normal(hit.mHitNormal);
                    const osg::Vec3d tangent = delta - normal * std::min(delta * normal, 0.);
                    const double distance2 = delta.length2();
                    if (distance2 > 0.)
                    {
                        const double denom = std::max(tangent * delta, .2 * distance2);
                        delta = denom > 0. ? tangent * (distance2 / denom) : osg::Vec3d();
                    }
                    else
                    {
                        delta = osg::Vec3d();
                    }
                }
            }
        };
        fit(first);
        if (mPreviousShift.length2() > .01 && (best - eye - mPreviousShift).length2() > 1.)
            fit(mPreviousShift * .8);
        if (bestGazeError > 0.)
            fit((best - eye) + gaze.correction(best));
        if (bestDepth > 0. || bestGazeError > 0. || (best - eye).length2() > 4. * radius * radius)
        {
            // Alternating closest points can get trapped between two
            // opposing surfaces (for example a gauntlet and the cuirass).
            // Project from both sides of their shared tangent plane.
            const auto normal = first.length2() > 0. ? first : gaze.correction(eye);
            const osg::Vec3d tangent = std::abs(normal.z()) < .8 * normal.length()
                ? normal ^ osg::Vec3d(0, 0, 1) : normal ^ osg::Vec3d(1, 0, 0);
            osg::Vec3d along = tangent, across = normal ^ tangent;
            along.normalize();
            across.normalize();
            const double distance = radius * 2. + first.length();
            for (const osg::Vec3d& axis : { along, -along, across, -across })
                fit(axis * distance);
            if (bestDepth > 0. || bestGazeError > 0.)
                for (const osg::Vec3d& axis : { along + across, along - across, across - along, -along - across })
                    fit(axis * distance);
        }
        // A wall can stop the gaze correction at a clear position that
        // still faces the neck. As a last resort, slide along that wall
        // using the same clearance checks and iteration limit.
        if (bestDepth == 0. && bestGazeError > 0.)
            fit((best - eye) + gaze.correction(best), true);
        mPreviousShift = best - eye;
        return best;
    }
}
