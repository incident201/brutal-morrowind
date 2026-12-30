#include "object.hpp"
#include "scenery.hpp"
#include "sackjoint.hpp"
#include "dynamics.hpp"
#include "mtphysics.hpp"
#include "../mwworld/class.hpp"

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadbook.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/nifosg/nifloader.hpp>
#include <components/nifosg/particle.hpp>
#include "objectkick.hpp"
#include "dynamictransform.hpp"
#include <components/resource/physicsshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace MWPhysics
{
    namespace
    {
        JPH::Quat safeNormalizedQuat(const osg::Quat& rotation)
        {
            const JPH::Quat q = Misc::Convert::toJolt(rotation);
            const float lenSq = q.LengthSq();
            if (!std::isfinite(lenSq) || lenSq <= 1e-12f)
                return JPH::Quat::sIdentity();
            return q / std::sqrt(lenSq);
        }
    }

    Object::Object(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
        osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler)
        : PtrHolder(ptr, osg::Vec3f())
        , mShapeInstance(std::move(shapeInstance))
        , mSolid(true)
        , mScale(ptr.getCellRef().getScale())
        , mStaticLayer(ObjectLayers::fromCollisionType(collisionType))
        , mPosition(ptr.getRefData().getPosition().asVec3())
        , mRotation(rotation)
        , mTaskScheduler(scheduler)
        , mCollidedWith(ScriptedCollisionType_None)
    {
        createStatic();
    }

    Object::~Object()
    {
        if (mCollidedWith != ScriptedCollisionType_None)
            mTaskScheduler->untrackCollidedObject(this);
        removeSackJoint(false);
        mTaskScheduler->destroyCollisionObject(mMovementHull);
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
    }

    bool Object::isPaperProp(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty())
            return false;
        if (ptr.getType() == ESM::REC_BOOK)
        {
            if (const auto* book = ptr.get<ESM::Book>()->mBase; book && book->mData.mIsScroll)
                return true;
        }
        const auto modelView = ptr.getClass().getModel(ptr);
        const std::string_view model = modelView.empty() ? std::string_view{} : modelView.value();
        const std::string id = Misc::StringUtils::lowerCase(ptr.getCellRef().getRefId().toString());
        const auto hasWord = [](std::string_view text) {
            for (const std::string_view word : { "scroll", "paper", "parchment", "note", "letter", "sheet", "pamphlet" })
                if (text.find(word) != std::string_view::npos)
                    return true;
            return false;
        };
        return hasWord(model) || hasWord(id);
    }

    JPH::ShapeRefC Object::scaledShape(bool movement) const
    {
        const float scale = isDynamic() ? mScale / mDynamicInitialScale : mScale;
        const JPH::Shape* shape = isDynamic() ? mDynamicShape.GetPtr()
            : (!movement && mMovementHull ? mShapeInstance->mRigidSurface : mShapeInstance->mCollisionShape).GetPtr();
        if (!shape)
            return nullptr;
        float combinedScale = scale;
        if (shape->GetSubType() == JPH::EShapeSubType::Scaled)
        {
            const auto* existing = static_cast<const JPH::ScaledShape*>(shape);
            const JPH::Vec3 prev = existing->GetScale();
            if (std::abs(prev.GetX() - prev.GetY()) < 1e-4f && std::abs(prev.GetX() - prev.GetZ()) < 1e-4f)
            {
                combinedScale *= prev.GetX();
                shape = existing->GetInnerShape();
            }
        }
        if (!std::isfinite(combinedScale) || combinedScale <= 1e-4f)
            combinedScale = 1.f;
        if (std::abs(combinedScale - 1.f) < 1e-5f)
            return shape;
        const JPH::Vec3 s = JPH::Vec3::sReplicate(combinedScale);
        if (!shape->IsValidScale(s))
            return shape;
        return new JPH::ScaledShape(shape, s);
    }

    void Object::createStatic()
    {
        const bool detailed = mStaticLayer == ObjectLayers::WORLD && mShapeInstance->mRigidSurface
            && (getPtr().getType() == ESM::REC_STAT || (getPtr().getType() == ESM::REC_ACTI && !isAnimated()));
        const auto create = [&](JPH::ObjectLayer layer) {
            JPH::BodyCreationSettings settings(scaledShape(layer == ObjectLayers::MOVEMENT_HULL),
                Misc::Convert::toJolt<JPH::RVec3>(mPosition), safeNormalizedQuat(mRotation),
                JPH::EMotionType::Static, layer);
            settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
            auto* body = mTaskScheduler->createPhysicsBody(settings);
            mTaskScheduler->addCollisionObject(body);
            return body;
        };
        if (detailed)
            mMovementHull = create(ObjectLayers::MOVEMENT_HULL);
        try
        {
            mPhysicsBody = create(detailed ? ObjectLayers::RIGID_SURFACE : mStaticLayer);
        }
        catch (...)
        {
            mTaskScheduler->destroyCollisionObject(mMovementHull);
            mMovementHull = nullptr;
            throw;
        }
    }

    // Dynamic bodies (makeStatic, makeDynamic, applyDynamicImpulse) are
    // derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    bool Object::makeStatic()
    {
        if (!isDynamic())
            return true;
        const auto savedDynamicShape = std::exchange(mDynamicShape, nullptr);
        const float savedDynamicMass = std::exchange(mDynamicMass, 0.f);
        JPH::Body* const oldBody = mPhysicsBody;
        JPH::Body* const oldMovementHull = mMovementHull;
        mPhysicsBody = nullptr;
        mMovementHull = nullptr;
        try
        {
            createStatic();
        }
        catch (const std::exception& e)
        {
            mPhysicsBody = oldBody;
            mMovementHull = oldMovementHull;
            mDynamicShape = savedDynamicShape;
            mDynamicMass = savedDynamicMass;
            Log(Debug::Error) << "Failed to revert dynamic object '" << getPtr().getCellRef().getRefId()
                              << "' to static: " << e.what();
            return false;
        }
        catch (...)
        {
            mPhysicsBody = oldBody;
            mMovementHull = oldMovementHull;
            mDynamicShape = savedDynamicShape;
            mDynamicMass = savedDynamicMass;
            throw;
        }
        removeSackJoint(false);
        mTaskScheduler->destroyCollisionObject(oldMovementHull);
        mTaskScheduler->destroyCollisionObject(oldBody);
        mMassPropertiesDirty = false;
        mSheet = false;
        mSheetNormal = JPH::Vec3::sAxisZ();
        mDynamicTransformReady = false;
        return true;
    }

    JPH::ShapeRefC Object::itemHull(
        const std::vector<osg::Vec3f>& vertices, float scale, bool release, JPH::AABox& bounds)
    {
        if (!(scale > 0.f) || !std::isfinite(scale))
            throw std::runtime_error("Invalid dynamic item scale");
        JPH::ConvexHullShapeSettings hull;
        hull.mPoints.reserve(vertices.size());
        hull.mMaxConvexRadius = release ? .15f : .05f;
        hull.mHullTolerance = release ? .05f : .03f;
        for (const auto& vertex : vertices)
        {
            const auto point = Misc::Convert::toJolt<JPH::Vec3>(vertex);
            if (point.IsNaN() || point.Abs().ReduceMax() > 4096.f)
                throw std::runtime_error("Invalid dynamic item vertex");
            const auto scaled = point * scale;
            if (!std::isfinite(scaled.Abs().ReduceMax()))
                throw std::runtime_error("Non-finite scaled dynamic item vertex");
            hull.mPoints.push_back(scaled);
            bounds.Encapsulate(scaled);
        }
        if (hull.mPoints.size() >= 192)
        {
            JPH::UnorderedSet<JPH::Vec3> seen;
            seen.reserve(hull.mPoints.size());
            std::size_t count = 0;
            for (const auto& pt : hull.mPoints)
                if (seen.insert(pt).second)
                    hull.mPoints[count++] = pt;
            hull.mPoints.resize(count);
        }
        // Preserve the open interior basin of recessed platters, plates and bowls.
        // A single convex hull spans across the raised rim and seals the cavity,
        // causing small items seated inside the basin to interpenetrate deeply and
        // eject the platter straight over/through them on impact.
        // Low-poly Morrowind platters/plates typically triangulate their flat bottom
        // from an inner ring (r ~ 0.55..0.80) with only 0..2 vertices near the center,
        // and oval platters have low side rims alongside taller end handles.
        if (!release && hull.mPoints.size() >= 16)
        {
            const JPH::Vec3 ext = bounds.GetExtent();
            const float minHoriz = std::min(ext.GetX(), ext.GetY());
            const float height = bounds.mMax.GetZ() - bounds.mMin.GetZ();
            if (minHoriz >= 4.f && height >= 1.4f && ext.GetZ() <= 14.f && minHoriz >= ext.GetZ() * 1.15f)
            {
                const JPH::Vec3 center = bounds.GetCenter();
                const float invX = 1.f / ext.GetX();
                const float invY = 1.f / ext.GetY();
                float inner62MaxZ = -std::numeric_limits<float>::max();
                float inner78MaxZ = -std::numeric_limits<float>::max();
                float inner85MaxZ = -std::numeric_limits<float>::max();
                unsigned inner62Count = 0;
                unsigned inner78Count = 0;
                unsigned inner85Count = 0;
                for (const auto& pt : hull.mPoints)
                {
                    const float nx = (pt.GetX() - center.GetX()) * invX;
                    const float ny = (pt.GetY() - center.GetY()) * invY;
                    const float r2 = nx * nx + ny * ny;
                    if (r2 <= 0.85f * 0.85f)
                    {
                        inner85MaxZ = std::max(inner85MaxZ, pt.GetZ());
                        ++inner85Count;
                        if (r2 <= 0.78f * 0.78f)
                        {
                            inner78MaxZ = std::max(inner78MaxZ, pt.GetZ());
                            ++inner78Count;
                            if (r2 <= 0.62f * 0.62f)
                            {
                                inner62MaxZ = std::max(inner62MaxZ, pt.GetZ());
                                ++inner62Count;
                            }
                        }
                    }
                }
                const float coreMaxZ = inner78Count >= 3 ? inner78MaxZ : inner85MaxZ;
                const float cavityDepth = bounds.mMax.GetZ() - coreMaxZ;
                const bool innerCavityClear = inner62Count == 0
                    || (inner62MaxZ - bounds.mMin.GetZ()) <= height * 0.55f;
                if (inner85Count >= 1 && innerCavityClear
                    && cavityDepth >= std::max(0.8f, height * 0.35f)
                    && (coreMaxZ - bounds.mMin.GetZ()) <= height * 0.55f)
                {
                    const float highThresh = coreMaxZ + cavityDepth * 0.25f;
                    unsigned quadMask = 0;
                    float highMinR = std::numeric_limits<float>::max();
                    for (const auto& pt : hull.mPoints)
                    {
                        if (pt.GetZ() >= highThresh)
                        {
                            const float nx = (pt.GetX() - center.GetX()) * invX;
                            const float ny = (pt.GetY() - center.GetY()) * invY;
                            highMinR = std::min(highMinR, std::hypot(nx, ny));
                            const unsigned q = (nx >= 0.f ? 1u : 0u) | (ny >= 0.f ? 2u : 0u);
                            quadMask |= (1u << q);
                        }
                    }
                    if (quadMask == 0xFu && highMinR >= 0.58f)
                    {
                        // Keep the base slab strictly flush with the visual basin floor (never
                        // extrude upward into flat seated rings/amulets).
                        const float baseTop = coreMaxZ + 0.05f;
                        JPH::ConvexHullShapeSettings baseSettings;
                        baseSettings.mMaxConvexRadius = 0.05f;
                        baseSettings.mHullTolerance = 0.03f;
                        for (const auto& pt : hull.mPoints)
                            if (pt.GetZ() <= baseTop)
                                baseSettings.mPoints.push_back(pt);
                        const float baseThick = baseTop - bounds.mMin.GetZ();
                        if (baseSettings.mPoints.size() >= 4 && baseThick < 0.25f)
                        {
                            const float lift = std::min(0.25f, cavityDepth * 0.15f + baseThick) - baseThick;
                            if (lift > 0.02f)
                            {
                                const std::size_t n = baseSettings.mPoints.size();
                                baseSettings.mPoints.reserve(n * 2);
                                for (std::size_t i = 0; i < n; ++i)
                                    baseSettings.mPoints.push_back(
                                        baseSettings.mPoints[i] + JPH::Vec3(0.f, 0.f, lift));
                            }
                        }
                        auto baseShape = baseSettings.mPoints.size() >= 4 ? baseSettings.Create()
                                                                          : JPH::Shape::ShapeResult{};
                        if (baseShape.IsValid() && baseShape.Get()->GetVolume() > 0.0001f)
                        {
                            JPH::StaticCompoundShapeSettings compound;
                            compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), baseShape.Get());
                            // Build a watertight closed ring of rim wall segments by clustering
                            // perimeter vertices into angular stations sorted around 360 deg and
                            // spanning every consecutive pair (station[i], station[(i+1) % N]).
                            // Fixed angular buckets fail on elongated octagonal/rectangular platters
                            // whose long straight sides have vertices only at the corners, leaving
                            // wide gaps in the middle of both side walls.
                            const float rimInnerR = std::clamp(highMinR - 0.10f, 0.58f, 0.80f);
                            const float rimInnerR2 = rimInnerR * rimInnerR;
                            struct RimPoint
                            {
                                float angle;
                                JPH::Vec3 pt;
                                bool high;
                            };
                            std::vector<RimPoint> rimPts;
                            rimPts.reserve(hull.mPoints.size());
                            for (const auto& pt : hull.mPoints)
                            {
                                const float nx = (pt.GetX() - center.GetX()) * invX;
                                const float ny = (pt.GetY() - center.GetY()) * invY;
                                if (nx * nx + ny * ny < rimInnerR2)
                                    continue;
                                rimPts.push_back({ std::atan2(ny, nx), pt, pt.GetZ() > baseTop + 0.15f });
                            }
                            std::sort(rimPts.begin(), rimPts.end(),
                                [](const RimPoint& a, const RimPoint& b) { return a.angle < b.angle; });
                            struct Station
                            {
                                float angle = 0.f;
                                std::vector<JPH::Vec3> pts;
                                bool hasHigh = false;
                            };
                            std::vector<Station> stations;
                            constexpr float clusterStep = 0.34f; // <= ~18 stations around 2*pi
                            for (const auto& rp : rimPts)
                            {
                                if (stations.empty() || rp.angle - stations.back().angle > clusterStep)
                                    stations.push_back({ rp.angle, { rp.pt }, rp.high });
                                else
                                {
                                    stations.back().pts.push_back(rp.pt);
                                    stations.back().hasHigh = stations.back().hasHigh || rp.high;
                                }
                            }
                            if (stations.size() >= 2
                                && (stations.front().angle + 2.f * 3.14159265f - stations.back().angle) <= clusterStep)
                            {
                                auto& first = stations.front();
                                const auto& last = stations.back();
                                first.pts.insert(first.pts.end(), last.pts.begin(), last.pts.end());
                                first.hasHigh = first.hasHigh || last.hasHigh;
                                stations.pop_back();
                            }
                            // Keep only stations that carry raised rim geometry so every consecutive
                            // pair forms a continuous solid wall spanning straight sides without gaps.
                            std::erase_if(stations, [](const Station& st) { return !st.hasHigh; });
                            int addedRims = 0;
                            if (stations.size() >= 4)
                            {
                                const std::size_t nSt = stations.size();
                                for (std::size_t s = 0; s < nSt; ++s)
                                {
                                    const auto& stA = stations[s];
                                    const auto& stB = stations[(s + 1) % nSt];
                                    JPH::ConvexHullShapeSettings rim;
                                    rim.mMaxConvexRadius = 0.05f;
                                    rim.mHullTolerance = 0.03f;
                                    const auto appendStation = [&](const Station& st) {
                                        for (const auto& pt : st.pts)
                                        {
                                            rim.mPoints.push_back(pt);
                                            if (pt.GetZ() > baseTop + 0.15f)
                                            {
                                                // Project raised rim vertices down to the platter bottom
                                                // and add a thin inward support point if needed so single-sheet
                                                // straight rim walls always have solid 3D thickness.
                                                rim.mPoints.push_back(
                                                    JPH::Vec3(pt.GetX(), pt.GetY(), bounds.mMin.GetZ()));
                                                const float dx = pt.GetX() - center.GetX();
                                                const float dy = pt.GetY() - center.GetY();
                                                const float len = std::hypot(dx, dy);
                                                if (len > 2.f)
                                                {
                                                    const float inset = std::min(1.0f, len * 0.12f);
                                                    const float scaleIn = (len - inset) / len;
                                                    const float ix = center.GetX() + dx * scaleIn;
                                                    const float iy = center.GetY() + dy * scaleIn;
                                                    rim.mPoints.push_back(JPH::Vec3(ix, iy, bounds.mMin.GetZ()));
                                                    rim.mPoints.push_back(JPH::Vec3(ix, iy, pt.GetZ()));
                                                }
                                            }
                                        }
                                    };
                                    appendStation(stA);
                                    appendStation(stB);
                                    auto rimRes = rim.Create();
                                    if (rimRes.IsValid() && rimRes.Get()->GetVolume() > 0.0001f)
                                    {
                                        compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), rimRes.Get());
                                        ++addedRims;
                                    }
                                }
                            }
                            if (addedRims >= 4 && addedRims == static_cast<int>(stations.size()))
                            {
                                auto compoundRes = compound.Create();
                                if (compoundRes.IsValid() && compoundRes.Get()->GetVolume() > 0.0001f)
                                    return compoundRes.Get();
                            }
                        }
                    }
                }
            }
        }
        // Preserve the narrow central stem of tall floor candelabra and lamp stands.
        // A single convex hull spans directly from the wide tripod base to the wide
        // upper candle crown, creating a solid prism that falsely collides with the
        // first-person camera sphere and nearby geometry along the slender pole.
        if (!release && hull.mPoints.size() >= 12)
        {
            const JPH::Vec3 ext = bounds.GetExtent();
            const float maxHoriz = std::max(ext.GetX(), ext.GetY());
            const float height = bounds.mMax.GetZ() - bounds.mMin.GetZ();
            if (height >= 40.f && maxHoriz >= 6.f && ext.GetZ() >= maxHoriz * 1.4f)
            {
                const float zMin = bounds.mMin.GetZ();
                const float zMax = bounds.mMax.GetZ();
                const JPH::Vec3 center = bounds.GetCenter();
                const float baseCutZ = zMin + height * 0.24f;
                const float crownCutZ = zMax - height * 0.24f;
                float midMaxR = 0.f;
                float baseMaxR = 0.f;
                float crownMaxR = 0.f;
                float stemSumX = 0.f, stemSumY = 0.f;
                unsigned midCount = 0;
                for (const auto& pt : hull.mPoints)
                {
                    const float r = std::hypot(pt.GetX() - center.GetX(), pt.GetY() - center.GetY());
                    const float z = pt.GetZ();
                    if (z <= baseCutZ)
                        baseMaxR = std::max(baseMaxR, r);
                    else if (z >= crownCutZ)
                        crownMaxR = std::max(crownMaxR, r);
                    else
                    {
                        midMaxR = std::max(midMaxR, r);
                        stemSumX += pt.GetX();
                        stemSumY += pt.GetY();
                        ++midCount;
                    }
                }
                const float stemLimit = maxHoriz * 0.48f;
                const bool hasWideBase = baseMaxR >= maxHoriz * 0.65f;
                const bool hasWideCrown = crownMaxR >= maxHoriz * 0.65f;
                if ((hasWideBase || hasWideCrown) && midMaxR <= stemLimit)
                {
                    const float stemX = midCount > 0 ? (stemSumX / float(midCount)) : center.GetX();
                    const float stemY = midCount > 0 ? (stemSumY / float(midCount)) : center.GetY();
                    const float stemR = std::clamp(midMaxR > 0.f ? midMaxR : 2.f, 1.4f, stemLimit);
                    const bool includeCrown = hasWideCrown || crownMaxR > stemR + 1.5f;
                    const auto buildSection = [&](float zLo, float zHi, bool padUpward) -> JPH::ShapeRefC {
                        JPH::ConvexHullShapeSettings sec;
                        sec.mMaxConvexRadius = 0.05f;
                        sec.mHullTolerance = 0.03f;
                        float secMinZ = std::numeric_limits<float>::max();
                        float secMaxZ = -std::numeric_limits<float>::max();
                        for (const auto& pt : hull.mPoints)
                        {
                            if (pt.GetZ() >= zLo && pt.GetZ() <= zHi)
                            {
                                sec.mPoints.push_back(pt);
                                secMinZ = std::min(secMinZ, pt.GetZ());
                                secMaxZ = std::max(secMaxZ, pt.GetZ());
                            }
                        }
                        if (sec.mPoints.size() < 4)
                            return {};
                        if (secMaxZ - secMinZ < 1.2f)
                        {
                            const float dz = (1.2f - (secMaxZ - secMinZ)) * (padUpward ? 1.f : -1.f);
                            const std::size_t n = sec.mPoints.size();
                            sec.mPoints.reserve(n * 2);
                            for (std::size_t i = 0; i < n; ++i)
                                sec.mPoints.push_back(sec.mPoints[i] + JPH::Vec3(0.f, 0.f, dz));
                        }
                        auto res = sec.Create();
                        if (res.IsValid() && res.Get()->GetVolume() > 0.0001f)
                            return res.Get();
                        return {};
                    };

                    // Use an octagonal prism for the central stem so it stays
                    // watertight even when the NIF shaft only has end-cap rings.
                    const float stemLoZ = hasWideBase ? (zMin + height * 0.10f) : zMin;
                    const float stemHiZ = includeCrown ? (zMax - height * 0.10f) : zMax;
                    JPH::ConvexHullShapeSettings stemHull;
                    stemHull.mMaxConvexRadius = 0.05f;
                    stemHull.mHullTolerance = 0.03f;
                    stemHull.mPoints.reserve(16);
                    for (int k = 0; k < 8; ++k)
                    {
                        const float angle = float(k) * (2.f * 3.14159265f / 8.f);
                        const float px = stemX + std::cos(angle) * stemR;
                        const float py = stemY + std::sin(angle) * stemR;
                        stemHull.mPoints.push_back(JPH::Vec3(px, py, stemLoZ));
                        stemHull.mPoints.push_back(JPH::Vec3(px, py, stemHiZ));
                    }
                    auto stemRes = stemHull.Create();
                    JPH::ShapeRefC baseShape
                        = hasWideBase ? buildSection(zMin - 0.1f, baseCutZ, true) : JPH::ShapeRefC{};
                    JPH::ShapeRefC crownShape
                        = includeCrown ? buildSection(crownCutZ, zMax + 0.1f, false) : JPH::ShapeRefC{};
                    if (stemRes.IsValid() && stemRes.Get()->GetVolume() > 0.0001f
                        && (!hasWideBase || baseShape) && (!includeCrown || crownShape))
                    {
                        JPH::StaticCompoundShapeSettings compound;
                        if (baseShape)
                            compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), baseShape);
                        compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), stemRes.Get());
                        if (crownShape)
                            compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), crownShape);
                        auto compoundRes = compound.Create();
                        if (compoundRes.IsValid() && compoundRes.Get()->GetVolume() > 0.0001f)
                            return compoundRes.Get();
                    }
                }
            }
        }
        // Razor-thin blades, plates and parchment sheets can have a collision
        // half-thickness < 0.3u, allowing heavy contacts to push their COM across
        // a one-sided static floor triangle in a single solver step. Guarantee a
        // safe minimum collision thickness while NEVER extending below the authored
        // resting bottom (origMinZ) so plates/books on shelves/tables do not spawn
        // intersecting their supporting surface.
        constexpr float minHalfThickness = 0.85f;
        const float origMinZ = bounds.mMin.GetZ();
        const JPH::Vec3 ext = bounds.GetExtent();
        for (int axis = 0; axis < 3; ++axis)
        {
            if (ext[axis] >= minHalfThickness)
                continue;
            const float delta = minHalfThickness - ext[axis];
            const std::size_t baseCount = hull.mPoints.size();
            hull.mPoints.reserve(baseCount * 2);
            if (axis == 2)
            {
                // Expand thin Z-axis upward only so the resting base stays flush.
                const JPH::Vec3 upOffset(0.f, 0.f, 2.f * delta);
                for (std::size_t i = 0; i < baseCount; ++i)
                    hull.mPoints.push_back(hull.mPoints[i] + upOffset);
                bounds.mMax.SetZ(bounds.mMax.GetZ() + 2.f * delta);
            }
            else
            {
                JPH::Vec3 offset = JPH::Vec3::sZero();
                offset.SetComponent(axis, delta);
                for (std::size_t i = 0; i < baseCount; ++i)
                {
                    const JPH::Vec3 p = hull.mPoints[i];
                    hull.mPoints[i] = p + offset;
                    hull.mPoints.push_back(p - offset);
                }
                bounds.ExpandBy(offset);
            }
        }
        auto result = hull.Create();
        // Long blades with a thicker crossguard/pommel pass the AABB extent check
        // above while the blade around the COM still has innerRadius < 0.5u,
        // letting a heavy crate crush the COM across a one-sided floor triangle.
        // Guarantee a minimum inner radius (~1.0u) around a clamped center so we
        // never push padded points below the resting base origMinZ.
        constexpr float minInnerRadius = 1.0f;
        if (result.IsValid() && result.Get()->GetInnerRadius() < minInnerRadius)
        {
            JPH::Vec3 com = result.Get()->GetCenterOfMass();
            if (com.GetZ() - minInnerRadius < origMinZ)
                com.SetZ(origMinZ + minInnerRadius);
            for (int axis = 0; axis < 3; ++axis)
            {
                JPH::Vec3 d = JPH::Vec3::sZero();
                d.SetComponent(axis, minInnerRadius);
                hull.mPoints.push_back(com + d);
                hull.mPoints.push_back(com - d);
            }
            // Jolt caches Create() even when mPoints changes. Retain the
            // original shape if rebuilding with the padded points fails.
            hull.ClearCachedResult();
            auto padded = hull.Create();
            if (padded.IsValid())
                result = std::move(padded);
        }
        if (result.IsValid() && result.Get()->GetVolume() > 0.0001f && result.Get()->GetInnerRadius() > 0.001f)
            return result.Get();
        return {};
    }

    void Object::createDynamic(float mass, const std::vector<osg::Vec3f>& vertices, const ReleasedHull* release)
    {
        if (!mPhysicsBody)
            throw std::runtime_error("Dynamic item requires an existing physics body");
        if (!std::isfinite(mass) || mass <= 0.f || mass > 500.f || (release && mass < 0.05f))
            throw std::runtime_error("Invalid dynamic item mass");

        JPH::ShapeRefC shape;
        JPH::AABox bounds;
        if (release)
        {
            shape = release->mShape;
            bounds = release->mBounds;
        }
        else if (mScenery)
            shape = sceneryShape();
        else if (vertices.size() >= 4 && vertices.size() <= 262144)
            shape = mTaskScheduler->getItemHull(vertices, mScale, false, bounds);
        else
        {
            const auto* original = mPhysicsBody->GetShape();
            bounds = original->GetLocalBounds();
            bounds.Translate(original->GetCenterOfMass());
            if (original->GetType() == JPH::EShapeType::Convex)
                shape = original;
        }

        if (!shape)
        {
            // Flat or degenerate meshes need a non-zero moment of inertia and
            // an inner radius for the continuous collision sweep.
            const auto extent = JPH::Vec3::sClamp(bounds.GetExtent(), JPH::Vec3::sReplicate(0.5f),
                JPH::Vec3::sReplicate(256.f));
            shape = new JPH::RotatedTranslatedShape(bounds.GetCenter(), JPH::Quat::sIdentity(),
                new JPH::BoxShape(extent, 0.05f));
        }

        // Jolt takes the model origin in creation settings. Velocities and
        // interpolation, on the other hand, are defined at the center of mass.
        const auto rotation = mPhysicsBody->GetRotation();
        JPH::BodyCreationSettings settings(shape, mPhysicsBody->GetPosition(), rotation,
            JPH::EMotionType::Dynamic, mScenery ? ObjectLayers::FURNITURE : ObjectLayers::PROP);
        // Released motion is validated and applied by setReleasedObjectMotion
        // after the world reference and its owner have both been resolved.
        const bool paper = !mScenery && !release && isPaperProp(getPtr());
        JPH::Vec3 sheetNormal = JPH::Vec3::sAxisZ();
        bool isSheet = false;
        if (paper)
        {
            const JPH::Vec3 ext = shape->GetLocalBounds().GetExtent();
            const float ax[3] = { ext.GetX(), ext.GetY(), ext.GetZ() };
            int minAxis = 0;
            if (ax[1] < ax[minAxis])
                minAxis = 1;
            if (ax[2] < ax[minAxis])
                minAxis = 2;
            const float maxAxis = std::max({ ax[0], ax[1], ax[2] });
            // Flat sheets / unrolled notes / open parchment: thin along one axis.
            if (ax[minAxis] <= 2.5f && maxAxis >= ax[minAxis] * 2.5f)
            {
                isSheet = true;
                sheetNormal = minAxis == 0 ? JPH::Vec3::sAxisX()
                    : (minAxis == 1 ? JPH::Vec3::sAxisY() : JPH::Vec3::sAxisZ());
            }
        }
        if (mScenery)
            configureFurnishing(settings, mass);
        else
            configureProp(settings, mass, release != nullptr, isSheet);
        settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));

        JPH::Body* body = mTaskScheduler->createPhysicsBody(settings);
        mTaskScheduler->destroyCollisionObject(mMovementHull);
        mMovementHull = nullptr;
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
        mPhysicsBody = body;
        mDynamicMass = mass;
        mDynamicInitialScale = mScale;
        mDynamicShape = shape;
        mSheet = isSheet;
        mSheetNormal = sheetNormal;
        mDynamicTransform = body->GetWorldTransform();
        mDynamicTransformReady = false;
        mTaskScheduler->addCollisionObject(body, true);
    }

    void Object::makeDynamic(float mass)
    {
        if (!isDynamic())
            createDynamic(mass, {});
    }

    void Object::makeReleasedDynamic(float mass, const ReleasedHull& hull)
    {
        if (isDynamic())
            throw std::runtime_error("Released equipment already has a rigid body");
        createDynamic(mass, {}, &hull);
    }

    void Object::makeGrabbableDynamic(float mass, const std::vector<osg::Vec3f>& vertices)
    {
        mass = std::clamp(mass, .03f, 500.f);
        if (!isDynamic())
            createDynamic(mass, vertices);
        else
        {
            restoreDynamicProperties(mass);
            if (mPhysicsBody)
            {
                mPhysicsBody->ResetMotion();
                mTaskScheduler->bodies().ActivateBody(getPhysicsBody());
            }
        }
    }

    void Object::restoreDynamicProperties(float mass)
    {
        if (!isDynamic() || !std::isfinite(mass))
            return;
        mass = std::clamp(mass, .03f, 500.f);
        mDynamicMass = mass;
        if (!mPhysicsBody || !mPhysicsBody->IsDynamic())
        {
            mMassPropertiesDirty = true;
            return;
        }
        const auto configure = [this](JPH::Body& part, float weight) {
            auto properties = part.GetShape()->GetMassProperties();
            properties.ScaleToMass(weight);
            auto* motion = part.GetMotionProperties();
            motion->SetMassProperties(JPH::EAllowedDOFs::All, properties);
            if (mScenery)
            {
                const auto steps = furnishingIterations(weight);
                motion->SetNumVelocityStepsOverride(steps.velocity);
                motion->SetNumPositionStepsOverride(steps.position);
            }
        };
        const float fraction = mSack ? mScenery->sections->baseFraction : 1.f;
        configure(*mPhysicsBody, mass * fraction);
        if (mSack)
            configure(*mSack->tip, mass * (1.f - fraction));
        mMassPropertiesDirty = false;
    }

    void Object::syncDynamicMassProperties()
    {
        if (mMassPropertiesDirty && isSimulatingDynamic())
            restoreDynamicProperties(mDynamicMass);
    }

    osg::Vec3f Object::getDynamicHalfExtents() const
    {
        if (!mPhysicsBody)
            return {};
        return Misc::Convert::toOsg(mPhysicsBody->GetShape()->GetLocalBounds().GetExtent());
    }

    JPH::Vec3 Object::getDynamicCenterWorldOffset(const osg::Quat& rotation) const
    {
        if (!mPhysicsBody)
            return JPH::Vec3::sZero();
        return Misc::Convert::toJolt(rotation) * mPhysicsBody->GetShape()->GetCenterOfMass();
    }

    void Object::applyDynamicImpulse(const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin)
    {
        if (!isDynamic() || !mPhysicsBody || !mPhysicsBody->IsDynamic())
            return;
        if (mass != mDynamicMass)
            restoreDynamicProperties(mass);
        const auto push = [&](JPH::Body& part, float fraction) {
            mTaskScheduler->bodies().ActivateBody(part.GetID());
            ObjectKick::apply(part, Misc::Convert::toJolt<JPH::Vec3>(impulse) * fraction, contactOrigin
                ? std::optional(Misc::Convert::toJolt<JPH::RVec3>(*contactOrigin)) : std::nullopt);
            const auto velocity = part.GetLinearVelocity();
            if (velocity.LengthSq() > 1400.f * 1400.f)
                part.SetLinearVelocity(velocity.Normalized() * 1400.f);
        };
        if (!mSack)
            return push(*mPhysicsBody, 1.f);
        // Share a centred impulse by weight. Bias an actual contact towards
        // the nearer half without injecting extra linear momentum.
        const auto& sections = *mScenery->sections;
        float fraction = sections.baseFraction;
        if (contactOrigin)
        {
            const auto p = JPH::Vec3(mPhysicsBody->GetWorldTransform().InversedRotationTranslation()
                * Misc::Convert::toJolt<JPH::RVec3>(*contactOrigin));
            const float distance = (Misc::Convert::toOsg(p) / mScale - sections.pivot) * sections.axis;
            fraction = std::clamp(fraction - .45f * distance / sections.halfBand, .18f, .86f);
        }
        push(*mPhysicsBody, fraction);
        push(*mSack->tip, 1.f - fraction);
    }

    void Object::captureDynamicTransform()
    {
        std::lock_guard lock(mPositionMutex);
        if (!isDynamic() || !mPhysicsBody || mTransformUpdatePending || mScaleUpdatePending)
            return;
        const auto transform = mPhysicsBody->GetWorldTransform();
        mDynamicTransformReady |= transform != mDynamicTransform;
        mDynamicTransform = transform;
        mPosition = Misc::Convert::toOsg(transform.GetTranslation());
        mRotation = Misc::Convert::toOsg(transform.GetQuaternion());
    }

    bool Object::takeDynamicTransforms(const JPH::RMat44& renderedCenterOfMass,
        JPH::RMat44& authoritative, JPH::RMat44& rendered, bool& authoritativeChanged)
    {
        std::lock_guard lock(mPositionMutex);
        if (!isDynamic() || !mPhysicsBody || mTransformUpdatePending || mScaleUpdatePending)
            return false;
        authoritative = mPhysicsBody->GetWorldTransform();
        rendered = dynamicItemRoot(renderedCenterOfMass, mPhysicsBody->GetShape()->GetCenterOfMass(), 1.f);
        authoritativeChanged = mDynamicTransformReady || authoritative != mDynamicTransform;
        mDynamicTransform = authoritative;
        mDynamicTransformReady = false;
        mPosition = Misc::Convert::toOsg(authoritative.GetTranslation());
        mRotation = Misc::Convert::toOsg(authoritative.GetQuaternion());
        return true;
    }

    const std::shared_ptr<Resource::PhysicsShapeInstance>& Object::getShapeInstance() const
    {
        return mShapeInstance;
    }

    void Object::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mScale = scale;
        mScaleUpdatePending = true;
    }

    void Object::setPosition(const osg::Vec3f& position)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = position;
        mTransformUpdatePending = true;
    }

    void Object::setRotation(osg::Quat quat)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mRotation = quat;
        mTransformUpdatePending = true;
    }

    void Object::updatePosition()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = getPtr().getRefData().getPosition().asVec3();
        mTransformUpdatePending = true;
    }

    bool Object::commitPositionChange()
    {
        std::lock_guard lock(mPositionMutex);
        if (!mPhysicsBody || (!mScaleUpdatePending && !mTransformUpdatePending))
            return false;
        auto& bodies = mTaskScheduler->bodies();
        // Scripted teleport/scale changes apply to both halves together.
        const bool reconnect = mSack != nullptr;
        if (reconnect)
            removeSackJoint(true);
        const bool bodyDynamic = isSimulatingDynamic();
        const auto activation = bodyDynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
        if (mScaleUpdatePending)
        {
            if (mMovementHull)
                bodies.SetShape(mMovementHull->GetID(), scaledShape(true), false, activation);
            bodies.SetShape(getPhysicsBody(), scaledShape(), false, activation);
            if (isDynamic())
                restoreDynamicProperties(mDynamicMass);
            mScaleUpdatePending = false;
        }
        if (bodyDynamic)
            mPhysicsBody->ResetMotion();
        const auto position = Misc::Convert::toJolt<JPH::RVec3>(mPosition);
        const auto rotation = safeNormalizedQuat(mRotation);
        if (mMovementHull)
            bodies.SetPositionAndRotation(mMovementHull->GetID(), position, rotation, activation);
        bodies.SetPositionAndRotation(getPhysicsBody(), position, rotation, activation);
        if (reconnect && bodyDynamic)
            enableSackJoint();
        mTransformUpdatePending = false;
        return true;
    }

    osg::Matrixd Object::getTransform() const
    {
        std::lock_guard lock(mPositionMutex);
        const float scale = (!std::isfinite(mScale) || mScale <= 1e-4f) ? 1.f : mScale;
        return osg::Matrixd::scale(scale, scale, scale) * osg::Matrixd::rotate(mRotation)
            * osg::Matrixd::translate(mPosition);
    }

    bool Object::isSolid() const
    {
        return mSolid;
    }

    void Object::setSolid(bool solid)
    {
        mSolid = solid;
    }

    bool Object::isAnimated() const
    {
        return mShapeInstance->isAnimated();
    }

    bool Object::animateCollisionShapes()
    {
        if (mShapeInstance->mAnimatedShapes.empty())
            return false;

        if (!mPtr.getRefData().getBaseNode())
            return false;

        const auto getNodePathByRecordIndex = [this](int recordIndex) -> osg::NodePath* {
            auto nodePathFound = mRecordIndexToNodePath.find(recordIndex);
            if (nodePathFound == mRecordIndexToNodePath.end())
            {
                NifOsg::FindGroupByRecordIndex visitor(static_cast<unsigned int>(recordIndex));
                mPtr.getRefData().getBaseNode()->accept(visitor);
                if (!visitor.mFound)
                    return nullptr;

                osg::NodePath nodePath = visitor.mFoundPath;
                nodePath.erase(nodePath.begin());
                nodePathFound = mRecordIndexToNodePath.emplace(recordIndex, std::move(nodePath)).first;
            }

            return &nodePathFound->second;
        };

        bool result = false;
        for (const auto& [recordIndex, shapeIndex] : mShapeInstance->mAnimatedShapes)
        {
            osg::NodePath* nodePath = getNodePathByRecordIndex(recordIndex);
            if (!nodePath)
            {
                Log(Debug::Warning) << "Warning: animateCollisionShapes can't find node " << recordIndex << " for "
                                    << mPtr.getCellRef().getRefId();

                // Remove nonexistent nodes from animated shapes map and early out
                mShapeInstance->mAnimatedShapes.erase(recordIndex);
                break;
            }

            bool disabled = false;
            if (const auto collisionSwitch = mShapeInstance->mCollisionSwitches.find(recordIndex);
                collisionSwitch != mShapeInstance->mCollisionSwitches.end())
            {
                const auto* path = getNodePathByRecordIndex(collisionSwitch->second);
                disabled = path && !path->empty()
                    && path->back()->getNodeMask() == NifOsg::Loader::getIntersectionDisabledNodeMask();
            }
            std::optional<osg::Matrixf> transform;
            if (!disabled)
                transform = osg::computeLocalToWorld(*nodePath);
            result |= mShapeInstance->updateAnimatedChild(shapeIndex, transform);
        }
        if (result && !isDynamic() && mPhysicsBody)
            mTaskScheduler->bodies().NotifyShapeChanged(getPhysicsBody(), mPhysicsBody->GetShape()->GetCenterOfMass(),
                false, JPH::EActivation::DontActivate);
        return result;
    }

    bool Object::collidedWith(ScriptedCollisionType type) const
    {
        return mCollidedWith & type;
    }

    void Object::addCollision(ScriptedCollisionType type)
    {
        bool first = false;
        {
            std::unique_lock<std::mutex> lock(mPositionMutex);
            first = (mCollidedWith == ScriptedCollisionType_None) && (type != ScriptedCollisionType_None);
            mCollidedWith |= type;
        }
        if (first)
            mTaskScheduler->trackCollidedObject(this);
    }

    void Object::resetCollisions()
    {
        mCollidedWith = ScriptedCollisionType_None;
    }
}
