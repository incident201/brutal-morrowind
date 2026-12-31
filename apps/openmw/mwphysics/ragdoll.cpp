#include <components/misc/brutalconstants.hpp>
// Derived from sunspotdark/morrowind-modern-physics
// (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40,
// apps/openmw/mwphysics/ragdoll.cpp), GPLv3; see LICENSE.
// Adapted for OpenMW 0.51: standard dead NPCs only, atomic lifecycle and pose snapshots.
#include "ragdoll.hpp"
#include "constants.hpp"
#include "creaturerig.hpp"
#include <components/esm3/loadcrea.hpp>
#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/limbsevering.hpp"
#include "../mwworld/livecellref.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/class.hpp"
#include "ragdollcontrol.hpp"
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/Skeleton.h>
#include "ragdollneutral.hpp"
#include "ragdollmotion.hpp"
#include "limbsevering.hpp"
#include <components/settings/values.hpp>
#include <components/physicshelpers/runtime.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <unordered_map>

#include <Jolt/Core/UnorderedSet.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>

#include <osg/Geometry>
#include <osg/Quat>

#include <components/misc/convert.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "joltfilters.hpp"
#include "dynamics.hpp"
#include "mtphysics.hpp"

namespace MWPhysics
{
    struct Ragdoll::Part final : public PtrHolder
    {
        explicit Part(const MWWorld::Ptr& ptr, const std::atomic<bool>* livingRagdoll = nullptr)
            : PtrHolder(ptr, osg::Vec3f())
            , mLivingRagdoll(livingRagdoll)
        {
        }

        bool isLivingRagdoll() const override
        {
            return mLivingRagdoll && mLivingRagdoll->load(std::memory_order_relaxed);
        }

        const std::atomic<bool>* mLivingRagdoll = nullptr;
        std::string mBone;
        int mParent = -1;
        JPH::ShapeRefC mShape;
        JPH::ShapeRefC mEnhancedShape;
        std::vector<JPH::Vec3> mExtremityVertices;
        JPH::Body* mBody = nullptr;
        PhysicsTaskScheduler* mScheduler = nullptr;

        void create(PhysicsTaskScheduler& scheduler, JPH::BodyCreationSettings& settings)
        {
            mScheduler = &scheduler;
            settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
            mBody = mPhysicsBody = scheduler.createPhysicsBody(settings);
        }

        void setDamping(float linear, float angular)
        {
            // Profile coefficients specify the fraction lost per second.
            auto* motion = mBody->GetMotionProperties();
            motion->SetLinearDamping(-std::log1p(-linear));
            motion->SetAngularDamping(-std::log1p(-angular));
        }
        osg::Matrixf mRenderFromBody; // full affine bone offset, including stretch/shear

        osg::Matrixf renderedBone(const JPH::RMat44& transform) const
        {
            return mRenderFromBody * osg::Matrixf::rotate(Misc::Convert::toOsg(transform.GetQuaternion()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(transform.GetTranslation()));
        }

        JPH::Quat boneRotationInBody() const
        {
            osg::Vec3f position, scale;
            osg::Quat rotation, scaleOrientation;
            mRenderFromBody.decompose(position, rotation, scale, scaleOrientation);
            const JPH::Quat q = Misc::Convert::toJolt(rotation);
            return (std::isfinite(q.LengthSq()) && q.LengthSq() > 1e-12f) ? q.Normalized() : JPH::Quat::sIdentity();
        }
        float mRelativeDensity = 1.05f; // to water: a creature's body sinks slowly (people's: see sPartDefs)

        ~Part() override { if (mScheduler) mScheduler->destroyCollisionObject(mBody); }
    };

    namespace
    {
        // Old mixed rigs applied the mount's joint limits to its rider. A
        // saved spine may be folded right through the seat. Project the saved
        // direction into the same swing/twist cone used by the live joint.
        void fitRiderJoint(const CreatureRigPart& parent, const CreatureRigPart& part,
            const osg::Matrixf& parentWorld, osg::Matrixf& target)
        {
            const auto basis = creatureJointBasis(parent, part);
            const auto a = extractMatrixQuat(parentWorld) * basis.mParent;
            const auto q = extractMatrixQuat(target);
            const auto relative = RagdollEnhancement::canonicalRotation(a.Conjugated() * q * basis.mChild);
            JPH::SwingTwistConstraintPart limits;
            RagdollEnhancement::setLimits(limits, JPH::Vec3(JPH::DegreesToRadians(part.mSwing1),
                JPH::DegreesToRadians(part.mSwing2), JPH::DegreesToRadians(part.mTwist)), 0.f);
            JPH::Quat swing, twist;
            relative.GetSwingTwist(swing, twist);
            JPH::uint clamped;
            limits.ClampSwingTwist(swing, twist, clamped);
            if (!clamped)
                return;
            const auto adjusted = (a * swing * twist * basis.mChild.Conjugated()).Normalized();
            const auto pivot = target.getTrans();
            target *= osg::Matrixf::rotate(Misc::Convert::toOsg((adjusted * q.Conjugated()).Normalized()));
            target.setTrans(pivot);
        }

        // Compact fragment persistence deliberately excludes scale, shear, and
        // individual limb poses. The actor's rigid reference survives reload;
        // its pelvis pose does not, so pelvis-relative offsets would turn a
        // horizontal gap into a vertical one when the lower half is rebuilt.
        constexpr std::size_t BisectionPoseBytes = 4 + 14 * sizeof(float);
        constexpr float BisectionPoseMaximumOffset = 131072;

        // A scatter animation can leave the original pivot far above
        // both visible bones. Use the same convex pieces as the solver;
        // the nearest points remain meaningful even across a small gap.
        JPH::RVec3 scatteredJoint(const JPH::Body& parent, const JPH::Body& child)
        {
            const auto base = parent.GetCenterOfMassPosition();
            const auto delta = JPH::Vec3(child.GetCenterOfMassPosition() - base);
            JPH::CollideShapeSettings options;
            options.mMaxSeparationDistance = delta.Length() + sCollisionMargin;
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
            child.GetTransformedShape().CollideShape(parent.GetShape(), JPH::Vec3::sReplicate(1.f),
                parent.GetCenterOfMassTransform(), options, base, hits);
            return base + .5f * (hits.HadHit() ? hits.mHit.mContactPointOn1 + hits.mHit.mContactPointOn2 : delta);
        }

        std::optional<JPH::RMat44> bisectionActorFrame(const MWWorld::Ptr& ptr)
        {
            const auto* root = ptr.getRefData().getBaseNode();
            if (!root) return {};
            const auto p = Misc::Convert::toJolt<JPH::RVec3>(root->getPosition());
            auto q = Misc::Convert::toJolt(root->getAttitude());
            if (!std::isfinite(p.GetX()) || !std::isfinite(p.GetY()) || !std::isfinite(p.GetZ())
                || !std::isfinite(q.GetX()) || !std::isfinite(q.GetY()) || !std::isfinite(q.GetZ())
                || !std::isfinite(q.GetW()) || !std::isfinite(q.LengthSq()) || q.LengthSq() < float(1e-12))
                return {};
            q = q.Normalized();
            return JPH::RMat44::sRotationTranslation(q, p);
        }

        bool validBisectionAnchor(const JPH::Vec3& p, const JPH::Quat& q)
        {
            return std::isfinite(p.GetX()) && std::isfinite(p.GetY()) && std::isfinite(p.GetZ())
                && std::abs(p.GetX()) <= BisectionPoseMaximumOffset && std::abs(p.GetY()) <= BisectionPoseMaximumOffset
                && std::abs(p.GetZ()) <= BisectionPoseMaximumOffset && std::isfinite(q.GetX()) && std::isfinite(q.GetY())
                && std::isfinite(q.GetZ()) && std::isfinite(q.GetW()) && std::isfinite(q.LengthSq())
                && std::abs(q.LengthSq() - 1) <= float(.001);
        }

        void appendBisectionFloat(std::string& out, float value)
        {
            const auto bits = std::bit_cast<std::uint32_t>(value);
            for (unsigned shift = 0; shift < 32; shift += 8)
                out.push_back(static_cast<char>((bits >> shift) & 0xff));
        }

        std::optional<std::array<JPH::RMat44, 2>> readBisectionPose(
            std::string_view bytes, const JPH::RMat44& actorFrame)
        {
            if (bytes.size() != BisectionPoseBytes || bytes.substr(0, 4) != "BSP1") return {};
            std::size_t cursor = 4;
            const auto read = [&]() {
                std::uint32_t bits = 0;
                for (unsigned shift = 0; shift < 32; shift += 8)
                    bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
                return std::bit_cast<float>(bits);
            };
            std::array<JPH::RMat44, 2> world;
            for (auto& anchor : world)
            {
                // Explicit ordering: argument evaluation order is unspecified.
                const float x = read(), y = read(), z = read();
                const float qx = read(), qy = read(), qz = read(), qw = read();
                const JPH::Vec3 position(x, y, z);
                JPH::Quat rotation(qx, qy, qz, qw);
                if (!validBisectionAnchor(position, rotation)) return {};
                rotation = rotation.Normalized();
                anchor = actorFrame * JPH::RMat44::sRotationTranslation(rotation, JPH::RVec3(position));
            }
            return world;
        }

        // A count alone cannot identify a generated rig. For example, both
        // guar layouts have 18 parts but assign transforms to different bones.
        // Leave the fixed NPC and humanoid cut payloads unchanged.
        template <class Parts>
        std::string poseTag(const Parts& parts)
        {
            // Stable FNV-1a over the ordered bone names and their parent indices.
            std::uint32_t hash = 2166136261u;
            for (const auto& part : parts)
            {
                for (unsigned char c : part.mBone)
                    hash = (hash ^ c) * 16777619u;
                hash = (hash ^ static_cast<std::uint32_t>(part.mParent + 1)) * 16777619u;
            }
            std::string tag;
            LimbSevering::appendUnsigned(tag, hash);
            return tag;
        }

        std::string creaturePoseTag(const CreatureRig* rig, bool legacy = false)
        {
            if (!rig || rig->mArchetype == CreatureArchetype::Biped)
                return {};
            return legacy ? poseTag(rig->mLegacyPose) : poseTag(rig->mParts);
        }

        // A welded child can animate scale as well as orientation. Store
        // the three affine columns, in local space to avoid losing precision
        // at large world coordinates. No saved matrix may be singular.
        bool validPoseTransform(const osg::Matrixf& matrix)
        {
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 3; ++col)
                    if (!std::isfinite(matrix(row, col)) || std::abs(matrix(row, col)) > BisectionPoseMaximumOffset)
                        return false;
            osg::Matrixf inverse;
            return matrix(0, 3) == 0.f && matrix(1, 3) == 0.f && matrix(2, 3) == 0.f && matrix(3, 3) == 1.f
                && inverse.invert(matrix) && inverse.valid();
        }

        // A disappearing death animation may have shrunk the skeleton by
        // the time the cell is loaded. RGB2 stores the scale of the actual
        // simulated bones alongside their actor-relative rigid transforms.
        bool validBoneScale(const osg::Vec3f& scale)
        {
            for (int i = 0; i < 3; ++i)
                if (!std::isfinite(scale[i]) || scale[i] <= 1e-4f || scale[i] > 1e3f)
                    return false;
            return true;
        }

        constexpr std::size_t AffineBytes = 12 * sizeof(float);

        // Stable NPL1 indices. These joints stop animating at the handoff
        // to Jolt, but still deform the skin used to fit collision shapes.
        // In particular a beast's toes can be the sole point of support.
        constexpr std::string_view sNpcLocalBones[] = {
            "Bip01 L Toe0", "Bip01 R Toe0", "Bip01 Tail", "Bip01 Tail1", "Bip01 Tail2", "Bip01 Tail3",
            "Bip01 Spine", "Bip01 Spine2", "Bip01 L Clavicle", "Bip01 R Clavicle",
            "Bip01 L Finger0", "Bip01 L Finger01", "Bip01 L Finger1", "Bip01 L Finger11",
            "Bip01 L Finger2", "Bip01 L Finger21", "Bip01 R Finger0", "Bip01 R Finger01",
            "Bip01 R Finger1", "Bip01 R Finger11", "Bip01 R Finger2", "Bip01 R Finger21",
        };

        void appendTransform(std::string& bytes, const osg::Matrixf& matrix)
        {
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 3; ++col)
                    appendBisectionFloat(bytes, matrix(row, col));
        }

        bool readTransform(std::string_view& bytes, osg::Matrixf& matrix)
        {
            if (bytes.size() < AffineBytes)
                return false;
            std::size_t cursor = 0;
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 3; ++col)
                {
                    std::uint32_t bits = 0;
                    for (unsigned shift = 0; shift < 32; shift += 8)
                        bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
                    matrix(row, col) = std::bit_cast<float>(bits);
                }
            bytes.remove_prefix(cursor);
            return validPoseTransform(matrix);
        }

        bool validAssemblyScale(const osg::Matrixf& matrix)
        {
            osg::Vec3f position, scale;
            osg::Quat rotation, orientation;
            matrix.decompose(position, rotation, scale, orientation);
            return validBoneScale(scale);
        }

        std::string encodeBonePoseImpl(
            const std::vector<std::string>& boneNames, const Ragdoll::BoneMatrices& bones,
            const JPH::RMat44& actorFrame, bool saveScale)
        {
            if (boneNames.empty() || boneNames.size() > 64 || !LimbSevering::finiteRigid(actorFrame))
                return {};
            std::string bytes(saveScale ? "RGB2" : "RGB1");
            bytes.reserve(8 + boneNames.size() * (saveScale ? 10 : 7) * sizeof(float));
            LimbSevering::appendUnsigned(bytes, static_cast<std::uint32_t>(boneNames.size()));
            const JPH::RMat44 invFrame = actorFrame.InversedRotationTranslation();
            for (const auto& name : boneNames)
            {
                const auto it = bones.find(name);
                if (it == bones.end())
                    return {};
                osg::Vec3f p, scale;
                osg::Quat rot, so;
                it->second.decompose(p, rot, scale, so);
                JPH::Quat bq = Misc::Convert::toJolt(rot);
                if (!std::isfinite(bq.LengthSq()) || bq.LengthSq() < float(1e-12))
                    return {};
                bq = bq.Normalized();
                const auto world = JPH::RMat44::sRotationTranslation(bq, Misc::Convert::toJolt<JPH::RVec3>(p));
                if (!LimbSevering::finiteRigid(world))
                    return {};
                const JPH::RMat44 relative = invFrame * world;
                const JPH::Vec3 rp(relative.GetTranslation());
                auto rq = relative.GetQuaternion();
                if (!validBisectionAnchor(rp, rq))
                    return {};
                rq = rq.Normalized();
                for (float value : { rp.GetX(), rp.GetY(), rp.GetZ(), rq.GetX(), rq.GetY(), rq.GetZ(), rq.GetW() })
                    appendBisectionFloat(bytes, static_cast<float>(value));
                if (saveScale)
                {
                    if (!validBoneScale(scale))
                        return {};
                    for (int i = 0; i < 3; ++i)
                        appendBisectionFloat(bytes, scale[i]);
                }
            }
            return bytes;
        }

        bool decodeBonePoseImpl(std::string_view bytes, const std::vector<std::string>& boneNames,
            const JPH::RMat44& actorFrame, Ragdoll::BoneMatrices& bones)
        {
            const std::size_t expected = boneNames.size();
            const bool hasScale = bytes.starts_with("RGB2");
            if (expected == 0 || expected > 64 || !LimbSevering::finiteRigid(actorFrame)
                || bytes.size() != 8 + expected * (hasScale ? 10 : 7) * sizeof(float)
                || (!hasScale && !bytes.starts_with("RGB1")))
                return false;
            std::size_t cursor = 4;
            const auto readU32 = [&]() {
                std::uint32_t bits = 0;
                for (unsigned shift = 0; shift < 32; shift += 8)
                    bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
                return bits;
            };
            if (readU32() != expected)
                return false;
            const auto readFloat = [&]() { return std::bit_cast<float>(readU32()); };
            std::vector<osg::Matrixf> decoded;
            decoded.reserve(expected);
            for (const auto& name : boneNames)
            {
                const auto it = bones.find(name);
                if (it == bones.end())
                    return false;
                const float x = readFloat(), y = readFloat(), z = readFloat();
                const float qx = readFloat(), qy = readFloat(), qz = readFloat(), qw = readFloat();
                const JPH::Vec3 p(x, y, z);
                JPH::Quat q(qx, qy, qz, qw);
                if (!validBisectionAnchor(p, q))
                    return false;
                q = q.Normalized();
                const JPH::RMat44 transform = actorFrame * JPH::RMat44::sRotationTranslation(q, JPH::RVec3(p));
                if (!LimbSevering::finiteRigid(transform))
                    return false;
                osg::Vec3f scale;
                if (hasScale)
                {
                    for (int axis = 0; axis < 3; ++axis)
                        scale[axis] = readFloat();
                    if (!validBoneScale(scale))
                        return false;
                }
                else
                {
                    osg::Vec3f oldPos;
                    osg::Quat oldRot, so;
                    it->second.decompose(oldPos, oldRot, scale, so);
                    if (!validBoneScale(scale))
                        scale.set(1.f, 1.f, 1.f);
                }
                decoded.push_back(osg::Matrixf::scale(scale)
                    * osg::Matrixf::rotate(Misc::Convert::toOsg(transform.GetQuaternion()))
                    * osg::Matrixf::translate(Misc::Convert::toOsg(transform.GetTranslation())));
            }
            for (std::size_t i = 0; i < expected; ++i)
                bones.at(boneNames[i]) = decoded[i];
            return true;
        }

        struct PartDef
        {
            std::string_view mBone;
            std::string_view mEnd; // where the part ends; empty for the head
            float mRadius;
            float mMass;
            int mParent; // index in sPartDefs, -1 for none
            // Joint limits (degrees): swing around two axes, twist around the bone
            float mSwing1;
            float mSwing2;
            float mTwist;
            // Relative to water: the chest floats high (the lungs), the rest only just, so a body floats face
            // down, near the surface, its head and limbs drooping a little.
            float mDensity;
            JPH::ESwingType mSwingType = JPH::ESwingType::Cone;
        };

        // A human-sized body (about 128 units tall). Knees and elbows swing mostly one way, so one swing span
        // is kept small. Preserve that lateral allowance at full flexion
        // using Jolt's pyramid limits. An elliptical cone collapses it at
        // either end and can lock a bent leg against a second contact.
        constexpr PartDef sPartDefs[] = {
            { "Bip01 Pelvis", "Bip01 Spine1", 11.f, 12.f, -1, 0, 0, 0, 0.8f },
            { "Bip01 Spine1", "Bip01 Neck", 12.f, 15.f, 0, 25, 25, 15, 0.65f },
            { "Bip01 Head", "", Ragdoll::NpcHeadRadius, 5.f, 1, 40, 40, 40, 0.93f },
            { "Bip01 L UpperArm", "Bip01 L Forearm", 4.5f, 3.f, 1, 80, 80, 40, 0.94f },
            { "Bip01 L Forearm", "Bip01 L Hand", 4.f, 2.f, 3, 70, 10, 20, 0.94f, JPH::ESwingType::Pyramid },
            { "Bip01 R UpperArm", "Bip01 R Forearm", 4.5f, 3.f, 1, 80, 80, 40, 0.94f },
            { "Bip01 R Forearm", "Bip01 R Hand", 4.f, 2.f, 5, 70, 10, 20, 0.94f, JPH::ESwingType::Pyramid },
            { "Bip01 L Thigh", "Bip01 L Calf", 6.5f, 7.f, 0, 60, 40, 15, 0.94f },
            { "Bip01 L Calf", "Bip01 L Foot", 5.f, 4.f, 7, 70, 10, 10, 0.94f, JPH::ESwingType::Pyramid },
            { "Bip01 R Thigh", "Bip01 R Calf", 6.5f, 7.f, 0, 60, 40, 15, 0.94f },
            { "Bip01 R Calf", "Bip01 R Foot", 5.f, 4.f, 9, 70, 10, 10, 0.94f, JPH::ESwingType::Pyramid },
        };

        constexpr std::size_t sChestPart = 1;
        static_assert(sPartDefs[sChestPart].mBone == "Bip01 Spine1");
        constexpr std::size_t sHeadPart = 2;
        // How strongly a chest kick reaches each part along the joint chain (sPartDefs order):
        // the chest leads, its neighbours follow, the ends of the limbs lag the most.
        constexpr float sChestKickShare[] = { .75f, 1.f, .75f, .75f, .55f, .75f, .55f, .55f, .45f, .55f, .45f };
        static_assert(std::size(sChestKickShare) == std::size(sPartDefs));
        static_assert(sPartDefs[sHeadPart].mBone == "Bip01 Head");

        // Save records and skeleton offsets use the authored bone centre.
        // Keep this frame even for an asymmetric hull or compound. Jolt
        // applies the parallel-axis correction to its mass properties.
        JPH::ShapeRefC alignWithBone(const JPH::Shape* shape)
        {
            return new JPH::OffsetCenterOfMassShape(shape, -shape->GetCenterOfMass());
        }

        void dedupHullPoints(JPH::Array<JPH::Vec3>& points)
        {
            // Clipped triangles and skin seams can repeat a position many times.
            // Keep the first occurrence in mesh order, without welding nearby
            // points or changing the surface samples used by the controller.
            if (points.size() >= 192)
            {
                JPH::UnorderedSet<JPH::Vec3> seen;
                seen.reserve(points.size());
                std::size_t count = 0;
                for (const auto& point : points)
                    if (seen.insert(point).second)
                        points[count++] = point;
                points.resize(count);
            }
        }

        JPH::ShapeSettings::ShapeResult createConvexHull(
            JPH::Array<JPH::Vec3>&& points, float maxConvexRadius, float hullTolerance = .08f)
        {
            dedupHullPoints(points);
            JPH::ConvexHullShapeSettings settings;
            settings.mMaxConvexRadius = maxConvexRadius;
            // Jolt's default 1e-3f hull tolerance is tuned for meters (1 mm).
            // At ~70 Morrowind units/meter, 0.08u (~1.1 mm, well below mMaxConvexRadius)
            // avoids splitting curved extremities into hundreds of micro-facets.
            settings.mHullTolerance = hullTolerance;
            settings.mPoints = std::move(points);
            return settings.Create();
        }

        float meanAbsScale(const osg::Matrixf& m)
        {
            const osg::Vec3f s = m.getScale();
            return (std::abs(s.x()) + std::abs(s.y()) + std::abs(s.z())) / 3.f;
        }

        osg::Matrixf makeBodyMatrix(const JPH::Quat& rotation, const osg::Vec3f& center)
        {
            return osg::Matrixf::rotate(Misc::Convert::toOsg(rotation)) * osg::Matrixf::translate(center);
        }

        osg::Matrixf makeRenderFromBody(const osg::Matrixf& bone, const JPH::Quat& rotation, const osg::Vec3f& center)
        {
            return bone * osg::Matrixf::inverse(makeBodyMatrix(rotation, center));
        }

        void computeLowTripKick(const osg::Vec3f& kick, const JPH::Vec3& lever, float totalMass,
            JPH::Vec3& outTrip, JPH::Vec3& outSpin, osg::Vec3f& outImpulse)
        {
            // A sliding kick at the shins: the whole body is thrown forward,
            // faster than the decelerating slide, so it stays ahead of the low
            // camera and lands in front of the player. The feet are swept a
            // little faster than the torso, tipping the airborne body onto its
            // back; a small side roll varies the landing.
            constexpr float comGain = 1.3f, sweep = .35f, maxTripSpin = 3.5f; // rad/s
            const JPH::Vec3 kickVelocity = Misc::Convert::toJolt<JPH::Vec3>(kick);
            JPH::Vec3 along(kickVelocity.GetX(), kickVelocity.GetY(), 0);
            const float speed = along.Length();
            outSpin = JPH::Vec3::sZero();
            if (speed > 1.f)
            {
                along /= speed;
                const JPH::Vec3 axis = lever.Cross(along);
                const float arm = axis.Length(); // contact height below the centre of mass
                if (arm > 5.f)
                {
                    const float pitch = std::min(maxTripSpin, speed * sweep / arm);
                    const JPH::Vec3 side = JPH::Vec3(0, 0, 1).Cross(along);
                    float offset = lever.Dot(side);
                    static std::atomic<unsigned> alternate{ 0 };
                    if (std::abs(offset) < 1.f)
                        offset = (alternate++ & 1) ? 1.f : -1.f;
                    outSpin = axis / arm * pitch + along * (offset > 0 ? .4f : -.4f) * pitch;
                }
                outTrip = along * (speed * comGain) + JPH::Vec3(0, 0, kickVelocity.GetZ());
            }
            outImpulse = Misc::Convert::toOsg(outTrip) * totalMass;
        }

        JPH::ShapeSettings::ShapeResult makeSurfaceHull(JPH::Array<JPH::Vec3>&& points)
        {
            return createConvexHull(std::move(points), .15f, .08f);
        }

        JPH::ShapeRefC makeDetachedShape(const std::vector<osg::Vec3f>& vertices, const osg::Matrixf& renderFromBody)
        {
            JPH::Array<JPH::Vec3> points;
            points.reserve(vertices.size());
            for (const auto& vertex : vertices)
            {
                const auto point = vertex * renderFromBody;
                if (std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z()))
                    points.push_back(Misc::Convert::toJolt<JPH::Vec3>(point));
            }
            if (points.size() < 4)
                return {};
            const auto shape = makeSurfaceHull(std::move(points));
            if (shape.HasError() || !(shape.Get()->GetVolume() > 0.f) || !(shape.Get()->GetInnerRadius() > 0.f))
                return {};
            return alignWithBone(shape.Get());
        }

        JPH::ShapeRefC makeCreatureShape(
            std::span<const CreatureHull> hulls, const osg::Matrixf& renderFromBody, bool useVolumeCenter = false)
        {
            JPH::StaticCompoundShapeSettings compound;
            JPH::ShapeRefC single;
            for (const auto& hull : hulls)
            {
                if (hull.mVertices.size() < 4)
                    continue;
                JPH::Array<JPH::Vec3> points;
                points.reserve(hull.mVertices.size());
                for (const auto& vLocal : hull.mVertices)
                {
                    const auto vertex = Misc::Convert::toJolt<JPH::Vec3>(vLocal * renderFromBody);
                    if (RagdollEnhancement::finite(vertex))
                        points.push_back(vertex);
                }
                if (points.size() < 4)
                    continue;
                auto convex = createConvexHull(std::move(points), .12f, .08f);
                if (convex.HasError() || convex.Get()->GetInnerRadius() <= 0.f || convex.Get()->GetVolume() <= 0.f)
                    continue;
                single = convex.Get();
                compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), single);
            }
            if (compound.mSubShapes.size() > 1)
            {
                auto result = compound.Create();
                if (!result.HasError())
                    return useVolumeCenter ? JPH::ShapeRefC(result.Get()) : alignWithBone(result.Get());
            }
            return single && !useVolumeCenter ? alignWithBone(single) : single;
        }

        // A nod rotates the skull around its own pivot. The vector from
        // the neck to that pivot still follows the chest, so it cannot
        // recover the centre of a head that turned during the fall.
        osg::Vec3f npcHeadOffset(const osg::Matrixf& head)
        {
            auto up = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), head);
            if (up.normalize() < 1e-5f)
                up = osg::Vec3f(0, 0, 1);
            return up * 7.f;
        }

        JPH::ShapeRefC makeHeadShape(float radius)
        {
            // A sphere rolls almost indefinitely on a level floor after a
            // cut. Use a compact faceted skull with a narrower jaw and rounded
            // edges (20 vertices instead of 62) cached by radius.
            const int key = static_cast<int>(std::lround(radius * 100.f));
            static std::mutex sCacheMutex;
            static std::unordered_map<int, JPH::ShapeRefC> sCache;
            static bool sCacheHooked = false;
            std::lock_guard lock(sCacheMutex);
            if (!sCacheHooked)
            {
                sCacheHooked = true;
                PhysicsSystemHelpers::Runtime::addShutdownHook([] {
                    std::lock_guard guard(sCacheMutex);
                    sCache.clear();
                });
            }
            auto& cached = sCache[key];
            if (cached)
                return cached;

            JPH::Array<JPH::Vec3> points;
            constexpr int segments = 6;
            points.reserve(3 * segments + 2);
            for (int ring = -1; ring <= 1; ++ring)
            {
                const float latitude = ring * (JPH::JPH_PI / 4);
                const float width = radius * std::cos(latitude) * (ring == -1 ? .82f : 1.f);
                const float phase = (ring & 1) ? (JPH::JPH_PI / segments) : 0.f;
                for (int j = 0; j < segments; ++j)
                {
                    const float angle = j * (2 * JPH::JPH_PI / segments) + phase;
                    points.emplace_back(width * std::cos(angle), radius * std::sin(latitude),
                        width * std::sin(angle));
                }
            }
            points.emplace_back(0, -radius, 0);
            points.emplace_back(0, radius, 0);
            const auto shape = JPH::ConvexHullShapeSettings(points, .3f).Create();
            if (shape.HasError())
                throw std::runtime_error("Invalid head collision shape");
            cached = alignWithBone(shape.Get());
            return cached;
        }

        // A cut creates rigid triangles in head-bone space. They already
        // include the worn helmet, hair and cut cap, with no held equipment.
        struct DetachedHeadHull : osg::NodeVisitor
        {
            DetachedHeadHull()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                setNodeMaskOverride(~0u);
            }

            void apply(osg::Geometry& geometry) override
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
                if (!vertices)
                    return;
                mPoints.insert(mPoints.end(), vertices->begin(), vertices->end());
            }

            std::vector<osg::Vec3f> mPoints;
        };

        JPH::ShapeRefC makeExtremityShape(const JPH::CapsuleShape& capsule,
            const JPH::RMat44& bodyWorld, const std::vector<osg::Vec3f>& worldVertices,
            std::vector<JPH::Vec3>& surfaceVertices)
        {
            if (worldVertices.empty())
                return {};
            std::vector<JPH::Vec3> local;
            local.reserve(worldVertices.size());
            const JPH::RMat44 worldToBody = bodyWorld.InversedRotationTranslation();
            for (const auto& world : worldVertices)
            {
                const JPH::Vec3 vertex(worldToBody * Misc::Convert::toJolt<JPH::RVec3>(world));
                if (!std::isfinite(vertex.GetX()) || !std::isfinite(vertex.GetY()) || !std::isfinite(vertex.GetZ()))
                    return {};
                local.push_back(vertex);
            }
            // Use a compact single-hull circumscribing polytope for the two outer
            // hemispheres of the capsule (42 vertices): keeps one ConvexHullShape
            // (no overlapping compound subshape contacts, clean pile settling,
            // bounded self-collision clearance) while keeping hull construction fast.
            JPH::Array<JPH::Vec3> points;
            constexpr int longitudes = 10, latitudes = 4;
            points.reserve(local.size() + 2 * (1 + (latitudes / 2) * longitudes));
            const float radius = capsule.GetRadius()
                / (std::cos(JPH::JPH_PI / longitudes) * std::cos(JPH::JPH_PI / (2 * latitudes)));
            for (int endpoint : { -1, 1 })
            {
                const int latBegin = endpoint > 0 ? 0 : latitudes / 2;
                const int latEnd = endpoint > 0 ? latitudes / 2 : latitudes;
                for (int latitude = latBegin; latitude <= latEnd; ++latitude)
                {
                    const float angle = JPH::JPH_PI * latitude / latitudes;
                    const float y = latitude == 0 ? 1.f
                        : latitude == latitudes ? -1.f : std::cos(angle);
                    const float ring = (latitude == 0 || latitude == latitudes) ? 0.f : std::sin(angle);
                    const int count = ring == 0.f ? 1 : longitudes;
                    for (int longitude = 0; longitude < count; ++longitude)
                    {
                        const float around = (2.f * JPH::JPH_PI) * longitude / longitudes;
                        points.emplace_back(radius * ring * std::cos(around),
                            endpoint * capsule.GetHalfHeightOfCylinder() + radius * y,
                            radius * ring * std::sin(around));
                    }
                }
            }
            // Any vertex strictly inside the capsule is already strictly inside
            // the circumscribing hemisphere polytope and cannot lie on the hull.
            const float halfH = capsule.GetHalfHeightOfCylinder();
            const float innerR = std::max(0.f, capsule.GetRadius() - .05f);
            const float innerR2 = innerR * innerR;
            for (const auto& vertex : local)
            {
                const float cy = std::clamp(vertex.GetY(), -halfH, halfH);
                const float dy = vertex.GetY() - cy;
                const float dist2 = vertex.GetX() * vertex.GetX() + dy * dy + vertex.GetZ() * vertex.GetZ();
                if (dist2 > innerR2)
                    points.push_back(vertex);
            }
            auto hull = makeSurfaceHull(std::move(points));
            if (hull.HasError())
                return {};
            surfaceVertices = std::move(local);
            return alignWithBone(hull.Get());
        }

    }

    std::string Ragdoll::encodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
        const BoneMatrices& bones, bool saveScale)
    {
        const auto frame = bisectionActorFrame(actor);
        if (!frame)
            return {};
        auto bytes = encodeBonePoseImpl(boneNames, bones, *frame, saveScale);
        if (!bytes.empty())
            bytes += creaturePoseTag(findCreatureRig(actor));
        return bytes;
    }

    // Race width and height scale different axes. In a rotated limb's
    // frame this includes shear. Storing only the three scale factors
    // changes the shape when the same bone is reconstructed after loading.
    std::string Ragdoll::encodeNpcAssembly(const BoneMatrices& bones, const JPH::RMat44& frame)
    {
        if (!LimbSevering::finiteRigid(frame))
            return {};
        const auto& names = getRequiredBones();
        std::string bytes("RGB3");
        bytes.reserve(8 + names.size() * AffineBytes);
        LimbSevering::appendUnsigned(bytes, static_cast<std::uint32_t>(names.size()));
        const auto inverse = frame.InversedRotationTranslation();
        const auto rotation = osg::Matrixf::rotate(Misc::Convert::toOsg(inverse.GetQuaternion()));
        for (const auto& name : names)
        {
            const auto it = bones.find(name);
            if (it == bones.end())
                return {};
            auto local = it->second * rotation;
            const auto position = Misc::Convert::toJolt<JPH::RVec3>(it->second.getTrans());
            local.setTrans(Misc::Convert::toOsg(inverse * position));
            if (!validPoseTransform(local) || !validAssemblyScale(local))
                return {};
            appendTransform(bytes, local);
        }
        return bytes;
    }

    bool Ragdoll::decodeNpcAssembly(std::string_view bytes, const JPH::RMat44& frame, BoneMatrices& bones)
    {
        const auto& names = getRequiredBones();
        std::string header("RGB3");
        LimbSevering::appendUnsigned(header, static_cast<std::uint32_t>(names.size()));
        if (bytes.size() != header.size() + names.size() * AffineBytes || !bytes.starts_with(header)
            || !LimbSevering::finiteRigid(frame))
            return false;
        bytes.remove_prefix(header.size());
        const auto rotation = osg::Matrixf::rotate(Misc::Convert::toOsg(frame.GetQuaternion()));
        BoneMatrices decoded;
        for (const auto& name : names)
        {
            osg::Matrixf local;
            if (!readTransform(bytes, local) || !validAssemblyScale(local))
                return false;
            auto world = local * rotation;
            const auto position = Misc::Convert::toJolt<JPH::RVec3>(local.getTrans());
            world.setTrans(Misc::Convert::toOsg(frame * position));
            decoded.emplace(name, world);
        }
        bones = std::move(decoded);
        return true;
    }

    std::string Ragdoll::encodeNpcLocalPose(const BoneMatrices& locals)
    {
        if (locals.empty() || locals.size() > std::size(sNpcLocalBones))
            return {};
        std::string bytes("NPL1");
        bytes.reserve(5 + locals.size() * (1 + AffineBytes));
        bytes.push_back(static_cast<char>(locals.size()));
        for (std::size_t i = 0; i < std::size(sNpcLocalBones); ++i)
        {
            const auto it = locals.find(sNpcLocalBones[i]);
            if (it == locals.end())
                continue;
            if (!validPoseTransform(it->second) || !validAssemblyScale(it->second))
                return {};
            bytes.push_back(static_cast<char>(i));
            appendTransform(bytes, it->second);
        }
        if (bytes.size() != 5 + locals.size() * (1 + AffineBytes))
            return {};
        return bytes;
    }

    bool Ragdoll::decodeNpcLocalPose(std::string_view bytes, BoneMatrices& locals)
    {
        if (!bytes.starts_with("NPL1") || bytes.size() <= 5)
            return false;
        const auto count = static_cast<unsigned char>(bytes[4]);
        if (count > std::size(sNpcLocalBones) || bytes.size() != 5 + count * (1 + AffineBytes))
            return false;
        bytes.remove_prefix(5);
        BoneMatrices decoded;
        std::size_t next = 0;
        while (!bytes.empty())
        {
            const auto index = static_cast<unsigned char>(bytes.front());
            bytes.remove_prefix(1);
            osg::Matrixf local;
            if (index < next || index >= std::size(sNpcLocalBones)
                || !readTransform(bytes, local) || !validAssemblyScale(local))
                return false;
            decoded.emplace(sNpcLocalBones[index], local);
            next = index + 1;
        }
        locals = std::move(decoded);
        return true;
    }

    std::string Ragdoll::captureWeldedPose(const CreatureRig& rig, const MWRender::Animation& animation)
    {
        std::vector<osg::Matrixf> transforms;
        transforms.reserve(rig.mWeldedBones.size());
        for (const auto& bone : rig.mWeldedBones)
        {
            const auto* node = dynamic_cast<const osg::MatrixTransform*>(animation.getNode(bone.mBone));
            if (!node)
                return {};
            transforms.emplace_back(node->getMatrix());
        }
        return encodeWeldedPose(rig, transforms);
    }

    std::string Ragdoll::encodeWeldedPose(const CreatureRig& rig, std::span<const osg::Matrixf> transforms)
    {
        constexpr std::size_t maxLinks = 64;
        constexpr std::size_t maxCore = 12 + maxLinks * 10 * sizeof(float);
        if (transforms.empty() || transforms.size() != rig.mWeldedBones.size()
            || transforms.size() > (MaxPoseBytes - maxCore - 8) / AffineBytes)
            return {};
        std::string bytes = "WLD1" + poseTag(rig.mWeldedBones);
        bytes.reserve(8 + transforms.size() * AffineBytes);
        for (const auto& matrix : transforms)
        {
            if (!validPoseTransform(matrix))
                return {};
            appendTransform(bytes, matrix);
        }
        return bytes;
    }

    bool Ragdoll::decodeWeldedPose(const CreatureRig& rig, std::string_view data, std::vector<osg::Matrixf>& transforms)
    {
        const auto count = rig.mWeldedBones.size();
        if (!count || data.size() != 8 + count * AffineBytes
            || !data.starts_with("WLD1") || data.substr(4, 4) != poseTag(rig.mWeldedBones))
            return false;
        std::vector<osg::Matrixf> decoded(count);
        data.remove_prefix(8);
        for (auto& matrix : decoded)
            if (!readTransform(data, matrix))
                return false;
        transforms = std::move(decoded);
        return true;
    }

    void Ragdoll::reconnectCreatureLimbs(const CreatureRig& rig, unsigned mask,
        const BoneMatrices& connected, BoneMatrices& bones)
    {
        // A saved fragment can be in another room. Never use its position
        // as a shoulder or knee pivot when constructing the connected rig.
        // The separate limb restore will put it back after removing the joint.
        std::vector<bool> detached(rig.mParts.size());
        for (std::size_t bit = 0; bit < LimbSevering::RootBones.size(); ++bit)
        {
            if (!(mask & (1u << bit)))
                continue;
            const auto names = humanoidBoneCandidates(LimbSevering::RootBones[bit]);
            for (std::size_t i = 0; i < rig.mParts.size(); ++i)
                for (const auto& name : names)
                    if (Misc::StringUtils::ciEqual(rig.mParts[i].mBone, name))
                        detached[i] = true;
        }
        for (std::size_t i = 0; i < rig.mParts.size(); ++i)
        {
            const auto& part = rig.mParts[i];
            if (part.mParent < 0 || (!detached[i] && !detached[part.mParent]))
                continue;
            detached[i] = true;
            const auto& parent = rig.mParts[part.mParent].mBone;
            const auto local = connected.at(part.mBone) * osg::Matrixf::inverse(connected.at(parent));
            bones.at(part.mBone) = local * bones.at(parent);
        }
    }

    void Ragdoll::repairLegacyCreatureScale(const CreatureRig& rig, float actorScale, BoneMatrices& bones)
    {
        if (rig.mParts.empty() || !std::isfinite(actorScale) || actorScale <= 0.f)
            return;
        const auto& root = rig.mParts.front();
        const auto savedRoot = bones.find(root.mBone);
        if (savedRoot == bones.end())
            return;
        const float modelScale = root.mBindWorld.getScale().x() * actorScale;
        const float liveScale = savedRoot->second.getScale().x();
        if (!(modelScale > 0.f && liveScale > 0.f)
            || (liveScale >= .5f * modelScale && liveScale <= 2.f * modelScale))
            return;

        // RGB1 recorded positions, but no scale. Require a majority of
        // surviving joint spans to agree with the unanimated model. Keep
        // genuinely collapsed poses and the actor's own reference scale.
        std::size_t compared = 0;
        std::size_t matches = 0;
        for (const auto& part : rig.mParts)
        {
            if (part.mParent < 0)
                continue;
            const auto& parent = rig.mParts[part.mParent];
            const auto a = bones.find(parent.mBone);
            const auto b = bones.find(part.mBone);
            if (a == bones.end() || b == bones.end())
                continue;
            const float length = (part.mBindWorld.getTrans() - parent.mBindWorld.getTrans()).length() * actorScale;
            if (length <= 1e-3f)
                continue;
            ++compared;
            const float saved = (a->second.getTrans() - b->second.getTrans()).length();
            if (std::abs(saved - length) < .25f * length)
                ++matches;
        }
        if (2 * matches <= compared)
            return;
        const float ratio = modelScale / liveScale;
        for (auto& [name, bone] : bones)
            bone.preMultScale(osg::Vec3f(ratio, ratio, ratio));
    }

    Ragdoll::BonePose Ragdoll::decodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
        std::string_view savedPose, BoneMatrices& bones, bool fitWhole, BoneMatrices* welded)
    {
        const auto frame = bisectionActorFrame(actor);
        if (!frame)
            return BonePose::Rejected;
        const auto* rig = findCreatureRig(actor);
        const bool hasScale = savedPose.starts_with("RGB2");
        if (savedPose.starts_with("RGB3"))
        {
            if (rig || boneNames != getRequiredBones())
                return BonePose::Rejected;
            const auto size = 8 + boneNames.size() * AffineBytes;
            BoneMatrices locals;
            if (savedPose.size() > size && !decodeNpcLocalPose(savedPose.substr(size), locals))
                return BonePose::Rejected;
            if (!decodeNpcAssembly(savedPose.substr(0, size), *frame, bones))
                return BonePose::Rejected;
            if (welded)
                *welded = std::move(locals);
            return BonePose::Current;
        }
        if (hasScale && !rig)
            return BonePose::Rejected;
        const auto decode = [&](const std::string& tag, const auto& names, BoneMatrices& target) {
            if (!savedPose.ends_with(tag)
                || !decodeBonePoseImpl(savedPose.substr(0, savedPose.size() - tag.size()), names, *frame, target))
                return false;
            if (rig && fitWhole && !hasScale)
                if (const auto* node = actor.getRefData().getBaseNode())
                    repairLegacyCreatureScale(*rig, node->getScale().x(), target);
            return true;
        };
        const auto tag = creaturePoseTag(rig);
        const auto coreSize = 8 + boneNames.size() * (hasScale ? 10 : 7) * sizeof(float) + tag.size();
        if (rig && savedPose.size() > coreSize && savedPose.substr(coreSize).starts_with("WLD1"))
        {
            std::vector<osg::Matrixf> transforms;
            if (!decodeWeldedPose(*rig, savedPose.substr(coreSize), transforms))
                return BonePose::Rejected;
            savedPose = savedPose.substr(0, coreSize);
            if (!decode(tag, boneNames, bones))
                return BonePose::Rejected;
            if (welded)
                for (std::size_t i = 0; i < transforms.size(); ++i)
                    welded->emplace(rig->mWeldedBones[i].mBone, transforms[i]);
            return BonePose::Current;
        }
        if (decode(tag, boneNames, bones))
            return BonePose::Current;
        if (!rig || rig->mLegacyPose.empty())
            return BonePose::Rejected;

        // Match only the known layout of this model. Discard a former
        // animation handle and reconstruct added links in their parent's
        // saved frame, without applying a stale transform to a new bone.
        BoneMatrices legacy;
        std::vector<std::string> names;
        for (const auto& old : rig->mLegacyPose)
        {
            names.push_back(old.mBone);
            if (old.mBody < 0)
                legacy.emplace(old.mBone, osg::Matrixf::identity());
            else
            {
                const auto boneIt = bones.find(old.mBone);
                if (boneIt == bones.end())
                    return BonePose::Rejected;
                legacy.emplace(old.mBone, boneIt->second);
            }
        }
        const auto& root = rig->mParts.front().mBone;
        const auto rootBoneIt = bones.find(root);
        if (rootBoneIt == bones.end())
            return BonePose::Rejected;
        if (!rig->mLegacyRootHolder.empty())
        {
            const auto holderIt = legacy.find(rig->mLegacyRootHolder);
            if (holderIt == legacy.end())
                return BonePose::Rejected;
            holderIt->second = rig->mLegacyRootLocal * rootBoneIt->second;
        }
        if (!decode(creaturePoseTag(rig, true), names, legacy))
            return BonePose::Rejected;
        if (!rig->mLegacyRootHolder.empty())
        {
            const auto holderIt = legacy.find(rig->mLegacyRootHolder);
            if (holderIt == legacy.end())
                return BonePose::Rejected;
            legacy.emplace(root, osg::Matrixf::inverse(rig->mLegacyRootLocal) * holderIt->second);
            if (fitWhole)
            {
                // In some old saves the mesh carrying the torso had already
                // torn free of its child pivots. A new constraint at one of
                // those displaced pivots would preserve the gap forever.
                // Compare in root-local space, allowing for animated joints.
                // A control node can animate the entire torso relative
                // to its origin. This offset belongs to all its branches.
                const bool marker = rig->mLegacyRootHolder == rig->mLegacyPose.front().mBone;
                const auto savedRootIt = legacy.find(root);
                if (savedRootIt == legacy.end())
                    return BonePose::Rejected;
                const auto savedRoot = osg::Matrixf::inverse(savedRootIt->second);
                const auto liveRoot = osg::Matrixf::inverse(rootBoneIt->second);
                const auto bindRoot = osg::Matrixf::inverse(rig->mParts.front().mBindWorld);
                for (const auto& part : rig->mParts)
                {
                    if (part.mParent != 0)
                        continue;
                    const auto legIt = legacy.find(part.mBone);
                    if (legIt == legacy.end())
                        continue;
                    const auto liveIt = bones.find(part.mBone);
                    if (liveIt == bones.end())
                        return BonePose::Rejected;
                    const auto point = legIt->second.getTrans() * savedRoot;
                    const auto rest = part.mBindWorld.getTrans() * bindRoot;
                    const auto live = liveIt->second.getTrans() * liveRoot;
                    const float reach = marker ? rig->mBodyExtent : part.mRadius;
                    if (std::min((point - rest).length(), (point - live).length()) > reach)
                        return BonePose::Rejected;
                }
            }
        }
        const bool mounted = std::any_of(rig->mParts.begin(), rig->mParts.end(),
            [](const auto& part) { return part.mIsRider; });
        const auto legacyRootIt = legacy.find(root);
        if (legacyRootIt == legacy.end())
            return BonePose::Rejected;
        // A shoulder that used to hang from the control root can be
        // several body lengths away from its new torso anchor. Keep the
        // connected death pose at the saved reference if the joint cannot
        // reach either its bind or its animated position. Do not apply
        // this to separated limbs, which can legitimately be far away.
        if (fitWhole && !mounted)
        {
            for (const auto& old : rig->mLegacyPose)
            {
                if (old.mBody <= 0)
                    continue;
                const auto& part = rig->mParts[old.mBody];
                if (old.mParent >= 0 && rig->mLegacyPose[old.mParent].mBody == part.mParent)
                    continue;
                const auto& parent = rig->mParts[part.mParent];
                const auto restored = legacy.find(parent.mBone);
                if (restored == legacy.end())
                    continue;
                const auto livePartIt = bones.find(part.mBone);
                const auto liveParentIt = bones.find(parent.mBone);
                const auto savedPartIt = legacy.find(part.mBone);
                if (livePartIt == bones.end() || liveParentIt == bones.end() || savedPartIt == legacy.end())
                    return BonePose::Rejected;
                const auto& torso = restored->second;
                const auto bind = part.mBindWorld.getTrans() * osg::Matrixf::inverse(parent.mBindWorld) * torso;
                const auto live = livePartIt->second.getTrans() * osg::Matrixf::inverse(liveParentIt->second) * torso;
                const auto saved = savedPartIt->second.getTrans();
                const float length = std::max((bind - torso.getTrans()).length(), (live - torso.getTrans()).length());
                const float reach = (parent.mRadius + parent.mHalfLength) * torso.getScale().x();
                if ((saved - torso.getTrans()).length() > length + reach)
                    return BonePose::LegacyCreature;
            }
        }
        // Replacing rigid mesh holders with animated legs changes both
        // sides of the old contacts. Restoring those rotations one by one
        // can trap a leg through the chest. Keep the saved root and seat a
        // connected pose from the model's animation in its coordinate frame.
        const bool refitRigid = fitWhole && rig->mRebuildRigidPose;
        if (refitRigid && std::none_of(rig->mParts.begin(), rig->mParts.end(), [&](const CreatureRigPart& part) {
                return part.mParent >= 0 && legacy.contains(part.mBone)
                    && legacy.contains(rig->mParts[part.mParent].mBone);
            }))
        {
            // With no surviving parent-child pair the old control root
            // could rotate independently of the visible torso. Retain the
            // saved location and use the actor's current orientation.
            auto& torso = legacyRootIt->second;
            const auto savedPosition = torso.getTrans();
            torso = rootBoneIt->second;
            torso.setTrans(savedPosition);
        }
        const BoneMatrices reference = mounted || refitRigid ? bones : BoneMatrices{};
        const auto assemble = [&](bool animateMount) -> bool {
            for (const auto& part : rig->mParts)
            {
                const auto targetIt = bones.find(part.mBone);
                if (targetIt == bones.end())
                    return false;
                auto& target = targetIt->second;
                const auto saved = legacy.find(part.mBone);
                if (saved != legacy.end())
                    target = saved->second;
                if (part.mParent < 0)
                    continue;
                const auto& parent = rig->mParts[part.mParent];
                const auto parentIt = bones.find(parent.mBone);
                if (parentIt == bones.end())
                    return false;
                const auto& parentWorld = parentIt->second;
                if (refitRigid || part.mIsRider || (animateMount && saved == legacy.end() && !part.mIsTail))
                {
                    const auto refPartIt = reference.find(part.mBone);
                    const auto refParentIt = reference.find(parent.mBone);
                    if (refPartIt == reference.end() || refParentIt == reference.end())
                        return false;
                    const auto live = refPartIt->second * osg::Matrixf::inverse(refParentIt->second) * parentWorld;
                    if (refitRigid || saved == legacy.end())
                        target = live;
                    else
                    {
                        target.setTrans(live.getTrans());
                        fitRiderJoint(parent, part, parentWorld, target);
                    }
                }
                else if (saved == legacy.end() || (part.mIsTail && parent.mIsTail))
                {
                    // A displaced child centre is not a new joint anchor.
                    const auto bind = part.mBindWorld * osg::Matrixf::inverse(parent.mBindWorld) * parentWorld;
                    if (saved == legacy.end())
                        target = bind;
                    else
                        target.setTrans(bind.getTrans());
                }
            }
            return true;
        };
        if (!assemble(mounted))
            return BonePose::Rejected;
        if ((mounted || refitRigid) && fitWhole)
        {
            // The old reference records the bottom of the retained hull.
            // Animated struts can be much shorter than the old rigid mesh.
            // Keep the rider's pose and use the bind frame for the mount
            // if the animated legs would lift the whole rig off its anchor.
            const auto bottom = [&] {
                float z = std::numeric_limits<float>::max();
                for (const auto& part : rig->mParts)
                {
                    const auto poseIt = bones.find(part.mBone);
                    if (poseIt == bones.end())
                        continue;
                    const auto& pose = poseIt->second;
                    for (const auto& hull : part.mHulls)
                        for (const auto& vertex : hull.mVertices)
                            z = std::min(z, (vertex * pose).z());
                }
                return z;
            };
            const float floor = actor.getRefData().getPosition().asVec3().z();
            float z = bottom();
            if (mounted && z < floor)
            {
                assemble(false);
                const float neutral = bottom();
                if (neutral >= z)
                    z = neutral;
                else
                    assemble(true);
            }
            if (std::isfinite(z) && z != std::numeric_limits<float>::max())
                for (auto& [name, bone] : bones)
                    bone.setTrans(bone.getTrans() + osg::Vec3f(0, 0, floor - z));
        }
        return BonePose::LegacyCreature;
    }

    const std::vector<std::string>& Ragdoll::getRequiredBones()
    {
        static const std::vector<std::string> bones = { "Bip01 Pelvis", "Bip01 Spine1", "Bip01 Neck", "Bip01 Head",
            "Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand", "Bip01 R UpperArm", "Bip01 R Forearm",
            "Bip01 R Hand", "Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot", "Bip01 R Thigh", "Bip01 R Calf",
            "Bip01 R Foot" };
        return bones;
    }

    Ragdoll::BoneMotion Ragdoll::sampleAnimationMotion(const BoneMatrices& previous, const BoneMatrices& current,
        const osg::Vec3f& actorTranslation, float duration, BoneMotion result)
    {
        const auto center = [](const BoneMatrices& bones, const PartDef& def) {
            const osg::Vec3f start = bones.at(std::string(def.mBone)).getTrans();
            if (!def.mEnd.empty()) return (start + bones.at(std::string(def.mEnd)).getTrans()) * .5f;
            return start + npcHeadOffset(bones.at("Bip01 Head"));
        };
        for (const auto& def : sPartDefs)
        {
            osg::Vec3f p, scale; osg::Quat oldRotation, rotation, stretch;
            previous.at(std::string(def.mBone)).decompose(p, oldRotation, scale, stretch);
            current.at(std::string(def.mBone)).decompose(p, rotation, scale, stretch);
            const auto motion = RagdollEnhancement::animationMotion(Misc::Convert::toJolt<JPH::Vec3>(center(previous, def)),
                Misc::Convert::toJolt<JPH::Vec3>(center(current, def)), Misc::Convert::toJolt(oldRotation),
                Misc::Convert::toJolt(rotation), Misc::Convert::toJolt<JPH::Vec3>(actorTranslation), duration);
            result[std::string(def.mBone)] = std::pair(Misc::Convert::toOsg(motion.linear), Misc::Convert::toOsg(motion.angular));
        }
        return result;
    }

    Ragdoll::BoneMotion Ragdoll::sampleCreatureAnimationMotion(const CreatureRig& rig, const BoneMatrices& previous,
        const BoneMatrices& current, const osg::Vec3f& actorTranslation, float duration, BoneMotion result)
    {
        for (const auto& def : rig.mParts)
        {
            const auto prevIt = previous.find(def.mBone);
            const auto curIt = current.find(def.mBone);
            if (prevIt == previous.end() || curIt == current.end())
                continue;
            const osg::Vec3f prevCenter = def.mCenter * prevIt->second;
            const osg::Vec3f curCenter = def.mCenter * curIt->second;
            osg::Vec3f p, scale;
            osg::Quat oldRotation, rotation, stretch;
            prevIt->second.decompose(p, oldRotation, scale, stretch);
            curIt->second.decompose(p, rotation, scale, stretch);
            const auto motion = RagdollEnhancement::animationMotion(Misc::Convert::toJolt<JPH::Vec3>(prevCenter),
                Misc::Convert::toJolt<JPH::Vec3>(curCenter), Misc::Convert::toJolt(oldRotation),
                Misc::Convert::toJolt(rotation), Misc::Convert::toJolt<JPH::Vec3>(actorTranslation), duration);
            result[def.mBone] = std::pair(Misc::Convert::toOsg(motion.linear), Misc::Convert::toOsg(motion.angular));
        }
        return result;
    }

    Ragdoll::Ragdoll(const MWWorld::Ptr& actor, const BoneMatrices& bones, const osg::Vec3f& velocity,
        const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler, const std::optional<osg::Vec3f>& contact,
        const BoneMotion& motion, const ExtremityVertices& surfaceVertices,
        const UnsupportedExtremityBones& unsupportedBones, KickProfile kickProfile, RagdollStart placement,
        bool startAsleep)
        : mTaskScheduler(scheduler), mInitialRootVelocity(velocity), mInheritedVelocity(velocity),
          mUnsupportedExtremityBones(unsupportedBones)
    {
        for (const auto& name : getRequiredBones())
        {
            const auto found = bones.find(name);
            if (found == bones.end())
                throw std::runtime_error("Ragdoll requires standard NPC bone: " + name);
            for (int i = 0; i < 16; ++i)
                if (!std::isfinite(found->second.ptr()[i]))
                    throw std::runtime_error("Ragdoll bone matrix is not finite");
        }
        mActorOffset = actor.getRefData().getPosition().asVec3() - bones.at("Bip01 Pelvis").getTrans();
        const auto position = [&](std::string_view bone) { return bones.find(bone)->second.getTrans(); };
        osg::Vec3f animatedMomentum;
        float totalAnimatedMass = 0.f;

        struct Extremity
        {
            std::size_t mIndex;
            const std::vector<osg::Vec3f>& mVertices;
        };
        std::vector<Extremity> extremities;
        extremities.reserve(surfaceVertices.size());
        std::array<JPH::RMat44, std::size(sPartDefs)> transforms;
        mParts.reserve(std::size(sPartDefs));
        for (const PartDef& def : sPartDefs)
        {
            auto part = std::make_unique<Part>(actor, &mLivingRagdoll);
            part->mBone = def.mBone;
            part->mParent = def.mParent;

            const osg::Vec3f start = position(def.mBone);
            osg::Vec3f end;
            if (!def.mEnd.empty())
                end = position(def.mEnd);
            else
                end = start + npcHeadOffset(bones.at("Bip01 Head")) * 2.f;
            JPH::Vec3 axis = Misc::Convert::toJolt<JPH::Vec3>(end - start);
            const float length = axis.Length();
            axis = length > 1e-3f ? axis / length : JPH::Vec3(0, 0, 1);

            // A capsule along the bone (capsules lie along their Y axis).
            const auto bodyWorld = JPH::RMat44::sRotationTranslation(
                JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), axis), Misc::Convert::toJolt<JPH::RVec3>((start + end) * 0.5f));
            if (def.mBone == "Bip01 Head")
                part->mShape = makeHeadShape(def.mRadius);
            else
                part->mShape = new JPH::CapsuleShape(std::max(.5f * length - def.mRadius, .05f), def.mRadius);
            if (((def.mBone == "Bip01 L Forearm" || def.mBone == "Bip01 R Forearm")
                    && !actor.getClass().getCreatureStats(actor).mWristWound.active())
                || def.mBone == "Bip01 L Calf" || def.mBone == "Bip01 R Calf")
                if (const auto found = surfaceVertices.find(def.mEnd); found != surfaceVertices.end())
                    extremities.push_back({ mParts.size(), found->second });
            const osg::Matrixf bodyMatrix=osg::Matrixf::rotate(Misc::Convert::toOsg(bodyWorld.GetQuaternion()))
                *osg::Matrixf::translate(Misc::Convert::toOsg(bodyWorld.GetTranslation()));
            part->mRenderFromBody=bones.find(def.mBone)->second*osg::Matrixf::inverse(bodyMatrix);

            part->mRelativeDensity = def.mDensity;
            transforms[mParts.size()] = bodyWorld;
            mParts.push_back(std::move(part));
        }

        // Each hull reads the captured pose and writes only its own part. Keep
        // scene access, body IDs and momentum accumulation in skeleton order.
        mTaskScheduler->buildRagdollShapes(extremities.size(), [&](std::size_t i) {
            const auto& [index, vertices] = extremities[i];
            auto& part = *mParts[index];
            part.mEnhancedShape = makeExtremityShape(*static_cast<const JPH::CapsuleShape*>(part.mShape.GetPtr()),
                transforms[index], vertices, part.mExtremityVertices);
        });

        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            const PartDef& def = sPartDefs[i];
            const auto& part = mParts[i];
            makeBody(*part, transforms[i], def.mMass);

            // The first-person camera is anchored to this bone. Limit spin in
            // the solver so the view stays aligned with the actual body.
            if (def.mBone == "Bip01 Head" && actor == MWMechanics::getPlayer())
                part->mBody->GetMotionProperties()->SetMaxAngularVelocity(JPH::DegreesToRadians(720.f));

            // Falling as it was moving, the upper body thrown back by the killing blow.
            JPH::Vec3 partVelocity = Misc::Convert::toJolt<JPH::Vec3>(velocity);
            if (const auto it = motion.find(part->mBone); it != motion.end())
            {
                partVelocity += Misc::Convert::toJolt<JPH::Vec3>(it->second.first);
                part->mBody->SetAngularVelocityClamped(Misc::Convert::toJolt<JPH::Vec3>(it->second.second));
                animatedMomentum += it->second.first * def.mMass;
            }
            totalAnimatedMass += def.mMass;
            if (!contact && (def.mBone == "Bip01 Spine1" || def.mBone == "Bip01 Head"))
                partVelocity += Misc::Convert::toJolt<JPH::Vec3>(kick);
            else if (!contact && def.mBone == "Bip01 Pelvis")
                partVelocity += Misc::Convert::toJolt<JPH::Vec3>(kick) * 0.6f;
            part->mBody->SetLinearVelocityClamped(partVelocity);
        }
        mInheritedVelocity += animatedMomentum / totalAnimatedMass;
        if (contact && kickProfile == KickProfile::CollarThrow)
        {
            // The collar pulls the chest first. Give the head a smaller share
            // so the neck can flex. The off-centre impulse already tips the
            // torso back. Let the joints pull the pelvis and limbs along.
            mImpulse = kick * mTotalMass;
            mContact = *contact;
            const auto impulse = Misc::Convert::toJolt<JPH::Vec3>(mImpulse);
            constexpr float headShare = .1f;
            mParts[sChestPart]->mBody->AddImpulse(impulse * (1.f - headShare));
            mParts[sHeadPart]->mBody->AddImpulse(impulse * headShare);
        }
        else if (contact)
        {
            // Apply one physical kick at contact without changing the initial
            // pose or actor reference. Its total linear impulse is mass * kick.
            float totalMass = 0.f;
            for (const auto& part : mParts) totalMass += 1.f / inverseMass(*part->mBody);
            mImpulse = kick * totalMass;
            mContact = *contact;
            // The whole impulse on the light chest alone (about 5x the kick and 60 rad/s in one
            // step) separated the neck and elbows by up to 11 units before the joints caught
            // up. Share it down the chain instead: the chest leads, neighbours follow with less,
            // so adjacent parts never differ enough to tear a joint. Momentum is unchanged.
            // A low trip instead shares translation uniformly. The low contact's
            // bounded angular field makes the legs lead and the torso lag while
            // every joint starts with compatible rigid-body motion.
            const auto kickShare = [&](std::size_t i) {
                return kickProfile == KickProfile::LowTrip ? 1.f : sChestKickShare[i];
            };
            float weighted = 0;
            for (std::size_t i = 0; i < mParts.size(); ++i)
                weighted += kickShare(i) / inverseMass(*mParts[i]->mBody);
            const JPH::Vec3 lead = Misc::Convert::toJolt<JPH::Vec3>(mImpulse) / weighted;
            // The off-centre contact tips the body over as a whole, at a tumble's pace.
            JPH::Vec3 com(0, 0, 0);
            for (const auto& part : mParts)
                com += centerOfMass(*part->mBody) / inverseMass(*part->mBody);
            com /= totalMass;
            JPH::Mat44 inertia = JPH::Mat44::sZero();
            for (const auto& part : mParts)
                inertia = inertia + inertiaAbout(*part->mBody, com);
            JPH::Mat44 invInertia;
            JPH::Vec3 spin = JPH::Vec3::sZero();
            if (safeInverse3x3(inertia, invInertia))
                spin = invInertia.Multiply3x3(
                    (Misc::Convert::toJolt<JPH::Vec3>(*contact) - com).Cross(Misc::Convert::toJolt<JPH::Vec3>(mImpulse)));
            JPH::Vec3 trip = lead;
            if (kickProfile == KickProfile::LowTrip)
                computeLowTripKick(kick, Misc::Convert::toJolt<JPH::Vec3>(*contact) - com, totalMass, trip, spin, mImpulse);
            constexpr float maxSpin = 4.f; // rad/s
            if (spin.Length() > maxSpin)
                spin *= maxSpin / spin.Length();
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                JPH::Body* body = mParts[i]->mBody;
                body->SetLinearVelocityClamped(body->GetLinearVelocity() + trip * kickShare(i)
                    + spin.Cross(centerOfMass(*body) - com));
                body->SetAngularVelocityClamped(body->GetAngularVelocity() + spin);
            }

        }
        // The profile is anatomical; retain each visual bone's fixed local offset
        // from its physical capsule so an arbitrary death pose is not the target.
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            osg::Vec3f bonePosition, scale; osg::Quat rotation, stretch;
            bones.at(mParts[i]->mBone).decompose(bonePosition, rotation, scale, stretch);
            const JPH::Quat rawBoneInBody = mParts[i]->mBody->GetRotation().Conjugated()
                * Misc::Convert::toJolt(rotation);
            if (!std::isfinite(rawBoneInBody.LengthSq()) || rawBoneInBody.LengthSq() <= 1e-12f)
                throw std::runtime_error("Invalid ragdoll anatomical bone frame");
            mBoneInBody[i] = rawBoneInBody.Normalized();
            if (!RagdollEnhancement::validRotation(mBoneInBody[i]))
                throw std::runtime_error("Invalid ragdoll anatomical bone frame");
        }
        mController = std::make_unique<RagdollController>();
        static std::atomic<std::uint64_t> generation{ 0 };
        static_cast<RagdollController*>(mController.get())->mGeneration = ++generation;
        // Joints where each part meets its parent, twisting around the part's own bone.
        for (size_t i = 0; i < mParts.size(); ++i)
        {
            const PartDef& def = sPartDefs[i];
            if (def.mParent >= 0)
                addJoint(def.mParent, i, position(def.mBone), def.mSwing1, def.mSwing2, def.mTwist);
        }
        JPH::RagdollSettings hierarchy;
        hierarchy.mSkeleton = new JPH::Skeleton;
        hierarchy.mParts.resize(mParts.size());
        for (const auto& part : mParts)
            hierarchy.mSkeleton->AddJoint(part->mBone.c_str(), part->mParent);
        setupController(hierarchy);
        addToWorld(placement, std::nullopt, startAsleep);
        struct RollbackGuard
        {
            Ragdoll* self;
            bool committed = false;
            ~RollbackGuard()
            {
                if (!committed && self->mRegistered)
                {
                    self->mTaskScheduler->removeRagdollBodies(
                        self->mBodies, self->mConstraints, self->mController.get());
                    self->mRegistered = false;
                }
            }
        } rollback{ this };
        if (placement == RagdollStart::Active)
            configureEnhancement();
        // The collar already drives the joints. Skip the extra limb torques used for strikes.
        if (kickProfile != KickProfile::CollarThrow && Settings::game().mRagdollEnhancement && kick.length2() > 0)
        {
            // Compatibility start/ledge paths already own their velocity change.
            // Inform the controller once, adding only its bounded limb response.
            const osg::Vec3f point = contact.value_or(Misc::Convert::toOsg(centerOfMass(*mParts[sChestPart]->mBody)));
            const std::size_t part = kickProfile == KickProfile::LowTrip
                ? std::numeric_limits<std::size_t>::max() : sChestPart;
            applyImpact(part, point, contact ? mImpulse : kick * 27.2f, 0, true);
        }
        mPartFragment.assign(mParts.size(), 0u);
        if (const auto head = cutPart(HeadFragment))
        {
            mHeadPart = *head;
            mHasHeadPart = true;
        }
        recordInitialPose(bones);
        rollback.committed = true;
    }

    std::optional<std::size_t> Ragdoll::cutPart(unsigned bit) const
    {
        if (mCreature && mCreature->mAnimalCuts.mMask)
        {
            if (!bit)
                return 0;
            if (!(mCreature->mAnimalCuts.mMask & bit))
                return {};
            return mCreature->mAnimalCuts.joint(bit).mPart;
        }
        if (!bit)
            return findPartByCanonicalBone("Bip01 Pelvis");
        if (bit == BisectionFragment)
            return findPartByCanonicalBone("Bip01 Spine1");
        if (bit == HeadFragment)
            return findPartByCanonicalBone("Bip01 Head");
        return findPartByCanonicalBone(LimbSevering::RootBones[std::countr_zero(bit)]);
    }

    std::optional<std::size_t> Ragdoll::findPartByCanonicalBone(std::string_view canonical) const
    {
        for (const auto& candidate : humanoidBoneCandidates(canonical))
            for (std::size_t i = 0; i < mParts.size(); ++i)
                if (Misc::StringUtils::ciEqual(mParts[i]->mBone, candidate))
                    return i;
        return std::nullopt;
    }

    bool Ragdoll::isDescendantOf(std::size_t part, std::size_t root) const
    {
        int cur = static_cast<int>(part);
        for (std::size_t guard = 0; cur >= 0 && cur < static_cast<int>(mParts.size()) && guard <= mParts.size(); ++guard)
        {
            if (static_cast<std::size_t>(cur) == root)
                return true;
            cur = mParts[cur]->mParent;
        }
        return false;
    }

    std::string Ragdoll::getPoseData() const
    {
        const auto ptr = getPtr();
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
        if (!animation || !animation->isRagdollPose())
            return {};
        std::vector<std::string> boneNames;
        const auto* rig = mCreature;
        if (rig)
        {
            boneNames.reserve(rig->mParts.size());
            for (const auto& part : rig->mParts)
                boneNames.push_back(part.mBone);
        }
        else
            boneNames = getRequiredBones();
        BoneMatrices bones;
        for (const auto& name : boneNames)
        {
            const auto bone = animation->getBoneWorldMatrix(name);
            if (!bone)
                return {};
            bones.emplace(name, *bone);
        }
        if (!rig)
        {
            // A joint rotated through a non-uniform race scale also needs
            // its affine frame while the corpse is still in one piece.
            const auto frame = bisectionActorFrame(ptr);
            if (!frame)
                return {};
            auto pose = encodeNpcAssembly(bones, *frame);
            if (!pose.empty())
                pose += mNpcLocalPose;
            return pose;
        }
        auto pose = encodeBonePose(ptr, boneNames, bones, true);
        if (!pose.empty() && !rig->mWeldedBones.empty())
            pose += captureWeldedPose(*rig, *animation);
        return pose;
    }

    std::string Ragdoll::getAssemblyPose() const
    {
        // Joint fitting needs the original connected skeleton. Independent
        // NIF props continue to move after it was captured. Save their live
        // local pose, including the transform of their animation root.
        if (!mLooseMeshes.empty() && !mAssemblyPose.empty())
            if (const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                return mAssemblyPose + captureWeldedPose(*mCreature, *animation);
        if (!mNpcLocalPose.empty() && !mAssemblyPose.empty())
            return mAssemblyPose + mNpcLocalPose;
        return mAssemblyPose;
    }

    void Ragdoll::recordInitialPose(const BoneMatrices& bones)
    {
        // Preserve the connected skeleton used to fit the joints. Never
        // size a new capsule from a detached head and a neck in another cell.
        if (!mCreature)
        {
            if (const auto frame = bisectionActorFrame(getPtr()))
                mAssemblyPose = encodeNpcAssembly(bones, *frame);
            // Frozen local transforms are identical for the connected pose
            // and every later fragment. Capture them once, before the first
            // simulation step, instead of sampling on each Lua pose request.
            if (const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
            {
                BoneMatrices locals;
                for (const auto name : sNpcLocalBones)
                    if (const auto* node = dynamic_cast<const osg::MatrixTransform*>(animation->getNode(name)))
                        locals.emplace(name, node->getMatrix());
                mNpcLocalPose = encodeNpcLocalPose(locals);
            }
        }
        else if (const auto* rig = findCreatureRig(getPtr()))
        {
            std::vector<std::string> names;
            names.reserve(rig->mParts.size());
            for (const auto& part : rig->mParts)
                names.push_back(part.mBone);
            mAssemblyPose = encodeBonePose(getPtr(), names, bones, true);
            if (!mAssemblyPose.empty() && !rig->mWeldedBones.empty() && mLooseMeshes.empty())
                if (const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr()))
                    mAssemblyPose += captureWeldedPose(*rig, *animation);
        }
        getBonePosesRef(1.f);
        mInitialCOMVelocity=getDynamics()[1]; // measured from all part masses, before their first step
        mInitialMaxAngularSpeed = mMaxAngularSpeed;
        for (const auto& [bone, pose] : mLastPoses)
        {
            const auto& source=bones.at(bone);
            const osg::Vec3f displacement = pose.getTrans() - source.getTrans();
            mInitialPoseError = std::max(mInitialPoseError, displacement.length());
            mInitialRelativeError = std::max(mInitialRelativeError, (displacement - mInitialPlacement).length());
            osg::Vec3f pa,pb,sa,sb;osg::Quat a,b,soa,sob;
            pose.decompose(pa,a,sa,soa);source.decompose(pb,b,sb,sob);
            for (int i=0;i<16;++i) mInitialMatrixError=std::max(mInitialMatrixError,std::abs(pose.ptr()[i]-source.ptr()[i]));
            const double dot=std::abs(a.x()*b.x()+a.y()*b.y()+a.z()*b.z()+a.w()*b.w())/(a.length()*b.length());
            mInitialRotationError=std::max(mInitialRotationError,float(2.*std::acos(std::clamp(dot,0.,1.))*57.295779513));
        }
    }

    Ragdoll::Ragdoll(const MWWorld::Ptr& actor, const CreatureRig& rig, const BoneMatrices& bones,
        const osg::Vec3f& velocity, const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler,
        const std::optional<osg::Vec3f>& contact, const BoneMotion& motion, KickProfile kickProfile, RagdollStart placement,
        std::optional<float> savedBottom, bool startAsleep)
        : mTaskScheduler(scheduler), mInitialRootVelocity(velocity), mInheritedVelocity(velocity), mCreature(&rig)
    {
        for (std::size_t partIdx = 0; partIdx < rig.mParts.size(); ++partIdx)
        {
            const auto& def = rig.mParts[partIdx];
            const auto found = bones.find(def.mBone);
            if (found == bones.end())
                throw std::runtime_error("Creature ragdoll requires bone: " + def.mBone);
            for (int i = 0; i < 16; ++i)
                if (!std::isfinite(found->second.ptr()[i]))
                    throw std::runtime_error("Ragdoll bone matrix is not finite");
        }
        const auto boneAt = [&](const CreatureRigPart& def) -> const osg::Matrixf& { return bones.find(def.mBone)->second; };
        mRootPoseIndex = rig.mRootPoseIndex;
        mActorOffset = actor.getRefData().getPosition().asVec3() - boneAt(rig.mParts.front()).getTrans();
        float totalMass = 0.f;
        // What a dead body of this kind does in water: metal and bare bone go down,
        // a gasbag or a fish comes up, flesh hangs near the surface.
        const auto* record = actor.get<ESM::Creature>()->mBase;
        const int flags = record->mFlags;
        // The record's blood type is its material: 1 is dust and bone, 2 is metal sparks.
        const float density = record->mBloodType == 2 ? 2.5f
            : record->mBloodType == 1 ? 1.3f
            : (flags & ESM::Creature::Flies) ? .7f
            : ((flags & ESM::Creature::Swims) && !(flags & ESM::Creature::Walks)) ? .9f
            : (flags & ESM::Creature::Bipedal) ? .95f : 1.05f;
        unsigned realThighs = 0;
        for (const auto& def : rig.mParts)
            if (def.mParent == 0 && (def.mHalfLength > 1.5f || def.mVolume > 400.f)
                && Misc::StringUtils::lowerCase(def.mBone).find("thigh") != std::string::npos)
                ++realThighs;
        const bool isBipedRig = rig.mArchetype == CreatureArchetype::Biped;
        const bool isQuadrupedRig = rig.mArchetype == CreatureArchetype::Quadruped;

        // Read canonical humanoid roles persisted by buildRuntimeCreatureRig (falling back
        // to bone-name matching only if a synthetic rig did not populate mHumanoidRole).
        using HumanoidRole = CreatureHumanoidRole;
        std::vector<HumanoidRole> partRoles(rig.mParts.size(), HumanoidRole::None);
        bool hasPersistedRoles = false;
        for (std::size_t idx = 0; idx < rig.mParts.size(); ++idx)
        {
            partRoles[idx] = rig.mParts[idx].mHumanoidRole;
            hasPersistedRoles |= (partRoles[idx] != HumanoidRole::None);
        }
        auto findRole = [&](HumanoidRole role) -> std::optional<std::size_t> {
            for (std::size_t idx = 0; idx < partRoles.size(); ++idx)
                if (partRoles[idx] == role)
                    return idx;
            return std::nullopt;
        };
        if (!hasPersistedRoles && isBipedRig && realThighs >= 2)
        {
            for (std::size_t idx = 0; idx < rig.mParts.size(); ++idx)
            {
                const std::string lb = Misc::StringUtils::lowerCase(rig.mParts[idx].mBone);
                const bool isLeft = lb.find(" l ") != std::string::npos || lb.find("_l_") != std::string::npos
                    || lb.find("la_l") != std::string::npos;
                const bool isRight = lb.find(" r ") != std::string::npos || lb.find("_r_") != std::string::npos;
                if (idx == 0 && lb.find("pelvis") != std::string::npos) partRoles[idx] = HumanoidRole::Pelvis;
                else if (lb.find("spine") != std::string::npos || lb.find("spjne") != std::string::npos)
                {
                    if (!findRole(HumanoidRole::Spine)) partRoles[idx] = HumanoidRole::Spine;
                }
                else if (lb.find("head") != std::string::npos && !findRole(HumanoidRole::Head))
                    partRoles[idx] = HumanoidRole::Head;
                else if (lb.find("upperarm") != std::string::npos)
                    partRoles[idx] = isLeft ? HumanoidRole::LUpperArm : (isRight ? HumanoidRole::RUpperArm : HumanoidRole::None);
                else if (lb.find("forearm") != std::string::npos || lb.find("la_l") != std::string::npos)
                    partRoles[idx] = isLeft ? HumanoidRole::LForearm : (isRight ? HumanoidRole::RForearm : HumanoidRole::None);
                else if (lb.find("thigh") != std::string::npos)
                    partRoles[idx] = isLeft ? HumanoidRole::LThigh : (isRight ? HumanoidRole::RThigh : HumanoidRole::None);
                else if (lb.find("calf") != std::string::npos)
                    partRoles[idx] = isLeft ? HumanoidRole::LCalf : (isRight ? HumanoidRole::RCalf : HumanoidRole::None);
            }
        }
        const auto idxPelvis = findRole(HumanoidRole::Pelvis);
        const auto idxSpine = findRole(HumanoidRole::Spine);
        const auto idxHead = findRole(HumanoidRole::Head);
        const auto idxLSh = findRole(HumanoidRole::LUpperArm);
        const auto idxRSh = findRole(HumanoidRole::RUpperArm);
        const auto idxLTh = findRole(HumanoidRole::LThigh);
        const auto idxRTh = findRole(HumanoidRole::RThigh);
        const auto idxLCalf = findRole(HumanoidRole::LCalf);
        const auto idxRCalf = findRole(HumanoidRole::RCalf);
        const bool uprightBiped = isBipedRig;
        bool humanoidAnatomical = uprightBiped && idxPelvis && idxSpine && idxHead && idxLSh && idxRSh && idxLTh && idxRTh
            && findRole(HumanoidRole::LForearm) && findRole(HumanoidRole::RForearm) && idxLCalf && idxRCalf;
        JPH::Vec3 torsoR(1, 0, 0), torsoF(0, 1, 0), torsoU(0, 0, 1);
        // Define the torso frame in bind space. On reload a rotated
        // shoulder or a folded leg must not move any joint's limit cone.
        float humanScale = 1.f;
        if (humanoidAnatomical)
        {
            const JPH::Vec3 midHip = (Misc::Convert::toJolt<JPH::Vec3>(rig.mParts[*idxLTh].mBindWorld.getTrans())
                + Misc::Convert::toJolt<JPH::Vec3>(rig.mParts[*idxRTh].mBindWorld.getTrans())) * float(0.5);
            const JPH::Vec3 headPos = Misc::Convert::toJolt<JPH::Vec3>(rig.mParts[*idxHead].mBindWorld.getTrans());
            const JPH::Vec3 lShPos = Misc::Convert::toJolt<JPH::Vec3>(rig.mParts[*idxLSh].mBindWorld.getTrans());
            const JPH::Vec3 rShPos = Misc::Convert::toJolt<JPH::Vec3>(rig.mParts[*idxRSh].mBindWorld.getTrans());
            const JPH::Vec3 midSh = (lShPos + rShPos) * float(0.5);
            const JPH::Vec3 upVec = (midSh - midHip).LengthSq() > float(100) ? (midSh - midHip) : (headPos - midHip);
            const float upLen = upVec.Length();
            JPH::Vec3 rVec = rShPos - lShPos;
            if (upLen > float(10) && rVec.LengthSq() > float(4))
            {
                torsoU = upVec / upLen;
                rVec -= torsoU * rVec.Dot(torsoU);
                if (rVec.LengthSq() > float(4))
                {
                    torsoR = rVec.Normalized();
                    torsoF = torsoU.Cross(torsoR).Normalized();
                    const auto& hips = rig.mParts[*idxPelvis];
                    const float scale = static_cast<float>(
                        boneAt(hips).getScale().x() / std::max(hips.mBindWorld.getScale().x(), 1.e-6));
                    humanScale = std::clamp((headPos - midHip).Length() * scale / 58.f, 0.35f, 4.f);
                }
                else
                    humanoidAnatomical = false;
            }
            else
                humanoidAnatomical = false;
        }

        // Capture the welded children's transforms before dispatch. Workers only
        // read the rig and bone snapshot, never the actor or its scene graph.
        struct PartBuild
        {
            std::vector<CreatureRigPart::HullTransform> mPose;
            JPH::RMat44 mBodyWorld;
            osg::Matrixf mRenderFromBody;
            JPH::ShapeRefC mShape;
            float mSize;
            bool mScattered = false;
            bool mUsedPosedHulls = false;
        };
        std::vector<PartBuild> builds(rig.mParts.size());
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(actor);
        for (std::size_t i = 0; i < builds.size(); ++i)
            builds[i].mPose = rig.mParts[i].captureHullPose(animation);

        mTaskScheduler->buildRagdollShapes(builds.size(), [&](std::size_t partIdx) {
            const auto& def = rig.mParts[partIdx];
            auto& build = builds[partIdx];
            const osg::Matrixf& bone = boneAt(def);
            const float size = meanAbsScale(bone);
            if (!std::isfinite(size) || size <= 1e-3f)
                throw std::runtime_error("Invalid creature bone scale: " + def.mBone);
            build.mSize = size;

            auto localCenter = def.mCenter;
            const auto posedHulls = def.fitAnimatedHulls(build.mPose, localCenter);
            build.mUsedPosedHulls = !posedHulls.empty();
            // Ordinary limb flexion leaves the torso near its pivot.
            // A disassembled death mesh can move it by more than its
            // entire length, invalidating the upright anatomical frame.
            if (def.mParent < 0 && placement != RagdollStart::Active && isBipedRig && !posedHulls.empty())
                build.mScattered = localCenter.length() > def.mCenter.length() + 2.f * (def.mRadius + def.mHalfLength);
            const osg::Vec3f center = localCenter * bone;
            osg::Vec3f axisWorld = osg::Matrixf::transform3x3(def.mAxis, bone);
            for (int i = 0; i < 3; ++i)
                if (!std::isfinite(center[i]) || !std::isfinite(axisWorld[i]))
                    throw std::runtime_error("Non-finite creature bone: " + def.mBone);
            if (axisWorld.normalize() < 1e-6f)
                axisWorld = osg::Vec3f(0, 0, 1);

            const JPH::Quat bodyRot = JPH::Quat::sFromTo(
                JPH::Vec3(0, 1, 0), Misc::Convert::toJolt<JPH::Vec3>(axisWorld));
            build.mBodyWorld = JPH::RMat44::sRotationTranslation(bodyRot, Misc::Convert::toJolt<JPH::RVec3>(center));
            build.mRenderFromBody = makeRenderFromBody(bone, bodyRot, center);

            // Keep each fitted convex piece. Concave creature parts then
            // participate in sweeps, contacts and buoyancy with the same shape.
            build.mShape = makeCreatureShape(posedHulls.empty() ? def.mHulls : posedHulls, build.mRenderFromBody);
            if (!build.mShape)
                build.mShape = new JPH::CapsuleShape(std::max(def.mHalfLength * size, .05f),
                    std::max(def.mRadius * size, 1.5f));
        });

        // Assign body IDs and accumulate mass in the original skeleton order.
        bool scattered = false;
        osg::Vec3f animatedMomentum;
        mParts.reserve(builds.size());
        for (std::size_t partIdx = 0; partIdx < builds.size(); ++partIdx)
        {
            const auto& def = rig.mParts[partIdx];
            auto& build = builds[partIdx];
            scattered |= build.mScattered;
            auto part = std::make_unique<Part>(actor, &mLivingRagdoll);
            part->mBone = def.mBone;
            part->mParent = def.mParent;
            part->mRenderFromBody = build.mRenderFromBody;
            part->mShape = std::move(build.mShape);
            const float size = build.mSize;
            const float mass = std::max(0.25f, def.mMass * std::pow(size, sCreatureMassScaleExponent));
            part->mRelativeDensity = density;
            makeBody(*part, build.mBodyWorld, mass);
            // Give long chains and wide wings a larger solver budget only
            // in the Jolt islands they touch. Ordinary props and NPCs keep
            // the cheaper profile.
            if (rig.mParts.size() >= 16 || rig.mBodyExtent > 320.f
                || (rig.mArchetype == CreatureArchetype::Aquatic && rig.mParts.size() >= 10))
            {
                auto* motionProperties = part->mBody->GetMotionProperties();
                // Long strider limbs and articulated tentacles can bear
                // the entire creature on a single contact at the tip.
                const bool longLevers = rig.mBodyExtent * size > 1000.f
                    || (rig.mArchetype == CreatureArchetype::Aquatic && rig.mParts.size() >= 10);
                motionProperties->SetNumVelocityStepsOverride(longLevers ? 18 : 14);
                motionProperties->SetNumPositionStepsOverride(longLevers ? 6 : 5);
            }

            // Convex hulls have real flat contact faces (unlike rolling capsules/spheres),
            // so keep angular damping moderate enough for natural collapse while still
            // dissipating floor-contact micro-jitter cleanly into sleep.
            part->mBody->SetRestitution(0.02f);
            part->setDamping(0.18f, 0.42f);
            part->mBody->SetFriction(0.78f);

            if (humanoidAnatomical)
            {
                const HumanoidRole role = partRoles[partIdx];
                if (role == HumanoidRole::Head)
                {
                    part->setDamping(0.15f, 0.35f);
                    part->mBody->SetFriction(0.62f);
                }
                else if (role == HumanoidRole::LUpperArm || role == HumanoidRole::RUpperArm)
                {
                    part->setDamping(0.16f, 0.32f);
                    part->mBody->SetFriction(0.62f);
                }
                else if (role == HumanoidRole::LForearm || role == HumanoidRole::RForearm)
                {
                    part->setDamping(0.16f, 0.30f);
                    part->mBody->SetFriction(0.54f);
                }
                else if (role == HumanoidRole::LCalf || role == HumanoidRole::RCalf
                    || Misc::StringUtils::ciEndsWith(def.mBone, " foot"))
                {
                    // Moderate boot friction lets legs buckle cleanly without ice-skating.
                    part->setDamping(0.16f, 0.34f);
                    part->mBody->SetFriction(0.46f);
                }
                else if (def.mIsWing || def.mIsAppendage)
                {
                    part->setDamping(0.15f, 0.28f);
                    part->mBody->SetFriction(0.38f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Arthropod)
            {
                if (partIdx == 0 || !def.mIsAppendage)
                {
                    part->setDamping(0.16f, 0.45f);
                    part->mBody->SetFriction(0.60f);
                }
                else
                {
                    // Multi-legged arthropods: low-friction legs still fold under the carapace,
                    // with enough angular damping to stop perpetual floor jitter.
                    part->setDamping(0.12f, 0.28f);
                    part->mBody->SetFriction(0.18f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Flyer)
            {
                if (def.mIsWing || def.mIsAppendage)
                {
                    part->setDamping(0.12f, 0.28f);
                    part->mBody->SetFriction(0.22f);
                }
                else
                {
                    part->setDamping(0.14f, 0.42f);
                    part->mBody->SetFriction(0.55f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Quadruped)
            {
                const std::string lb = Misc::StringUtils::lowerCase(def.mBone);
                const bool limbOrTail = def.mIsAppendage
                    || lb.find("thigh") != std::string::npos || lb.find("calf") != std::string::npos
                    || lb.find("forearm") != std::string::npos || lb.find("upperarm") != std::string::npos
                    || lb.find("leg") != std::string::npos || lb.find("foot") != std::string::npos
                    || lb.find("hand") != std::string::npos;
                if (limbOrTail)
                {
                    part->setDamping(0.14f, 0.34f);
                    part->mBody->SetFriction(def.mIsThin ? 0.30f : 0.55f);
                }
                else
                {
                    part->setDamping(0.18f, 0.48f);
                    part->mBody->SetFriction(0.78f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Aquatic)
            {
                const bool floatingGasbag = (flags & ESM::Creature::Flies) != 0;
                // Buoyant floating gas-bags (netches) drift down cleanly onto their side
                // while loose tentacles fold flat beneath the dome without rolling endlessly.
                if (floatingGasbag)
                    part->setDamping(0.65f, partIdx == 0 ? 0.78f : 0.64f);
                else
                    part->setDamping(0.16f, partIdx == 0 ? 0.55f : 0.32f);
                part->mBody->SetFriction(partIdx == 0 ? 0.65f : 0.18f);
            }
            else
            {
                part->setDamping(0.16f, 0.44f);
                part->mBody->SetFriction(0.55f);
            }

            if (def.mIsThin)
            {
                // Long thin tentacles/whip-tails slide out cleanly without propping the body up,
                // while retaining mild friction/damping so they come to rest instead of whipping.
                part->mBody->SetFriction(0.09f);
            }

            JPH::Vec3 partVelocity = Misc::Convert::toJolt<JPH::Vec3>(velocity);
            if (const auto it = motion.find(part->mBone); it != motion.end())
            {
                partVelocity += Misc::Convert::toJolt<JPH::Vec3>(it->second.first);
                part->mBody->SetAngularVelocityClamped(Misc::Convert::toJolt<JPH::Vec3>(it->second.second));
            }
            part->mBody->SetLinearVelocityClamped(partVelocity);
            mParts.push_back(std::move(part));
        }
        mController = std::make_unique<RagdollController>();
        static std::atomic<std::uint64_t> generation{ 0 };
        auto* creatureControl = static_cast<RagdollController*>(mController.get());
        creatureControl->mGeneration = (std::uint64_t(1) << 62) | ++generation;
        creatureControl->mCreature = true;
        creatureControl->mStartFromAnimation = placement == RagdollStart::Active;
        // Stabilize the complete hierarchy before computing momentum. Jolt
        // redistributes mass along the chain while retaining its total.
        std::vector<JPH::RVec3> pivots(mParts.size());
        for (std::size_t i = 1; i < mParts.size(); ++i)
        {
            const auto& part = rig.mParts[i];
            pivots[i] = scattered ? scatteredJoint(*mParts[part.mParent]->mBody, *mParts[i]->mBody)
                                  : Misc::Convert::toJolt<JPH::RVec3>(boneAt(part).getTrans());
        }
        JPH::RagdollSettings settings;
        {
            settings.mSkeleton = new JPH::Skeleton;
            settings.mParts.resize(mParts.size());
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const auto& part = mParts[i];
                settings.mSkeleton->AddJoint(part->mBone.c_str(), part->mParent);
                static_cast<JPH::BodyCreationSettings&>(settings.mParts[i]) = part->mBody->GetBodyCreationSettings();
            }
            // Reuse the cached bind-pose exclusion table for this creature model
            // instead of re-running O(N^2) CollideShape queries on every death.
            JPH::Ref<JPH::GroupFilterTable> cachedAnatomy;
            const bool canCacheAnatomy = rig.mWeldedBones.empty() && rig.mParts.size() == mParts.size() && rig.mAnatomyCache;
            if (canCacheAnatomy)
            {
                std::lock_guard lock(rig.mAnatomyCache->mMutex);
                cachedAnatomy = rig.mAnatomyCache->mFilter;
            }
            if (!cachedAnatomy)
            {
                const auto rigidBindTransform = [](const osg::Matrixf& transform, const CreatureRigPart& def,
                    float relScale, JPH::Quat& outRot, JPH::Vec3& outPos) -> bool {
                    osg::Vec3f t, sc;
                    osg::Quat r, so;
                    transform.decompose(t, r, sc, so);
                    const JPH::Quat q = Misc::Convert::toJolt(r).Normalized();
                    const JPH::Vec3 p = Misc::Convert::toJolt<JPH::Vec3>(t);
                    if (RagdollEnhancement::validRotation(q) && RagdollEnhancement::finite(p))
                    {
                        outRot = q;
                        outPos = p;
                        return true;
                    }
                    const osg::Vec3f center = (def.mCenter * def.mBindWorld) * relScale;
                    osg::Vec3f axisWorld = osg::Matrixf::transform3x3(def.mAxis, def.mBindWorld);
                    if (axisWorld.normalize() < 1e-6f)
                        axisWorld = osg::Vec3f(0, 0, 1);
                    outRot = JPH::Quat::sFromTo(JPH::Vec3(0, 1, 0), Misc::Convert::toJolt<JPH::Vec3>(axisWorld));
                    outPos = Misc::Convert::toJolt<JPH::Vec3>(center);
                    return false;
                };
                if (canCacheAnatomy)
                {
                    // Build bind-pose collision exclusions from unscaled template shapes
                    // and transforms so a scaled creature dying first cannot poison the
                    // shared anatomy cache for normal-scale instances.
                    JPH::RagdollSettings anatomySettings;
                    anatomySettings.mSkeleton = settings.mSkeleton;
                    anatomySettings.mParts.resize(rig.mParts.size());
                    std::vector<JPH::Mat44> bind;
                    bind.reserve(rig.mParts.size());
                    for (std::size_t i = 0; i < rig.mParts.size(); ++i)
                    {
                        const auto& def = rig.mParts[i];
                        const osg::Vec3f boneS = boneAt(def).getScale();
                        const osg::Vec3f bindS = def.mBindWorld.getScale();
                        const bool reuseLiveShape = i < builds.size() && !builds[i].mUsedPosedHulls
                            && mParts[i]->mShape && (boneS - bindS).length2() < 1e-6f;
                        JPH::Quat bindRot;
                        JPH::Vec3 bindPos;
                        JPH::ShapeRefC shape;
                        if (reuseLiveShape)
                        {
                            const osg::Matrixf transform = osg::Matrixf::inverse(mParts[i]->mRenderFromBody) * def.mBindWorld;
                            if (rigidBindTransform(transform, def, 1.f, bindRot, bindPos))
                                shape = mParts[i]->mShape;
                        }
                        if (!shape)
                        {
                            const osg::Vec3f center = def.mCenter * def.mBindWorld;
                            osg::Vec3f axisWorld = osg::Matrixf::transform3x3(def.mAxis, def.mBindWorld);
                            if (axisWorld.normalize() < 1e-6f)
                                axisWorld = osg::Vec3f(0, 0, 1);
                            bindRot = JPH::Quat::sFromTo(
                                JPH::Vec3(0, 1, 0), Misc::Convert::toJolt<JPH::Vec3>(axisWorld));
                            bindPos = Misc::Convert::toJolt<JPH::Vec3>(center);
                            const osg::Matrixf renderFromBody = makeRenderFromBody(def.mBindWorld, bindRot, center);
                            shape = makeCreatureShape(def.mHulls, renderFromBody);
                            if (!shape)
                                shape = new JPH::CapsuleShape(
                                    std::max(def.mHalfLength, .05f), std::max(def.mRadius, 1.5f));
                        }
                        anatomySettings.mParts[i].SetShape(shape.GetPtr());
                        anatomySettings.mParts[i].mPosition = JPH::RVec3(bindPos);
                        anatomySettings.mParts[i].mRotation = bindRot;
                        bind.push_back(JPH::Mat44::sRotationTranslation(bindRot, bindPos));
                    }
                    anatomySettings.DisableParentChildCollisions(bind.data());
                    cachedAnatomy = const_cast<JPH::GroupFilterTable*>(static_cast<const JPH::GroupFilterTable*>(
                        anatomySettings.mParts.front().mCollisionGroup.GetGroupFilter()));
                    if (cachedAnatomy)
                    {
                        std::lock_guard lock(rig.mAnatomyCache->mMutex);
                        if (!rig.mAnatomyCache->mFilter)
                            rig.mAnatomyCache->mFilter = cachedAnatomy;
                        else
                            cachedAnatomy = rig.mAnatomyCache->mFilter;
                    }
                }
                else
                {
                    std::vector<JPH::Mat44> bind;
                    bind.reserve(mParts.size());
                    for (std::size_t i = 0; i < mParts.size(); ++i)
                    {
                        const float s = i < builds.size() ? builds[i].mSize : 1.f;
                        const float bindScale = meanAbsScale(rig.mParts[i].mBindWorld);
                        const float relScale = bindScale > 1e-6f ? s / bindScale : 1.f;
                        const auto scaledBind = rig.mParts[i].mBindWorld
                            * osg::Matrixf::scale(relScale, relScale, relScale);
                        const auto transform = osg::Matrixf::inverse(mParts[i]->mRenderFromBody) * scaledBind;
                        JPH::Quat bindRot;
                        JPH::Vec3 bindPos;
                        rigidBindTransform(transform, rig.mParts[i], relScale, bindRot, bindPos);
                        bind.push_back(JPH::Mat44::sRotationTranslation(bindRot, bindPos));
                    }
                    settings.DisableParentChildCollisions(bind.data());
                    cachedAnatomy = const_cast<JPH::GroupFilterTable*>(static_cast<const JPH::GroupFilterTable*>(
                        settings.mParts.front().mCollisionGroup.GetGroupFilter()));
                }
            }
            creatureControl->mAnatomy = cachedAnatomy.GetPtr();

            // Opposite boots may touch in the bind pose. Permanently
            // excluding the lower legs lets them pass through each other
            // as the knees fold, trapping them between pelvis and ground.
            if (humanoidAnatomical && rig.mParts[*idxLCalf].mParent == static_cast<int>(*idxLTh)
                && rig.mParts[*idxRCalf].mParent == static_cast<int>(*idxRTh))
                creatureControl->enableIndependentPair(*idxLCalf, *idxRCalf);

            // The collision hull may cover only the tip of a long limb.
            // Account for the span to its furthest pivot as a uniform link.
            // Its mean squared lever is L^2 / 3. Use the parallel-axis
            // theorem so a long link resists bending without also resisting
            // axial spin. Stabilize the hierarchy with these moments in place.
            std::vector<JPH::Vec3> arms(mParts.size(), JPH::Vec3::sZero());
            for (std::size_t i = 1; i < mParts.size(); ++i)
            {
                const auto pivot = pivots[i];
                for (std::size_t j : { i, static_cast<std::size_t>(mParts[i]->mParent) })
                {
                    const auto& body = *mParts[j]->mBody;
                    const auto arm = body.GetRotation().Conjugated() * JPH::Vec3(body.GetCenterOfMassPosition() - pivot);
                    if (arm.LengthSq() > arms[j].LengthSq())
                        arms[j] = arm;
                }
            }
            for (std::size_t i = 0; i < mParts.size(); ++i)
                settings.mParts[i].mMassPropertiesOverride.Translate(arms[i] * std::sqrt(1.f / 3.f));
            if (settings.Stabilize())
            {
                float mass = 0.f;
                float volume = 0.f;
                for (std::size_t i = 0; i < mParts.size(); ++i)
                {
                    mass += settings.mParts[i].mMassPropertiesOverride.mMass;
                    volume += mParts[i]->mBody->GetShape()->GetVolume();
                }
                for (std::size_t i = 0; i < mParts.size(); ++i)
                {
                    auto& body = *mParts[i]->mBody;
                    RagdollEnhancement::setLinkMass(*body.GetMotionProperties(),
                        settings.mParts[i].mMassPropertiesOverride, body.GetShape()->GetVolume(), volume / mass);
                }
            }
        }
        for (const auto& part : mParts)
        {
            const float mass = 1.f / inverseMass(*part->mBody);
            animatedMomentum += Misc::Convert::toOsg(part->mBody->GetLinearVelocity()) * mass;
            totalMass += mass;
        }
        if (totalMass > 0.f)
            mInheritedVelocity = animatedMomentum / totalMass;
        mKickScale = std::clamp(std::pow(64.f / std::max(totalMass, 1.f), 0.85f), .16f, 1.f);

        // Find the struck body part (chest/spine for humanoid chest kicks, or closest part to contact)
        // and compute undirected graph hop distance from it so the struck torso leads while limbs lag.
        std::size_t hitPart = (humanoidAnatomical && idxSpine) ? *idxSpine : 0;
        if (contact && (!humanoidAnatomical || kickProfile == KickProfile::LowTrip))
        {
            const JPH::Vec3 contactPoint = Misc::Convert::toJolt<JPH::Vec3>(*contact);
            float bestDist2 = std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                if (rig.mParts[i].mIsThin)
                    continue;
                const float d2 = (centerOfMass(*mParts[i]->mBody) - contactPoint).LengthSq();
                if (d2 < bestDist2)
                {
                    bestDist2 = d2;
                    hitPart = i;
                }
            }
        }
        else if (!humanoidAnatomical && !contact)
        {
            for (std::size_t i = 1; i < rig.mParts.size(); ++i)
            {
                const std::string lb = Misc::StringUtils::lowerCase(rig.mParts[i].mBone);
                if (lb.find("spine") != std::string::npos || lb.find("chest") != std::string::npos
                    || lb.find("thorax") != std::string::npos)
                {
                    hitPart = i;
                    break;
                }
            }
        }
        std::vector<int> hopDist(mParts.size(), 99);
        {
            std::vector<std::vector<std::size_t>> adj(mParts.size());
            for (std::size_t i = 0; i < rig.mParts.size(); ++i)
            {
                const int p = rig.mParts[i].mParent;
                if (p >= 0 && static_cast<std::size_t>(p) < mParts.size())
                {
                    adj[i].push_back(static_cast<std::size_t>(p));
                    adj[static_cast<std::size_t>(p)].push_back(i);
                }
            }
            std::vector<std::size_t> queue;
            queue.reserve(mParts.size());
            hopDist[hitPart] = 0;
            queue.push_back(hitPart);
            for (std::size_t head = 0; head < queue.size(); ++head)
            {
                const std::size_t cur = queue[head];
                for (std::size_t nxt : adj[cur])
                {
                    if (hopDist[nxt] > hopDist[cur] + 1)
                    {
                        hopDist[nxt] = hopDist[cur] + 1;
                        queue.push_back(nxt);
                    }
                }
            }
        }
        const auto kickShare = [&](std::size_t i) -> float {
            if (kickProfile == KickProfile::LowTrip) return 1.f;
            if (humanoidAnatomical)
            {
                switch (partRoles[i])
                {
                    case HumanoidRole::Spine: return 1.00f;
                    case HumanoidRole::Pelvis:
                    case HumanoidRole::Head:
                    case HumanoidRole::LUpperArm:
                    case HumanoidRole::RUpperArm: return 0.75f;
                    case HumanoidRole::LForearm:
                    case HumanoidRole::RForearm:
                    case HumanoidRole::LThigh:
                    case HumanoidRole::RThigh: return 0.55f;
                    case HumanoidRole::LCalf:
                    case HumanoidRole::RCalf: return 0.45f;
                    case HumanoidRole::None:
                        return hopDist[i] <= 1 ? 0.65f : (hopDist[i] == 2 ? 0.50f : 0.40f);
                }
            }
            const bool peripheral = rig.mParts[i].mIsAppendage || rig.mParts[i].mIsWing || rig.mParts[i].mIsThin;
            if (hopDist[i] == 0) return 1.00f;
            if (hopDist[i] == 1) return peripheral ? 0.55f : 0.72f;
            if (hopDist[i] == 2) return peripheral ? 0.42f : 0.52f;
            return 0.42f;
        };
        JPH::Vec3 rootMin(0, 0, 0), rootMax(0, 0, 0);
        JPH::Vec3 totalMin(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
        JPH::Vec3 totalMax(-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max());
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            const auto& bMin = mParts[i]->mBody->GetWorldSpaceBounds().mMin;
            const auto& bMax = mParts[i]->mBody->GetWorldSpaceBounds().mMax;
            if (i == 0)
            {
                rootMin = bMin;
                rootMax = bMax;
            }
            totalMin = JPH::Vec3::sMin(totalMin, bMin);
            totalMax = JPH::Vec3::sMax(totalMax, bMax);
        }
        const JPH::Vec3 rootSpan = rootMax - rootMin;
        const JPH::Vec3 totalSpan = totalMax - totalMin;
        // A tall upright legless column (e.g. Bonelord in a full-length rigid robe) has a wide flat
        // bottom hem on its root body and no leg joints to buckle, so it would balance upright like a
        // statue unless given enough pitch angular velocity to clear its base stability angle.
        const bool tallUprightColumn = !uprightBiped && !isQuadrupedRig
            && rig.mArchetype == CreatureArchetype::Generic
            && totalSpan.GetZ() > std::max(totalSpan.GetX(), totalSpan.GetY()) * float(1.15)
            && rootSpan.GetZ() > std::max(rootSpan.GetX(), rootSpan.GetY()) * float(1.35)
            && rootSpan.GetZ() > totalSpan.GetZ() * float(0.50);

        // A rigid hem has to roll over its support edge before gravity
        // takes over. Equate the change in potential energy to the kinetic
        // energy of the whole rig about that edge. Angular damping costs
        // an additional damping * angle along the way to the balance point.
        const auto tipOver = [&](JPH::Vec3 com, JPH::Vec3 direction) {
            const auto pitchAxis = JPH::Vec3::sAxisZ().Cross(direction);
            const auto& rootBody = *mParts.front()->mBody;
            const auto orient = JPH::RMat44::sRotation(JPH::Quat::sFromTo(direction, -JPH::Vec3::sAxisZ()));
            const auto base = rootBody.GetCenterOfMassTransform();
            const auto center = JPH::RMat44::sTranslation(-JPH::RVec3(com));
            const float radius = std::max(0.f, -shapeBottom(*rootBody.GetShape(), orient * center * base));
            const float height = std::max(0.f, com.GetZ() - shapeBottom(*rootBody.GetShape(), base));
            const auto pivot = com + direction * radius - JPH::Vec3::sAxisZ() * height;
            const float lift = std::hypot(radius, height) - height;
            float moment = 0.f;
            for (const auto& part : mParts)
                moment += pitchAxis.Dot(inertiaAbout(*part->mBody, pivot).Multiply3x3(pitchAxis));
            const float gravity = mTaskScheduler->world().GetGravity().Length();
            const float damping = rootBody.GetMotionProperties()->GetAngularDamping();
            const float speed = moment > 0.f ? std::sqrt(2.f * totalMass * gravity * lift / moment) : 0.f;
            return std::pair{ pivot, speed + damping * std::atan2(radius, height) };
        };

        if (kick.length2() > 0.f)
        {
            float weighted = 0;
            JPH::Vec3 com(0, 0, 0);
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const float mass = 1 / inverseMass(*mParts[i]->mBody);
                weighted += kickShare(i) * mass;
                com += centerOfMass(*mParts[i]->mBody) * mass;
            }
            com /= totalMass;
            JPH::Vec3 trip = Misc::Convert::toJolt<JPH::Vec3>(kick) * totalMass / weighted;
            JPH::Vec3 spin(0, 0, 0);
            const bool needsTipOver = uprightBiped || isQuadrupedRig || tallUprightColumn
                || rig.mArchetype == CreatureArchetype::Flyer
                || (rig.mArchetype == CreatureArchetype::Aquatic && (flags & ESM::Creature::Flies));
            if (contact)
            {
                mImpulse = kick * totalMass;
                mContact = *contact;
                const JPH::Vec3 contactPoint = Misc::Convert::toJolt<JPH::Vec3>(*contact);
                const JPH::Vec3 lever = contactPoint - com;
                if (kickProfile == KickProfile::LowTrip)
                {
                    computeLowTripKick(kick, lever, totalMass, trip, spin, mImpulse);
                }
                else
                {
                    // Match NPC composite inertia tensor spin so an off-centre chest hit tips the
                    // torso backward with physically scaled tumble instead of zero-lever translation.
                    JPH::Mat44 inertia = JPH::Mat44::sZero();
                    for (const auto& part : mParts)
                        inertia = inertia + inertiaAbout(*part->mBody, com);
                    JPH::Mat44 invInertia;
                    if (safeInverse3x3(inertia, invInertia))
                    {
                        // On low horizontal non-bipeds (e.g. horkers, quadrupeds, arthropods), crossing a
                        // long horizontal lever with the synthetic upward kick loft slams the hind end
                        // straight down into the floor and bounces the body backward. Use only the
                        // horizontal kick impulse for torque on non-bipeds.
                        const JPH::Vec3 kickImpulse = Misc::Convert::toJolt<JPH::Vec3>(mImpulse);
                        const JPH::Vec3 torqueImpulse = (uprightBiped || tallUprightColumn)
                            ? kickImpulse : JPH::Vec3(kickImpulse.GetX(), kickImpulse.GetY(), 0);
                        spin = invInertia.Multiply3x3(lever.Cross(torqueImpulse));
                    }
                    JPH::Vec3 along(kick.x(), kick.y(), 0);
                    const float speed = along.Length();
                    if (speed > 1.f)
                    {
                        along /= speed;
                        if (spin.LengthSq() < float(1e-4))
                        {
                            const JPH::Vec3 axis = lever.Cross(along);
                            if (axis.Length() > 1.f)
                                spin = axis.Normalized() * std::min(float(3.5), speed * float(.35) / std::max(lever.Length(), float(5)));
                        }
                        if (tallUprightColumn)
                        {
                            const JPH::Vec3 pitchAxis = JPH::Vec3(0, 0, 1).Cross(along);
                            const float currentPitch = spin.Dot(pitchAxis);
                            const float minToppleSpin = tipOver(com, along).second;
                            if (currentPitch < minToppleSpin)
                                spin += pitchAxis * (minToppleSpin - currentPitch);
                        }
                        if (needsTipOver)
                            spin -= along * float(0.25);
                    }
                }
                const float maxSpin = (isQuadrupedRig || rig.mArchetype == CreatureArchetype::Arthropod)
                    ? float(2.0) : float(4.0);
                if (spin.Length() > maxSpin)
                    spin *= maxSpin / spin.Length();
            }
            else if (needsTipOver)
            {
                JPH::Vec3 along(kick.x(), kick.y(), 0);
                const float speed = along.Length();
                if (speed > 1.f)
                {
                    along /= speed;
                    const JPH::Vec3 axis = JPH::Vec3(0, 0, 1).Cross(along);
                    if (tallUprightColumn)
                    {
                        const auto [pivot, minimum] = tipOver(com, along);
                        const auto arm = com - pivot;
                        const float pitch = arm.LengthSq() > 0.f
                            ? arm.Cross(Misc::Convert::toJolt<JPH::Vec3>(kick)).Dot(axis) / arm.LengthSq()
                            : 0.f;
                        spin = axis * std::max(minimum, pitch);
                    }
                    else
                        spin = axis * std::clamp(speed * 0.015f, 1.4f, 2.4f) + along * 0.35f;
                }
            }
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                JPH::Body* body = mParts[i]->mBody;
                body->SetLinearVelocityClamped(body->GetLinearVelocity() + trip * kickShare(i)
                    + spin.Cross(centerOfMass(*body) - com));
                body->SetAngularVelocityClamped(body->GetAngularVelocity() + spin);
            }
        }
        else if (tallUprightColumn && placement == RagdollStart::Active)
        {
            JPH::Vec3 com(0, 0, 0);
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const float mass = 1 / inverseMass(*mParts[i]->mBody);
                com += centerOfMass(*mParts[i]->mBody) * mass;
            }
            if (totalMass > 0)
                com /= totalMass;
            const float yaw = actor.getRefData().getPosition().rot[2];
            const JPH::Vec3 backward(-std::sin(yaw), -std::cos(yaw), 0);
            const auto [pivot, rate] = tipOver(com, backward);
            const auto spin = JPH::Vec3::sAxisZ().Cross(backward) * rate;
            for (const auto& part : mParts)
            {
                auto& body = *part->mBody;
                body.SetLinearVelocityClamped(body.GetLinearVelocity() + spin.Cross(centerOfMass(body) - pivot));
                body.SetAngularVelocityClamped(body.GetAngularVelocity() + spin);
            }
        }
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            const auto& def = rig.mParts[i];
            if (def.mParent < 0)
                continue;
            const auto& parentDef = rig.mParts[def.mParent];
            JPH::Body& parent = *mParts[def.mParent]->mBody;
            JPH::Body& child = *mParts[i]->mBody;
            const JPH::RMat44& parentWorld = parent.GetCenterOfMassTransform();
            const JPH::RMat44& childWorld = child.GetCenterOfMassTransform();
            JPH::Vec3 jointPos(pivots[i]);
            if (!scattered && humanoidAnatomical && partRoles[i] == HumanoidRole::Spine)
            {
                const JPH::Vec3 parentBonePos = Misc::Convert::toJolt<JPH::Vec3>(boneAt(parentDef).getTrans());
                if ((jointPos - parentBonePos).Length() < float(3.f * humanScale))
                    jointPos = JPH::Vec3((parentWorld.GetTranslation() + childWorld.GetTranslation()) * .5);
            }
            const JPH::Vec3 childAxis = childWorld.GetAxisY();
            const auto jointWorld = JPH::RMat44::sRotationTranslation(
                JPH::Quat::sFromTo(JPH::Vec3::sAxisX(), childAxis), JPH::RVec3(jointPos));
            const HumanoidRole role = humanoidAnatomical && !scattered ? partRoles[i] : HumanoidRole::None;
            const bool elbow = role == HumanoidRole::LForearm || role == HumanoidRole::RForearm;
            const bool knee = role == HumanoidRole::LCalf || role == HumanoidRole::RCalf;
            auto joint = std::make_unique<RagdollEnhancement::ConeTwist>(parent, child,
                (parent.GetInverseCenterOfMassTransform() * jointWorld).ToMat44(),
                (child.GetInverseCenterOfMassTransform() * jointWorld).ToMat44(),
                elbow || knee ? JPH::ESwingType::Pyramid : JPH::ESwingType::Cone);

            RagdollJointControl control;
            control.joint = joint.get();
            control.parent = static_cast<std::size_t>(def.mParent);
            control.child = i;
            control.baselineA = joint->parentFrame();
            control.baselineB = joint->childFrame();
            control.baselineSpans = JPH::Vec3(JPH::DegreesToRadians(def.mSwing1), JPH::DegreesToRadians(def.mSwing2), JPH::DegreesToRadians(def.mTwist));
            control.enhancedA = control.baselineA;
            control.enhancedB = control.baselineB;
            control.enhancedSpans = control.baselineSpans;
            control.neutral = JPH::Quat(0, 0, 0, 1);

            const auto childDistal = creatureDistalAxis(def);
            const auto parentDistal = creatureDistalAxis(parentDef);

            auto setAnatomical = [&](JPH::Vec3 xLim, JPH::Vec3 xNeut, const JPH::Vec3& zHint,
                float s1Deg, float s2Deg, float twDeg, bool hinge) {
                xLim = xLim.Normalized();
                xNeut = xNeut.Normalized();
                const JPH::Quat qLim = makeJointQuat(xLim, zHint);
                // Build qNeut using qLim's already-orthonormalized Z axis so an extreme
                // bind/live axis (e.g. wide Minotaur horns) can never trigger a different
                // fallback Z branch and inject a spurious ~90 deg twist violation.
                const JPH::Vec3 zLim = JPH::Mat44::sRotation(qLim).GetColumn3(2);
                const JPH::Quat qNeut = makeJointQuat(xNeut, zLim);
                const JPH::Quat qChild = hinge
                    ? makeJointQuat(childDistal, zLim)
                    : (JPH::Quat::sFromTo(xLim, childDistal) * qLim).Normalized();
                control.enhancedA = JPH::Mat44::sRotationTranslation(
                    creatureBindToBody(parentDef, boneAt(parentDef), parent.GetRotation()) * qLim,
                    control.baselineA.GetTranslation());
                control.enhancedB = JPH::Mat44::sRotationTranslation(
                    creatureBindToBody(def, boneAt(def), child.GetRotation()) * qChild,
                    control.baselineB.GetTranslation());
                control.neutral = qLim.Conjugated() * qNeut;
                control.neutral = control.neutral.Normalized();
                control.enhancedSpans = JPH::Vec3(JPH::DegreesToRadians(s1Deg), JPH::DegreesToRadians(s2Deg), JPH::DegreesToRadians(twDeg));
            };

            if (role != HumanoidRole::None && role != HumanoidRole::Pelvis)
            {
                switch (role)
                {
                    case HumanoidRole::Spine:
                    {
                        const JPH::Vec3 xNeut = (torsoU + float(0.09) * torsoF).Normalized();
                        setAnatomical(torsoU, xNeut, torsoR, 25.f, 25.f, 15.f, false);
                        break;
                    }
                    case HumanoidRole::Head:
                    {
                        control.neck = true;
                        // Ignore sideways PCA axes on horned/antlered skulls (e.g. Minotaur);
                        // only follow childDistal when it points genuinely upward/forward.
                        const JPH::Vec3 headLim = childDistal.Dot(torsoU) > float(0.35)
                            ? (float(0.5) * torsoU + float(0.5) * childDistal).Normalized()
                            : torsoU;
                        const auto limBasis = JPH::Mat44::sRotation(makeJointQuat(headLim, torsoR));
                        const JPH::Vec3 yLim = limBasis.GetColumn3(1);
                        const float fwdSign = yLim.Dot(torsoF) >= float(0) ? float(1) : float(-1);
                        const JPH::Vec3 headNeut = (std::cos(JPH::DegreesToRadians(12.f)) * headLim
                            + std::sin(JPH::DegreesToRadians(12.f)) * fwdSign * yLim).Normalized();
                        setAnatomical(headLim, headNeut, torsoR, 40.f, 40.f, 40.f, false);
                        break;
                    }
                    case HumanoidRole::LUpperArm:
                    case HumanoidRole::RUpperArm:
                    {
                        const float side = role == HumanoidRole::LUpperArm ? float(-1) : float(1);
                        const JPH::Vec3 xLim = (-float(0.90) * torsoU + float(0.22) * side * torsoR
                            + float(0.32) * torsoF).Normalized();
                        const JPH::Vec3 xNeut = (-float(0.92) * torsoU + float(0.18) * side * torsoR
                            + float(0.28) * torsoF).Normalized();
                        setAnatomical(xLim, xNeut, torsoF, 88.f, 88.f, 85.f, false);
                        control.limbRoot = true;
                        break;
                    }
                    case HumanoidRole::LForearm:
                    case HumanoidRole::RForearm:
                    {
                        const JPH::Vec3 bend = parentDistal.Cross(childDistal);
                        JPH::Vec3 zHinge;
                        if (bend.Length() > float(0.25)
                            && (bend.Dot(torsoR) > float(0) || parentDistal.Dot(-torsoU) <= float(0.35)))
                            zHinge = bend.Normalized();
                        else
                        {
                            const JPH::Vec3 fallback = std::abs(parentDistal.Dot(torsoR)) < float(0.8) ? torsoR : torsoF;
                            zHinge = JPH::Mat44::sRotation(makeJointQuat(parentDistal, fallback)).GetColumn3(2);
                        }
                        const JPH::Vec3 yFlex = zHinge.Cross(parentDistal).Normalized();
                        const JPH::Vec3 xLim = (std::cos(JPH::DegreesToRadians(65.f)) * parentDistal + std::sin(JPH::DegreesToRadians(65.f)) * yFlex).Normalized();
                        const JPH::Vec3 xNeut = (std::cos(JPH::DegreesToRadians(5.f)) * parentDistal + std::sin(JPH::DegreesToRadians(5.f)) * yFlex).Normalized();
                        setAnatomical(xLim, xNeut, zHinge, 70.f, 22.f, 22.f, true);
                        break;
                    }
                    case HumanoidRole::LThigh:
                    case HumanoidRole::RThigh:
                    {
                        const float side = role == HumanoidRole::LThigh ? float(-1) : float(1);
                        const JPH::Vec3 xLim = bipedHipLimitAxis(torsoR, torsoF, torsoU, side);
                        const JPH::Vec3 xNeut = (-float(0.97) * torsoU + float(0.16) * side * torsoR
                            + float(0.10) * torsoF).Normalized();
                        setAnatomical(xLim, xNeut, torsoR, 68.f, 32.f, 25.f, false);
                        control.limbRoot = true;
                        break;
                    }
                    case HumanoidRole::LCalf:
                    case HumanoidRole::RCalf:
                    {
                        const JPH::Vec3 bend = parentDistal.Cross(childDistal);
                        JPH::Vec3 zHinge;
                        if (bend.Length() > float(0.25) && bend.Dot(-torsoR) > float(0))
                            zHinge = bend.Normalized();
                        else
                            zHinge = JPH::Mat44::sRotation(makeJointQuat(parentDistal, -torsoR)).GetColumn3(2);
                        const JPH::Vec3 yFlex = zHinge.Cross(parentDistal).Normalized();
                        // Relaxed bent knee neutral (~35 deg): bends naturally in flight and
                        // buckles standing legs instead of propping them straight.
                        const JPH::Vec3 xLim = (std::cos(JPH::DegreesToRadians(65.f)) * parentDistal + std::sin(JPH::DegreesToRadians(65.f)) * yFlex).Normalized();
                        const JPH::Vec3 xNeut = (std::cos(JPH::DegreesToRadians(35.f)) * parentDistal + std::sin(JPH::DegreesToRadians(35.f)) * yFlex).Normalized();
                        setAnatomical(xLim, xNeut, zHinge, 70.f, 12.f, 12.f, true);
                        break;
                    }
                    case HumanoidRole::Pelvis:
                    case HumanoidRole::None:
                        break;
                }
            }
            // The baseline frames above are already centered on the
            // scattered bones. Bind-pose drives would reassemble the pile.
            else if (!scattered)
            {
                // Universal bind-pose joint frame for ALL non-biped creatures (quadrupeds,
                // arthropods, flyers, swimmers, netches, centurions) and extra biped appendages
                // (tails, wings, ponytails): centers limits on the anatomical bind pose instead
                // of freezing mid-attack death frames!
                const auto basis = creatureJointBasis(parentDef, def);
                const auto qAWorld = (extractMatrixQuat(boneAt(parentDef)) * basis.mParent).Normalized();
                const auto qBWorld = (extractMatrixQuat(boneAt(def)) * basis.mChild).Normalized();

                control.enhancedA = JPH::Mat44::sRotationTranslation(
                    parentWorld.GetQuaternion().Conjugated() * qAWorld, control.baselineA.GetTranslation());
                control.enhancedB = JPH::Mat44::sRotationTranslation(
                    childWorld.GetQuaternion().Conjugated() * qBWorld, control.baselineB.GetTranslation());
                control.neutral = JPH::Quat::sIdentity();
                control.enhancedSpans = RagdollEnhancement::fitCreatureJoint(
                    control.baselineSpans, qAWorld.Conjugated() * qBWorld, def.mIsTail && parentDef.mIsTail);
                const bool parentIsPeripheral = parentDef.mIsWing || parentDef.mIsAppendage || parentDef.mIsThin;
                if ((def.mIsWing || def.mIsAppendage) && !parentIsPeripheral)
                    control.limbRoot = true;
                else if (!humanoidAnatomical)
                {
                    const std::string lb = Misc::StringUtils::lowerCase(def.mBone);
                    if (lb.find("upperarm") != std::string::npos || lb.find("thigh") != std::string::npos
                        || lb.find("shoulder") != std::string::npos || lb.find("hip") != std::string::npos
                        || (def.mParent == 0 && (lb.find("leg") != std::string::npos || lb.find("arm") != std::string::npos)))
                        control.limbRoot = true;
                }
            }

            control.elbow = elbow;
            creatureControl->mLinks.push_back(control);
            mJoints.push_back(std::move(joint));
        }
        setupController(settings);
        addToWorld(placement, savedBottom, startAsleep);
        struct RollbackGuard
        {
            Ragdoll* self;
            bool committed = false;
            ~RollbackGuard()
            {
                if (committed)
                    return;
                if (!self->mLooseMeshes.empty())
                {
                    std::vector<JPH::Body*> looseBodies;
                    looseBodies.reserve(self->mLooseMeshes.size());
                    for (const auto& prop : self->mLooseMeshes)
                        if (prop && prop->mBody)
                            looseBodies.push_back(prop->mBody);
                    if (!looseBodies.empty())
                        self->mTaskScheduler->removeRagdollBodies(looseBodies, {}, nullptr);
                    self->mLooseMeshes.clear();
                }
                if (self->mRegistered)
                {
                    self->mTaskScheduler->removeRagdollBodies(
                        self->mBodies, self->mConstraints, self->mController.get());
                    self->mRegistered = false;
                }
            }
        } rollback{ this };
        // A live impact needs drives immediately. On load PhysicsSystem
        // configures the controller after rebuilding the last tail joint,
        // so the self-collision filter sees the actual restored contacts.
        if (placement == RagdollStart::Active)
            configureEnhancement();
        if (!rig.mLooseMeshes.empty())
            dropLooseMeshes(placement);
        if (Settings::game().mRagdollEnhancement && kick.length2() > 0.f)
        {
            const std::size_t chestIdx = (humanoidAnatomical && idxSpine) ? *idxSpine : hitPart;
            const osg::Vec3f point = contact.value_or(
                Misc::Convert::toOsg(centerOfMass(*mParts[chestIdx]->mBody)));
            const std::size_t part = kickProfile == KickProfile::LowTrip
                ? std::numeric_limits<std::size_t>::max() : chestIdx;
            const osg::Vec3f impactImpulse = contact ? mImpulse : (kick * (totalMass * 0.45f));
            applyImpact(part, point, impactImpulse, 0, true);
        }
        mPartFragment.assign(mParts.size(), 0u);
        if (const auto head = cutPart(HeadFragment))
        {
            mHeadPart = *head;
            mHasHeadPart = true;
        }
        recordInitialPose(bones);
        rollback.committed = true;
    }

    void Ragdoll::dropLooseMeshes(RagdollStart placement)
    {
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(getPtr());
        if (!animation)
            return;
        for (const auto& def : mCreature->mLooseMeshes)
        {
            const auto matrix = animation->getBoneWorldMatrix(def.mBone);
            if (!matrix || !matrix->valid())
                continue;
            auto prop = std::make_unique<Part>(getPtr());
            prop->mBone = def.mBone;
            prop->mRenderFromBody = *matrix;
            prop->mRenderFromBody.setTrans(0, 0, 0);
            prop->mShape = makeCreatureShape(std::span(&def.mHull, 1), prop->mRenderFromBody, true);
            if (!prop->mShape)
                continue;
            // Rendering and interpolation both use the real center of mass,
            // which can be a long way from an animated mesh's pivot.
            prop->mRenderFromBody.setTrans(-Misc::Convert::toOsg(prop->mShape->GetCenterOfMass()));
            JPH::BodyCreationSettings settings(prop->mShape, Misc::Convert::toJolt<JPH::RVec3>(matrix->getTrans()),
                JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::LOOSE_MESH);
            configureDynamicBody(settings, 1.f);
            settings.mFriction = .75f;
            if (placement == RagdollStart::Active)
                settings.mLinearVelocity = Misc::Convert::toJolt<JPH::Vec3>(mInheritedVelocity);
            prop->create(*mTaskScheduler, settings);
            const auto anchor = mParts.front()->mBody->GetCenterOfMassPosition();
            mTaskScheduler->addRagdollBodies({ prop->mBody }, {}, nullptr, JPH::Vec3(anchor), placement,
                std::nullopt, placement != RagdollStart::Active);
            static_cast<RagdollController*>(mController.get())->mWaterBodies.emplace_back(
                prop->mBody, prop->mRelativeDensity);
            mLooseMeshes.emplace_back(std::move(prop));
        }
    }

    void Ragdoll::makeBody(Part& part, const JPH::RMat44& bodyWorld, float mass)
    {
        mTotalMass += mass;
        const auto* shape = Settings::game().mRagdollEnhancement && part.mEnhancedShape
            ? part.mEnhancedShape.GetPtr() : part.mShape.GetPtr();
        JPH::BodyCreationSettings settings(shape, bodyWorld.GetTranslation(), bodyWorld.GetQuaternion(),
            JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        settings.mFriction = .8f;
        settings.mRestitution = .05f;
        configureDynamicBody(settings, mass);
        settings.mMaxAngularVelocity = 20 * JPH::JPH_PI;
        // MeshShape already welded adjacent triangles and marked active
        // edges. Keep that information for thin links sliding over a seam.
        // The extra runtime edge collector tests *all* triangle edges and
        // can produce opposing, oblique contacts on a flat surface.
        settings.mEnhancedInternalEdgeRemoval = false;
        part.create(*mTaskScheduler, settings);
        part.setDamping(.15f, .7f);
    }

    void Ragdoll::addToWorld(RagdollStart placement, std::optional<float> savedBottom, bool startAsleep)
    {
        for (const auto& part : mParts)
            mBodies.push_back(part->mBody);
        for (const auto& joint : mJoints)
            mConstraints.push_back(joint.get());
        JPH::Vec3 safeAnchor = JPH::Vec3::sZero();
        if ((placement == RagdollStart::Active || placement == RagdollStart::Placed) && !mParts.empty())
        {
            const osg::Vec3f actorPos = mParts.front()->getPtr().getRefData().getPosition().asVec3();
            const auto rootOrigin = centerOfMass(*mParts.front()->mBody);
            const float anchorZ = std::clamp(rootOrigin.GetZ(), float(actorPos.z() + 20.f), float(actorPos.z() + 100.f));
            safeAnchor = JPH::Vec3(actorPos.x(), actorPos.y(), anchorZ);
        }
        const auto start = mBodies.front()->GetCenterOfMassPosition();
        mTaskScheduler->addRagdollBodies(
            mBodies, mConstraints, mController.get(), safeAnchor, placement, savedBottom, startAsleep);
        mInitialPlacement = Misc::Convert::toOsg(mBodies.front()->GetCenterOfMassPosition() - start);
        mRegistered = true;
    }

    void Ragdoll::addJoint(size_t parentIndex, size_t childIndex, const osg::Vec3f& position, float swing1,
        float swing2, float twist)
    {
        // Twisting around the child part's own length.
        JPH::Body& parent = *mParts[parentIndex]->mBody;
        JPH::Body& child = *mParts[childIndex]->mBody;
        const JPH::RMat44& childWorld = child.GetCenterOfMassTransform();
        JPH::Vec3 childAxis = childWorld.GetAxisY();
        const auto jointWorld = JPH::RMat44::sRotationTranslation(
            JPH::Quat::sFromTo(JPH::Vec3::sAxisX(), childAxis), Misc::Convert::toJolt<JPH::RVec3>(position));
        auto joint = std::make_unique<RagdollEnhancement::ConeTwist>(parent, child,
            (parent.GetInverseCenterOfMassTransform() * jointWorld).ToMat44(),
            (child.GetInverseCenterOfMassTransform() * jointWorld).ToMat44(), sPartDefs[childIndex].mSwingType);
        RagdollJointControl control;
        control.joint = joint.get(); control.parent = parentIndex; control.child = childIndex;
        control.limbRoot = (childIndex == 3 || childIndex == 5 || childIndex == 7 || childIndex == 9);
        control.baselineA = joint->parentFrame(); control.baselineB = joint->childFrame();
        control.baselineSpans = JPH::Vec3(JPH::DegreesToRadians(swing1), JPH::DegreesToRadians(swing2), JPH::DegreesToRadians(twist));
        control.enhancedSpans = control.baselineSpans;
        if (childIndex == 3 || childIndex == 5) control.enhancedSpans.SetY(JPH::DegreesToRadians(55));
        const RagdollNeutralProfile pose;
        const JPH::Quat neutralParent = pose.neutral[parentIndex] * mBoneInBody[parentIndex].Conjugated();
        control.enhancedA = JPH::Mat44::sRotationTranslation(neutralParent.Conjugated() * pose.limitCenter[childIndex],
            control.baselineA.GetTranslation());
        control.enhancedB = JPH::Mat44::sRotationTranslation(mBoneInBody[childIndex], control.baselineB.GetTranslation());
        control.neutral = pose.limitCenter[childIndex].Conjugated() * pose.neutral[childIndex];
        control.neck = childIndex == 2;
        static_cast<RagdollController*>(mController.get())->mLinks.push_back(control);
        mJoints.push_back(std::move(joint));
    }

    void Ragdoll::setupController(JPH::RagdollSettings& hierarchy)
    {
        auto* controller = static_cast<RagdollController*>(mController.get());
        controller->mBodies.reserve(mParts.size());
        controller->mWaterBodies.reserve(mParts.size());
        for (const auto& part : mParts)
        {
            controller->mBodies.push_back(part->mBody);
            controller->mWaterBodies.emplace_back(part->mBody, part->mRelativeDensity);
        }
        for (std::size_t i = 0; i < mParts.size(); ++i)
            if (const auto& part = mParts[i]; part->mEnhancedShape)
            {
                RagdollShapeControl shape;
                shape.body = part->mBody;
                shape.part = i;
                shape.kind = i == 8 || i == 10 ? RagdollShapeControl::Kind::Foot : RagdollShapeControl::Kind::Hand;
                shape.baseline = part->mShape.GetPtr();
                shape.enhanced = part->mEnhancedShape.GetPtr();
                shape.mass = 1 / inverseMass(*part->mBody);
                shape.surfaceVertices = part->mExtremityVertices;
                const auto* offset = static_cast<const JPH::OffsetCenterOfMassShape*>(shape.enhanced);
                shape.hullVertices = static_cast<const JPH::ConvexHullShape*>(offset->GetInnerShape())->GetNumPoints();
                controller->mShapes.push_back(std::move(shape));
            }
        // Solve from the leaves towards the root. A long articulated chain
        // needs additional iterations to propagate a contact back to the
        // tip. The override follows the joint, affecting only its Jolt island.
        for (const auto& link : controller->mLinks)
            hierarchy.mParts[link.child].mToParent = new JPH::SwingTwistConstraintSettings;
        hierarchy.CalculateConstraintPriorities();
        const bool enhanced = Settings::game().mRagdollEnhancement;
        for (const auto& link : controller->mLinks)
        {
            auto& settings = static_cast<JPH::SwingTwistConstraintSettings&>(*hierarchy.mParts[link.child].mToParent);
            link.joint->configure(settings, enhanced ? link.enhancedA : link.baselineA,
                enhanced ? link.enhancedB : link.baselineB,
                enhanced ? link.enhancedSpans : link.baselineSpans);
        }
    }

    Ragdoll::~Ragdoll()
    {
        releaseWallPin(false);
        if (mRegistered)
            mTaskScheduler->removeRagdollBodies(mBodies, mConstraints, mController.get());
        // Detach any held-object / joint references while both mParts and mJoints
        // are still alive, then let member teardown destroy mJoints before mParts.
        if (mTaskScheduler)
        {
            for (const auto& part : mParts)
                if (part && part->mBody)
                    mTaskScheduler->forgetBody(part->mBody);
            for (const auto& loose : mLooseMeshes)
                if (loose && loose->mBody)
                    mTaskScheduler->forgetBody(loose->mBody);
        }
    }

    void Ragdoll::updateDetachedHeadShape(osg::Node* geometry)
    {
        if (mCreature || !geometry || mHeadGeometry.get() == geometry || !mHasHeadPart)
            return;
        auto& head = *mParts[mHeadPart];
        if (!head.mBody->IsDynamic())
            return;
        mHeadGeometry = geometry;
        DetachedHeadHull hull;
        geometry->accept(hull);
        if (const auto shape = makeDetachedShape(hull.mPoints, head.mRenderFromBody))
        {
            setDetachedShape(head, shape);
            mPublishedSleep = false;
        }
    }

    void Ragdoll::updateDetachedLimbShapes(const MWRender::LimbSeveringGeometry* geometry)
    {
        // Combined restoration publishes the complete skin before it
        // removes the joints. Cache the skin only once its last physical
        // split is committed, or the limbs keep their intact capsules.
        if (!geometry || geometry->regions.empty() || cutMask() != geometry->mask
            || geometry->regions.front().get() == mLimbGeometry.get())
            return;
        std::array<bool, 7> resized{};
        std::array<float, 7> growth{};
        const auto resize = [&](std::size_t i, const JPH::Shape* shape) {
            const auto& body = *mBodies[i];
            if (!shape || shape == body.GetShape())
                return;
            const auto pose = body.GetCenterOfMassTransform();
            const auto piece = mPartFragment[i];
            const float oldBottom = shapeBottom(*body.GetShape(), pose);
            const auto delta = shape->GetCenterOfMass() - body.GetShape()->GetCenterOfMass();
            const auto velocity = body.GetPointVelocity(pose * delta);
            setDetachedShape(*mParts[i], shape);
            const auto next = body.GetCenterOfMassTransform();
            growth[piece] = std::max(growth[piece], oldBottom - shapeBottom(*shape, next));
            if (!delta.IsNearZero())
            {
                // SetShape preserves the body origin. Keep the rendered
                // bone, elbow and velocity field in the same world pose.
                auto& local = mParts[i]->mRenderFromBody;
                local.setTrans(local.getTrans() - Misc::Convert::toOsg(delta));
                static_cast<RagdollController*>(mController.get())->notifyShapeChanged(i, delta);
                if (mWallPinConstraint && mWallPinPart == i)
                {
                    mWallPinLocalPos -= delta;
                    mWallPinConstraint->NotifyShapeChanged(mBodies[i]->GetID(), delta);
                }
                mTaskScheduler->restoreRagdollPart(*mBodies[i], next, velocity, body.GetAngularVelocity());
                if (i < mLastTransforms.size())
                    mLastTransforms[i] = next;
            }
            resized[piece] = true;
        };
        if (mCreature)
        {
            if (mCreature->mBind.empty()
                || std::any_of(mBodies.begin(), mBodies.end(), [](const auto* body) { return !body->IsDynamic(); }))
                return;
            std::vector<int> roots{ 0 };
            std::array<bool, 7> affected{};
            for (const auto& cut : geometry->cuts)
            {
                const auto part = cutPart(cut.bit);
                if (!part || !*part)
                    return;
                roots.push_back(static_cast<int>(*part));
                if (!(mFittedCutMask & cut.bit))
                {
                    affected[mPartFragment[*part]] = true;
                    affected[mPartFragment[mCreature->mParts[*part].mParent]] = true;
                }
            }
            // Detached creature pieces have no interchangeable equipment.
            // Never change a distant, sleeping fragment during a later cut.
            mLimbGeometry = geometry->regions.front().get();
            if (mFittedCutMask == geometry->mask)
                return;
            // Refit in the same connected pose that sized these bodies,
            // irrespective of which limb moved first or how it was saved.
            // RGB2 also preserves the individual scales of creature bones.
            std::vector<std::string> names;
            BoneMatrices assembly;
            for (const auto& part : mCreature->mParts)
            {
                names.push_back(part.mBone);
                assembly.try_emplace(part.mBone);
            }
            const auto core = std::string_view(mAssemblyPose).substr(0, 8 + names.size() * 10 * sizeof(float));
            if (!decodeBonePoseImpl(core, names, JPH::RMat44::sIdentity(), assembly))
                assembly.clear();
            auto vertices = geometry->getCreatureCollisionVertices(*mCreature, roots, assembly);
            if (vertices.empty())
                return;
            mFittedCutMask = geometry->mask;
            for (std::size_t i = 0; i < vertices.size(); ++i)
            {
                if (!affected[mPartFragment[i]])
                    continue;
                // A later cut can give a link its entire skin back. In that
                // case put back the original posed hull instead of leaving
                // the smaller shape fitted for a previous partition.
                JPH::ShapeRefC shape = mParts[i]->mShape;
                if (!vertices[i].empty())
                {
                    const auto hulls = mCreature->mParts[i].fitCutHulls(std::move(vertices[i]));
                    // On a cut through a long limb the old mass centre can
                    // be entirely outside the remaining skin (nix-hound).
                    // Let Jolt use the volume of the new hull or compound.
                    const bool limb = mPartFragment[i] >= 1 && mPartFragment[i] <= 4;
                    auto boneInShape = mParts[i]->mRenderFromBody;
                    const auto previous = mBodies[i]->GetShape()->GetCenterOfMass();
                    boneInShape.setTrans(boneInShape.getTrans() + Misc::Convert::toOsg(previous));
                    shape = makeCreatureShape(hulls, boneInShape, limb);
                }
                resize(i, shape);
            }
        }
        else
        {
            // A held limb is kinematic. Wait until it regains its dynamic mass.
            for (std::size_t i = 0; i < mParts.size(); ++i)
                if (mPartFragment[i] >= 1 && mPartFragment[i] <= 4 && !mBodies[i]->IsDynamic())
                    return;
            mLimbGeometry = geometry->regions.front().get();
            const auto vertices = geometry->getCollisionVertices();
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                if (mPartFragment[i] < 1 || mPartFragment[i] > 4)
                    continue;
                const auto& part = *mParts[i];
                if (const auto it = vertices.find(part.mBone); it != vertices.end())
                    resize(i, makeDetachedShape(it->second, part.mRenderFromBody));
            }
        }
        // A new boot or an elongated paw can grow through a one-sided
        // floor in a single SetShape. Sweep from the old support side
        // once per piece, preserving the joint frames and velocity.
        std::array<std::vector<JPH::Body*>, 7> pieces;
        for (std::size_t i = 0; i < mBodies.size(); ++i)
            if (resized[mPartFragment[i]] && mBodies[i]->IsInBroadPhase())
                pieces[mPartFragment[i]].push_back(mBodies[i]);
        for (std::size_t i = 0; i < pieces.size(); ++i)
            if (!pieces[i].empty())
                mTaskScheduler->fitFragment(pieces[i], PhysicsTaskScheduler::FragmentFit::Resized, growth[i]);
    }

    void Ragdoll::setDetachedShape(Part& part, const JPH::Shape* selected)
    {
        // Recompute inertia for the new shape while retaining the link's mass.
        auto& body = *part.mBody;
        auto properties = selected->GetMassProperties();
        properties.ScaleToMass(1.f / inverseMass(body));
        const auto& before = body.GetShape()->GetLocalBounds();
        const auto& after = selected->GetLocalBounds();
        const bool changed = !before.mMin.IsClose(after.mMin, .01f) || !before.mMax.IsClose(after.mMax, .01f);
        const bool wasFitted = body.GetShape() != part.mShape.GetPtr() && body.GetShape() != part.mEnhancedShape.GetPtr();
        const auto activate = wasFitted && changed && body.IsInBroadPhase()
            ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
        mTaskScheduler->bodies().SetShape(body.GetID(), selected, false, activate);
        body.GetMotionProperties()->SetMassProperties(JPH::EAllowedDOFs::All, properties);
    }

    namespace
    {
        std::unique_ptr<RagdollController> splitController(const LimbSevering::Split& split,
            const std::vector<JPH::Body*>& bodies, std::size_t head)
        {
            auto controller = std::make_unique<RagdollController>();
            controller->mPartFragment = split.after;
            for (const unsigned piece : split.after)
            {
                if (piece == LimbSevering::Head)
                    controller->mDetachedHead = bodies[head];
                else if (piece == LimbSevering::UpperBody)
                    controller->mTorsoDetached = true;
                else if (piece > 0 && piece <= 4)
                    controller->mSeveredLimbsMask |= 1u << (piece - 1);
            }
            return controller;
        }
    }

    bool Ragdoll::detachHead(const osg::Vec3f& cutVelocity, const osg::Vec3f& headAngularImpulse, bool corpseCut,
        osg::Node* geometry)
    {
        if (mHeadDetached)
            return true;
        for (int axis = 0; axis < 3; ++axis)
            if (!std::isfinite(cutVelocity[axis]) || !std::isfinite(headAngularImpulse[axis]))
                return false;
        if (!mRegistered || !mHasHeadPart || mHeadPart >= mParts.size())
            return false;
        const int parentIdx = mParts[mHeadPart]->mParent;
        if (parentIdx < 0 || static_cast<std::size_t>(parentIdx) >= mParts.size())
            return false;
        JPH::Body* head = mParts[mHeadPart]->mBody;
        JPH::Body* parent = mParts[parentIdx]->mBody;
        const auto found = std::find_if(mJoints.begin(), mJoints.end(), [head, parent](const auto& joint) {
            return (&joint->parent() == parent && &joint->child() == head)
                || (&joint->child() == parent && &joint->parent() == head);
        });
        if (found == mJoints.end())
            return false;
        RagdollEnhancement::ConeTwist* removed = found->get();
        LimbSevering::Split split(mPartFragment);
        split.separate(mHeadPart, LimbSevering::Head,
            [&](std::size_t i, std::size_t root) { return isDescendantOf(i, root); });
        auto controller = splitController(split, mBodies, mHeadPart);
        updateDetachedHeadShape(geometry);
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        // Scale creature cut launch velocity by mass-based momentum (mKickScale) so heavy
        // creatures (Minotaur, Daedroth, Giant) crash down with realistic weight instead of
        // flying across the room at light-human NPC velocity.
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const auto snapshot = mTaskScheduler->detachRagdollConstraint(
            removed, mController.get(), controller.get(), head, mBodies, split,
            Misc::Convert::toJolt<JPH::Vec3>(effectiveCutVelocity), Misc::Convert::toJolt<JPH::Vec3>(headAngularImpulse), corpseCut);
        mConstraints.erase(std::remove(mConstraints.begin(), mConstraints.end(), removed), mConstraints.end());
        mJoints.erase(found);
        mController = std::move(controller);
        mPartFragment = std::move(split.after);
        mHeadDetached = true;
        if (!mCreature && cutVelocity.length2() == 0.f)
            mTaskScheduler->fitFragment({ head });
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        mPublishedSleep = false;
        configureEnhancement();

        const auto renderMatrix = [&](const JPH::RMat44& body) {
            return mParts[mHeadPart]->mRenderFromBody
                * osg::Matrixf::rotate(Misc::Convert::toOsg(body.GetQuaternion()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(body.GetTranslation()));
        };
        const osg::Matrixf before = renderMatrix(snapshot.before);
        const osg::Matrixf after = renderMatrix(snapshot.after);
        for (int i = 0; i < 16; ++i)
            mHeadDetachTransformError = std::max(mHeadDetachTransformError, std::abs(before.ptr()[i] - after.ptr()[i]));
        mHeadDetachLinearVelocityError = (snapshot.linearAfter
            - (snapshot.launched ? snapshot.requestedVelocity + JPH::Vec3(0, 0, Misc::BrutalHeadSeparationSpeed) : snapshot.linearBefore)).Length();
        mHeadDetachAngularVelocityError = (snapshot.angularAfter - snapshot.headAngularExpected).Length();
        mHeadDetachLinearVelocity = Misc::Convert::toOsg(snapshot.linearBefore);
        mHeadDetachAngularVelocity = Misc::Convert::toOsg(snapshot.angularBefore);
        const auto& retainedBefore = snapshot.retainedBefore;
        const auto& retainedAfter = snapshot.retainedAfter;
        const auto comVelocity = [](const auto& state) {
            return state.mass > 0 ? osg::Vec3f(Misc::Convert::toOsg(state.linear / state.mass)) : osg::Vec3f();
        };
        mHeadDetachRetainedState = { comVelocity(retainedBefore), comVelocity(retainedAfter),
            osg::Vec3f(snapshot.retainedTransformError, snapshot.retainedLinearVelocityError,
                snapshot.retainedAngularVelocityError),
            Misc::Convert::toOsg(retainedBefore.linear), Misc::Convert::toOsg(retainedAfter.linear),
            Misc::Convert::toOsg(retainedBefore.angular), Misc::Convert::toOsg(retainedAfter.angular),
            osg::Vec3f(retainedBefore.mass, (retainedAfter.linear - retainedBefore.linear).Length(),
                (retainedAfter.angular - retainedBefore.angular).Length()),
            Misc::Convert::toOsg(retainedBefore.center), Misc::Convert::toOsg(retainedAfter.center) };
        mHeadDetachAppliedState = { cutVelocity, Misc::Convert::toOsg(snapshot.linearAfter),
            Misc::Convert::toOsg(snapshot.angularAfter), headAngularImpulse,
            Misc::Convert::toOsg(snapshot.angularAfter - snapshot.angularBefore),
            osg::Vec3f(snapshot.targetLinearVelocityError, mHeadDetachAngularVelocityError,
                snapshot.retainedAngularVelocityError),
            Misc::Convert::toOsg(snapshot.appliedHeadImpulse),
            osg::Vec3f(snapshot.launched, 62.831853071795864, snapshot.unclampedHeadAngularSpeed) };
        for (const auto& velocity : snapshot.partLinearAfter)
            mHeadDetachPartVelocities.emplace_back(Misc::Convert::toOsg(velocity));
        return true;
    }

    std::string Ragdoll::getBisectionPoseData() const
    {
        if (!mTorsoDetached || !mRegistered) return {};
        const auto pelvisIdx = cutPart(0);
        const auto torsoIdx = cutPart(BisectionFragment);
        if (!pelvisIdx || !torsoIdx) return {};
        const auto actorFrame = bisectionActorFrame(getPtr());
        if (!actorFrame) return {};
        // Both anchors belong to the same completed physics snapshot, even when
        // the physics worker advances independently of the save operation.
        const auto anchors = mTaskScheduler->readRigidBodyTransforms({ mBodies[*pelvisIdx], mBodies[*torsoIdx] });
        std::string bytes("BSP1");
        bytes.reserve(BisectionPoseBytes);
        for (const auto& world : anchors)
        {
            const auto relative = actorFrame->InversedRotationTranslation() * world;
            const JPH::Vec3 position(relative.GetTranslation());
            auto rotation = relative.GetQuaternion();
            if (!validBisectionAnchor(position, rotation)) return {};
            rotation = rotation.Normalized();
            for (float value : { position.GetX(), position.GetY(), position.GetZ(),
                     rotation.GetX(), rotation.GetY(), rotation.GetZ(), rotation.GetW() })
                appendBisectionFloat(bytes, static_cast<float>(value));
        }
        return bytes;
    }

    bool Ragdoll::detachTorso(const osg::Vec3f& cutVelocity, const osg::Vec3f& upperSeparation,
        const std::string& savedPose, bool corpseCut)
    {
        for (int i = 0; i < 3; ++i)
            if (!std::isfinite(cutVelocity[i]) || !std::isfinite(upperSeparation[i])) return false;
        if (mTorsoDetached) return true;
        if (!mRegistered) return false;
        const auto pelvisIdx = cutPart(0);
        const auto torsoIdx = cutPart(BisectionFragment);
        if (!pelvisIdx || !torsoIdx) return false;
        const int parentIdx = mParts[*torsoIdx]->mParent;
        if (parentIdx < 0 || static_cast<std::size_t>(parentIdx) >= mParts.size()) return false;
        auto* parentBody = mBodies[parentIdx];
        auto* torso = mBodies[*torsoIdx];
        const auto found = std::find_if(mJoints.begin(), mJoints.end(), [&](const auto& joint) {
            return (&joint->parent() == parentBody && &joint->child() == torso)
                || (&joint->child() == parentBody && &joint->parent() == torso);
        });
        if (found == mJoints.end()) return false;
        LimbSevering::Split split(mPartFragment);
        split.separate(*torsoIdx, LimbSevering::UpperBody,
            [&](std::size_t i, std::size_t root) { return isDescendantOf(i, root); });
        std::optional<std::array<JPH::RMat44, 2>> desiredAnchors;
        if (!savedPose.empty())
            if (const auto actorFrame = bisectionActorFrame(getPtr()))
                desiredAnchors = readBisectionPose(savedPose, *actorFrame);
        mTorsoPosePayloadRejected = !savedPose.empty() && !desiredAnchors;
        auto* removed = found->get();
        auto controller = splitController(split, mBodies, mHeadPart);
        // A nonempty payload denotes restoration, including a rejected payload
        // from an older/corrupt save. It must never replay a fresh cut launch.
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const osg::Vec3f effectiveSeparation = mCreature ? upperSeparation * (mKickScale * 0.70f) : upperSeparation;
        const auto snapshot = mTaskScheduler->detachRagdollTorso(removed, mController.get(),
            controller.get(), mBodies, *pelvisIdx, *torsoIdx, split,
            savedPose.empty() ? Misc::Convert::toJolt<JPH::Vec3>(effectiveCutVelocity) : JPH::Vec3(0, 0, 0),
            savedPose.empty() ? Misc::Convert::toJolt<JPH::Vec3>(effectiveSeparation) : JPH::Vec3(0, 0, 0),
            desiredAnchors, corpseCut);
        mTorsoDetachErrors = snapshot.errors;
        mTorsoPoseRestored = snapshot.poseRestored;
        mTorsoPosePayloadRejected |= desiredAnchors.has_value() && !snapshot.poseRestored;
        mTorsoPoseRestoreError = snapshot.poseRestoreError;
        mTorsoPoseRestoreDisplacement = snapshot.poseRestoreDisplacement;
        mTorsoPoseRestoreRotation = snapshot.poseRestoreRotation;
        mTorsoPoseAnchorDistance = snapshot.poseAnchorDistance;
        mConstraints.erase(std::remove(mConstraints.begin(), mConstraints.end(), removed), mConstraints.end());
        mJoints.erase(found);
        mController = std::move(controller);
        mPartFragment = std::move(split.after);
        mTorsoDetached = true;
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        mPublishedSleep = false;
        if (!savedPose.empty())
            mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        return true;
    }

    std::optional<std::vector<JPH::RMat44>> Ragdoll::decodeLimbPose(
        std::string_view savedPose, unsigned mask, const JPH::RMat44& frame,
        std::string_view bonePose, const std::vector<unsigned>& fragments) const
    {
        using LimbSevering::Orientation;
        if (mCreature && savedPose.starts_with("LSP3"))
        {
            auto result = LimbSevering::decodePose(savedPose, mask, mBodies.size(), frame, Orientation::Bone);
            if (!result)
                return {};
            for (std::size_t i = 0; i < result->size(); ++i)
            {
                auto& pose = (*result)[i];
                const auto rotation = pose.GetQuaternion() * mParts[i]->boneRotationInBody().Conjugated();
                pose = JPH::RMat44::sRotationTranslation(rotation.Normalized(), pose.GetTranslation());
            }
            return result;
        }
        if (!mCreature)
            return LimbSevering::decodePose(savedPose, mask, mBodies.size(), frame);
        const auto* rig = findCreatureRig(getPtr());
        if (!rig)
            return {};

        // 0.5.2 saved the centre of each link in LSP2 (LSP1 for an
        // eleven-part creature). Prefer the original layout even if two
        // different skeletons happen to have the same number of links.
        const auto& layout = rig->mLegacyPose;
        const auto old = LimbSevering::decodePose(savedPose, mask, layout.size(), frame);
        std::vector<bool> restored(mBodies.size(), !old);
        std::vector<JPH::RMat44> pose;
        if (old)
        {
            pose.resize(mBodies.size());
            for (std::size_t i = 0; i < old->size(); ++i)
            {
                const int index = layout[i].mBody;
                if (index >= 0)
                {
                    pose[index] = (*old)[i];
                    restored[index] = true;
                }
            }
        }
        else
        {
            auto current = LimbSevering::decodePose(savedPose, mask, mBodies.size(), frame);
            if (!current)
                return {};
            pose = std::move(*current);
        }

        // The old rotation is in a shape frame computed from the animation
        // at death. Its twist can differ from the frame at load by half a
        // turn. RGB1 gives the actual bone rotation even in those saves.
        std::vector<std::string> names;
        names.reserve(mParts.size());
        for (const auto& part : mParts)
            names.push_back(part->mBone);
        BoneMatrices bones(mLastPoses.begin(), mLastPoses.end());
        std::vector<JPH::RVec3> centers;
        const bool fromBones = !bonePose.empty() && bones.size() == mParts.size()
            && decodeBonePose(getPtr(), names, bonePose, bones, false) != BonePose::Rejected;
        if (fromBones)
        {
            for (std::size_t i = 0; i < pose.size(); ++i)
            {
                const auto& bone = bones.at(names[i]);
                const auto q = (extractMatrixQuat(bone) * mParts[i]->boneRotationInBody().Conjugated()).Normalized();
                const auto center = restored[i] ? pose[i].GetTranslation()
                    : Misc::Convert::toJolt<JPH::RVec3>(bone.getTrans())
                        - q * Misc::Convert::toJolt<JPH::Vec3>(mParts[i]->mRenderFromBody.getTrans());
                pose[i] = JPH::RMat44::sRotationTranslation(q, center);
            }
            // Alignment moves the new links. Keep the centres of the
            // original, longer links as guides for the intermediate ones.
            if (old)
            {
                centers.reserve(pose.size());
                for (const auto& link : pose)
                    centers.push_back(link.GetTranslation());
            }
            alignFragmentJoints(pose, fragments);
        }
        if ((fromBones || old) && !fitLegacyAppendages(*rig, pose, restored, fromBones, centers))
            return {};
        return pose;
    }

    void Ragdoll::fitRestoredCreature(const CreatureRig& rig, bool legacyLayout, bool fitWhole)
    {
        mPublishedSleep = false;
        auto& controller = static_cast<RagdollController&>(*mController);
        // Earlier solvers could save an elbow, neck or hip well beyond
        // the new anatomical limit. Resolve these poses while still at
        // rest, before a light touch can release the constraint error.
        if (fitWhole)
            for (const auto& link : controller.mLinks)
                controller.mRestoredAngularViolation = std::max(controller.mRestoredAngularViolation,
                    link.joint->limitViolation(link.joint->relativeRotation()));
        // Preserve corrections small enough for a body to traverse in
        // one ordinary simulation step, including residuals on reload.
        const bool align = !mBodies.empty() && controller.mRestoredAngularViolation
            > mBodies.front()->GetMotionProperties()->GetMaxAngularVelocity() * activeDynamicsStep;
        const bool fitTail = legacyLayout
            && std::any_of(rig.mParts.begin(), rig.mParts.end(), [](const auto& part) { return part.mIsTail; });
        if (!align && !fitTail)
            return;
        std::vector<JPH::RMat44> pose;
        pose.reserve(mBodies.size());
        for (const auto* body : mBodies)
            pose.push_back(body->GetCenterOfMassTransform());
        if (fitTail)
        {
            std::vector<bool> restored(mBodies.size());
            for (const auto& old : rig.mLegacyPose)
                if (old.mBody >= 0)
                    restored[old.mBody] = true;
            if (!fitLegacyAppendages(rig, pose, restored, true))
                throw std::runtime_error("Incomplete creature joint chain during pose migration");
        }
        if (align)
            alignFragmentJoints(pose, mPartFragment);
        const float lift = fitWhole ? RagdollEnhancement::projectedSupportLift(mBodies, pose) : 0.f;
        for (std::size_t i = 0; i < pose.size(); ++i)
        {
            if (!align && !rig.mParts[i].mIsTail && lift == 0.f)
                continue;
            pose[i].SetTranslation(pose[i].GetTranslation() + JPH::RVec3(0, 0, lift));
            const auto displacement = pose[i].GetTranslation() - mBodies[i]->GetCenterOfMassPosition();
            controller.mRestoredJointCorrection = std::max(
                controller.mRestoredJointCorrection, static_cast<float>(displacement.Length()));
            mTaskScheduler->restoreRagdollPart(*mBodies[i], pose[i], JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }
        // A projected limb can change the support of the entire
        // assembly. Leave separately restored fragments at their anchors.
        if (fitWhole)
            mTaskScheduler->fitFragment(mBodies);
        // Keep the original connected frame for rebuilding the joints.
        // Publish and save the corrected body transforms from now on.
        getBonePosesRef(1.f);
    }

    bool Ragdoll::fitLegacyAppendages(const CreatureRig& rig, std::vector<JPH::RMat44>& pose,
        const std::vector<bool>& restored, bool fromBones, std::span<const JPH::RVec3> centers) const
    {
        std::vector<const RagdollEnhancement::ConeTwist*> joints(mBodies.size());
        for (const auto& link : static_cast<const RagdollController&>(*mController).mLinks)
            joints[link.child] = link.joint;

        // LSP2 stores centres of mass. Splitting a link changes its centre.
        // Keep detached limbs exactly where they were and join the new tail
        // to the saved pelvis at the actual Jolt constraint anchors.
        for (std::size_t i = 0; i < mBodies.size(); ++i)
        {
            const auto& part = rig.mParts[i];
            // RGB1 already reconstructed rigid branches in the saved
            // parent's bind space, including any newly articulated limbs.
            if ((fromBones && !part.mIsTail) || (restored[i] && (!part.mIsTail || part.mParent < 0)))
                continue;
            const auto* joint = joints[i];
            if (!part.mIsTail || part.mParent < 0 || !joint)
                return false;
            const auto anchor = pose[part.mParent] * joint->parentFrame();
            const auto& local = joint->childFrame();
            const auto pivot = anchor.GetTranslation();
            // The old link covered several bones. Its orientation describes
            // that entire hull, not the new child's frame. Aim at the saved
            // centre line and continue the last segment along its parent.
            JPH::Vec3 guide = centers.empty() ? JPH::Vec3(pivot - pose[part.mParent].GetTranslation())
                                              : pose[part.mParent].GetAxisY();
            for (std::size_t next = i; next < pose.size(); ++next)
                if (restored[next] && rig.mParts[next].mIsTail && isDescendantOf(next, i))
                {
                    const auto target = centers.empty() ? pose[next].GetTranslation() : centers[next];
                    guide = JPH::Vec3(target - pivot);
                    break;
                }
            const auto neutral = anchor * local.InversedRotationTranslation();
            auto rotation = neutral.GetQuaternion();
            const auto lever = -local.GetTranslation();
            const auto axis = rotation * lever;
            if (fromBones && restored[i])
                rotation = pose[i].GetQuaternion();
            else if (!fromBones && axis.LengthSq() > .001f && guide.LengthSq() > .001f)
                rotation = (JPH::Quat::sFromTo(axis, guide) * rotation).Normalized();
            if (rig.mParts[part.mParent].mIsTail)
            {
                // Local Y follows the segment, even when the centre of
                // its tapered hull is near the joint. Carry the last
                // tangent through a tip that had no old body of its own.
                if (!centers.empty() && guide.LengthSq() > .001f)
                {
                    const auto tangent = rotation * JPH::Vec3::sAxisY();
                    rotation = (JPH::Quat::sFromTo(tangent, guide) * rotation).Normalized();
                }
                // A legacy hinge could carry the bend of several links.
                // Project its orientation into the actual Jolt joint cone.
                JPH::SwingTwistConstraintPart limits;
                RagdollEnhancement::setLimits(limits, JPH::Vec3(JPH::DegreesToRadians(part.mSwing1),
                    JPH::DegreesToRadians(part.mSwing2), JPH::DegreesToRadians(part.mTwist)), 0.f);
                const auto a = anchor.GetQuaternion();
                const auto b = local.GetQuaternion();
                JPH::Quat swing, twist;
                (a.Conjugated() * rotation * b).Normalized().GetSwingTwist(swing, twist);
                JPH::uint clamped;
                limits.ClampSwingTwist(swing, twist, clamped);
                if (clamped)
                    rotation = (a * swing * twist * b.Conjugated()).Normalized();
            }
            pose[i] = JPH::RMat44::sRotationTranslation(rotation, pivot + rotation * lever);
        }

        // CCD starts at the reconstructed pose. Sweep each new link first,
        // including tips whose centre may already be below a one-sided mesh.
        // Tilt the entire chain around its attachment, preserving the
        // projected swing/twist between consecutive links and the body pose.
        JPH::ShapeCastSettings settings;
        settings.mUseShrunkenShapeAndConvexRadius = true;
        const auto& query = mTaskScheduler->world().GetNarrowPhaseQuery();
        for (std::size_t root = 0; root < pose.size(); ++root)
        {
            const auto& def = rig.mParts[root];
            if (!def.mIsTail || def.mParent < 0 || rig.mParts[def.mParent].mIsTail)
                continue;
            const auto* joint = joints[root];
            if (!joint)
                return false;
            const auto pivot = pose[def.mParent] * joint->parentFrame().GetTranslation();
            for (int pass = 0; pass < 4; ++pass)
            {
                auto rotation = JPH::Quat::sIdentity();
                for (std::size_t i = root; i < pose.size(); ++i)
                {
                    if (!isDescendantOf(i, root))
                        continue;
                    const auto* shape = mBodies[i]->GetShape();
                    auto from = pose[i];
                    const float radius = shape->GetLocalBounds().GetExtent().Length();
                    const auto up = JPH::Vec3::sAxisZ() * std::max(2.f * radius,
                        radius + static_cast<float>(pivot.GetZ() - from.GetTranslation().GetZ()));
                    from.SetTranslation(from.GetTranslation() + up);
                    JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hit;
                    query.CastShape(JPH::RShapeCast(shape, JPH::Vec3::sReplicate(1.f), from, -up),
                        settings, pivot, hit, {}, FixedScenery{});
                    if (!hit.HadHit() || hit.mHit.mFraction <= 0.f || hit.mHit.mFraction >= 1.f)
                        continue;
                    // The contact is relative to the pivot (the cast base offset).
                    const auto contact = hit.mHit.mContactPointOn1;
                    const auto arm = contact - up * (1.f - hit.mHit.mFraction);
                    const auto flat = arm - JPH::Vec3::sAxisZ() * arm.GetZ();
                    const float r2 = arm.LengthSq() - contact.GetZ() * contact.GetZ();
                    if (r2 <= 0.f || flat.IsNearZero())
                        continue;
                    const auto clear = flat.Normalized() * std::sqrt(r2) + JPH::Vec3::sAxisZ() * contact.GetZ();
                    const auto correction = JPH::Quat::sFromTo(arm, clear);
                    if (std::abs(correction.GetW()) < std::abs(rotation.GetW()))
                        rotation = correction;
                }
                if (fromBones && !rotation.IsClose(JPH::Quat::sIdentity()))
                {
                    // Lifting the tip must not twist the root outside its
                    // cone. The remaining clearance belongs to the whole
                    // fragment when the ground is too close to the pivot.
                    const auto a = pose[def.mParent].GetQuaternion() * joint->parentFrame().GetQuaternion();
                    const auto b = pose[root].GetQuaternion() * joint->childFrame().GetQuaternion();
                    auto relative = (a.Conjugated() * rotation * b).Normalized();
                    if (joint->clampToLimits(relative))
                        rotation = (a * relative * b.Conjugated()).Normalized();
                }
                if (rotation.IsClose(JPH::Quat::sIdentity()))
                    break;
                for (std::size_t i = root; i < pose.size(); ++i)
                    if (isDescendantOf(i, root))
                        pose[i] = JPH::RMat44::sRotationTranslation((rotation * pose[i].GetQuaternion()).Normalized(),
                            pivot + rotation * JPH::Vec3(pose[i].GetTranslation() - pivot));
            }
        }
        return true;
    }

    void Ragdoll::alignNpcFragments(std::vector<JPH::RMat44>& poses, std::string_view bonePose,
        const JPH::RMat44& frame, const std::vector<unsigned>& fragments) const
    {
        // LSP1 stores the centres and rotations of the physical links. The
        // animation used to assemble those links can differ at load, in
        // particular the twist of the pelvis or spine about the capsule axis.
        // RGB1 carries the matching NIF rotations even in a 0.5.2 save.
        BoneMatrices bones;
        for (const auto& name : getRequiredBones())
            bones.emplace(name, osg::Matrixf::identity());
        if (decodeBonePoseImpl(bonePose, getRequiredBones(), frame, bones))
            for (std::size_t i = 0; i < poses.size(); ++i)
            {
                const auto rotation = extractMatrixQuat(bones.at(mParts[i]->mBone)) * mBoneInBody[i].Conjugated();
                poses[i] = JPH::RMat44::sRotationTranslation(rotation.Normalized(), poses[i].GetTranslation());
            }

        alignFragmentJoints(poses, fragments);
    }

    void Ragdoll::alignFragmentJoints(std::vector<JPH::RMat44>& poses, const std::vector<unsigned>& fragments) const
    {
        // Assemble each connected chain in parent order before the first
        // solver step. Retain the saved root of every detached fragment.
        for (const auto& link : static_cast<const RagdollController&>(*mController).mLinks)
        {
            if (fragments[link.parent] != fragments[link.child])
                continue;
            const auto anchor = poses[link.parent] * link.joint->parentFrame().GetTranslation();
            auto& child = poses[link.child];
            if (mCreature)
            {
                // A former broad cone may allow sideways knee flexion
                // outside the Jolt pyramid. Project in constraint space
                // before placing descendants or enabling gravity.
                const auto a = poses[link.parent].GetQuaternion() * link.joint->parentFrame().GetQuaternion();
                const auto b = link.joint->childFrame().GetQuaternion();
                auto rotation = (a.Conjugated() * child.GetQuaternion() * b).Normalized();
                if (link.joint->clampToLimits(rotation))
                    child = JPH::RMat44::sRotationTranslation(
                        (a * rotation * b.Conjugated()).Normalized(), child.GetTranslation());
            }
            child.SetTranslation(anchor - child.GetQuaternion() * link.joint->childFrame().GetTranslation());
        }
    }

    void Ragdoll::fitRestoredFragments()
    {
        mPublishedSleep = false;
        const bool headOnly = !mLimbPoseRestored && mCreature && mHeadDetached;
        if (!mLimbPoseRestored && !headOnly)
            return;
        // A boot, gauntlet or helmet can change the support of a single
        // fragment. Translating the whole assembly would move distant parts.
        std::array<std::vector<JPH::Body*>, 7> pieces;
        for (std::size_t i = 0; i < mBodies.size(); ++i)
            if (mBodies[i]->IsInBroadPhase() && mBodies[i]->IsDynamic())
                pieces[mPartFragment[i]].push_back(mBodies[i]);
        if (headOnly)
        {
            // In an old head-only save a replacement pelvis or foot hull
            // can cross the floor. Keep the separately restored head at its
            // saved position, even when it rests on another surface.
            mTaskScheduler->fitFragment(pieces[0], PhysicsTaskScheduler::FragmentFit::LegacyAnchor);
            return;
        }
        for (const auto& piece : pieces)
            mTaskScheduler->fitFragment(piece, mCreature ? PhysicsTaskScheduler::FragmentFit::SleepOnSupport
                                                       : PhysicsTaskScheduler::FragmentFit::Resting);
    }

    bool Ragdoll::detachLimbs(unsigned mask, const osg::Vec3f& cutVelocity, const std::string& savedPose,
        std::string_view bonePose)
    {
        if (!LimbSevering::validMask(mask)) return false;
        if ((mask & mSeveredLimbsMask) != mSeveredLimbsMask) return false;
        const unsigned newMask = mask & ~mSeveredLimbsMask;
        if (!newMask) return true;
        if (!mRegistered || mBodies.empty()
            || mBodies.size() > LimbSevering::MaxParts)
            return false;
        for (int axis = 0; axis < 3; ++axis)
            if (!std::isfinite(cutVelocity[axis])) return false;
        std::vector<RagdollEnhancement::ConeTwist*> removed;
        LimbSevering::Split split(mPartFragment);
        for (std::size_t bit = 0; bit < LimbSevering::RootBones.size(); ++bit)
        {
            if (!(newMask & (1u << bit))) continue;
            const auto rootIdx = cutPart(1u << bit);
            if (!rootIdx) return false;
            const int parentIdx = mParts[*rootIdx]->mParent;
            if (parentIdx < 0 || static_cast<std::size_t>(parentIdx) >= mParts.size()) return false;
            auto* child = mBodies[*rootIdx];
            auto* parent = mBodies[parentIdx];
            const auto found = std::find_if(mJoints.begin(), mJoints.end(), [&](const auto& joint) {
                return (&joint->parent() == parent && &joint->child() == child)
                    || (&joint->child() == parent && &joint->parent() == child);
            });
            if (found == mJoints.end()) return false;
            removed.push_back(found->get());
            split.separate(*rootIdx, static_cast<unsigned>(bit + 1),
                [&](std::size_t i, std::size_t root) { return isDescendantOf(i, root); });
        }
        auto controller = splitController(split, mBodies, mHeadPart);
        controller->mRemovedConstraints = removed;
        std::optional<std::vector<JPH::RMat44>> desiredPose;
        if (!savedPose.empty())
            if (const auto frame = bisectionActorFrame(getPtr()))
            {
                desiredPose = decodeLimbPose(savedPose, mask, *frame, bonePose, split.after);
                if (desiredPose && !mCreature)
                    alignNpcFragments(*desiredPose, bonePose, *frame, split.after);
            }
        mLimbPosePayloadRejected = !savedPose.empty() && !desiredPose;
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const auto snapshot = mTaskScheduler->detachRagdollLimbs(removed, mController.get(), controller.get(),
            mBodies, split, savedPose.empty() ? Misc::Convert::toJolt<JPH::Vec3>(effectiveCutVelocity) : JPH::Vec3(0, 0, 0),
            desiredPose);
        mLimbDetachErrors = snapshot.errors;
        mLimbPoseRestored = snapshot.poseRestored;
        mLimbPosePayloadRejected |= desiredPose.has_value() && !snapshot.poseRestored;
        mLimbPoseRestoreError = snapshot.poseRestoreError;
        std::erase_if(mConstraints, [&](auto* constraint) {
            return std::find(removed.begin(), removed.end(), constraint) != removed.end();
        });
        std::erase_if(mJoints, [&](const auto& joint) {
            return std::find(removed.begin(), removed.end(), joint.get()) != removed.end();
        });
        mController = std::move(controller);
        mPartFragment = std::move(split.after);
        mSeveredLimbsMask = mask;
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        mPublishedSleep = false;
        if (!savedPose.empty())
            mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        return true;
    }

    std::string Ragdoll::getLimbSeveringPoseData() const
    {
        return encodePartPoses(false);
    }

    unsigned Ragdoll::cutMask() const
    {
        return mSeveredLimbsMask | (isHeadDetached() ? HeadFragment : 0u) | (isTorsoDetached() ? 32u : 0u);
    }

    std::string Ragdoll::getFragmentPose() const
    {
        auto bytes = encodePartPoses(true);
        if (!bytes.empty())
        {
            unsigned moving = 0;
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (mBodies[i]->IsActive() || !mBodies[i]->IsDynamic())
                    moving |= 1u << mPartFragment[i];
            bytes.push_back(static_cast<char>(moving));
        }
        return bytes;
    }

    std::string Ragdoll::encodePartPoses(bool allCuts) const
    {
        const unsigned mask = allCuts ? cutMask() : mSeveredLimbsMask;
        if (!mask || !mRegistered || mBodies.empty() || mBodies.size() > LimbSevering::MaxParts) return {};
        const auto frame = bisectionActorFrame(getPtr());
        if (!frame) return {};
        // Body and every fragment are read under one completed-step lock. The
        // stable actor frame avoids turning a saved floor gap vertical on reload.
        auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        if (!allCuts && !mCreature)
            return LimbSevering::encodePose(mask, transforms, *frame);

        // Aligning the hull with a bone axis leaves one free rotation about
        // that axis. A different animation at load can change it even when
        // the restored centres and joint anchors are identical.
        for (std::size_t i = 0; i < transforms.size(); ++i)
        {
            auto& pose = transforms[i];
            const auto orientation = pose.GetQuaternion();
            auto position = pose.GetTranslation();
            if (allCuts)
                position += orientation * Misc::Convert::toJolt<JPH::Vec3>(mParts[i]->mRenderFromBody.getTrans());
            const auto rotation = orientation * (mCreature ? mParts[i]->boneRotationInBody() : mBoneInBody[i]);
            pose = JPH::RMat44::sRotationTranslation(rotation.Normalized(), position);
        }
        return LimbSevering::encodePose(mask, transforms, *frame,
            allCuts ? LimbSevering::Orientation::FragmentBone : LimbSevering::Orientation::Bone);
    }

    bool Ragdoll::restoreFragmentPose(std::string_view pose)
    {
        mPublishedSleep = false;
        const auto frame = bisectionActorFrame(getPtr());
        if (!frame || !mRegistered || pose.empty())
            return false;
        const auto moving = static_cast<unsigned char>(pose.back());
        if (moving >= 1u << LimbSevering::FragmentCount)
            return false;
        pose.remove_suffix(1);
        auto poses = LimbSevering::decodePose(
            pose, cutMask(), mBodies.size(), *frame, LimbSevering::Orientation::FragmentBone);
        if (!poses)
            return false;
        for (std::size_t i = 0; i < poses->size(); ++i)
        {
            auto& part = (*poses)[i];
            const auto offset = mCreature ? mParts[i]->boneRotationInBody() : mBoneInBody[i];
            const auto rotation = (part.GetQuaternion() * offset.Conjugated()).Normalized();
            // The centre of a compound collider can change when welded
            // meshes have a different animation or equipment is removed.
            // Reconstruct COM from the stable bone pivot, not vice versa.
            const auto center = part.GetTranslation()
                - rotation * Misc::Convert::toJolt<JPH::Vec3>(mParts[i]->mRenderFromBody.getTrans());
            part = JPH::RMat44::sRotationTranslation(rotation, center);
        }
        for (std::size_t i = 0; i < poses->size(); ++i)
            mTaskScheduler->restoreRagdollPart(*mBodies[i], (*poses)[i], JPH::Vec3::sZero(), JPH::Vec3::sZero());
        mLimbPoseRestored = mSeveredLimbsMask != 0;
        mTorsoPoseRestored = isTorsoDetached();
        // Preserve the saved support on each island independently. A part
        // saved mid-flight still needs gravity when the scene starts.
        std::array<std::vector<JPH::Body*>, LimbSevering::FragmentCount> resting;
        for (std::size_t i = 0; i < mBodies.size(); ++i)
            if (!(moving & (1u << mPartFragment[i])))
                resting[mPartFragment[i]].push_back(mBodies[i]);
        for (const auto& piece : resting)
            mTaskScheduler->fitFragment(piece, PhysicsTaskScheduler::FragmentFit::Resized, 0.f);

        // A restored hull may have changed, e.g. after unequipping armour.
        // Leave only the affected islands awake to resolve residual contacts.
        auto& controller = *static_cast<RagdollController*>(mController.get());
        const unsigned wake = controller.overlappingIslands();
        for (std::size_t i = 0; i < resting.size(); ++i)
        {
            if (wake & (1u << i))
            {
                for (auto* body : resting[i])
                    controller.activate(body);
            }
            else if (!resting[i].empty())
                mTaskScheduler->sleepRagdollBodies(resting[i]);
        }
        mLastPublishedTransforms.clear();
        getBonePosesRef(std::nullopt, false);
        return true;
    }

    unsigned Ragdoll::corpseFragmentZoneMask(std::size_t part) const
    {
        if (part >= mParts.size())
            return 0u;
        const unsigned frag = fragmentIndex(part);
        if (frag != 0 && frag != LimbSevering::UpperBody)
            return 0u;
        unsigned allowed = 63u & ~cutMask();
        if (mCreature && mCreature->mAnimalCuts.mMask)
        {
            unsigned fragMask = 0u;
            for (std::size_t i = 0; i < mParts.size() && i < mCreature->mAnimalCuts.mZones.size(); ++i)
                if (fragmentIndex(i) == frag)
                    fragMask |= mCreature->mAnimalCuts.mZones[i];
            return allowed & fragMask;
        }
        if (mTorsoDetached)
            allowed &= (frag == LimbSevering::UpperBody)
                ? (16u | LimbSevering::LeftArm | LimbSevering::RightArm)
                : (LimbSevering::LeftLeg | LimbSevering::RightLeg);
        return allowed;
    }

    unsigned Ragdoll::classifyCorpseHitZone(std::size_t part, const osg::Vec3f& hitPoint) const
    {
        if (part >= mParts.size() || (fragmentIndex(part) != 0 && fragmentIndex(part) != LimbSevering::UpperBody))
            return 0;
        if (mCreature && mCreature->mAnimalCuts.mMask)
        {
            if (part >= mCreature->mAnimalCuts.mZones.size())
                return 0;
            const unsigned zone = mCreature->mAnimalCuts.mZones[part];
            return zone & ~cutMask();
        }
        if (mHasHeadPart && isDescendantOf(part, mHeadPart))
            return 16u;
        if (const auto lArm = findPartByCanonicalBone("Bip01 L UpperArm"); lArm && isDescendantOf(part, *lArm))
            return LimbSevering::LeftArm;
        if (const auto rArm = findPartByCanonicalBone("Bip01 R UpperArm"); rArm && isDescendantOf(part, *rArm))
            return LimbSevering::RightArm;
        if (const auto lLeg = findPartByCanonicalBone("Bip01 L Thigh"); lLeg && isDescendantOf(part, *lLeg))
            return LimbSevering::LeftLeg;
        if (const auto lCalf = findPartByCanonicalBone("Bip01 L Calf"); lCalf && isDescendantOf(part, *lCalf))
            return LimbSevering::LeftLeg;
        if (const auto rLeg = findPartByCanonicalBone("Bip01 R Thigh"); rLeg && isDescendantOf(part, *rLeg))
            return LimbSevering::RightLeg;
        if (const auto rCalf = findPartByCanonicalBone("Bip01 R Calf"); rCalf && isDescendantOf(part, *rCalf))
            return LimbSevering::RightLeg;
        const auto pelvis = findPartByCanonicalBone("Bip01 Pelvis");
        const auto spine = findPartByCanonicalBone("Bip01 Spine1");
        if ((pelvis && part == *pelvis) || (spine && part == *spine))
        {
            // A downward chop/slash aimed at the neck base can hit the top of the spine hull.
            if (mHasHeadPart && !mHeadDetached && spine && part == *spine && mHeadPart < mLastTransforms.size()
                && *spine < mLastTransforms.size())
            {
                const osg::Vec3f headPos = Misc::Convert::toOsg(mLastTransforms[mHeadPart].GetTranslation());
                const osg::Vec3f spinePos = Misc::Convert::toOsg(mLastTransforms[*spine].GetTranslation());
                if ((hitPoint - headPos).length2() < (hitPoint - spinePos).length2())
                    return 16u;
            }
            if (!mTorsoDetached)
                return 32u;
        }
        return 0;
    }

    void Ragdoll::sleep(RagdollStart placement)
    {
        mPublishedSleep = false;
        // A rig rebuilt from an airborne save can touch down on a
        // single limb. Let gravity finish the landing immediately.
        if (placement == RagdollStart::RebuiltWhole && mInitialPlacement.z() < -sStepSizeDown)
        {
            if (mRegistered)
                for (auto* body : mBodies)
                    if (body->IsInBroadPhase() && body->IsDynamic() && !body->IsActive())
                        mTaskScheduler->bodies().ActivateBody(body->GetID());
            return;
        }
        if (mRegistered)
            mTaskScheduler->sleepRagdollBodies(mBodies);
    }

    std::vector<osg::Vec3f> Ragdoll::getHeadState() const
    {
        osg::Vec3f position, linear, angular;
        if (mHasHeadPart && mLastTransforms.size() > mHeadPart)
        {
            const auto& body = mLastTransforms[mHeadPart];
            position = (mParts[mHeadPart]->mRenderFromBody
                * osg::Matrixf::rotate(Misc::Convert::toOsg(body.GetQuaternion()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(body.GetTranslation()))).getTrans();
        }
        if (mHasHeadPart && mLinearVelocities.size() > mHeadPart)
            linear = Misc::Convert::toOsg(mLinearVelocities[mHeadPart]);
        if (mHasHeadPart && mAngularVelocities.size() > mHeadPart)
            angular = Misc::Convert::toOsg(mAngularVelocities[mHeadPart]);
        const auto* controller = static_cast<const RagdollController*>(mController.get());
        std::vector<osg::Vec3f> state{ osg::Vec3f(mHeadDetached, mJoints.size(),
                     controller ? controller->mHeadCollisionPairsEnabled.load(std::memory_order_relaxed) : 0),
            osg::Vec3f(mHeadDetachTransformError, mHeadDetachLinearVelocityError, mHeadDetachAngularVelocityError),
            position, linear, angular, mHeadDetachLinearVelocity, mHeadDetachAngularVelocity };
        state.insert(state.end(), mHeadDetachRetainedState.begin(), mHeadDetachRetainedState.end());
        state.insert(state.end(), mHeadDetachAppliedState.begin(), mHeadDetachAppliedState.end());
        state.insert(state.end(), mHeadDetachPartVelocities.begin(), mHeadDetachPartVelocities.end());
        return state;
    }

    const std::vector<std::pair<std::string, osg::Matrixf>>& Ragdoll::getBonePosesRef(
        std::optional<float> interpolation, bool onlyChanged) const
    {
        static const std::vector<std::pair<std::string, osg::Matrixf>> sEmpty;
        if (onlyChanged && mPublishedSleep)
        {
            const bool anyActive = std::any_of(mBodies.begin(), mBodies.end(),
                                       [](const JPH::Body* b) { return b->IsActive(); })
                || std::any_of(mLooseMeshes.begin(), mLooseMeshes.end(),
                    [](const auto& p) { return p->mBody->IsActive(); });
            if (!anyActive)
                return sEmpty;
            mPublishedSleep = false;
        }
        // One lock spans the entire articulated body, so joints cannot mix physics steps.
        mTaskScheduler->readRigidBodyTransformsInto(
            mBodies, mLastTransforms, &mLinearVelocities, &mAngularVelocities, &mScratchRendered, interpolation);
        mMaxSpeed = mMaxAngularSpeed = 0.f;
        for (size_t i = 0; i < mBodies.size(); ++i)
        {
            mMaxSpeed = std::max(mMaxSpeed, float(mLinearVelocities[i].Length()));
            mMaxAngularSpeed = std::max(mMaxAngularSpeed, float(mAngularVelocities[i].Length()));
        }
        for (const auto& prop : mLooseMeshes)
            mScratchRendered.push_back(mTaskScheduler->renderedRagdollTransform(*prop->mBody, interpolation));
        const bool anyActive = std::any_of(mBodies.begin(), mBodies.end(),
                                   [](const JPH::Body* b) { return b->IsActive(); })
            || std::any_of(mLooseMeshes.begin(), mLooseMeshes.end(),
                [](const auto& p) { return p->mBody->IsActive(); });
        // Sleeping bodies retain their evaluated matrices. Avoid dirtying every
        // bone and its bounds merely because another render frame has elapsed.
        // While active in a dense pile, ignore sub-millimetre jitter until sleep.
        // For a barely-nudged body (speed < 8 u/s, angular < 0.25 rad/s), require
        // a visible displacement (~0.25u / ~1.8 deg) before unbaking/dirtying render state.
        const bool barelyMoving = anyActive && mMaxSpeed < 8.f && mMaxAngularSpeed < .25f;
        const float posEpsSq = barelyMoving ? (.25f * .25f) : (.02f * .02f);
        const float axisEpsSq = barelyMoving ? 1e-3f : 1e-5f;
        auto transformsChanged = [&](const std::vector<JPH::RMat44>& a, const std::vector<JPH::RMat44>& b) {
            if (a.size() != b.size())
                return true;
            if (!anyActive)
                return a != b;
            for (std::size_t i = 0; i < a.size(); ++i)
            {
                if (JPH::Vec3(a[i].GetTranslation() - b[i].GetTranslation()).LengthSq() > posEpsSq)
                    return true;
                if ((a[i].GetAxisX() - b[i].GetAxisX()).LengthSq() > axisEpsSq
                    || (a[i].GetAxisY() - b[i].GetAxisY()).LengthSq() > axisEpsSq)
                    return true;
            }
            return false;
        };
        const bool publish = !onlyChanged || transformsChanged(mScratchRendered, mLastPublishedTransforms);
        if (onlyChanged && publish)
            mLastPublishedTransforms = mScratchRendered;
        if (!publish)
        {
            if (onlyChanged && !anyActive && mMaxSpeed == 0.f && mMaxAngularSpeed == 0.f)
                mPublishedSleep = true;
            return sEmpty;
        }
        if (mScratchRendered == mLastRenderedTransforms)
            return getLastBonePosesRef();
        mPublishedSleep = false;
        mLastRenderedTransforms.swap(mScratchRendered);
        if (mLastPoses.size() != mParts.size())
        {
            mLastPoses.clear();
            mLastPoses.reserve(mParts.size());
            for (size_t i = 0; i < mParts.size(); ++i)
            {
                const auto& part = mParts[i];
                mLastPoses.emplace_back(part->mBone, part->renderedBone(mLastRenderedTransforms[i]));
            }
        }
        else
        {
            for (size_t i = 0; i < mParts.size(); ++i)
                mLastPoses[i].second = mParts[i]->renderedBone(mLastRenderedTransforms[i]);
        }
        mOutputPosesDirty = true;
        return getLastBonePosesRef();
    }

    std::vector<std::pair<std::string, osg::Matrixf>> Ragdoll::getBonePoses(
        std::optional<float> interpolation, bool onlyChanged) const
    {
        return getBonePosesRef(interpolation, onlyChanged);
    }

    const std::vector<std::pair<std::string, osg::Matrixf>>& Ragdoll::getLastBonePosesRef() const
    {
        if (!mOutputPosesDirty && !mOutputPoses.empty())
            return mOutputPoses;
        const bool hasSkinRoot = mCreature && mCreature->mSkinRoot && !mLastPoses.empty();
        const std::size_t looseCount = mLastRenderedTransforms.size() > mParts.size()
            ? std::min(mLooseMeshes.size(), mLastRenderedTransforms.size() - mParts.size())
            : 0;
        const std::size_t totalCount = (hasSkinRoot ? 1 : 0) + mLastPoses.size() + looseCount;
        const bool rebuildNames = mOutputPoses.size() != totalCount;
        if (rebuildNames)
        {
            mOutputPoses.clear();
            mOutputPoses.reserve(totalCount);
            if (hasSkinRoot)
            {
                const auto& root = *mCreature->mSkinRoot;
                mOutputPoses.emplace_back(root.mBone, root.mInRoot * mLastPoses.front().second);
            }
            const std::size_t startIdx = mOutputPoses.size();
            for (const auto& entry : mLastPoses)
                mOutputPoses.push_back(entry);
            if (mRootPoseIndex > 0 && mRootPoseIndex < mLastPoses.size())
                std::rotate(mOutputPoses.begin() + startIdx, mOutputPoses.begin() + startIdx + 1,
                    mOutputPoses.begin() + startIdx + mRootPoseIndex + 1);
            for (std::size_t i = 0; i < looseCount; ++i)
            {
                const auto& prop = *mLooseMeshes[i];
                const auto& body = mLastRenderedTransforms[mParts.size() + i];
                mOutputPoses.emplace_back(prop.mBone, prop.renderedBone(body));
            }
        }
        else
        {
            std::size_t outIdx = 0;
            if (hasSkinRoot)
            {
                const auto& root = *mCreature->mSkinRoot;
                mOutputPoses[outIdx++].second = root.mInRoot * mLastPoses.front().second;
            }
            if (mRootPoseIndex > 0 && mRootPoseIndex < mLastPoses.size())
            {
                for (std::size_t i = 1; i <= mRootPoseIndex; ++i)
                    mOutputPoses[outIdx++].second = mLastPoses[i].second;
                mOutputPoses[outIdx++].second = mLastPoses[0].second;
                for (std::size_t i = mRootPoseIndex + 1; i < mLastPoses.size(); ++i)
                    mOutputPoses[outIdx++].second = mLastPoses[i].second;
            }
            else
            {
                for (std::size_t i = 0; i < mLastPoses.size(); ++i)
                    mOutputPoses[outIdx++].second = mLastPoses[i].second;
            }
            for (std::size_t i = 0; i < looseCount; ++i)
            {
                const auto& prop = *mLooseMeshes[i];
                const auto& body = mLastRenderedTransforms[mParts.size() + i];
                mOutputPoses[outIdx++].second = prop.renderedBone(body);
            }
        }
        mOutputPosesDirty = false;
        return mOutputPoses;
    }

    std::vector<std::pair<std::string, osg::Matrixf>> Ragdoll::getLastBonePoses() const
    {
        return getLastBonePosesRef();
    }

    namespace
    {
        float partSupportBottomZ(const JPH::Body* body, const JPH::RMat44& transform)
        {
            return shapeBottom(*body->GetShape(), transform);
        }
    }

    float Ragdoll::bottom() const
    {
        float z = std::numeric_limits<float>::max();
        const std::size_t count = std::min(mParts.size(), mLastTransforms.size());
        for (size_t i = 0; i < count; ++i)
            z = std::min(z, partSupportBottomZ(mParts[i]->mBody, mLastTransforms[i]));
        return z;
    }

    float Ragdoll::retainedBottom() const
    {
        float z = std::numeric_limits<float>::max();
        const std::size_t count = std::min(mParts.size(), mLastTransforms.size());
        for (size_t i = 0; i < count; ++i)
        {
            // Any detached head, upper torso or limb can fall to a different floor.
            // It must not drag the remaining corpse's persisted scene reference down with it.
            if (fragmentIndex(i) != 0)
                continue;
            z = std::min(z, partSupportBottomZ(mParts[i]->mBody, mLastTransforms[i]));
        }
        return z;
    }

    float findBodyKickHit(const JPH::PhysicsSystem& world, const JPH::Body& body, const osg::Vec3f& bodyPosition,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach, float minimumDot, float bestDistance,
        osg::Vec3f& outPoint)
    {
        const osg::Vec3f offset = bodyPosition - origin;
        osg::Vec3f flat(offset.x(), offset.y(), 0.f);
        if (flat.normalize() < 1e-3f || flat * forward < minimumDot)
            return -1.f;
        const auto from = Misc::Convert::toJolt<JPH::RVec3>(origin);
        const auto target = Misc::Convert::toJolt<JPH::RVec3>(bodyPosition);
        const JPH::RRayCast ray(from, JPH::Vec3(target - from));
        JPH::RayCastResult hit;
        // A solid cast also finds a boot already inside the limb, with
        // fraction zero. Compound hulls retain their empty spaces.
        if (!body.GetTransformedShape().CastRay(ray, hit))
            return -1.f;
        const auto contact = ray.GetPointOnRay(hit.mFraction);
        const float distance = JPH::Vec3(contact - from).Length();
        if (distance > reach || (bestDistance >= 0.f && distance >= bestDistance))
            return -1.f;
        // Ragdolls and detached fragments are dynamic bodies; only solid world
        // geometry blocks the boot-to-surface ray.
        JPH::RayCastResult obstruction;
        if (distance > 0.f
            && world.GetNarrowPhaseQuery().CastRay(JPH::RRayCast(from, JPH::Vec3(contact - from)), obstruction, {},
                MaskedObjectLayerFilter(Layers::SCENERY, Layers::RAGDOLL))
            && obstruction.mFraction < .999f)
            return -1.f;
        outPoint = Misc::Convert::toOsg(contact);
        return distance;
    }

    float sweepBodyKickBoot(const JPH::PhysicsSystem& world, const JPH::Body& body, const JPH::RShapeCast& shapeCast,
        const JPH::ShapeCastSettings& castSettings, const osg::Vec3f& from, const osg::Vec3f& hip,
        float bestFraction, osg::Vec3f& outPoint)
    {
        const auto jFrom = Misc::Convert::toJolt<JPH::RVec3>(from);
        const auto jHip = Misc::Convert::toJolt<JPH::RVec3>(hip);
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
        body.GetTransformedShape().CastShape(shapeCast, castSettings, jFrom, hits);
        if (!hits.HadHit())
            return -1.f;
        const float frac = hits.mHit.mFraction;
        if (bestFraction >= 0.f && frac >= bestFraction)
            return -1.f;
        const JPH::RVec3 contact = jFrom + hits.mHit.mContactPointOn2;
        const JPH::Vec3 toContact(contact - jHip);
        if (toContact.LengthSq() > 1.f)
        {
            JPH::RayCastResult obstruction;
            if (world.GetNarrowPhaseQuery().CastRay(JPH::RRayCast(jHip, toContact), obstruction, {},
                    MaskedObjectLayerFilter(Layers::SCENERY, Layers::RAGDOLL))
                && obstruction.mFraction < 0.94f)
                return -1.f;
        }
        outPoint = Misc::Convert::toOsg(contact);
        return frac;
    }

    float Ragdoll::findKickPart(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach,
        float minimumDot, std::size_t& part, osg::Vec3f& point) const
    {
        float best = -1.f;
        // Render interpolation intentionally trails physics. Target the latest
        // completed physical pose, then measure reach to its collision surface.
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        const auto& world = mTaskScheduler->world();
        for (std::size_t i = 0; i < mParts.size() && i < transforms.size(); ++i)
        {
            if (!mBodies[i]->IsInBroadPhase())
                continue;
            osg::Vec3f hitPoint;
            const float distance = findBodyKickHit(world, *mBodies[i],
                Misc::Convert::toOsg(transforms[i].GetTranslation()), origin, forward, reach, minimumDot, best,
                hitPoint);
            if (distance >= 0.f)
            {
                best = distance;
                part = i;
                point = hitPoint;
            }
        }
        return best;
    }

    float Ragdoll::sweepKickBoot(const osg::Vec3f& hip, const osg::Vec3f& from, const osg::Vec3f& to, float radius,
        std::size_t& part, osg::Vec3f& point) const
    {
        float bestFraction = -1.f;
        const auto jFrom = Misc::Convert::toJolt<JPH::RVec3>(from);
        const auto jTo = Misc::Convert::toJolt<JPH::RVec3>(to);
        const JPH::Vec3 disp(jTo - jFrom);
        const float r = std::max(radius, 0.5f);
        JPH::SphereShape sphere(r);
        sphere.SetEmbedded();
        JPH::ShapeCastSettings castSettings;
        castSettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        castSettings.mBackFaceModeConvex = JPH::EBackFaceMode::CollideWithBackFaces;
        castSettings.mReturnDeepestPoint = true;
        const JPH::RShapeCast shapeCast(&sphere, JPH::Vec3::sReplicate(1.f), JPH::RMat44::sTranslation(jFrom), disp);
        const auto& world = mTaskScheduler->world();

        for (std::size_t i = 0; i < mParts.size() && i < mBodies.size(); ++i)
        {
            if (!mBodies[i] || !mBodies[i]->IsInBroadPhase())
                continue;
            osg::Vec3f hitPoint;
            const float frac = sweepBodyKickBoot(
                world, *mBodies[i], shapeCast, castSettings, from, hip, bestFraction, hitPoint);
            if (frac >= 0.f)
            {
                bestFraction = frac;
                part = i;
                point = hitPoint;
            }
        }
        return bestFraction;
    }

    bool Ragdoll::isDetachedHeadPart(std::size_t part) const
    {
        return mHeadDetached && fragmentIndex(part) == 6;
    }

    unsigned Ragdoll::fragmentIndex(std::size_t part) const
    {
        return part < mPartFragment.size() ? mPartFragment[part] : 0u;
    }

    unsigned Ragdoll::detachedFragment(const JPH::Body* body) const
    {
        const auto found = std::find(mBodies.begin(), mBodies.end(), body);
        if (found == mBodies.end())
            return 0;
        return detachedFragment(static_cast<std::size_t>(std::distance(mBodies.begin(), found)));
    }

    unsigned Ragdoll::detachedFragment(std::size_t part) const
    {
        const unsigned frag = fragmentIndex(part);
        if (frag >= 1 && frag <= 4)
            return 1u << (frag - 1);
        return frag == 6 ? HeadFragment : 0;
    }

    bool Ragdoll::hasResidentFragment(unsigned fragment) const
    {
        return fragment != 0 && std::any_of(mBodies.begin(), mBodies.end(), [&](const auto* body) {
            return body->IsInBroadPhase() && detachedFragment(body) == fragment;
        });
    }

    void Ragdoll::setResidentFragments(bool showOwner, unsigned absent)
    {
        // Keep the fitted shapes and their joint frames. Only complete
        // connected islands enter or leave the active Jolt scene.
        auto& interface = mTaskScheduler->bodies();
        std::size_t removedCount = 0;
        // Props remain in the owner's cell when a piece is carried away.
        for (const auto& prop : mLooseMeshes)
        {
            if (showOwner != prop->mBody->IsInBroadPhase())
            {
                if (showOwner)
                    interface.AddBody(prop->mBody->GetID(), JPH::EActivation::DontActivate);
                else
                {
                    mTaskScheduler->forgetBodyExclusions(*prop->mBody);
                    interface.RemoveBody(prop->mBody->GetID());
                    ++removedCount;
                }
            }
        }
        const JPH::Body* pinWeapon = (!mWallPinWeapon.IsInvalid() && mWallPinned)
            ? mTaskScheduler->world().GetBodyLockInterfaceNoLock().TryGetBody(mWallPinWeapon)
            : nullptr;
        for (auto* body : mBodies)
        {
            const unsigned bit = detachedFragment(body);
            const bool resident = bit ? !(absent & bit) : showOwner;
            if (resident == body->IsInBroadPhase())
                continue;
            for (auto* joint : mConstraints)
                if (&joint->parent() == body || &joint->child() == body)
                    joint->constraint()->SetEnabled(resident);
            if (mWallPinConstraint && mWallPinPart < mBodies.size() && mBodies[mWallPinPart] == body)
                mWallPinConstraint->SetEnabled(resident);
            if (resident)
            {
                interface.AddBody(body->GetID(), JPH::EActivation::DontActivate);
                if (pinWeapon && pinWeapon->IsInBroadPhase())
                    mTaskScheduler->excludeBodyCollision(*pinWeapon, *body, std::numeric_limits<float>::infinity());
            }
            else
            {
                mTaskScheduler->forgetBodyExclusions(*body);
                interface.RemoveBody(body->GetID());
                ++removedCount;
            }
        }
        if (removedCount > 0)
            mTaskScheduler->recordBroadPhaseRemovals(removedCount);
    }

    std::vector<JPH::Body*> Ragdoll::detachedBodies(unsigned fragment) const
    {
        std::vector<JPH::Body*> bodies;
        if (fragment)
            for (auto* body : mBodies)
                if (detachedFragment(body) == fragment)
                    bodies.push_back(body);
        return bodies;
    }

    std::vector<RagdollEnhancement::ConeTwist*> Ragdoll::detachedJoints(unsigned fragment) const
    {
        std::vector<RagdollEnhancement::ConeTwist*> result;
        if (fragment)
            for (auto* joint : mConstraints)
                if (detachedFragment(&joint->parent()) == fragment
                    && detachedFragment(&joint->child()) == fragment)
                    result.push_back(joint);
        return result;
    }

    std::vector<std::pair<std::string, osg::Matrixf>> Ragdoll::detachedBonePoses(unsigned fragment) const
    {
        const auto bodies = detachedBodies(fragment);
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(bodies);
        std::vector<std::pair<std::string, osg::Matrixf>> poses;
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const auto part = static_cast<std::size_t>(
                std::distance(mBodies.begin(), std::find(mBodies.begin(), mBodies.end(), bodies[i])));
            const auto& pose = transforms[i];
            if (part < mLastTransforms.size())
                mLastTransforms[part] = pose;
            const auto bone = mParts[part]->renderedBone(pose);
            // Held links are kinematic and can move while the rest of the
            // ragdoll sleeps. Publish the same bone we submit to the renderer
            // without waking the entire corpse to refresh its pose cache.
            if (part < mLastPoses.size() && part < mLastRenderedTransforms.size())
            {
                mLastRenderedTransforms[part] = pose;
                mLastPoses[part].second = bone;
                mOutputPosesDirty = true;
            }
            poses.emplace_back(mParts[part]->mBone, bone);
        }
        return poses;
    }

    void Ragdoll::syncDetachedFragmentTransforms(unsigned fragment) const
    {
        const auto bodies = detachedBodies(fragment);
        if (bodies.empty())
            return;
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(bodies);
        for (std::size_t i = 0; i < bodies.size() && i < transforms.size(); ++i)
        {
            const auto found = std::find(mBodies.begin(), mBodies.end(), bodies[i]);
            if (found == mBodies.end())
                continue;
            const auto part = static_cast<std::size_t>(std::distance(mBodies.begin(), found));
            if (part < mLastTransforms.size())
                mLastTransforms[part] = transforms[i];
        }
    }

    float Ragdoll::minDetachedFragmentDistance(const osg::Vec3f& from) const
    {
        if (!hasDetachedFragments())
            return std::numeric_limits<float>::infinity();
        float bestSq = std::numeric_limits<float>::infinity();
        const std::size_t count = std::min(mPartFragment.size(), mLastTransforms.size());
        for (std::size_t i = 0; i < count; ++i)
        {
            if (mPartFragment[i] == 0u || !mBodies[i]->IsInBroadPhase())
                continue;
            const float distSq = (Misc::Convert::toOsg(mLastTransforms[i].GetTranslation()) - from).length2();
            if (distSq < bestSq)
                bestSq = distSq;
        }
        return std::isfinite(bestSq) ? std::sqrt(bestSq) : std::numeric_limits<float>::infinity();
    }

    MWWorld::DetachedFragmentValues Ragdoll::detachedFragmentDistances(const osg::Vec3f& from) const
    {
        MWWorld::DetachedFragmentValues result;
        if (!hasDetachedFragments())
            return result;
        const std::size_t count = std::min(mPartFragment.size(), mLastTransforms.size());
        for (std::size_t i = 0; i < count; ++i)
        {
            const unsigned raw = mPartFragment[i];
            if (raw == 0u)
                continue;
            unsigned fragId = 0u;
            if (raw >= 1u && raw <= 4u)
                fragId = 1u << (raw - 1u);
            else if (raw == 5u)
                fragId = BisectionFragment;
            else if (raw == 6u)
                fragId = HeadFragment;
            else
                continue;
            const float distSq = mBodies[i]->IsInBroadPhase()
                ? (Misc::Convert::toOsg(mLastTransforms[i].GetTranslation()) - from).length2()
                : std::numeric_limits<float>::infinity();
            auto it = std::find_if(result.begin(), result.end(),
                [fragId](const auto& entry) { return entry.fragment == fragId; });
            if (it == result.end())
                result.push_back({ fragId, distSq });
            else if (distSq < it->value)
                it->value = distSq;
        }
        for (auto& [_, dist] : result)
            dist = std::sqrt(dist);
        return result;
    }

    const osg::Matrixf& Ragdoll::getHeadBoneFromBody() const
    {
        return mParts[mHasHeadPart ? mHeadPart : sHeadPart]->mRenderFromBody;
    }

    bool Ragdoll::canGrabDetachedFragment(unsigned fragment, float* outMass, float* outMaxExtent) const
    {
        if (!hasResidentFragment(fragment))
            return false;
        if (!mCreature)
            return true;
        const auto bodies = detachedBodies(fragment);
        if (bodies.empty())
            return false;
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(bodies);
        if (transforms.size() != bodies.size())
            return false;
        const JPH::RMat44 rootInverse = transforms.front().InversedRotationTranslation();
        JPH::Vec3 lower(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()), upper = -lower;
        float mass = 0.f;
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const float invMass = inverseMass(*bodies[i]);
            if (invMass <= 0)
                return false;
            mass += float(float(1) / invMass);
            const auto bounds = bodies[i]->GetShape()->GetWorldSpaceBounds(rootInverse * transforms[i],
                JPH::Vec3::sReplicate(1));
            lower = JPH::Vec3::sMin(lower, bounds.mMin);
            upper = JPH::Vec3::sMax(upper, bounds.mMax);
        }
        const JPH::Vec3 ext = upper - lower;
        const float maxExtent = float(std::max(ext.GetX(), std::max(ext.GetY(), ext.GetZ())));
        const float radius = float(ext.Length() * float(0.5));
        if (outMass)
            *outMass = mass;
        if (outMaxExtent)
            *outMaxExtent = maxExtent;
        // Reject oversized/heavy creature fragments (e.g. Minotaur/Hircine horned skulls,
        // Giant limbs) that would be implausible and obscure the first-person viewport.
        constexpr float maxCreatureGrabMass = 22.f;
        constexpr float maxCreatureGrabExtent = 54.f;
        constexpr float maxCreatureGrabRadius = 34.f;
        return mass <= maxCreatureGrabMass && maxExtent <= maxCreatureGrabExtent && radius <= maxCreatureGrabRadius;
    }

    bool Ragdoll::applyKick(std::size_t part, const osg::Vec3f& velocity, const osg::Vec3f& point)
    {
        if (!mRegistered || part >= mParts.size()) return false;
        auto* control = static_cast<RagdollController*>(mController.get());
        if (!mTaskScheduler->applyRagdollKick(mController.get(), part, Misc::Convert::toJolt<JPH::Vec3>(point),
                Misc::Convert::toJolt<JPH::Vec3>(velocity * mKickScale), (std::uint64_t(1) << 63) | ++control->mSerial)) return false;
        ++mKickCount;
        return true;
    }

    bool Ragdoll::applyCorpseImpulse(std::size_t part, const osg::Vec3f& point,
        const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee)
    {
        if (!mRegistered || part >= mParts.size()) return false;
        return mTaskScheduler->applyRagdollCorpseImpulse(mController.get(), part,
            Misc::Convert::toJolt<JPH::Vec3>(point), Misc::Convert::toJolt<JPH::Vec3>(localDeltaV * mKickScale),
            Misc::Convert::toJolt<JPH::Vec3>(carryDeltaV * mKickScale), isMelee);
    }

    bool Ragdoll::applyCorpseImpulseAtPoint(const osg::Vec3f& point,
        const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee,
        unsigned ignoredFragmentMask)
    {
        if (!mRegistered || mParts.empty()) return false;
        return mTaskScheduler->applyRagdollCorpseImpulseAtPoint(mController.get(),
            Misc::Convert::toJolt<JPH::Vec3>(point), Misc::Convert::toJolt<JPH::Vec3>(localDeltaV * mKickScale),
            Misc::Convert::toJolt<JPH::Vec3>(carryDeltaV * mKickScale), isMelee, ignoredFragmentMask);
    }

    bool Ragdoll::applyGroundFinisherImpulse(const osg::Vec3f& point, float strength, bool pullOut)
    {
        if (!mRegistered || mParts.empty()) return false;
        return mTaskScheduler->applyRagdollGroundFinisherImpulse(mController.get(),
            Misc::Convert::toJolt<JPH::Vec3>(point), float(strength * mKickScale), pullOut);
    }

    bool Ragdoll::startSuperKick(std::uint64_t token, std::uint64_t kickId, const osg::Vec3f& velocity,
        const JPH::Body* attacker)
    {
        if (!mRegistered || mHeadDetached || mTorsoDetached || mSeveredLimbsMask
            || (!mCreature && mBodies.size() != 11)) return false;
        if (isWallPinned() || isWallPinCarrying())
            releaseWallPin(false);
        mTaskScheduler->startSuperKick(token, kickId, mBodies, velocity * mKickScale, attacker);
        mSuperKickToken = token;
        if (Settings::game().mRagdollEnhancement && velocity.length2() > 0.f && !mParts.empty())
        {
            // startSuperKick overwrote per-part velocities cleanly; re-apply the bounded
            // inertial limb-lag torques so shoulders & hips snap back into the flight pose.
            const float totalMass = mTotalMass;
            const std::size_t chestIdx = findPartByCanonicalBone("Bip01 Spine1").value_or(mParts.size() > 1 ? 1 : 0);
            const osg::Vec3f point = Misc::Convert::toOsg(
                mTaskScheduler->readRigidBodyTransforms({ mBodies[chestIdx] }).front().GetTranslation());
            applyImpact(chestIdx, point, (velocity * mKickScale) * totalMass, 0, true);
        }
        getBonePosesRef(1.f);
        mInitialCOMVelocity = getDynamics()[1];
        return true;
    }

    std::map<std::string, double> Ragdoll::getSuperKickState() const
    {
        return mSuperKickToken ? mTaskScheduler->readSuperKick(mSuperKickToken) : std::map<std::string, double>{};
    }

    void Ragdoll::guardSuperKickSpawn()
    {
        mTaskScheduler->guardSuperKickSpawn(mBodies);
    }

    void Ragdoll::configureEnhancement()
    {
        const auto& game = Settings::game();
        RagdollControlConfig config;
        // Enable graph-filtered self-collision for NPCs and supported creatures (bipeds,
        // quadrupeds, arthropods, flyers, generic) so heads/limbs do not fold through torsos.
        config.enabled = game.mRagdollEnhancement;
        config.softStops = game.mRagdollSoftStops; config.neutralPose = game.mRagdollNeutralPose;
        config.limbResponse = game.mRagdollLimbResponse;
        config.selfCollision = game.mRagdollSelfCollision;
        config.softStrength = game.mRagdollSoftStrength; config.toneStrength = game.mRagdollToneStrength;
        config.impactStrength = game.mRagdollImpactStrength;
        config.waterEnabled = mWaterEnabled;
        config.waterHeight = mWaterHeight;
        if (!std::isfinite(config.softStrength) || !std::isfinite(config.toneStrength)
            || !std::isfinite(config.impactStrength))
            throw std::runtime_error("Non-finite ragdoll profile strength");
        if (mAppliedConfig && *mAppliedConfig == config)
            return;
        mTaskScheduler->configureRagdoll(mController.get(), config);
        mAppliedConfig = config;
    }

    std::map<std::string, double> Ragdoll::getEnhancementState() const
    {
        auto state = mTaskScheduler->readRagdollControl(mController.get(), mBodies);
        state["initialRelativeError"] = mInitialRelativeError;
        state["placementShift"] = mInitialPlacement.length();
        state["placementLift"] = mInitialPlacement.z();
        state["limbsMask"] = mSeveredLimbsMask;
        if (hasDetachedFragments())
            state["fragmentBottom"] = bottom();
        state["limbConstraintCount"] = mJoints.size();
        state["limbDetachTransformError"] = mLimbDetachErrors[0];
        state["limbDetachVelocityError"] = mLimbDetachErrors[1];
        state["limbDetachAngularError"] = mLimbDetachErrors[2];
        state["limbPoseRestored"] = mLimbPoseRestored;
        state["limbPosePayloadRejected"] = mLimbPosePayloadRejected;
        state["limbPoseRestoreError"] = mLimbPoseRestoreError;
        state["torsoDetached"] = mTorsoDetached;
        state["torsoConstraintCount"] = mJoints.size();
        state["torsoDetachTransformError"] = mTorsoDetachErrors[0];
        state["torsoDetachVelocityError"] = mTorsoDetachErrors[1];
        state["torsoDetachAngularError"] = mTorsoDetachErrors[2];
        state["torsoPoseRestored"] = mTorsoPoseRestored;
        state["torsoPosePayloadRejected"] = mTorsoPosePayloadRejected;
        state["torsoPoseRestoreError"] = mTorsoPoseRestoreError;
        state["torsoPoseRestoreDisplacement"] = mTorsoPoseRestoreDisplacement;
        state["torsoPoseRestoreRotation"] = mTorsoPoseRestoreRotation;
        state["torsoPoseAnchorDistance"] = mTorsoPoseAnchorDistance;
        for (const auto& [bone, prefix] : { std::pair{ "Bip01 L Hand", "hand4." },
                 std::pair{ "Bip01 R Hand", "hand6." }, std::pair{ "Bip01 L Foot", "foot8." },
                 std::pair{ "Bip01 R Foot", "foot10." } })
        {
            const auto found = mUnsupportedExtremityBones.find(bone);
            state[std::string(prefix) + "unsupportedBoneCount"]
                = found == mUnsupportedExtremityBones.end() ? 0 : found->second;
        }
        state["kickCount"] = mKickCount;
        state["initialMaxAngularSpeed"] = mInitialMaxAngularSpeed;
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::string suffix(1, "XYZ"[axis]);
            state["initialRootVelocity" + suffix] = mInitialRootVelocity[axis];
            state["initialAnimationVelocity" + suffix] = mInheritedVelocity[axis] - mInitialRootVelocity[axis];
        }
        return state;
    }

    bool Ragdoll::applyImpact(std::size_t part, const osg::Vec3f& point, const osg::Vec3f& impulse,
        std::uint64_t id, bool alreadyApplied)
    {
        if (part == std::numeric_limits<std::size_t>::max())
        {
            const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
            float distance = std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < transforms.size(); ++i)
            {
                const auto delta = transforms[i].GetTranslation() - Misc::Convert::toJolt<JPH::Vec3>(point);
                if (delta.LengthSq() < distance) { distance = delta.LengthSq(); part = i; }
            }
        }
        if (part >= mParts.size())
            return false;
        if (!id)
            id = (std::uint64_t(1) << 62) | ++static_cast<RagdollController*>(mController.get())->mSerial;
        if (mCreature)
        {
            if (part >= mParts.size()) return false;
            if (!Settings::game().mRagdollEnhancement)
            {
                if (alreadyApplied) return false;
                const float mass = mTotalMass;
                if (!std::isfinite(mass) || mass <= 0) return false;
                const bool applied = mTaskScheduler->applyRagdollKick(mController.get(), part,
                    Misc::Convert::toJolt<JPH::Vec3>(point), Misc::Convert::toJolt<JPH::Vec3>(impulse) / mass, id);
                if (applied && !mImpulse.length2())
                {
                    mImpulse = impulse;
                    mContact = point;
                }
                return applied;
            }
            // Scale incoming human-calibrated impulses down only for small light creatures so
            // rats/scribs stay bounded while human-sized & heavy creatures respond with true weight.
            osg::Vec3f effectiveImpulse = impulse;
            if (!alreadyApplied)
            {
                const float mass = mTotalMass;
                if (!std::isfinite(mass) || mass <= 0) return false;
                const float lightScale = std::clamp(static_cast<float>(mass) / 64.f, 0.12f, 1.f);
                effectiveImpulse *= lightScale;
            }
            const bool applied = mTaskScheduler->applyRagdollImpact(mController.get(),
                { id, part, Misc::Convert::toJolt<JPH::Vec3>(point), Misc::Convert::toJolt<JPH::Vec3>(effectiveImpulse), alreadyApplied });
            if (applied && !alreadyApplied && mController && mController->simulatedAge() == 0.f)
            {
                mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies, &mLinearVelocities, &mAngularVelocities);
                mInitialCOMVelocity = getDynamics()[1];
                mImpulse = effectiveImpulse;
                mContact = point;
            }
            return applied;
        }
        const bool applied = mTaskScheduler->applyRagdollImpact(mController.get(),
            { id, part, Misc::Convert::toJolt<JPH::Vec3>(point), Misc::Convert::toJolt<JPH::Vec3>(impulse), alreadyApplied });
        if (applied && !alreadyApplied && mController && mController->simulatedAge() == 0.f)
        {
            // Native lethal hits create the pose with zero kick, then deliver J.
            // Record the resulting initial state before the first physical step;
            // compatibility notifications and later corpse hits retain their history.
            mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies, &mLinearVelocities, &mAngularVelocities);
            mInitialCOMVelocity = getDynamics()[1];
            mImpulse = impulse;
            mContact = point;
        }
        return applied;
    }

    bool Ragdoll::getEquipmentFrame(bool left, osg::Matrixf& frame, osg::Vec3f& linear, osg::Vec3f& angular) const
    {
        std::size_t index = left ? 4 : 6; // Actual hand geometry is rigidly owned by its forearm.
        if (mCreature)
        {
            const auto found = findPartByCanonicalBone(left ? "Bip01 L Forearm" : "Bip01 R Forearm");
            if (!found)
                return false;
            index = *found;
        }
        if (mBodies.size() <= index)
            return false;
        std::vector<JPH::Vec3> velocities, spins;
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies, &velocities, &spins);
        const auto& transform = transforms[index];
        frame = osg::Matrixf::rotate(Misc::Convert::toOsg(transform.GetQuaternion()))
            * osg::Matrixf::translate(Misc::Convert::toOsg(transform.GetTranslation()));
        linear = Misc::Convert::toOsg(velocities[index]);
        angular = Misc::Convert::toOsg(spins[index]);
        return true;
    }

    std::vector<JPH::Body*> Ragdoll::getEquipmentGripBodies() const
    {
        if (mCreature)
        {
            std::vector<JPH::Body*> bodies;
            if (const auto l = findPartByCanonicalBone("Bip01 L Forearm"); l && *l < mBodies.size())
                bodies.push_back(mBodies[*l]);
            if (const auto r = findPartByCanonicalBone("Bip01 R Forearm"); r && *r < mBodies.size())
                bodies.push_back(mBodies[*r]);
            return bodies;
        }
        if (mBodies.size() <= 6)
            return {};
        return { mBodies[4], mBodies[6] };
    }

    std::vector<osg::Vec3f> Ragdoll::getDynamics() const
    {
        osg::Vec3f center, velocity; float mass = 0.f;
        const std::size_t count = std::min({ mParts.size(), mLastTransforms.size(), mLinearVelocities.size() });
        for (size_t i=0; i<count; ++i)
        {
            const auto* body = mParts[i]->mBody;
            const float invMass = inverseMass(*body);
            if (invMass <= 0.f || !body->IsDynamic())
                continue;
            const float m = 1.f / invMass;
            mass += m;
            center += Misc::Convert::toOsg(mLastTransforms[i].GetTranslation())*m;
            velocity += Misc::Convert::toOsg(mLinearVelocities[i])*m;
        }
        if (mass > 0.f)
        {
            center /= mass;
            velocity /= mass;
        }
        return {center, velocity, mInheritedVelocity, mInitialCOMVelocity,
            mImpulse, mContact, osg::Vec3f(mInitialPoseError, mMaxSpeed, mMaxAngularSpeed)};
    }

    float Ragdoll::maxJointError() const
    {
        if (mLastTransforms.size() != mParts.size() || mLastTransforms.size() != mBodies.size())
            return 0.f;
        float result = 0.f;
        for (const auto& joint : mJoints)
        {
            const auto a = std::find(mBodies.begin(), mBodies.end(), &joint->parent());
            const auto b = std::find(mBodies.begin(), mBodies.end(), &joint->child());
            if (a == mBodies.end() || b == mBodies.end())
                continue;
            const auto anchorA = mLastTransforms[static_cast<std::size_t>(a - mBodies.begin())]
                * joint->parentFrame().GetTranslation();
            const auto anchorB = mLastTransforms[static_cast<std::size_t>(b - mBodies.begin())]
                * joint->childFrame().GetTranslation();
            result = std::max(result, static_cast<float>((anchorA - anchorB).Length()));
        }
        return result;
    }

    void Ragdoll::moveBy(const osg::Vec3f& offset)
    {
        mPublishedSleep = false;
        if ((isWallPinned() || isWallPinCarrying()) && fragmentIndex(mWallPinPart) == 0 && offset.length2() > 0.f)
            releaseWallPin(false);
        // SetPos and MoveWorld translate the reference, not independent
        // fragments. Move the entire connected island without sweeping from
        // the old location, then let it find support at the new location.
        const auto shift = Misc::Convert::toJolt<JPH::RVec3>(offset);
        for (std::size_t i = 0; i < mBodies.size(); ++i)
        {
            if (fragmentIndex(i) != 0)
                continue;
            auto& body = *mBodies[i];
            auto pose = body.GetCenterOfMassTransform();
            pose.SetTranslation(pose.GetTranslation() + shift);
            // A script can pin one axis for several seconds. Do not accumulate
            // gravity on that axis while preserving motion on the other two.
            auto velocity = body.GetLinearVelocity();
            for (int axis = 0; axis < 3; ++axis)
                if (offset[axis] != 0.f)
                    velocity.SetComponent(axis, 0.f);
            mTaskScheduler->restoreRagdollPart(body, pose, velocity, body.GetAngularVelocity());
            if (body.IsInBroadPhase() && !body.IsActive())
                mTaskScheduler->bodies().ActivateBody(body.GetID());
        }
    }

    std::optional<osg::Vec3f> Ragdoll::getActorPosition()
    {
        if (mLastTransforms.empty() || !mBodies.front()->IsInBroadPhase())
            return std::nullopt;
        const auto& body = mLastTransforms.front();
        return (mParts.front()->mRenderFromBody
            * osg::Matrixf::rotate(Misc::Convert::toOsg(body.GetQuaternion()))
            * osg::Matrixf::translate(Misc::Convert::toOsg(body.GetTranslation()))).getTrans() + mActorOffset;
    }

    MWWorld::Ptr Ragdoll::getPtr() const
    {
        return mParts.front()->getPtr();
    }

    void Ragdoll::updatePtr(const MWWorld::Ptr& updated)
    {
        for (const auto& part : mParts)
            part->updatePtr(updated);
        for (const auto& prop : mLooseMeshes)
            prop->updatePtr(updated);
    }

    namespace
    {
        float estimatePartClearance(const JPH::Body* body)
        {
            if (!body || !body->GetShape())
                return 11.5f;
            const auto extent = body->GetShape()->GetLocalBounds().GetExtent();
            const float minAxis = std::min({ extent.GetX(), extent.GetY(), extent.GetZ() });
            const float radius = std::max(body->GetShape()->GetInnerRadius(), minAxis);
            // Keep the capsule strictly outside one-sided wall triangles (radius + 1.5u margin)
            // so neither the pinned torso nor neighbouring limbs ever clip inside thin meshes.
            return std::clamp(radius + 1.5f, 7.f, 16.f);
        }

        void buildWallPinAxes(const osg::Vec3f& pinDir, JPH::Vec3& axisX, JPH::Vec3& axisY)
        {
            axisX = Misc::Convert::toJolt<JPH::Vec3>(pinDir);
            if (axisX.LengthSq() < 1e-6f)
                axisX = JPH::Vec3(0.f, 1.f, 0.f);
            axisX = axisX.Normalized();
            axisY = axisX.Cross(JPH::Vec3::sAxisZ());
            if (axisY.LengthSq() < 1e-4f)
                axisY = axisX.Cross(JPH::Vec3::sAxisX());
            axisY = axisY.Normalized();
        }

        JPH::SixDOFConstraint* createWallPinConstraint(JPH::Body& body, const osg::Vec3f& pinWorldPos,
            const osg::Vec3f& pinDir, const JPH::Vec3& bodyLocalPos, const JPH::Vec3& bodyLocalAxisX,
            const JPH::Vec3& bodyLocalAxisY, float gravity)
        {
            JPH::SixDOFConstraintSettings settings;
            settings.mNumPositionStepsOverride = 8;
            // Body 1 is sFixedToWorld (COM at world origin, identity rotation), so LocalToBodyCOM
            // puts mPosition1/mAxis*1 in world space while preserving Body 2's fixed local attachment
            // when a moving door updates the world pin target.
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPosition1 = Misc::Convert::toJolt<JPH::RVec3>(pinWorldPos);
            settings.mPosition2 = JPH::RVec3(bodyLocalPos);
            JPH::Vec3 axisX, axisY;
            buildWallPinAxes(pinDir, axisX, axisY);
            settings.mAxisX1 = axisX;
            settings.mAxisY1 = axisY;
            settings.mAxisX2 = bodyLocalAxisX;
            settings.mAxisY2 = bodyLocalAxisY;
            settings.MakeFixedAxis(JPH::SixDOFConstraintSettings::EAxis::TranslationX);
            settings.MakeFixedAxis(JPH::SixDOFConstraintSettings::EAxis::TranslationY);
            settings.MakeFixedAxis(JPH::SixDOFConstraintSettings::EAxis::TranslationZ);
            settings.SetLimitedAxis(JPH::SixDOFConstraintSettings::EAxis::RotationX,
                JPH::DegreesToRadians(-18.f), JPH::DegreesToRadians(18.f));
            settings.SetLimitedAxis(JPH::SixDOFConstraintSettings::EAxis::RotationY,
                JPH::DegreesToRadians(-16.f), JPH::DegreesToRadians(16.f));
            settings.SetLimitedAxis(JPH::SixDOFConstraintSettings::EAxis::RotationZ,
                JPH::DegreesToRadians(-16.f), JPH::DegreesToRadians(16.f));
            const float mass = inverseMass(body) > 0.f ? (1.f / inverseMass(body)) : 12.f;
            const float friction = std::clamp(mass * gravity * 3.0f, 8000.f, 65000.f);
            settings.mMaxFriction[static_cast<int>(JPH::SixDOFConstraintSettings::EAxis::RotationX)] = friction;
            settings.mMaxFriction[static_cast<int>(JPH::SixDOFConstraintSettings::EAxis::RotationY)] = friction;
            settings.mMaxFriction[static_cast<int>(JPH::SixDOFConstraintSettings::EAxis::RotationZ)] = friction;
            auto* constraint = new JPH::SixDOFConstraint(JPH::Body::sFixedToWorld, body, settings);
            constraint->AddRef();
            return constraint;
        }
    }

    std::size_t Ragdoll::chooseWallPinPart(const osg::Vec3f& hitPos, bool headHit, float& outClearance) const
    {
        if (mParts.empty())
        {
            outClearance = 9.f;
            return 0;
        }
        if (headHit && mHasHeadPart && !mHeadDetached && mHeadPart < mParts.size() && mParts[mHeadPart]->mBody)
        {
            outClearance = estimatePartClearance(mParts[mHeadPart]->mBody);
            return mHeadPart;
        }

        const auto torso = findPartByCanonicalBone("Bip01 Spine1");
        const auto pelvis = findPartByCanonicalBone("Bip01 Pelvis");
        std::size_t bestPart = torso.value_or(pelvis.value_or(0));
        float bestScore = std::numeric_limits<float>::max();

        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            const auto* body = mParts[i]->mBody;
            if (!body || !body->IsDynamic() || !body->IsInBroadPhase())
                continue;
            if (detachedFragment(i) != 0)
                continue;
            // Skip distal extremities (forearms, calves, tails, wings) so heavy bodies
            // pin cleanly through core anatomy rather than dangling from a wrist or ankle.
            if (!mCreature && (i == 4 || i == 6 || i == 8 || i == 10))
                continue;
            if (mCreature && i < mCreature->mParts.size()
                && (mCreature->mParts[i].mIsTail || mCreature->mParts[i].mIsWing))
                continue;

            const osg::Vec3f pos = Misc::Convert::toOsg(body->GetCenterOfMassPosition());
            float dist = (pos - hitPos).length();
            // Favor torso/pelvis slightly on ambiguous hits so upper-chest/shoulder impacts pin solidly.
            if (torso && i == *torso)
                dist *= 0.80f;
            else if (pelvis && i == *pelvis)
                dist *= 0.90f;
            if (dist < bestScore)
            {
                bestScore = dist;
                bestPart = i;
            }
        }
        outClearance = bestPart < mParts.size() ? estimatePartClearance(mParts[bestPart]->mBody) : 9.f;
        return bestPart;
    }

    osg::Vec3f Ragdoll::getPartCenter(std::size_t part, osg::Vec3f* rendered) const
    {
        if (part < mParts.size() && mParts[part]->mBody)
        {
            const auto& body = *mParts[part]->mBody;
            if (rendered)
                *rendered = Misc::Convert::toOsg(
                    mTaskScheduler->renderedRagdollTransform(body, std::nullopt).GetTranslation());
            return Misc::Convert::toOsg(body.GetCenterOfMassPosition());
        }
        return {};
    }

    static bool validPinPoint(const osg::Vec3f& point)
    {
        return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
    }

    static bool validPinDirection(const osg::Vec3f& direction)
    {
        const float length2 = direction.length2();
        return std::isfinite(length2) && length2 >= 1e-8f;
    }

    bool Ragdoll::startWallPinCarry(std::size_t part, const osg::Vec3f& wallPos, const osg::Vec3f& wallNormal,
        const osg::Vec3f& pinDir, float carrySpeed, float maxTime, float partClearance)
    {
        if (!mRegistered || !mController || part >= mParts.size() || !mParts[part]->mBody)
            return false;
        if (!validPinPoint(wallPos) || !validPinDirection(wallNormal) || !validPinDirection(pinDir)
            || !std::isfinite(carrySpeed) || carrySpeed <= 0.f
            || !std::isfinite(maxTime) || maxTime <= 0.f
            || !std::isfinite(partClearance))
            return false;
        releaseWallPin(false);
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        WallPinCarryParams params;
        params.part = part;
        params.targetWallPos = Misc::Convert::toJolt<JPH::RVec3>(wallPos);
        params.targetWallNormal = Misc::Convert::toJolt<JPH::Vec3>(wallNormal).Normalized();
        params.pinDir = Misc::Convert::toJolt<JPH::Vec3>(pinDir).Normalized();
        params.partClearance = std::clamp(partClearance, 5.f, 16.f);
        params.carrySpeed = carrySpeed;
        params.maxTime = maxTime;
        if (!mController->startWallPinCarry(params))
            return false;
        mPublishedSleep = false;
        mWallPinPart = part;
        mWallPinDir = pinDir;
        mWallPinNormal = wallNormal;
        return true;
    }

    WallPinCarryStatus Ragdoll::pollWallPinCarry(
        osg::Vec3f& outWallPos, osg::Vec3f& outWallNormal, JPH::BodyID& outSurfaceId) const
    {
        if (!mController)
            return WallPinCarryStatus::None;
        JPH::RVec3 wallPos;
        JPH::Vec3 wallNormal;
        const auto status = mController->pollWallPinCarry(wallPos, wallNormal, outSurfaceId);
        outWallPos = Misc::Convert::toOsg(wallPos);
        outWallNormal = Misc::Convert::toOsg(wallNormal);
        return status;
    }

    void Ragdoll::cancelWallPinCarry()
    {
        if (mController)
            mController->clearWallPinCarry();
    }

    bool Ragdoll::lockWallPin(std::size_t part, const osg::Vec3f& pinWorldPos, const osg::Vec3f& pinDir,
        const osg::Vec3f& wallNormal, bool freshImpact)
    {
        if (!mRegistered || !mTaskScheduler || part >= mParts.size() || !mParts[part]->mBody)
            return false;
        auto* body = mParts[part]->mBody;
        if (!body->IsDynamic() || !body->IsInBroadPhase() || !validPinPoint(pinWorldPos)
            || !validPinDirection(wallNormal) || !validPinDirection(pinDir))
            return false;

        if (mWallPinConstraint)
        {
            mTaskScheduler->world().RemoveConstraint(mWallPinConstraint);
            mWallPinConstraint->Release();
            mWallPinConstraint = nullptr;
        }

        const unsigned frag = fragmentIndex(part);
        osg::Vec3f anchorWorldPos = pinWorldPos;
        if (freshImpact)
        {
            // Never teleport unpinned limbs into a wall or sloped column base!
            // Keep the pinned part strictly on the outside of the wall plane (push outward only if
            // it came closer than pinWorldPos along wallNormal), and lock the SixDOF pin right at
            // the collision-safe position of the struck body.
            const JPH::RVec3 desired = Misc::Convert::toJolt<JPH::RVec3>(pinWorldPos);
            const JPH::Vec3 normal = Misc::Convert::toJolt<JPH::Vec3>(wallNormal).Normalized();
            const JPH::RVec3 current = body->GetCenterOfMassPosition();
            const float signedOutward = JPH::Vec3(current - desired).Dot(normal);
            if (signedOutward < 0.f)
            {
                const JPH::Vec3 pushOut = normal * std::min(-signedOutward, 18.f);
                auto pose = body->GetCenterOfMassTransform();
                pose.SetTranslation(pose.GetTranslation() + pushOut);
                mTaskScheduler->restoreRagdollPart(*body, pose, JPH::Vec3::sZero(), body->GetAngularVelocity() * 0.15f);
                anchorWorldPos = Misc::Convert::toOsg(body->GetCenterOfMassPosition());
            }
            else
            {
                body->SetLinearVelocityClamped(JPH::Vec3::sZero());
                body->SetAngularVelocityClamped(body->GetAngularVelocity() * 0.15f);
                anchorWorldPos = Misc::Convert::toOsg(current);
            }
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                if (fragmentIndex(i) != frag)
                    continue;
                auto* b = mParts[i]->mBody;
                if (!b || !b->IsDynamic() || !b->IsInBroadPhase())
                    continue;
                mTaskScheduler->bodies().ActivateBody(b->GetID());
                if (i != part)
                {
                    // Cancel any remaining velocity heading into the wall so limbs recoil
                    // and slump cleanly along the outside of the surface.
                    JPH::Vec3 v = b->GetLinearVelocity();
                    const float intoWall = -v.Dot(normal);
                    if (intoWall > 0.f)
                        v += normal * intoWall;
                    b->SetLinearVelocityClamped(v * 0.30f + JPH::Vec3(0.f, 0.f, -30.f));
                    b->SetAngularVelocityClamped(b->GetAngularVelocity() * 0.40f);
                }
            }
        }

        const float gravity = mTaskScheduler->world().GetGravity().Length();
        JPH::Vec3 worldAxisX, worldAxisY;
        buildWallPinAxes(pinDir, worldAxisX, worldAxisY);
        const JPH::RMat44 invCom = body->GetInverseCenterOfMassTransform();
        const JPH::Quat invRot = body->GetRotation().Conjugated();
        mWallPinLocalPos = JPH::Vec3(invCom * Misc::Convert::toJolt<JPH::RVec3>(anchorWorldPos));
        mWallPinLocalAxisX = (invRot * worldAxisX).Normalized();
        mWallPinLocalAxisY = (invRot * worldAxisY).Normalized();
        mWallPinConstraint = createWallPinConstraint(
            *body, anchorWorldPos, pinDir, mWallPinLocalPos, mWallPinLocalAxisX, mWallPinLocalAxisY, gravity);
        mTaskScheduler->world().AddConstraint(mWallPinConstraint);
        mWallPinPart = part;
        mWallPinPos = anchorWorldPos;
        mWallPinDir = pinDir;
        mWallPinNormal = wallNormal;
        mWallPinned = true;
        if (mController)
            mController->setWallPinned(true, mWallPinPart);
        if (freshImpact)
            mPublishedSleep = false;
        return true;
    }

    bool Ragdoll::updateWallPinAnchor(const osg::Vec3f& newPinWorldPos, const osg::Vec3f& newPinDir,
        const osg::Vec3f& newWallNormal)
    {
        if (!mWallPinned || !mRegistered || !mTaskScheduler || mWallPinPart >= mParts.size()
            || !mParts[mWallPinPart]->mBody)
            return false;
        auto* body = mParts[mWallPinPart]->mBody;
        if (!body->IsDynamic() || !body->IsInBroadPhase() || !validPinPoint(newPinWorldPos)
            || !validPinDirection(newWallNormal) || !validPinDirection(newPinDir))
            return false;

        if (mWallPinConstraint)
        {
            mTaskScheduler->world().RemoveConstraint(mWallPinConstraint);
            mWallPinConstraint->Release();
            mWallPinConstraint = nullptr;
        }
        const float gravity = mTaskScheduler->world().GetGravity().Length();
        mWallPinConstraint = createWallPinConstraint(
            *body, newPinWorldPos, newPinDir, mWallPinLocalPos, mWallPinLocalAxisX, mWallPinLocalAxisY, gravity);
        mTaskScheduler->world().AddConstraint(mWallPinConstraint);
        mWallPinPos = newPinWorldPos;
        mWallPinDir = newPinDir;
        mWallPinNormal = newWallNormal;
        mPublishedSleep = false;
        const unsigned frag = fragmentIndex(mWallPinPart);
        for (std::size_t i = 0; i < mParts.size(); ++i)
            if (fragmentIndex(i) == frag && mParts[i]->mBody && mParts[i]->mBody->IsInBroadPhase())
                mTaskScheduler->bodies().ActivateBody(mParts[i]->mBody->GetID());
        return true;
    }

    void Ragdoll::excludeWallPinWeapon(const JPH::Body& weapon)
    {
        if (!mWallPinned || !mTaskScheduler)
            return;
        if (!mWallPinWeapon.IsInvalid() && mWallPinWeapon != weapon.GetID())
        {
            if (const auto* previous = mTaskScheduler->world().GetBodyLockInterfaceNoLock().TryGetBody(mWallPinWeapon);
                previous && previous->IsInBroadPhase())
                for (const auto* part : mBodies)
                    if (part)
                        mTaskScheduler->excludeBodyCollision(*previous, *part, 0.f);
        }
        mWallPinWeapon = weapon.GetID();
        for (const auto* part : mBodies)
            if (part)
                mTaskScheduler->excludeBodyCollision(weapon, *part, std::numeric_limits<float>::infinity());
    }

    bool Ragdoll::releaseWallPin(bool wakeAndNudge)
    {
        // A removed weapon's body id may already be stale. After release,
        // re-enable each pair as soon as the weapon clears that part.
        if (mTaskScheduler && !mWallPinWeapon.IsInvalid())
        {
            if (const auto* weapon = mTaskScheduler->world().GetBodyLockInterfaceNoLock().TryGetBody(mWallPinWeapon);
                weapon && weapon->IsInBroadPhase())
                for (const auto* part : mBodies)
                    if (part)
                        mTaskScheduler->excludeBodyCollision(*weapon, *part, 0.f);
            mWallPinWeapon = JPH::BodyID();
        }
        const bool wasPinned = mWallPinned || mWallPinConstraint != nullptr;
        if (mWallPinConstraint && mTaskScheduler)
        {
            mTaskScheduler->world().RemoveConstraint(mWallPinConstraint);
            mWallPinConstraint->Release();
            mWallPinConstraint = nullptr;
        }
        else if (mWallPinConstraint)
        {
            mWallPinConstraint->Release();
            mWallPinConstraint = nullptr;
        }
        mWallPinned = false;
        mWallPinPart = 0;
        if (mController)
        {
            if (wakeAndNudge && wasPinned)
            {
                const osg::Vec3f nudge = mWallPinNormal * 22.f + osg::Vec3f(0.f, 0.f, -24.f);
                mController->wakeAllForUnpin(Misc::Convert::toJolt<JPH::Vec3>(nudge));
                mPublishedSleep = false;
            }
            else
            {
                mController->setWallPinned(false);
                mController->clearWallPinCarry();
            }
        }
        return wasPinned;
    }

    bool Ragdoll::isWallPinCarrying() const
    {
        if (!mController)
            return false;
        JPH::RVec3 p;
        JPH::Vec3 n;
        JPH::BodyID id;
        const auto s = mController->pollWallPinCarry(p, n, id);
        return s == WallPinCarryStatus::Carrying || s == WallPinCarryStatus::Arrived;
    }
}
