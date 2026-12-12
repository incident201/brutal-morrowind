#include <components/misc/brutalconstants.hpp>
// Derived from sunspotdark/morrowind-modern-physics
// (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40,
// apps/openmw/mwphysics/ragdoll.cpp), GPLv3; see LICENSE.
// Adapted for OpenMW 0.51: standard dead NPCs only, atomic lifecycle and pose snapshots.
#include "ragdoll.hpp"
#include "creaturerig.hpp"
#include <components/esm3/loadcrea.hpp>
#include "../mwworld/livecellref.hpp"
#include "ragdollcontrol.hpp"
#include "ragdollneutral.hpp"
#include "ragdollmotion.hpp"
#include "limbsevering.hpp"
#include <components/settings/values.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string_view>

#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCapsuleShape.h>
#include <BulletCollision/CollisionShapes/btCompoundShape.h>
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/CollisionShapes/btSphereShape.h>
#include <BulletDynamics/ConstraintSolver/btConeTwistConstraint.h>
#include <BulletDynamics/Dynamics/btActionInterface.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <LinearMath/btMotionState.h>

#include <osg/Quat>

#include <components/misc/convert.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "collisiontype.hpp"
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
        // Declared before mShape so child convex hulls outlive any btCompoundShape referencing them.
        std::vector<std::unique_ptr<btCollisionShape>> mChildShapes;
        std::unique_ptr<btCollisionShape> mShape;
        std::unique_ptr<btCollisionShape> mEnhancedShape;
        std::vector<btVector3> mExtremityVertices;
        btRigidBody* mBody = nullptr; // owned by mCollisionObject

        void setBody(std::unique_ptr<btRigidBody> body)
        {
            mBody = body.get();
            mCollisionObject = std::move(body);
        }
        osg::Matrixf mRenderFromBody; // full affine bone offset, including stretch/shear
        osg::Vec3f mBoxHalfExtents; // for a single box body
        float mRelativeDensity = 1.05f; // to water: a creature's body sinks slowly (people's: see sPartDefs)

        ~Part() override { mCollisionObject.reset(); }
    };

    namespace
    {
        // Compact fragment persistence deliberately excludes scale, shear, and
        // individual limb poses. The actor's rigid reference survives reload;
        // its pelvis pose does not, so pelvis-relative offsets would turn a
        // horizontal gap into a vertical one when the lower half is rebuilt.
        constexpr std::size_t BisectionPoseBytes = 4 + 14 * sizeof(float);
        constexpr btScalar BisectionPoseMaximumOffset = 131072;

        std::optional<btTransform> bisectionActorFrame(const MWWorld::Ptr& ptr)
        {
            const auto* root = ptr.getRefData().getBaseNode();
            if (!root) return {};
            const auto& p = root->getPosition();
            auto q = Misc::Convert::toBullet(root->getAttitude());
            if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())
                || !std::isfinite(q.x()) || !std::isfinite(q.y()) || !std::isfinite(q.z())
                || !std::isfinite(q.w()) || !std::isfinite(q.length2()) || q.length2() < btScalar(1e-12))
                return {};
            q.normalize();
            return btTransform(q, Misc::Convert::toBullet(p));
        }

        bool validBisectionAnchor(const btVector3& p, const btQuaternion& q)
        {
            return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z())
                && btFabs(p.x()) <= BisectionPoseMaximumOffset && btFabs(p.y()) <= BisectionPoseMaximumOffset
                && btFabs(p.z()) <= BisectionPoseMaximumOffset && std::isfinite(q.x()) && std::isfinite(q.y())
                && std::isfinite(q.z()) && std::isfinite(q.w()) && std::isfinite(q.length2())
                && btFabs(q.length2() - 1) <= btScalar(.001);
        }

        void appendBisectionFloat(std::string& out, float value)
        {
            const auto bits = std::bit_cast<std::uint32_t>(value);
            for (unsigned shift = 0; shift < 32; shift += 8)
                out.push_back(static_cast<char>((bits >> shift) & 0xff));
        }

        std::optional<std::array<btTransform, 2>> readBisectionPose(
            std::string_view bytes, const btTransform& actorFrame)
        {
            if (bytes.size() != BisectionPoseBytes || bytes.substr(0, 4) != "BSP1") return {};
            std::size_t cursor = 4;
            const auto read = [&]() {
                std::uint32_t bits = 0;
                for (unsigned shift = 0; shift < 32; shift += 8)
                    bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
                return std::bit_cast<float>(bits);
            };
            std::array<btTransform, 2> world;
            for (auto& anchor : world)
            {
                // Explicit ordering: argument evaluation order is unspecified.
                const float x = read(), y = read(), z = read();
                const float qx = read(), qy = read(), qz = read(), qw = read();
                const btVector3 position(x, y, z);
                btQuaternion rotation(qx, qy, qz, qw);
                if (!validBisectionAnchor(position, rotation)) return {};
                rotation.normalize();
                anchor = actorFrame * btTransform(rotation, position);
            }
            return world;
        }

        // A count alone cannot identify a generated rig. For example, both
        // guar layouts have 18 parts but assign transforms to different bones.
        // Leave the fixed NPC and humanoid cut payloads unchanged.
        std::string creaturePoseTag(const MWWorld::Ptr& actor)
        {
            const auto* rig = findCreatureRig(actor);
            if (!rig || rig->mArchetype == CreatureArchetype::Biped)
                return {};
            // Stable FNV-1a over the ordered bone names and their parent indices.
            std::uint32_t hash = 2166136261u;
            for (const auto& part : rig->mParts)
            {
                for (unsigned char c : part.mBone)
                    hash = (hash ^ c) * 16777619u;
                hash = (hash ^ static_cast<std::uint32_t>(part.mParent + 1)) * 16777619u;
            }
            std::string tag;
            LimbSevering::appendUnsigned(tag, hash);
            return tag;
        }

        std::string encodeBonePoseImpl(
            const std::vector<std::string>& boneNames, const Ragdoll::BoneMatrices& bones, const btTransform& actorFrame)
        {
            if (boneNames.empty() || boneNames.size() > 64 || !LimbSevering::finiteRigid(actorFrame))
                return {};
            std::string bytes("RGB1");
            bytes.reserve(8 + boneNames.size() * 7 * sizeof(float));
            LimbSevering::appendUnsigned(bytes, static_cast<std::uint32_t>(boneNames.size()));
            const btTransform invFrame = actorFrame.inverse();
            for (const auto& name : boneNames)
            {
                const auto it = bones.find(name);
                if (it == bones.end())
                    return {};
                osg::Vec3f p, scale;
                osg::Quat rot, so;
                it->second.decompose(p, rot, scale, so);
                btQuaternion bq = Misc::Convert::toBullet(rot);
                if (!std::isfinite(bq.length2()) || bq.length2() < btScalar(1e-12))
                    return {};
                bq.normalize();
                const btTransform world(bq, Misc::Convert::toBullet(p));
                if (!LimbSevering::finiteRigid(world))
                    return {};
                const btTransform relative = invFrame * world;
                const auto& rp = relative.getOrigin();
                auto rq = relative.getRotation();
                if (!validBisectionAnchor(rp, rq))
                    return {};
                rq.normalize();
                for (btScalar value : { rp.x(), rp.y(), rp.z(), rq.x(), rq.y(), rq.z(), rq.w() })
                    appendBisectionFloat(bytes, static_cast<float>(value));
            }
            return bytes;
        }

        bool decodeBonePoseImpl(std::string_view bytes, const std::vector<std::string>& boneNames,
            const btTransform& actorFrame, Ragdoll::BoneMatrices& bones)
        {
            const std::size_t expected = boneNames.size();
            if (expected == 0 || expected > 64 || !LimbSevering::finiteRigid(actorFrame)
                || bytes.size() != 8 + expected * 7 * sizeof(float) || bytes.substr(0, 4) != "RGB1")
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
            std::vector<btTransform> decoded;
            decoded.reserve(expected);
            for (std::size_t i = 0; i < expected; ++i)
            {
                const float x = readFloat(), y = readFloat(), z = readFloat();
                const float qx = readFloat(), qy = readFloat(), qz = readFloat(), qw = readFloat();
                const btVector3 p(x, y, z);
                btQuaternion q(qx, qy, qz, qw);
                if (!validBisectionAnchor(p, q))
                    return false;
                q.normalize();
                const btTransform transform = actorFrame * btTransform(q, p);
                if (!LimbSevering::finiteRigid(transform))
                    return false;
                decoded.push_back(transform);
            }
            for (std::size_t i = 0; i < expected; ++i)
            {
                auto it = bones.find(boneNames[i]);
                if (it == bones.end())
                    return false;
                osg::Vec3f oldPos, scale;
                osg::Quat oldRot, so;
                it->second.decompose(oldPos, oldRot, scale, so);
                if (!std::isfinite(scale.x()) || !std::isfinite(scale.y()) || !std::isfinite(scale.z())
                    || scale.x() <= 1e-4f || scale.y() <= 1e-4f || scale.z() <= 1e-4f)
                    scale.set(1.f, 1.f, 1.f);
                it->second = osg::Matrixf::scale(scale)
                    * osg::Matrixf::rotate(Misc::Convert::toOsg(decoded[i].getRotation()))
                    * osg::Matrixf::translate(Misc::Convert::toOsg(decoded[i].getOrigin()));
            }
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
        };

        // A human-sized body (about 128 units tall). Knees and elbows swing mostly one way, so one swing span
        // is kept small; shoulders and hips are loose.
        constexpr PartDef sPartDefs[] = {
            { "Bip01 Pelvis", "Bip01 Spine1", 11.f, 12.f, -1, 0, 0, 0, 0.8f },
            { "Bip01 Spine1", "Bip01 Neck", 12.f, 15.f, 0, 25, 25, 15, 0.65f },
            { "Bip01 Head", "", 8.f, 5.f, 1, 40, 40, 40, 0.95f },
            { "Bip01 L UpperArm", "Bip01 L Forearm", 4.5f, 3.f, 1, 80, 80, 40, 0.98f },
            { "Bip01 L Forearm", "Bip01 L Hand", 4.f, 2.f, 3, 70, 10, 20, 0.98f },
            { "Bip01 R UpperArm", "Bip01 R Forearm", 4.5f, 3.f, 1, 80, 80, 40, 0.98f },
            { "Bip01 R Forearm", "Bip01 R Hand", 4.f, 2.f, 5, 70, 10, 20, 0.98f },
            { "Bip01 L Thigh", "Bip01 L Calf", 6.5f, 7.f, 0, 60, 40, 15, 0.98f },
            { "Bip01 L Calf", "Bip01 L Foot", 5.f, 4.f, 7, 70, 10, 10, 0.98f },
            { "Bip01 R Thigh", "Bip01 R Calf", 6.5f, 7.f, 0, 60, 40, 15, 0.98f },
            { "Bip01 R Calf", "Bip01 R Foot", 5.f, 4.f, 9, 70, 10, 10, 0.98f },
        };

        constexpr std::size_t sHeadPart = 2;
        // How strongly a chest kick reaches each part along the joint chain (sPartDefs order):
        // the chest leads, its neighbours follow, the ends of the limbs lag the most.
        constexpr float sChestKickShare[] = { .75f, 1.f, .75f, .75f, .55f, .75f, .55f, .55f, .45f, .55f, .45f };
        static_assert(std::size(sChestKickShare) == std::size(sPartDefs));
        static_assert(sPartDefs[sHeadPart].mBone == "Bip01 Head");

        std::unique_ptr<btConvexHullShape> makeExtremityShape(const btCapsuleShape& capsule,
            const btTransform& bodyWorld, const std::vector<osg::Vec3f>& worldVertices,
            std::vector<btVector3>& surfaceVertices)
        {
            if (worldVertices.empty())
                return {};
            std::vector<btVector3> local;
            local.reserve(worldVertices.size());
            const btTransform worldToBody = bodyWorld.inverse();
            for (const auto& world : worldVertices)
            {
                const btVector3 vertex = worldToBody * Misc::Convert::toBullet(world);
                if (!std::isfinite(vertex.x()) || !std::isfinite(vertex.y()) || !std::isfinite(vertex.z()))
                    return {};
                local.push_back(vertex);
            }
            auto hull = std::make_unique<btConvexHullShape>();
            hull->setMargin(btScalar(.15)); // Native game units, outside the sampled hand surface.
            constexpr int longitudes = 16, latitudes = 8;
            // A nearest grid vertex has directional support at least
            // cos(pi/longitudes)*cos(pi/(2*latitudes)). Inflating by its inverse
            // makes the polytope contain the sphere, rather than cut into it.
            // Translating its copies to both cap centres also contains the full
            // original capsule. At radii 4/5 the excess is at most .159/.198 units.
            const btScalar radius = capsule.getRadius()
                / (btCos(SIMD_PI / longitudes) * btCos(SIMD_PI / (2 * latitudes)));
            for (int endpoint : { -1, 1 })
                for (int latitude = 0; latitude <= latitudes; ++latitude)
                {
                    const btScalar angle = SIMD_PI * latitude / latitudes;
                    const btScalar y = latitude == 0 ? btScalar(1)
                        : latitude == latitudes ? btScalar(-1) : btCos(angle);
                    const btScalar ring = latitude == 0 || latitude == latitudes ? btScalar(0) : btSin(angle);
                    const int count = ring == 0 ? 1 : longitudes;
                    for (int longitude = 0; longitude < count; ++longitude)
                    {
                        const btScalar around = SIMD_2_PI * longitude / longitudes;
                        hull->addPoint(btVector3(radius * ring * btCos(around),
                            endpoint * capsule.getHalfHeight() + radius * y,
                            radius * ring * btSin(around)), false);
                    }
                }
            for (const auto& vertex : local)
                hull->addPoint(vertex, false);
            hull->optimizeConvexHull();
            hull->recalcLocalAabb();
            surfaceVertices = std::move(local);
            return hull;
        }

    }

    std::string Ragdoll::encodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
        const BoneMatrices& bones)
    {
        const auto frame = bisectionActorFrame(actor);
        if (!frame)
            return {};
        auto bytes = encodeBonePoseImpl(boneNames, bones, *frame);
        if (!bytes.empty())
            bytes += creaturePoseTag(actor);
        return bytes;
    }

    bool Ragdoll::decodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
        std::string_view savedPose, BoneMatrices& bones)
    {
        const auto frame = bisectionActorFrame(actor);
        const std::string tag = creaturePoseTag(actor);
        if (!savedPose.ends_with(tag))
            return false;
        savedPose.remove_suffix(tag.size());
        return frame && decodeBonePoseImpl(savedPose, boneNames, *frame, bones);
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
            auto up = start - bones.at("Bip01 Neck").getTrans();
            if (up.normalize() < 1e-3f) up = osg::Vec3f(0, 0, 1);
            return start + up * 7.f;
        };
        for (const auto& def : sPartDefs)
        {
            osg::Vec3f p, scale; osg::Quat oldRotation, rotation, stretch;
            previous.at(std::string(def.mBone)).decompose(p, oldRotation, scale, stretch);
            current.at(std::string(def.mBone)).decompose(p, rotation, scale, stretch);
            const auto motion = RagdollEnhancement::animationMotion(Misc::Convert::toBullet(center(previous, def)),
                Misc::Convert::toBullet(center(current, def)), Misc::Convert::toBullet(oldRotation),
                Misc::Convert::toBullet(rotation), Misc::Convert::toBullet(actorTranslation), duration);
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
            const auto motion = RagdollEnhancement::animationMotion(Misc::Convert::toBullet(prevCenter),
                Misc::Convert::toBullet(curCenter), Misc::Convert::toBullet(oldRotation),
                Misc::Convert::toBullet(rotation), Misc::Convert::toBullet(actorTranslation), duration);
            result[def.mBone] = std::pair(Misc::Convert::toOsg(motion.linear), Misc::Convert::toOsg(motion.angular));
        }
        return result;
    }

    Ragdoll::Ragdoll(const MWWorld::Ptr& actor, const BoneMatrices& bones, const osg::Vec3f& velocity,
        const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler, const std::optional<osg::Vec3f>& contact,
        const BoneMotion& motion, const ExtremityVertices& surfaceVertices,
        const UnsupportedExtremityBones& unsupportedBones, KickProfile kickProfile, bool skipSanitize)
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
            {
                // The head goes on from the neck.
                osg::Vec3f up = start - position("Bip01 Neck");
                if (up.normalize() < 1e-3f)
                    up = osg::Vec3f(0, 0, 1);
                end = start + up * 14.f;
            }
            btVector3 axis = Misc::Convert::toBullet(end - start);
            const btScalar length = axis.length();
            axis = length > 1e-3f ? axis / length : btVector3(0, 0, 1);

            // A capsule along the bone (capsules lie along their Y axis).
            const btTransform bodyWorld(
                shortestArcQuat(btVector3(0, 1, 0), axis), Misc::Convert::toBullet((start + end) * 0.5f));
            part->mShape = std::make_unique<btCapsuleShape>(
                def.mRadius, std::max(length - 2 * def.mRadius, btScalar(0.1)));
            if (def.mBone == "Bip01 L Forearm" || def.mBone == "Bip01 R Forearm"
                || def.mBone == "Bip01 L Calf" || def.mBone == "Bip01 R Calf")
                if (const auto found = surfaceVertices.find(def.mEnd); found != surfaceVertices.end())
                    part->mEnhancedShape = makeExtremityShape(*static_cast<btCapsuleShape*>(part->mShape.get()),
                        bodyWorld, found->second, part->mExtremityVertices);
            const osg::Matrixf bodyMatrix=osg::Matrixf::rotate(Misc::Convert::toOsg(bodyWorld.getRotation()))
                *osg::Matrixf::translate(Misc::Convert::toOsg(bodyWorld.getOrigin()));
            part->mRenderFromBody=bones.find(def.mBone)->second*osg::Matrixf::inverse(bodyMatrix);

            part->mRelativeDensity = def.mDensity;
            makeBody(*part, bodyWorld, def.mMass, def.mRadius);

            // Falling as it was moving, the upper body thrown back by the killing blow.
            btVector3 partVelocity = Misc::Convert::toBullet(velocity);
            if (const auto it = motion.find(part->mBone); it != motion.end())
            {
                partVelocity += Misc::Convert::toBullet(it->second.first);
                part->mBody->setAngularVelocity(Misc::Convert::toBullet(it->second.second));
                animatedMomentum += it->second.first * def.mMass;
            }
            totalAnimatedMass += def.mMass;
            if (!contact && (def.mBone == "Bip01 Spine1" || def.mBone == "Bip01 Head"))
                partVelocity += Misc::Convert::toBullet(kick);
            else if (!contact && def.mBone == "Bip01 Pelvis")
                partVelocity += Misc::Convert::toBullet(kick) * 0.6f;
            part->mBody->setLinearVelocity(partVelocity);

            mParts.push_back(std::move(part));
        }
        mInheritedVelocity += animatedMomentum / totalAnimatedMass;
        if (contact)
        {
            // Apply one physical kick at contact without changing the initial
            // pose or actor reference. Its total linear impulse is mass * kick.
            float totalMass = 0.f;
            for (const auto& part : mParts) totalMass += 1.f / part->mBody->getInvMass();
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
            btScalar weighted = 0;
            for (std::size_t i = 0; i < mParts.size(); ++i)
                weighted += kickShare(i) / mParts[i]->mBody->getInvMass();
            const btVector3 lead = Misc::Convert::toBullet(mImpulse) / weighted;
            // The off-centre contact tips the body over as a whole, at a tumble's pace.
            btVector3 com(0, 0, 0);
            for (const auto& part : mParts)
                com += part->mBody->getCenterOfMassPosition() / part->mBody->getInvMass();
            com /= totalMass;
            btMatrix3x3 inertia(0, 0, 0, 0, 0, 0, 0, 0, 0);
            for (const auto& part : mParts)
            {
                const btRigidBody* body = part->mBody;
                const btVector3 local = body->getInvInertiaDiagLocal();
                const btMatrix3x3 diag(1 / local.x(), 0, 0, 0, 1 / local.y(), 0, 0, 0, 1 / local.z());
                const btMatrix3x3& basis = body->getWorldTransform().getBasis();
                const btVector3 d = body->getCenterOfMassPosition() - com;
                const btScalar m = 1 / body->getInvMass(), dd = d.dot(d);
                inertia = inertia + basis * diag * basis.transpose()
                    + btMatrix3x3(dd - d.x() * d.x(), -d.x() * d.y(), -d.x() * d.z(), -d.y() * d.x(),
                          dd - d.y() * d.y(), -d.y() * d.z(), -d.z() * d.x(), -d.z() * d.y(), dd - d.z() * d.z())
                        * m;
            }
            btVector3 spin = inertia.inverse() * (Misc::Convert::toBullet(*contact) - com).cross(Misc::Convert::toBullet(mImpulse));
            btVector3 trip = lead;
            if (kickProfile == KickProfile::LowTrip)
            {
                // A sliding kick at the shins: the whole body is thrown forward,
                // faster than the decelerating slide, so it stays ahead of the low
                // camera and lands in front of the player. The feet are swept a
                // little faster than the torso, tipping the airborne body onto its
                // back; a small side roll varies the landing.
                constexpr btScalar comGain = 1.3f, sweep = .35f, maxTripSpin = 3.5f; // rad/s
                const btVector3 kickVelocity = Misc::Convert::toBullet(kick);
                btVector3 along(kickVelocity.x(), kickVelocity.y(), 0);
                const btScalar speed = along.length();
                spin.setZero();
                if (speed > 1.f)
                {
                    along /= speed;
                    const btVector3 axis = (Misc::Convert::toBullet(*contact) - com).cross(along);
                    const btScalar arm = axis.length(); // contact height below the centre of mass
                    if (arm > 5.f)
                    {
                        const btScalar pitch = std::min(maxTripSpin, speed * sweep / arm);
                        const btVector3 side = btVector3(0, 0, 1).cross(along);
                        btScalar offset = (Misc::Convert::toBullet(*contact) - com).dot(side);
                        static std::atomic<unsigned> alternate{ 0 };
                        if (std::abs(offset) < 1.f)
                            offset = (alternate++ & 1) ? 1.f : -1.f;
                        spin = axis / arm * pitch + along * (offset > 0 ? .4f : -.4f) * pitch;
                    }
                    trip = along * (speed * comGain) + btVector3(0, 0, kickVelocity.z());
                }
                mImpulse = Misc::Convert::toOsg(trip) * totalMass;
            }
            constexpr btScalar maxSpin = 4.f; // rad/s
            if (spin.length() > maxSpin)
                spin *= maxSpin / spin.length();
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                btRigidBody* body = mParts[i]->mBody;
                body->setLinearVelocity(body->getLinearVelocity() + trip * kickShare(i)
                    + spin.cross(body->getCenterOfMassPosition() - com));
                body->setAngularVelocity(body->getAngularVelocity() + spin);
            }

        }
        // The profile is anatomical; retain each visual bone's fixed local offset
        // from its physical capsule so an arbitrary death pose is not the target.
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            osg::Vec3f bonePosition, scale; osg::Quat rotation, stretch;
            bones.at(mParts[i]->mBone).decompose(bonePosition, rotation, scale, stretch);
            mBoneInBody[i] = mParts[i]->mBody->getWorldTransform().getRotation().inverse()
                * Misc::Convert::toBullet(rotation);
            mBoneInBody[i].normalize();
            if (!RagdollEnhancement::validRotation(mBoneInBody[i]))
                throw std::runtime_error("Invalid ragdoll anatomical bone frame");
        }
        mJointFriction = std::make_unique<JointFriction>();
        static std::atomic<std::uint64_t> generation{ 0 };
        static_cast<JointFriction*>(mJointFriction.get())->mGeneration = ++generation;
        // Joints where each part meets its parent, twisting around the part's own bone.
        for (size_t i = 0; i < mParts.size(); ++i)
        {
            const PartDef& def = sPartDefs[i];
            if (def.mParent >= 0)
                addJoint(def.mParent, i, position(def.mBone), def.mSwing1, def.mSwing2, def.mTwist);
        }
        addJointFriction();
        addToWorld(skipSanitize);
        try { configureEnhancement(); }
        catch (...) { mTaskScheduler->removeRagdollBodies(mBodies, mConstraints, mJointFriction.get()); mRegistered = false; throw; }
        if (Settings::game().mRagdollEnhancement && kick.length2() > 0)
        {
            // Compatibility start/ledge paths already own their velocity change.
            // Inform the controller once, adding only its bounded limb response.
            const osg::Vec3f point = contact.value_or(Misc::Convert::toOsg(mParts[1]->mBody->getCenterOfMassPosition()));
            const std::size_t part = kickProfile == KickProfile::LowTrip
                ? std::numeric_limits<std::size_t>::max() : 1;
            applyImpact(part, point, contact ? mImpulse : kick * 27.2f, 0, true);
        }
        mPartFragment.assign(mParts.size(), 0u);
        if (const auto head = findPartByCanonicalBone("Bip01 Head"))
        {
            mHeadPart = *head;
            mHasHeadPart = true;
        }
        recordInitialPose(bones);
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

    void Ragdoll::recordInitialPose(const BoneMatrices& bones)
    {
        getBonePoses(1.f);
        mInitialCOMVelocity=getDynamics()[1]; // measured from all Bullet masses, before their first step
        mInitialMaxAngularSpeed = mMaxAngularSpeed;
        for (const auto& [bone, pose] : mLastPoses)
        {
            const auto& source=bones.at(bone);
            mInitialPoseError = std::max(mInitialPoseError, float((pose.getTrans()-source.getTrans()).length()));
            osg::Vec3f pa,pb,sa,sb;osg::Quat a,b,soa,sob;
            pose.decompose(pa,a,sa,soa);source.decompose(pb,b,sb,sob);
            for (int i=0;i<16;++i) mInitialMatrixError=std::max(mInitialMatrixError,std::abs(pose.ptr()[i]-source.ptr()[i]));
            const double dot=std::abs(a.x()*b.x()+a.y()*b.y()+a.z()*b.z()+a.w()*b.w())/(a.length()*b.length());
            mInitialRotationError=std::max(mInitialRotationError,float(2.*std::acos(std::clamp(dot,0.,1.))*57.295779513));
        }
    }

    Ragdoll::Ragdoll(const MWWorld::Ptr& actor, const CreatureRig& rig, const BoneMatrices& bones,
        const osg::Vec3f& velocity, const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler,
        const std::optional<osg::Vec3f>& contact, const BoneMotion& motion, KickProfile kickProfile, bool skipSanitize,
        bool startAsleep)
        : mTaskScheduler(scheduler), mInitialRootVelocity(velocity), mInheritedVelocity(velocity), mCreature(true)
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

        // Identify canonical 11 humanoid skeleton indices on upright bipedal creatures
        // so humanoid limbs get anatomical shoulder/elbow/hip/knee profiles while any extra
        // appendages (tails, wings, ponytails) and all non-biped creatures use universal
        // bind-pose geometry-derived joints.
        enum class HumanoidRole { None, Pelvis, Spine, Head, LUpperArm, LForearm, RUpperArm, RForearm, LThigh, LCalf, RThigh, RCalf };
        std::vector<HumanoidRole> partRoles(rig.mParts.size(), HumanoidRole::None);
        auto findRole = [&](HumanoidRole role) -> std::optional<std::size_t> {
            for (std::size_t idx = 0; idx < partRoles.size(); ++idx)
                if (partRoles[idx] == role)
                    return idx;
            return std::nullopt;
        };
        if (isBipedRig && realThighs >= 2)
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
        const bool uprightBiped = isBipedRig;
        bool humanoidAnatomical = uprightBiped && idxPelvis && idxSpine && idxHead && idxLSh && idxRSh && idxLTh && idxRTh
            && findRole(HumanoidRole::LForearm) && findRole(HumanoidRole::RForearm)
            && findRole(HumanoidRole::LCalf) && findRole(HumanoidRole::RCalf);
        btVector3 torsoR(1, 0, 0), torsoF(0, 1, 0), torsoU(0, 0, 1);
        float humanScale = 1.f;
        if (humanoidAnatomical)
        {
            const btVector3 midHip = (Misc::Convert::toBullet(boneAt(rig.mParts[*idxLTh]).getTrans())
                + Misc::Convert::toBullet(boneAt(rig.mParts[*idxRTh]).getTrans())) * btScalar(0.5);
            const btVector3 headPos = Misc::Convert::toBullet(boneAt(rig.mParts[*idxHead]).getTrans());
            const btVector3 lShPos = Misc::Convert::toBullet(boneAt(rig.mParts[*idxLSh]).getTrans());
            const btVector3 rShPos = Misc::Convert::toBullet(boneAt(rig.mParts[*idxRSh]).getTrans());
            const btVector3 midSh = (lShPos + rShPos) * btScalar(0.5);
            const btVector3 upVec = (midSh - midHip).length2() > btScalar(100) ? (midSh - midHip) : (headPos - midHip);
            const btScalar upLen = upVec.length();
            btVector3 rVec = rShPos - lShPos;
            if (upLen > btScalar(10) && rVec.length2() > btScalar(4))
            {
                torsoU = upVec / upLen;
                rVec -= torsoU * rVec.dot(torsoU);
                if (rVec.length2() > btScalar(4))
                {
                    torsoR = rVec.normalized();
                    torsoF = torsoU.cross(torsoR).normalized();
                    humanScale = std::clamp(static_cast<float>((headPos - midHip).length()) / 58.f, 0.35f, 4.f);
                }
                else
                    humanoidAnatomical = false;
            }
            else
                humanoidAnatomical = false;
        }
        mHumanoidEnhancement = humanoidAnatomical;
        // Enable graph-filtered self-collision for all creatures except hanging-tentacle
        // aquatics (e.g. Bull Netch) where dense underside tentacles should drape freely.
        mCreatureSelfCollision = (rig.mArchetype != CreatureArchetype::Aquatic);

        auto extractMatrixQuat = [](const osg::Matrixf& m) -> btQuaternion {
            btVector3 x(m(0, 0), m(0, 1), m(0, 2));
            btVector3 y(m(1, 0), m(1, 1), m(1, 2));
            if (x.length2() < btScalar(1e-10))
                x.setValue(1, 0, 0);
            else
                x.normalize();
            y -= x * y.dot(x);
            if (y.length2() < btScalar(1e-10))
            {
                const btVector3 fallback = std::abs(x.z()) < btScalar(0.9) ? btVector3(0, 0, 1) : btVector3(0, 1, 0);
                y = fallback.cross(x).normalized();
            }
            else
                y.normalize();
            const btVector3 z = x.cross(y).normalized();
            btQuaternion q;
            btMatrix3x3(
                x.x(), y.x(), z.x(),
                x.y(), y.y(), z.y(),
                x.z(), y.z(), z.z()).getRotation(q);
            q.normalize();
            return q;
        };

        osg::Vec3f animatedMomentum;
        for (std::size_t partIdx = 0; partIdx < rig.mParts.size(); ++partIdx)
        {
            const auto& def = rig.mParts[partIdx];
            const osg::Matrixf& bone = boneAt(def);
            const osg::Vec3f scale = bone.getScale();
            const float size = (std::abs(scale.x()) + std::abs(scale.y()) + std::abs(scale.z())) / 3.f;
            if (!std::isfinite(size) || size <= 1e-3f)
                throw std::runtime_error("Invalid creature bone scale: " + def.mBone);

            const osg::Vec3f center = def.mCenter * bone;
            osg::Vec3f axisWorld = osg::Matrixf::transform3x3(def.mAxis, bone);
            for (int i = 0; i < 3; ++i)
                if (!std::isfinite(center[i]) || !std::isfinite(axisWorld[i]))
                    throw std::runtime_error("Non-finite creature bone: " + def.mBone);
            if (axisWorld.normalize() < 1e-6f)
                axisWorld = osg::Vec3f(0, 0, 1);

            auto part = std::make_unique<Part>(actor, &mLivingRagdoll);
            part->mBone = def.mBone;
            part->mParent = def.mParent;

            const btTransform bodyWorld(shortestArcQuat(btVector3(0, 1, 0), Misc::Convert::toBullet(axisWorld)),
                Misc::Convert::toBullet(center));
            const btTransform worldToBody = bodyWorld.inverse();
            const osg::Matrixf bodyMatrix = osg::Matrixf::rotate(Misc::Convert::toOsg(bodyWorld.getRotation()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(bodyWorld.getOrigin()));
            part->mRenderFromBody = bone * osg::Matrixf::inverse(bodyMatrix);

            // Build exact visible-geometry collision shape(s) directly in bodyWorld space.
            float minThickness = std::max(def.mRadius * size, 1.2f);
            auto makeHullShape = [&](const CreatureHull& hull) -> std::unique_ptr<btConvexHullShape> {
                auto convex = std::make_unique<btConvexHullShape>();
                convex->setMargin(btScalar(0.12));
                for (const auto& vLocal : hull.mVertices)
                {
                    const osg::Vec3f vWorld = vLocal * bone;
                    const btVector3 vBody = worldToBody * Misc::Convert::toBullet(vWorld);
                    if (std::isfinite(vBody.x()) && std::isfinite(vBody.y()) && std::isfinite(vBody.z()))
                        convex->addPoint(vBody, false);
                }
                if (convex->getNumPoints() < 4)
                    throw std::runtime_error("Invalid creature collision hull: " + def.mBone);
                convex->recalcLocalAabb();
                minThickness = std::min(minThickness, std::max(hull.mMinThickness * size, 0.8f));
                return convex;
            };

            if (def.mHulls.size() == 1 && def.mHulls[0].mVertices.size() >= 4)
            {
                part->mShape = makeHullShape(def.mHulls[0]);
            }
            else if (def.mHulls.size() >= 2)
            {
                auto compound = std::make_unique<btCompoundShape>(true, static_cast<int>(def.mHulls.size()));
                for (const auto& hull : def.mHulls)
                {
                    if (hull.mVertices.size() < 4)
                        continue;
                    auto child = makeHullShape(hull);
                    compound->addChildShape(btTransform::getIdentity(), child.get());
                    part->mChildShapes.push_back(std::move(child));
                }
                if (part->mChildShapes.size() == 1)
                {
                    part->mShape = std::move(part->mChildShapes[0]);
                    part->mChildShapes.clear();
                }
                else if (!part->mChildShapes.empty())
                    part->mShape = std::move(compound);
            }
            if (!part->mShape)
            {
                const float r = std::max(def.mRadius * size, 1.5f);
                part->mShape = std::make_unique<btCapsuleShape>(r, std::max(2.f * def.mHalfLength * size, 0.1f));
                minThickness = r;
            }

            const float mass = std::max(0.25f, def.mMass * std::pow(size, 2.25f));
            part->mRelativeDensity = density;
            auto inscribedRadiusOfConvex = [](const btConvexShape* cvx) -> float {
                float minSupport = 1e30f;
                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dz = -1; dz <= 1; ++dz)
                        {
                            if (dx == 0 && dy == 0 && dz == 0)
                                continue;
                            btVector3 dir{ static_cast<btScalar>(dx), static_cast<btScalar>(dy), static_cast<btScalar>(dz) };
                            dir.normalize();
                            const float s = static_cast<float>(cvx->localGetSupportingVertex(dir).dot(dir));
                            minSupport = std::min(minSupport, s);
                        }
                return minSupport > 0.f ? minSupport : 0.f;
            };
            float inscribedRadius = 0.f;
            if (part->mShape->isConvex())
                inscribedRadius = inscribedRadiusOfConvex(static_cast<const btConvexShape*>(part->mShape.get()));
            else if (part->mShape->isCompound())
            {
                const auto* comp = static_cast<const btCompoundShape*>(part->mShape.get());
                for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                    if (const auto* ch = comp->getChildShape(ci); ch && ch->isConvex())
                        inscribedRadius = std::max(inscribedRadius,
                            inscribedRadiusOfConvex(static_cast<const btConvexShape*>(ch)));
            }
            // Bullet's CCD swept sphere MUST lie strictly inside the collision shape.
            // A protruding sphere on flat flippers/paws or curved compound hulls overlaps
            // the floor on contact and clamps Bullet CCD motion to fraction=0, pinning the
            // limb to the ground and clotheslining the whole creature backward.
            const float safeCcdRadius = std::min(inscribedRadius * 0.65f, minThickness * 0.65f);
            makeBody(*part, bodyWorld, mass, 0.f);
            if (safeCcdRadius >= 0.8f)
            {
                part->mBody->setCcdSweptSphereRadius(safeCcdRadius);
                part->mBody->setCcdMotionThreshold(std::max(safeCcdRadius * 1.25f, 1.5f));
            }

            // Convex hulls have real flat contact faces (unlike rolling capsules/spheres),
            // so keep angular damping moderate enough for natural collapse while still
            // dissipating floor-contact micro-jitter cleanly into sleep.
            part->mBody->setRestitution(0.02f);
            part->mBody->setDamping(0.18f, 0.42f);
            part->mBody->setFriction(0.78f);
            part->mBody->setRollingFriction(0.08f);
            part->mBody->setSpinningFriction(0.05f);
            part->mBody->setSleepingThresholds(3.5f, 0.75f);

            if (humanoidAnatomical)
            {
                const HumanoidRole role = partRoles[partIdx];
                if (role == HumanoidRole::Head)
                {
                    part->mBody->setDamping(0.15f, 0.35f);
                    part->mBody->setFriction(0.62f);
                    part->mBody->setRollingFriction(0.06f);
                    part->mBody->setSpinningFriction(0.04f);
                    part->mBody->setSleepingThresholds(2.5f, 0.55f);
                }
                else if (role == HumanoidRole::LUpperArm || role == HumanoidRole::RUpperArm)
                {
                    part->mBody->setDamping(0.16f, 0.32f);
                    part->mBody->setFriction(0.62f);
                    part->mBody->setRollingFriction(0.05f);
                }
                else if (role == HumanoidRole::LForearm || role == HumanoidRole::RForearm)
                {
                    part->mBody->setDamping(0.16f, 0.30f);
                    part->mBody->setFriction(0.54f);
                    part->mBody->setRollingFriction(0.05f);
                }
                else if (role == HumanoidRole::LCalf || role == HumanoidRole::RCalf)
                {
                    // Moderate boot friction lets legs buckle cleanly without ice-skating.
                    part->mBody->setDamping(0.16f, 0.34f);
                    part->mBody->setFriction(0.46f);
                    part->mBody->setRollingFriction(0.05f);
                }
                else if (def.mIsWing || def.mIsAppendage)
                {
                    part->mBody->setDamping(0.15f, 0.28f);
                    part->mBody->setFriction(0.38f);
                    part->mBody->setRollingFriction(0.03f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Arthropod)
            {
                if (partIdx == 0 || !def.mIsAppendage)
                {
                    part->mBody->setDamping(0.16f, 0.45f);
                    part->mBody->setFriction(0.60f);
                    part->mBody->setRollingFriction(0.08f);
                }
                else
                {
                    // Multi-legged arthropods: low-friction legs still fold under the carapace,
                    // with enough angular damping to stop perpetual floor jitter.
                    part->mBody->setDamping(0.12f, 0.28f);
                    part->mBody->setFriction(0.18f);
                    part->mBody->setRollingFriction(0.03f);
                    part->mBody->setSpinningFriction(0.03f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Flyer)
            {
                if (def.mIsWing || def.mIsAppendage)
                {
                    part->mBody->setDamping(0.12f, 0.28f);
                    part->mBody->setFriction(0.22f);
                    part->mBody->setRollingFriction(0.03f);
                }
                else
                {
                    part->mBody->setDamping(0.14f, 0.42f);
                    part->mBody->setFriction(0.55f);
                    part->mBody->setRollingFriction(0.06f);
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
                    part->mBody->setDamping(0.14f, 0.34f);
                    part->mBody->setFriction(def.mIsThin ? 0.30f : 0.55f);
                    part->mBody->setRollingFriction(def.mIsThin ? 0.04f : 0.12f);
                }
                else
                {
                    part->mBody->setDamping(0.18f, 0.48f);
                    part->mBody->setFriction(0.78f);
                    part->mBody->setRollingFriction(0.25f);
                }
            }
            else if (rig.mArchetype == CreatureArchetype::Aquatic)
            {
                const bool floatingGasbag = (flags & ESM::Creature::Flies) != 0;
                // Buoyant floating gas-bags (netches) drift down cleanly onto their side
                // while loose tentacles fold flat beneath the dome without rolling endlessly.
                if (floatingGasbag)
                    part->mBody->setDamping(0.65f, partIdx == 0 ? 0.78f : 0.64f);
                else
                    part->mBody->setDamping(0.16f, partIdx == 0 ? 0.55f : 0.32f);
                part->mBody->setFriction(partIdx == 0 ? 0.65f : 0.18f);
                part->mBody->setRollingFriction(partIdx == 0 ? 0.25f : 0.04f);
                part->mBody->setSpinningFriction(partIdx == 0 ? 0.16f : 0.03f);
            }
            else
            {
                part->mBody->setDamping(0.16f, 0.44f);
                part->mBody->setFriction(0.55f);
                part->mBody->setRollingFriction(0.06f);
            }

            if (def.mIsThin)
            {
                // Long thin tentacles/whip-tails slide out cleanly without propping the body up,
                // while retaining mild friction/damping so they come to rest instead of whipping.
                part->mBody->setFriction(0.09f);
                part->mBody->setRollingFriction(0.02f);
                part->mBody->setSpinningFriction(0.02f);
            }

            btVector3 partVelocity = Misc::Convert::toBullet(velocity);
            if (const auto it = motion.find(part->mBone); it != motion.end())
            {
                partVelocity += Misc::Convert::toBullet(it->second.first);
                part->mBody->setAngularVelocity(Misc::Convert::toBullet(it->second.second));
                animatedMomentum += it->second.first * mass;
            }
            part->mBody->setLinearVelocity(partVelocity);
            totalMass += mass;
            mParts.push_back(std::move(part));
        }
        if (totalMass > 0.f)
            mInheritedVelocity += animatedMomentum / totalMass;
        mKickScale = std::clamp(std::pow(64.f / std::max(totalMass, 1.f), 0.85f), .16f, 1.f);

        // Find the struck body part (chest/spine for humanoid chest kicks, or closest part to contact)
        // and compute undirected graph hop distance from it so the struck torso leads while limbs lag.
        std::size_t hitPart = (humanoidAnatomical && idxSpine) ? *idxSpine : 0;
        if (contact && (!humanoidAnatomical || kickProfile == KickProfile::LowTrip))
        {
            const btVector3 contactBt = Misc::Convert::toBullet(*contact);
            btScalar bestDist2 = BT_LARGE_FLOAT;
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                if (rig.mParts[i].mIsThin)
                    continue;
                const btScalar d2 = (mParts[i]->mBody->getCenterOfMassPosition() - contactBt).length2();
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
        btVector3 rootMin(0, 0, 0), rootMax(0, 0, 0);
        btVector3 totalMin(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
        btVector3 totalMax(-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT);
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            btVector3 bMin, bMax;
            mParts[i]->mBody->getAabb(bMin, bMax);
            if (i == 0)
            {
                rootMin = bMin;
                rootMax = bMax;
            }
            totalMin.setMin(bMin);
            totalMax.setMax(bMax);
        }
        const btVector3 rootSpan = rootMax - rootMin;
        const btVector3 totalSpan = totalMax - totalMin;
        // A tall upright legless column (e.g. Bonelord in a full-length rigid robe) has a wide flat
        // bottom hem on its root body and no leg joints to buckle, so it would balance upright like a
        // statue unless given enough pitch angular velocity to clear its base stability angle.
        const bool tallUprightColumn = !uprightBiped && !isQuadrupedRig
            && rig.mArchetype == CreatureArchetype::Generic
            && totalSpan.z() > btMax(totalSpan.x(), totalSpan.y()) * btScalar(1.15)
            && rootSpan.z() > btMax(rootSpan.x(), rootSpan.y()) * btScalar(1.35)
            && rootSpan.z() > totalSpan.z() * btScalar(0.50);

        if (kick.length2() > 0.f)
        {
            btScalar weighted = 0;
            btVector3 com(0, 0, 0);
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const btScalar mass = 1 / mParts[i]->mBody->getInvMass();
                weighted += kickShare(i) * mass;
                com += mParts[i]->mBody->getCenterOfMassPosition() * mass;
            }
            com /= totalMass;
            btVector3 trip = Misc::Convert::toBullet(kick) * totalMass / weighted;
            btVector3 spin(0, 0, 0);
            const bool needsTipOver = uprightBiped || isQuadrupedRig || tallUprightColumn
                || rig.mArchetype == CreatureArchetype::Flyer
                || (rig.mArchetype == CreatureArchetype::Aquatic && (flags & ESM::Creature::Flies));
            if (contact)
            {
                mImpulse = kick * totalMass;
                mContact = *contact;
                const btVector3 contactBt = Misc::Convert::toBullet(*contact);
                const btVector3 lever = contactBt - com;
                if (kickProfile == KickProfile::LowTrip)
                {
                    constexpr btScalar comGain = 1.3f, sweep = .35f, maxTripSpin = 3.5f;
                    const btVector3 kickVelocity = Misc::Convert::toBullet(kick);
                    btVector3 along(kickVelocity.x(), kickVelocity.y(), 0);
                    const btScalar speed = along.length();
                    if (speed > 1.f)
                    {
                        along /= speed;
                        const btVector3 axis = lever.cross(along);
                        const btScalar arm = axis.length();
                        if (arm > 5.f)
                        {
                            const btScalar pitch = std::min(maxTripSpin, speed * sweep / arm);
                            const btVector3 side = btVector3(0, 0, 1).cross(along);
                            btScalar offset = lever.dot(side);
                            static std::atomic<unsigned> alternate{ 0 };
                            if (std::abs(offset) < 1.f)
                                offset = (alternate++ & 1) ? 1.f : -1.f;
                            spin = axis / arm * pitch + along * (offset > 0 ? .4f : -.4f) * pitch;
                        }
                        trip = along * (speed * comGain) + btVector3(0, 0, kickVelocity.z());
                    }
                    mImpulse = Misc::Convert::toOsg(trip) * totalMass;
                }
                else
                {
                    // Match NPC composite inertia tensor spin so an off-centre chest hit tips the
                    // torso backward with physically scaled tumble instead of zero-lever translation.
                    btMatrix3x3 inertia(0, 0, 0, 0, 0, 0, 0, 0, 0);
                    for (const auto& part : mParts)
                    {
                        const btRigidBody* body = part->mBody;
                        const btVector3 local = body->getInvInertiaDiagLocal();
                        if (local.x() <= btScalar(1e-8) || local.y() <= btScalar(1e-8) || local.z() <= btScalar(1e-8))
                            continue;
                        const btMatrix3x3 diag(1 / local.x(), 0, 0, 0, 1 / local.y(), 0, 0, 0, 1 / local.z());
                        const btMatrix3x3& basis = body->getWorldTransform().getBasis();
                        const btVector3 d = body->getCenterOfMassPosition() - com;
                        const btScalar m = 1 / body->getInvMass(), dd = d.dot(d);
                        inertia = inertia + basis * diag * basis.transpose()
                            + btMatrix3x3(dd - d.x() * d.x(), -d.x() * d.y(), -d.x() * d.z(),
                                          -d.y() * d.x(), dd - d.y() * d.y(), -d.y() * d.z(),
                                          -d.z() * d.x(), -d.z() * d.y(), dd - d.z() * d.z()) * m;
                    }
                    const btScalar det = inertia.determinant();
                    if (std::isfinite(det) && det > btScalar(1e-6))
                    {
                        // On low horizontal non-bipeds (e.g. horkers, quadrupeds, arthropods), crossing a
                        // long horizontal lever with the synthetic upward kick loft slams the hind end
                        // straight down into the floor and bounces the body backward. Use only the
                        // horizontal kick impulse for torque on non-bipeds.
                        const btVector3 impBt = Misc::Convert::toBullet(mImpulse);
                        const btVector3 torqueImpulse = (uprightBiped || tallUprightColumn)
                            ? impBt : btVector3(impBt.x(), impBt.y(), 0);
                        spin = inertia.inverse() * lever.cross(torqueImpulse);
                    }
                    btVector3 along(kick.x(), kick.y(), 0);
                    const btScalar speed = along.length();
                    if (speed > 1.f)
                    {
                        along /= speed;
                        if (spin.length2() < btScalar(1e-4))
                        {
                            const btVector3 axis = lever.cross(along);
                            if (axis.length() > 1.f)
                                spin = axis.normalized() * btMin(btScalar(3.5), speed * btScalar(.35) / btMax(lever.length(), btScalar(5)));
                        }
                        if (tallUprightColumn)
                        {
                            const btVector3 pitchAxis = btVector3(0, 0, 1).cross(along);
                            const btScalar currentPitch = spin.dot(pitchAxis);
                            constexpr btScalar minToppleSpin = btScalar(2.6);
                            if (currentPitch < minToppleSpin)
                                spin += pitchAxis * (minToppleSpin - currentPitch);
                        }
                        if (needsTipOver)
                            spin -= along * btScalar(0.25);
                    }
                }
                const btScalar maxSpin = (isQuadrupedRig || rig.mArchetype == CreatureArchetype::Arthropod)
                    ? btScalar(2.0) : btScalar(4.0);
                if (spin.length() > maxSpin)
                    spin *= maxSpin / spin.length();
            }
            else if (needsTipOver)
            {
                btVector3 along(kick.x(), kick.y(), 0);
                const btScalar speed = along.length();
                if (speed > 1.f)
                {
                    along /= speed;
                    const btVector3 axis = btVector3(0, 0, 1).cross(along);
                    const btScalar minPitch = tallUprightColumn ? btScalar(2.6) : btScalar(1.4);
                    const btScalar maxPitch = tallUprightColumn ? btScalar(3.2) : btScalar(2.4);
                    spin = axis * btMin(maxPitch, btMax(minPitch, speed * btScalar(0.015)))
                        + along * btScalar(0.35);
                }
            }
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                btRigidBody* body = mParts[i]->mBody;
                body->setLinearVelocity(body->getLinearVelocity() + trip * kickShare(i)
                    + spin.cross(body->getCenterOfMassPosition() - com));
                body->setAngularVelocity(body->getAngularVelocity() + spin);
            }
        }
        else if (tallUprightColumn && !startAsleep)
        {
            btVector3 com(0, 0, 0);
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                const btScalar mass = 1 / mParts[i]->mBody->getInvMass();
                com += mParts[i]->mBody->getCenterOfMassPosition() * mass;
            }
            if (totalMass > 0)
                com /= totalMass;
            const float yaw = actor.getRefData().getPosition().rot[2];
            const btVector3 backward(-std::sin(yaw), -std::cos(yaw), 0);
            const btScalar rollSign = (actor.getCellRef().getRefNum().mIndex & 1u) ? btScalar(1) : btScalar(-1);
            const btVector3 pitchAxis = btVector3(0, 0, 1).cross(backward);
            const btVector3 spin = pitchAxis * btScalar(2.6) + backward * (rollSign * btScalar(0.35));
            const btVector3 basePivot(com.x(), com.y(), totalMin.z());
            for (std::size_t i = 0; i < mParts.size(); ++i)
            {
                btRigidBody* body = mParts[i]->mBody;
                body->setLinearVelocity(body->getLinearVelocity()
                    + spin.cross(body->getCenterOfMassPosition() - basePivot));
                body->setAngularVelocity(body->getAngularVelocity() + spin);
            }
        }
        mJointFriction = std::make_unique<JointFriction>();
        static std::atomic<std::uint64_t> generation{ 0 };
        auto* creatureControl = static_cast<JointFriction*>(mJointFriction.get());
        creatureControl->mGeneration = (std::uint64_t(1) << 62) | ++generation;
        creatureControl->mCreature = true;
        const auto makeJointQuat = [](btVector3 xAxis, btVector3 zHint) {
            if (xAxis.length2() < btScalar(1e-8))
                xAxis.setValue(1, 0, 0);
            else
                xAxis.normalize();
            btVector3 zAxis = zHint - xAxis * zHint.dot(xAxis);
            if (zAxis.length2() < btScalar(1e-6))
            {
                const btVector3 fallback = std::abs(xAxis.z()) < btScalar(0.9) ? btVector3(0, 0, 1) : btVector3(0, 1, 0);
                zAxis = fallback - xAxis * fallback.dot(xAxis);
            }
            zAxis.normalize();
            const btVector3 yAxis = zAxis.cross(xAxis).normalized();
            zAxis = xAxis.cross(yAxis).normalized();
            btQuaternion q;
            btMatrix3x3(
                xAxis.x(), yAxis.x(), zAxis.x(),
                xAxis.y(), yAxis.y(), zAxis.y(),
                xAxis.z(), yAxis.z(), zAxis.z()).getRotation(q);
            q.normalize();
            return q;
        };
        const auto distalAxisOf = [](const btTransform& bodyWorld, const btVector3& jointPos) {
            btVector3 axis = bodyWorld.getBasis() * btVector3(0, 1, 0);
            if (axis.dot(bodyWorld.getOrigin() - jointPos) < 0)
                axis = -axis;
            return axis.length2() > btScalar(1e-8) ? axis.normalized() : btVector3(0, 0, -1);
        };
        for (std::size_t i = 0; i < mParts.size(); ++i)
        {
            const auto& def = rig.mParts[i];
            if (def.mParent < 0)
                continue;
            const auto& parentDef = rig.mParts[def.mParent];
            btRigidBody& parent = *mParts[def.mParent]->mBody;
            btRigidBody& child = *mParts[i]->mBody;
            const btTransform& parentWorld = parent.getWorldTransform();
            const btTransform& childWorld = child.getWorldTransform();
            btVector3 jointPos = Misc::Convert::toBullet(boneAt(def).getTrans());
            if (humanoidAnatomical && partRoles[i] == HumanoidRole::Spine)
            {
                const btVector3 parentBonePos = Misc::Convert::toBullet(boneAt(parentDef).getTrans());
                if ((jointPos - parentBonePos).length() < btScalar(3.f * humanScale))
                    jointPos = (parentWorld.getOrigin() + childWorld.getOrigin()) * btScalar(0.5);
            }
            const btVector3 childAxis = childWorld.getBasis() * btVector3(0, 1, 0);
            const btTransform jointWorld(shortestArcQuat(btVector3(1, 0, 0), childAxis), jointPos);
            auto joint = std::make_unique<RagdollEnhancement::ConeTwist>(
                parent, child, parentWorld.inverse() * jointWorld, childWorld.inverse() * jointWorld);
            joint->setLimit(btRadians(def.mSwing1), btRadians(def.mSwing2), btRadians(def.mTwist), .9f, .6f, 1.f);
            // Use the scheduler's shared contact/joint iteration budget.
            for (int axis = 0; axis < 3; ++axis)
            {
                joint->setParam(BT_CONSTRAINT_ERP, .9f, axis);
                joint->setParam(BT_CONSTRAINT_CFM, 0.f, axis);
            }

            RagdollJointControl control;
            control.joint = joint.get();
            control.parent = static_cast<std::size_t>(def.mParent);
            control.child = i;
            control.baselineA = joint->getAFrame();
            control.baselineB = joint->getBFrame();
            control.baselineSpans = btVector3(btRadians(def.mSwing1), btRadians(def.mSwing2), btRadians(def.mTwist));
            control.enhancedA = control.baselineA;
            control.enhancedB = control.baselineB;
            control.enhancedSpans = control.baselineSpans;
            control.neutral = btQuaternion(0, 0, 0, 1);

            const HumanoidRole role = humanoidAnatomical ? partRoles[i] : HumanoidRole::None;
            const btVector3 childDistal = distalAxisOf(childWorld, jointPos);
            const btVector3 parentJointPos = Misc::Convert::toBullet(boneAt(parentDef).getTrans());
            const btVector3 parentDistal = distalAxisOf(parentWorld, parentJointPos);
            btScalar gradientBound = btScalar(13);

            auto setAnatomical = [&](btVector3 xLim, btVector3 xNeut, const btVector3& zHint,
                float s1Deg, float s2Deg, float twDeg, btScalar gBound, bool hinge) {
                xLim.normalize();
                xNeut.normalize();
                const btQuaternion qLim = makeJointQuat(xLim, zHint);
                // Build qNeut using qLim's already-orthonormalized Z axis so an extreme
                // bind/live axis (e.g. wide Minotaur horns) can never trigger a different
                // fallback Z branch and inject a spurious ~90 deg twist violation.
                const btVector3 zLim = btMatrix3x3(qLim).getColumn(2);
                const btQuaternion qNeut = makeJointQuat(xNeut, zLim);
                const btQuaternion qChild = hinge
                    ? makeJointQuat(childDistal, zLim)
                    : (shortestArcQuat(xLim, childDistal) * qLim).normalized();
                control.enhancedA = btTransform(parentWorld.getRotation().inverse() * qLim, control.baselineA.getOrigin());
                control.enhancedB = btTransform(childWorld.getRotation().inverse() * qChild, control.baselineB.getOrigin());
                control.neutral = qLim.inverse() * qNeut;
                control.neutral.normalize();
                control.enhancedSpans = btVector3(btRadians(s1Deg), btRadians(s2Deg), btRadians(twDeg));
                gradientBound = gBound;
            };

            if (role != HumanoidRole::None && role != HumanoidRole::Pelvis)
            {
                switch (role)
                {
                    case HumanoidRole::Spine:
                    {
                        const btVector3 xNeut = (torsoU + btScalar(0.09) * torsoF).normalized();
                        setAnatomical(torsoU, xNeut, torsoR, 25.f, 25.f, 15.f, btScalar(13), false);
                        break;
                    }
                    case HumanoidRole::Head:
                    {
                        // Ignore sideways PCA axes on horned/antlered skulls (e.g. Minotaur);
                        // only follow childDistal when it points genuinely upward/forward.
                        const btVector3 headLim = childDistal.dot(torsoU) > btScalar(0.35)
                            ? (btScalar(0.5) * torsoU + btScalar(0.5) * childDistal).normalized()
                            : torsoU;
                        const btMatrix3x3 limBasis(makeJointQuat(headLim, torsoR));
                        const btVector3 yLim = limBasis.getColumn(1);
                        const btScalar fwdSign = yLim.dot(torsoF) >= btScalar(0) ? btScalar(1) : btScalar(-1);
                        const btVector3 headNeut = (btCos(btRadians(12.f)) * headLim
                            + btSin(btRadians(12.f)) * fwdSign * yLim).normalized();
                        setAnatomical(headLim, headNeut, torsoR, 40.f, 40.f, 40.f, btScalar(12), false);
                        break;
                    }
                    case HumanoidRole::LUpperArm:
                    case HumanoidRole::RUpperArm:
                    {
                        const btScalar side = role == HumanoidRole::LUpperArm ? btScalar(-1) : btScalar(1);
                        const btVector3 xLim = (-btScalar(0.90) * torsoU + btScalar(0.22) * side * torsoR
                            + btScalar(0.32) * torsoF).normalized();
                        const btVector3 xNeut = (-btScalar(0.92) * torsoU + btScalar(0.18) * side * torsoR
                            + btScalar(0.28) * torsoF).normalized();
                        setAnatomical(xLim, xNeut, torsoF, 88.f, 88.f, 85.f, btScalar(13), false);
                        control.limbRoot = true;
                        break;
                    }
                    case HumanoidRole::LForearm:
                    case HumanoidRole::RForearm:
                    {
                        const btVector3 bend = parentDistal.cross(childDistal);
                        btVector3 zHinge;
                        if (bend.length() > btScalar(0.25)
                            && (bend.dot(torsoR) > btScalar(0) || parentDistal.dot(-torsoU) <= btScalar(0.35)))
                            zHinge = bend.normalized();
                        else
                        {
                            const btVector3 fallback = std::abs(parentDistal.dot(torsoR)) < btScalar(0.8) ? torsoR : torsoF;
                            zHinge = btMatrix3x3(makeJointQuat(parentDistal, fallback)).getColumn(2);
                        }
                        const btVector3 yFlex = zHinge.cross(parentDistal).normalized();
                        const btVector3 xLim = (btCos(btRadians(65.f)) * parentDistal + btSin(btRadians(65.f)) * yFlex).normalized();
                        const btVector3 xNeut = (btCos(btRadians(5.f)) * parentDistal + btSin(btRadians(5.f)) * yFlex).normalized();
                        setAnatomical(xLim, xNeut, zHinge, 70.f, 22.f, 22.f, btScalar(20), true);
                        break;
                    }
                    case HumanoidRole::LThigh:
                    case HumanoidRole::RThigh:
                    {
                        const btScalar side = role == HumanoidRole::LThigh ? btScalar(-1) : btScalar(1);
                        // Keep maximum forward hip flexion below 80 deg (< 90 deg) so legs on a
                        // supine corpse can never cross vertical and pin against the hip hard stop.
                        const btVector3 xLim = (-btScalar(0.97) * torsoU + btScalar(0.18) * side * torsoR
                            + btScalar(0.14) * torsoF).normalized();
                        const btVector3 xNeut = (-btScalar(0.97) * torsoU + btScalar(0.16) * side * torsoR
                            + btScalar(0.10) * torsoF).normalized();
                        setAnatomical(xLim, xNeut, torsoR, 68.f, 32.f, 25.f, btScalar(14), false);
                        control.limbRoot = true;
                        break;
                    }
                    case HumanoidRole::LCalf:
                    case HumanoidRole::RCalf:
                    {
                        const btVector3 bend = parentDistal.cross(childDistal);
                        btVector3 zHinge;
                        if (bend.length() > btScalar(0.25) && bend.dot(-torsoR) > btScalar(0))
                            zHinge = bend.normalized();
                        else
                            zHinge = btMatrix3x3(makeJointQuat(parentDistal, -torsoR)).getColumn(2);
                        const btVector3 yFlex = zHinge.cross(parentDistal).normalized();
                        // Relaxed bent knee neutral (~35 deg): bends naturally in flight and
                        // buckles standing legs instead of propping them straight.
                        const btVector3 xLim = (btCos(btRadians(65.f)) * parentDistal + btSin(btRadians(65.f)) * yFlex).normalized();
                        const btVector3 xNeut = (btCos(btRadians(35.f)) * parentDistal + btSin(btRadians(35.f)) * yFlex).normalized();
                        setAnatomical(xLim, xNeut, zHinge, 70.f, 12.f, 12.f, btScalar(20), true);
                        break;
                    }
                    case HumanoidRole::Pelvis:
                    case HumanoidRole::None:
                        break;
                }
            }
            else
            {
                // Universal bind-pose joint frame for ALL non-biped creatures (quadrupeds,
                // arthropods, flyers, swimmers, netches, centurions) and extra biped appendages
                // (tails, wings, ponytails): centers limits on the anatomical bind pose instead
                // of freezing mid-attack death frames!
                const btQuaternion parentBindQ = extractMatrixQuat(parentDef.mBindWorld);
                const btQuaternion childBindQ = extractMatrixQuat(def.mBindWorld);
                const btQuaternion parentLiveQ = extractMatrixQuat(boneAt(parentDef));
                const btQuaternion childLiveQ = extractMatrixQuat(boneAt(def));

                const btVector3 xBindModel = btMatrix3x3(childBindQ) * Misc::Convert::toBullet(def.mAxis);
                const btVector3 zBindModel = def.mHasBendAxis
                    ? (btMatrix3x3(parentBindQ) * Misc::Convert::toBullet(def.mBindBendAxisParent))
                    : btVector3(0, 0, 1);
                const btQuaternion qJointBind = makeJointQuat(xBindModel, zBindModel);

                const btQuaternion qJointInParentBone = parentBindQ.inverse() * qJointBind;
                const btQuaternion qJointInChildBone = childBindQ.inverse() * qJointBind;

                const btQuaternion qAWorld = (parentLiveQ * qJointInParentBone).normalized();
                const btQuaternion qBWorld = (childLiveQ * qJointInChildBone).normalized();

                // If a creature's animated pose sits far outside its static NIF bind pose
                // (e.g. unrolled Dwarven Sphere Centurion), widen spans minimally instead of
                // shifting the bind center so limbs start snap-free and still collapse flat.
                const btQuaternion qDiff = RagdollEnhancement::canonicalRotation(qAWorld.inverse() * qBWorld);
                const float diffDeg = std::isfinite(qDiff.getAngle()) ? static_cast<float>(btDegrees(qDiff.getAngle())) : 0.f;
                float effS1 = diffDeg > def.mSwing1 ? std::min(135.f, diffDeg + 4.f) : def.mSwing1;
                float effS2 = diffDeg > def.mSwing2 ? std::min(135.f, diffDeg + 4.f) : def.mSwing2;
                float effTw = diffDeg > def.mTwist ? std::min(120.f, diffDeg + 4.f) : def.mTwist;
                const std::string lowerBone = Misc::StringUtils::lowerCase(def.mBone);
                if (rig.mArchetype == CreatureArchetype::Quadruped && def.mHasBendAxis
                    && (lowerBone.find("thigh") != std::string::npos || lowerBone.find("upperarm") != std::string::npos
                        || lowerBone.find("shoulder") != std::string::npos
                        || lowerBone.find("hip") != std::string::npos))
                {
                    // A forward-bent animated hip may need extra flexion, but
                    // that must not also unlock lateral swing and axial twist.
                    // Fit the cone in the starting swing direction only.
                    const btVector3 direction = quatRotate(qDiff.inverse(), btVector3(1, 0, 0));
                    const btScalar sine = btSqrt(direction.y() * direction.y() + direction.z() * direction.z());
                    const btScalar angle = btAtan2(sine, direction.x()) + btRadians(btScalar(4));
                    const btScalar w1 = sine > SIMD_EPSILON ? direction.y() / sine : btScalar(0);
                    const btScalar w2 = sine > SIMD_EPSILON ? direction.z() / sine : btScalar(0);
                    const btScalar s1 = btRadians(def.mSwing1), s2 = btRadians(def.mSwing2);
                    btScalar lo = 0, hi = SIMD_PI * SIMD_PI;
                    for (int step = 0; step < 24; ++step)
                    {
                        const btScalar extra = (lo + hi) * btScalar(.5);
                        const btScalar inverseLimitSq
                            = w1 * w1 / (s1 * s1 + extra * w1 * w1) + w2 * w2 / (s2 * s2 + extra * w2 * w2);
                        if (inverseLimitSq * angle * angle > btScalar(1))
                            lo = extra;
                        else
                            hi = extra;
                    }
                    effS1 = std::min(135.f, float(btDegrees(btSqrt(s1 * s1 + hi * w1 * w1))));
                    effS2 = std::min(135.f, float(btDegrees(btSqrt(s2 * s2 + hi * w2 * w2))));
                    const float twistDeg
                        = float(btDegrees(btScalar(2) * btAtan2(btFabs(qDiff.x()), btFabs(qDiff.w()))));
                    effTw = std::max(def.mTwist, std::min(120.f, twistDeg + 4.f));
                }

                control.enhancedA = btTransform(parentWorld.getRotation().inverse() * qAWorld, control.baselineA.getOrigin());
                control.enhancedB = btTransform(childWorld.getRotation().inverse() * qBWorld, control.baselineB.getOrigin());
                control.neutral = btQuaternion(0, 0, 0, 1);
                control.enhancedSpans = btVector3(btRadians(effS1), btRadians(effS2), btRadians(effTw));
                gradientBound = def.mHasBendAxis ? btScalar(18) : btScalar(13);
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

            const btVector3 inertiaAxis = childWorld.getBasis().getColumn(2);
            const btScalar inertia = RagdollEnhancement::effectiveInertia(parent, child, inertiaAxis);
            const btScalar mass = btScalar(1) / child.getInvMass();
            const btScalar lever = btMax(btScalar(8), (child.getCenterOfMassPosition() - jointPos).length());
            const btScalar gravityTorque = mass * btScalar(627.2) * lever;
            // Proportional soft-stop & light natural joint viscosity so joints cushion real stops
            // without ever holding bulky convex-hull arms, legs, wings, or severed halves off the floor.
            control.soft = { btRadians(5), gravityTorque * btScalar(.25) / gradientBound, inertia * 8,
                gravityTorque * btScalar(.22), false };
            const btScalar frequency = btScalar(.35) * SIMD_2_PI;
            const bool armJoint = role == HumanoidRole::LUpperArm || role == HumanoidRole::RUpperArm
                || role == HumanoidRole::LForearm || role == HumanoidRole::RForearm;
            const bool elbowHinge = role == HumanoidRole::LForearm || role == HumanoidRole::RForearm;
            const btScalar springCap = elbowHinge ? btScalar(.03) : btScalar(0);
            const btScalar springK = springCap > 0 ? (inertia * frequency * frequency) : btScalar(0);
            const btScalar dampGain = (armJoint || role == HumanoidRole::None) ? btScalar(0.12) : btScalar(0.22);
            const btScalar dampCap = (armJoint || role == HumanoidRole::None) ? btScalar(.02) : btScalar(.035);
            control.tone = { springK, dampGain * inertia * frequency,
                gravityTorque * springCap, gravityTorque * dampCap };
            creatureControl->mLinks.push_back(control);
            mJoints.push_back(std::move(joint));
        }
        addJointFriction();
        addToWorld(skipSanitize);
        try { configureEnhancement(); }
        catch (...) { mTaskScheduler->removeRagdollBodies(mBodies, mConstraints, mJointFriction.get()); mRegistered = false; throw; }
        if (Settings::game().mRagdollEnhancement && kick.length2() > 0.f)
        {
            const std::size_t chestIdx = (humanoidAnatomical && idxSpine) ? *idxSpine : hitPart;
            const osg::Vec3f point = contact.value_or(
                Misc::Convert::toOsg(mParts[chestIdx]->mBody->getCenterOfMassPosition()));
            const std::size_t part = kickProfile == KickProfile::LowTrip
                ? std::numeric_limits<std::size_t>::max() : chestIdx;
            const osg::Vec3f impactImpulse = contact ? mImpulse : (kick * (totalMass * 0.45f));
            applyImpact(part, point, impactImpulse, 0, true);
        }
        mPartFragment.assign(mParts.size(), 0u);
        if (const auto head = findPartByCanonicalBone("Bip01 Head"))
        {
            mHeadPart = *head;
            mHasHeadPart = true;
        }
        recordInitialPose(bones);
    }

    void Ragdoll::makeBody(Part& part, const btTransform& bodyWorld, float mass, float thickness)
    {
        mTotalMass += mass;
        // Choose the activation shape before computing any off-centre impulse.
        auto* shape = Settings::game().mRagdollEnhancement && part.mEnhancedShape
            ? part.mEnhancedShape.get() : part.mShape.get();
        btVector3 inertia(0, 0, 0);
        shape->calculateLocalInertia(mass, inertia);
        btRigidBody::btRigidBodyConstructionInfo info(mass, nullptr, shape, inertia);
        info.m_friction = 0.8f;
        info.m_restitution = 0.05f;
        info.m_linearDamping = 0.15f;
        info.m_angularDamping = 0.7f;
        // In game units (~70 per meter), like the other simulated objects.
        info.m_linearSleepingThreshold = 4.f;
        info.m_angularSleepingThreshold = 1.f;
        auto body = std::make_unique<btRigidBody>(info);
        body->setWorldTransform(bodyWorld);
        body->setInterpolationWorldTransform(bodyWorld);
        if (thickness > 0)
        {
            body->setCcdMotionThreshold(thickness * 0.25f);
            body->setCcdSweptSphereRadius(thickness * 0.75f);
            // Round parts would roll away down any slope. Rolling resistance has to grow with the size (holding
            // still takes a torque of weight x radius), so this holds them on slopes up to about 30 degrees.
            body->setRollingFriction(thickness);
            body->setSpinningFriction(thickness * 0.3f);
        }
        body->setUserPointer(&part);
        part.setBody(std::move(body));
    }

    void Ragdoll::addToWorld(bool skipSanitize)
    {
        // The parts don't collide with each other: they overlap at the joints.
        for (size_t i = 0; i < mParts.size(); ++i)
            for (size_t j = i + 1; j < mParts.size(); ++j)
            {
                mParts[i]->mBody->setIgnoreCollisionCheck(mParts[j]->mBody, true);
                mParts[j]->mBody->setIgnoreCollisionCheck(mParts[i]->mBody, true);
            }
        for (const auto& part : mParts)
            mBodies.push_back(part->mBody);
        for (const auto& joint : mJoints)
            mConstraints.push_back(joint.get());
        std::optional<btVector3> safeAnchor;
        if (!skipSanitize && !mParts.empty())
        {
            const osg::Vec3f actorPos = mParts.front()->getPtr().getRefData().getPosition().asVec3();
            const btVector3 rootOrigin = mParts.front()->mBody->getWorldTransform().getOrigin();
            const btScalar anchorZ = btClamped(rootOrigin.z(), btScalar(actorPos.z() + 20.f), btScalar(actorPos.z() + 100.f));
            safeAnchor = btVector3(actorPos.x(), actorPos.y(), anchorZ);
        }
        mTaskScheduler->addRagdollBodies(mBodies, mConstraints, mJointFriction.get(), safeAnchor);
        mRegistered = true;
    }

    void Ragdoll::addJoint(size_t parentIndex, size_t childIndex, const osg::Vec3f& position, float swing1,
        float swing2, float twist)
    {
        // Twisting around the child part's own length.
        btRigidBody& parent = *mParts[parentIndex]->mBody;
        btRigidBody& child = *mParts[childIndex]->mBody;
        const btTransform& childWorld = child.getWorldTransform();
        btVector3 childAxis = childWorld.getBasis() * btVector3(0, 1, 0);
        const btTransform jointWorld(
            shortestArcQuat(btVector3(1, 0, 0), childAxis), Misc::Convert::toBullet(position));
        auto joint = std::make_unique<RagdollEnhancement::ConeTwist>(
            parent, child, parent.getWorldTransform().inverse() * jointWorld, childWorld.inverse() * jointWorld);
        // Firm limits (little give, quickly corrected), so joints don't stretch.
        joint->setLimit(btRadians(swing1), btRadians(swing2), btRadians(twist), 0.9f, 0.6f, 1.f);
        // The scheduler raises a shared contact/joint budget for hard impacts.
        // A joint-only override would keep solving after support contacts stop,
        // reintroducing floor jitter and defeating the adaptive settling budget.
        for (int axis = 0; axis < 3; ++axis)
        {
            joint->setParam(BT_CONSTRAINT_ERP, 0.9f, axis);
            joint->setParam(BT_CONSTRAINT_CFM, 0.f, axis);
        }
        RagdollJointControl control;
        control.joint = joint.get(); control.parent = parentIndex; control.child = childIndex;
        control.limbRoot = (childIndex == 3 || childIndex == 5 || childIndex == 7 || childIndex == 9);
        control.baselineA = joint->getAFrame(); control.baselineB = joint->getBFrame();
        control.baselineSpans = btVector3(btRadians(swing1), btRadians(swing2), btRadians(twist));
        control.enhancedSpans = control.baselineSpans;
        if (childIndex == 3 || childIndex == 5) control.enhancedSpans.setY(btRadians(55));
        const RagdollNeutralProfile pose;
        const btQuaternion neutralParent = pose.neutral[parentIndex] * mBoneInBody[parentIndex].inverse();
        control.enhancedA = btTransform(neutralParent.inverse() * pose.limitCenter[childIndex],
            control.baselineA.getOrigin());
        control.enhancedB = btTransform(mBoneInBody[childIndex], control.baselineB.getOrigin());
        control.neutral = pose.limitCenter[childIndex].inverse() * pose.neutral[childIndex];
        const btVector3 axis = child.getWorldTransform().getBasis().getColumn(2);
        const btScalar inertia = RagdollEnhancement::effectiveInertia(parent, child, axis);
        const btScalar mass = 1 / child.getInvMass();
        const btScalar lever = btMax(btScalar(8), (child.getCenterOfMassPosition()
            - Misc::Convert::toBullet(position)).length());
        const btScalar gravityTorque = mass * btScalar(627.2) * lever;
        // Near-critical boundary damping, still smoothly gated by penetration
        // and independently capped. A 12*I setting stored too much rebound.
        // Bounds for the SUM of cone/twist potential world gradients and guard.
        // Update these with profile spans, soft width or guard changes; the fixed
        // normalization preserves a conservative potential and caps |spring| at .5*mgL.
        constexpr btScalar gradientBounds[] = { 0, 13, 12, 13, 20, 13, 20, 14, 20, 14, 20 };
        control.soft = { btRadians(12), gravityTorque * btScalar(.5) / gradientBounds[childIndex], inertia * 60,
            gravityTorque, false };
        const btScalar frequency = btScalar(.55) * SIMD_2_PI;
        control.tone = { inertia * frequency * frequency, 4 * inertia * frequency,
            gravityTorque * btScalar(.06), gravityTorque * btScalar(.30) };
        static_cast<JointFriction*>(mJointFriction.get())->mLinks.push_back(control);
        mJoints.push_back(std::move(joint));
    }

    void Ragdoll::addJointFriction()
    {
        auto* friction = static_cast<JointFriction*>(mJointFriction.get());
        friction->mBodies = mBodies;
        // mBodies is populated on registration; parts are already available here.
        for (const auto& part : mParts)
        {
            friction->mBodies.push_back(part->mBody);
            friction->mWaterBodies.emplace_back(part->mBody, part->mRelativeDensity);
        }
        for (std::size_t i = 0; i < mParts.size(); ++i)
            if (const auto& part = mParts[i]; part->mEnhancedShape)
            {
                RagdollShapeControl shape;
                shape.body = part->mBody;
                shape.part = i;
                shape.kind = i == 8 || i == 10 ? RagdollShapeControl::Kind::Foot : RagdollShapeControl::Kind::Hand;
                shape.baseline = part->mShape.get();
                shape.enhanced = part->mEnhancedShape.get();
                shape.mass = 1 / part->mBody->getInvMass();
                shape.baseline->calculateLocalInertia(shape.mass, shape.baselineInertia);
                shape.enhanced->calculateLocalInertia(shape.mass, shape.enhancedInertia);
                shape.surfaceVertices = part->mExtremityVertices;
                shape.hullVertices = static_cast<btConvexHullShape*>(shape.enhanced)->getNumPoints();
                friction->mShapes.push_back(std::move(shape));
            }
        for (const auto& joint : mJoints)
            friction->mPairs.emplace_back(&joint->getRigidBodyA(), &joint->getRigidBodyB());
    }

    Ragdoll::~Ragdoll()
    {
        if (mRegistered)
            mTaskScheduler->removeRagdollBodies(mBodies, mConstraints, mJointFriction.get());
    }

    bool Ragdoll::detachHead(const osg::Vec3f& cutVelocity, const osg::Vec3f& headAngularImpulse, bool corpseCut)
    {
        if (mTorsoDetached) return false;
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
        btRigidBody* head = mParts[mHeadPart]->mBody;
        btRigidBody* parent = mParts[parentIdx]->mBody;
        const auto found = std::find_if(mJoints.begin(), mJoints.end(), [head, parent](const auto& joint) {
            return (&joint->getRigidBodyA() == parent && &joint->getRigidBodyB() == head)
                || (&joint->getRigidBodyB() == parent && &joint->getRigidBodyA() == head);
        });
        if (found == mJoints.end())
            return false;
        btTypedConstraint* removed = found->get();
        std::vector<bool> headMask(mParts.size(), false);
        std::vector<unsigned> partFragments = mPartFragment;
        partFragments.resize(mParts.size(), 0u);
        for (std::size_t i = 0; i < mParts.size(); ++i)
            if (isDescendantOf(i, mHeadPart))
            {
                headMask[i] = true;
                partFragments[i] = 6u;
            }
        auto friction = std::make_unique<JointFriction>();
        for (const auto& joint : mJoints)
            if (joint.get() != removed)
                friction->mPairs.emplace_back(&joint->getRigidBodyA(), &joint->getRigidBodyB());
        friction->mDetachedHead = head;
        friction->mSeveredLimbsMask = mSeveredLimbsMask;
        friction->mPartFragment = partFragments;
        if (!mSeveredLimbsMask)
            for (std::size_t a = 0; a < mBodies.size(); ++a)
                if (headMask[a])
                    for (std::size_t b = 0; b < mBodies.size(); ++b)
                        if (!headMask[b])
                            friction->mHeadCollisionPending.emplace_back(mBodies[a], mBodies[b]);

        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        // Scale creature cut launch velocity by mass-based momentum (mKickScale) so heavy
        // creatures (Minotaur, Daedroth, Giant) crash down with realistic weight instead of
        // flying across the room at light-human NPC velocity.
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const auto snapshot = mTaskScheduler->detachRagdollConstraint(
            removed, mJointFriction.get(), friction.get(), head, mBodies, headMask, partFragments,
            Misc::Convert::toBullet(effectiveCutVelocity), Misc::Convert::toBullet(headAngularImpulse), corpseCut);
        mConstraints.erase(std::remove(mConstraints.begin(), mConstraints.end(), removed), mConstraints.end());
        mJoints.erase(found);
        mJointFriction = std::move(friction);
        mPartFragment = std::move(partFragments);
        mHeadDetached = true;
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        configureEnhancement();

        const auto renderMatrix = [&](const btTransform& body) {
            return mParts[mHeadPart]->mRenderFromBody
                * osg::Matrixf::rotate(Misc::Convert::toOsg(body.getRotation()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(body.getOrigin()));
        };
        const osg::Matrixf before = renderMatrix(snapshot.before);
        const osg::Matrixf after = renderMatrix(snapshot.after);
        for (int i = 0; i < 16; ++i)
            mHeadDetachTransformError = std::max(mHeadDetachTransformError, std::abs(before.ptr()[i] - after.ptr()[i]));
        mHeadDetachLinearVelocityError = (snapshot.linearAfter
            - (snapshot.launched ? snapshot.requestedVelocity + btVector3(0, 0, Misc::BrutalHeadSeparationSpeed) : snapshot.linearBefore)).length();
        mHeadDetachAngularVelocityError = (snapshot.angularAfter - snapshot.headAngularExpected).length();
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
            osg::Vec3f(retainedBefore.mass, (retainedAfter.linear - retainedBefore.linear).length(),
                (retainedAfter.angular - retainedBefore.angular).length()),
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
        const auto pelvisIdx = findPartByCanonicalBone("Bip01 Pelvis");
        const auto torsoIdx = findPartByCanonicalBone("Bip01 Spine1");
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
            const auto relative = actorFrame->inverse() * world;
            const auto position = relative.getOrigin();
            auto rotation = relative.getRotation();
            if (!validBisectionAnchor(position, rotation)) return {};
            rotation.normalize();
            for (btScalar value : { position.x(), position.y(), position.z(),
                     rotation.x(), rotation.y(), rotation.z(), rotation.w() })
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
        if (mHeadDetached || mSeveredLimbsMask || !mRegistered) return false;
        const auto pelvisIdx = findPartByCanonicalBone("Bip01 Pelvis");
        const auto torsoIdx = findPartByCanonicalBone("Bip01 Spine1");
        if (!pelvisIdx || !torsoIdx) return false;
        const int parentIdx = mParts[*torsoIdx]->mParent;
        if (parentIdx < 0 || static_cast<std::size_t>(parentIdx) >= mParts.size()) return false;
        auto* parentBody = mBodies[parentIdx];
        auto* torso = mBodies[*torsoIdx];
        const auto found = std::find_if(mJoints.begin(), mJoints.end(), [&](const auto& joint) {
            return (&joint->getRigidBodyA() == parentBody && &joint->getRigidBodyB() == torso)
                || (&joint->getRigidBodyB() == parentBody && &joint->getRigidBodyA() == torso);
        });
        if (found == mJoints.end()) return false;
        std::vector<bool> upperMask(mParts.size(), false);
        std::vector<unsigned> partFragments(mParts.size(), 0u);
        for (std::size_t i = 0; i < mParts.size(); ++i)
            if (isDescendantOf(i, *torsoIdx))
            {
                upperMask[i] = true;
                partFragments[i] = 5u;
            }
        std::optional<std::array<btTransform, 2>> desiredAnchors;
        if (!savedPose.empty())
            if (const auto actorFrame = bisectionActorFrame(getPtr()))
                desiredAnchors = readBisectionPose(savedPose, *actorFrame);
        mTorsoPosePayloadRejected = !savedPose.empty() && !desiredAnchors;
        auto* removed = found->get();
        auto friction = std::make_unique<JointFriction>();
        friction->mTorsoDetached = true;
        friction->mPartFragment = partFragments;
        for (const auto& joint : mJoints)
            if (joint.get() != removed)
                friction->mPairs.emplace_back(&joint->getRigidBodyA(), &joint->getRigidBodyB());
        // A nonempty payload denotes restoration, including a rejected payload
        // from an older/corrupt save. It must never replay a fresh cut launch.
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const osg::Vec3f effectiveSeparation = mCreature ? upperSeparation * (mKickScale * 0.70f) : upperSeparation;
        const auto snapshot = mTaskScheduler->detachRagdollTorso(removed, mJointFriction.get(),
            friction.get(), mBodies, *pelvisIdx, *torsoIdx, upperMask,
            savedPose.empty() ? Misc::Convert::toBullet(effectiveCutVelocity) : btVector3(0, 0, 0),
            savedPose.empty() ? Misc::Convert::toBullet(effectiveSeparation) : btVector3(0, 0, 0),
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
        mJointFriction = std::move(friction);
        mPartFragment = std::move(partFragments);
        mTorsoDetached = true;
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        if (!savedPose.empty())
            mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        return true;
    }

    bool Ragdoll::detachLimbs(unsigned mask, const osg::Vec3f& cutVelocity, const std::string& savedPose)
    {
        if (!LimbSevering::validMask(mask)) return false;
        if ((mask & mSeveredLimbsMask) != mSeveredLimbsMask) return false;
        const unsigned newMask = mask & ~mSeveredLimbsMask;
        if (!newMask) return true;
        if (mTorsoDetached || !mRegistered || mBodies.empty()
            || mBodies.size() > LimbSevering::MaxParts)
            return false;
        for (int axis = 0; axis < 3; ++axis)
            if (!std::isfinite(cutVelocity[axis])) return false;
        std::vector<btTypedConstraint*> removed;
        std::vector<unsigned> partFragments = mPartFragment;
        partFragments.resize(mParts.size(), 0u);
        for (std::size_t bit = 0; bit < LimbSevering::RootBones.size(); ++bit)
        {
            if (!(newMask & (1u << bit))) continue;
            const auto rootIdx = findPartByCanonicalBone(LimbSevering::RootBones[bit]);
            if (!rootIdx) return false;
            const int parentIdx = mParts[*rootIdx]->mParent;
            if (parentIdx < 0 || static_cast<std::size_t>(parentIdx) >= mParts.size()) return false;
            auto* child = mBodies[*rootIdx];
            auto* parent = mBodies[parentIdx];
            const auto found = std::find_if(mJoints.begin(), mJoints.end(), [&](const auto& joint) {
                return (&joint->getRigidBodyA() == parent && &joint->getRigidBodyB() == child)
                    || (&joint->getRigidBodyB() == parent && &joint->getRigidBodyA() == child);
            });
            if (found == mJoints.end()) return false;
            removed.push_back(found->get());
            for (std::size_t i = 0; i < mParts.size(); ++i)
                if (isDescendantOf(i, *rootIdx))
                    partFragments[i] = static_cast<unsigned>(bit + 1);
        }
        auto friction = std::make_unique<JointFriction>();
        if (mHeadDetached && mHasHeadPart && mHeadPart < mBodies.size())
            friction->mDetachedHead = mBodies[mHeadPart];
        friction->mSeveredLimbsMask = mask;
        friction->mPartFragment = partFragments;
        friction->mRemovedConstraints = removed;
        for (const auto& joint : mJoints)
            if (std::find(removed.begin(), removed.end(), joint.get()) == removed.end())
                friction->mPairs.emplace_back(&joint->getRigidBodyA(), &joint->getRigidBodyB());
        std::optional<std::vector<btTransform>> desiredPose;
        if (!savedPose.empty())
            if (const auto frame = bisectionActorFrame(getPtr()))
                desiredPose = LimbSevering::decodePose(savedPose, mask, mBodies.size(), *frame);
        mLimbPosePayloadRejected = !savedPose.empty() && !desiredPose;
        mTaskScheduler->cancelSuperKick(mSuperKickToken);
        const osg::Vec3f effectiveCutVelocity = mCreature ? cutVelocity * (mKickScale * 0.80f) : cutVelocity;
        const auto snapshot = mTaskScheduler->detachRagdollLimbs(removed, mJointFriction.get(), friction.get(),
            mBodies, partFragments, savedPose.empty() ? Misc::Convert::toBullet(effectiveCutVelocity) : btVector3(0, 0, 0),
            desiredPose, newMask);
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
        mJointFriction = std::move(friction);
        mPartFragment = std::move(partFragments);
        mSeveredLimbsMask = mask;
        mAppliedConfig.reset();
        mLastRenderedTransforms.clear();
        mLastPublishedTransforms.clear();
        if (!savedPose.empty())
            mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        return true;
    }

    std::string Ragdoll::getLimbSeveringPoseData() const
    {
        if (!mSeveredLimbsMask || !mRegistered || mBodies.empty() || mBodies.size() > LimbSevering::MaxParts) return {};
        const auto frame = bisectionActorFrame(getPtr());
        if (!frame) return {};
        // Body and every fragment are read under one completed-step lock. The
        // stable actor frame avoids turning a saved floor gap vertical on reload.
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        return LimbSevering::encodePose(mSeveredLimbsMask, transforms, *frame);
    }

    std::string_view Ragdoll::classifyCorpseHitZone(std::size_t part, const osg::Vec3f& hitPoint) const
    {
        if (part >= mParts.size() || fragmentIndex(part) != 0u)
            return {};
        if (mHasHeadPart && isDescendantOf(part, mHeadPart))
            return "head";
        if (const auto lArm = findPartByCanonicalBone("Bip01 L UpperArm"); lArm && isDescendantOf(part, *lArm))
            return "leftArm";
        if (const auto rArm = findPartByCanonicalBone("Bip01 R UpperArm"); rArm && isDescendantOf(part, *rArm))
            return "rightArm";
        if (const auto lLeg = findPartByCanonicalBone("Bip01 L Thigh"); lLeg && isDescendantOf(part, *lLeg))
            return "leftLeg";
        if (const auto lCalf = findPartByCanonicalBone("Bip01 L Calf"); lCalf && isDescendantOf(part, *lCalf))
            return "leftLeg";
        if (const auto rLeg = findPartByCanonicalBone("Bip01 R Thigh"); rLeg && isDescendantOf(part, *rLeg))
            return "rightLeg";
        if (const auto rCalf = findPartByCanonicalBone("Bip01 R Calf"); rCalf && isDescendantOf(part, *rCalf))
            return "rightLeg";
        const auto pelvis = findPartByCanonicalBone("Bip01 Pelvis");
        const auto spine = findPartByCanonicalBone("Bip01 Spine1");
        if ((pelvis && part == *pelvis) || (spine && part == *spine))
        {
            // A downward chop/slash aimed at the neck base can hit the top of the spine hull.
            if (mHasHeadPart && !mHeadDetached && spine && part == *spine && mHeadPart < mLastTransforms.size()
                && *spine < mLastTransforms.size())
            {
                const osg::Vec3f headPos = Misc::Convert::toOsg(mLastTransforms[mHeadPart].getOrigin());
                const osg::Vec3f spinePos = Misc::Convert::toOsg(mLastTransforms[*spine].getOrigin());
                if ((hitPoint - headPos).length2() < (hitPoint - spinePos).length2())
                    return "head";
            }
            return "waist";
        }
        return {};
    }

    void Ragdoll::sleep()
    {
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
                * osg::Matrixf::rotate(Misc::Convert::toOsg(body.getRotation()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(body.getOrigin()))).getTrans();
        }
        if (mHasHeadPart && mLinearVelocities.size() > mHeadPart)
            linear = Misc::Convert::toOsg(mLinearVelocities[mHeadPart]);
        if (mHasHeadPart && mAngularVelocities.size() > mHeadPart)
            angular = Misc::Convert::toOsg(mAngularVelocities[mHeadPart]);
        const auto* friction = static_cast<const JointFriction*>(mJointFriction.get());
        std::vector<osg::Vec3f> state{ osg::Vec3f(mHeadDetached, mJoints.size(),
                     friction ? friction->mHeadCollisionPairsEnabled.load(std::memory_order_relaxed) : 0),
            osg::Vec3f(mHeadDetachTransformError, mHeadDetachLinearVelocityError, mHeadDetachAngularVelocityError),
            position, linear, angular, mHeadDetachLinearVelocity, mHeadDetachAngularVelocity };
        state.insert(state.end(), mHeadDetachRetainedState.begin(), mHeadDetachRetainedState.end());
        state.insert(state.end(), mHeadDetachAppliedState.begin(), mHeadDetachAppliedState.end());
        state.insert(state.end(), mHeadDetachPartVelocities.begin(), mHeadDetachPartVelocities.end());
        return state;
    }

    std::vector<std::pair<std::string, osg::Matrixf>> Ragdoll::getBonePoses(
        std::optional<float> interpolation, bool onlyChanged) const
    {
        // One lock spans the entire articulated body, so joints cannot mix physics steps.
        std::vector<btTransform> rendered;
        mLastTransforms = mTaskScheduler->readRigidBodyTransforms(
            mBodies, &mLinearVelocities, &mAngularVelocities, &rendered, interpolation);
        mMaxSpeed = mMaxAngularSpeed = 0.f;
        for (size_t i=0; i<mBodies.size(); ++i)
        {
            mMaxSpeed = std::max(mMaxSpeed, float(mLinearVelocities[i].length()));
            mMaxAngularSpeed = std::max(mMaxAngularSpeed, float(mAngularVelocities[i].length()));
        }
        // Sleeping bodies retain their evaluated matrices. Avoid dirtying every
        // bone and its bounds merely because another render frame has elapsed.
        // Cache-only diagnostics/constructor reads must not consume a pose before
        // moveNpcRagdolls publishes it to the live skeleton.
        const bool publish = !onlyChanged || rendered != mLastPublishedTransforms;
        if (onlyChanged && publish)
            mLastPublishedTransforms = rendered;
        if (rendered == mLastRenderedTransforms)
            return publish ? mLastPoses : std::vector<std::pair<std::string, osg::Matrixf>>();
        mLastRenderedTransforms = std::move(rendered);
        mLastPoses.clear();
        mLastPoses.reserve(mParts.size());
        for (size_t i = 0; i < mParts.size(); ++i)
        {
            const auto& part = mParts[i];
            const auto& body=mLastRenderedTransforms[i];
            mLastPoses.emplace_back(part->mBone,part->mRenderFromBody
                *osg::Matrixf::rotate(Misc::Convert::toOsg(body.getRotation()))
                *osg::Matrixf::translate(Misc::Convert::toOsg(body.getOrigin())));
        }
        return mLastPoses;
    }

    namespace
    {
        float partSupportBottomZ(const btRigidBody* body, const btTransform& transform)
        {
            const auto* shape = body->getCollisionShape();
            if (shape->isConvex())
            {
                const btVector3 localDown = transform.getBasis().transpose() * btVector3(0, 0, -1);
                const btVector3 support
                    = transform * static_cast<const btConvexShape*>(shape)->localGetSupportingVertex(localDown);
                return float(support.z());
            }
            if (shape->isCompound())
            {
                const auto* comp = static_cast<const btCompoundShape*>(shape);
                float minZ = std::numeric_limits<float>::max();
                for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                {
                    const auto* child = comp->getChildShape(ci);
                    if (!child || !child->isConvex())
                        continue;
                    const btTransform childTr = transform * comp->getChildTransform(ci);
                    const btVector3 localDown = childTr.getBasis().transpose() * btVector3(0, 0, -1);
                    const btVector3 support
                        = childTr * static_cast<const btConvexShape*>(child)->localGetSupportingVertex(localDown);
                    minZ = std::min(minZ, float(support.z()));
                }
                if (minZ < std::numeric_limits<float>::max())
                    return minZ;
            }
            btVector3 lo, hi;
            shape->getAabb(transform, lo, hi);
            return float(lo.z());
        }
    }

    float Ragdoll::bottom() const
    {
        float z = std::numeric_limits<float>::max();
        for (size_t i = 0; i < mParts.size(); ++i)
            z = std::min(z, partSupportBottomZ(mParts[i]->mBody, mLastTransforms[i]));
        return z;
    }

    float Ragdoll::retainedBottom() const
    {
        float z = std::numeric_limits<float>::max();
        for (size_t i = 0; i < mParts.size(); ++i)
        {
            // Any detached head, upper torso or limb can fall to a different floor.
            // It must not drag the remaining corpse's persisted scene reference down with it.
            if (fragmentIndex(i) != 0)
                continue;
            z = std::min(z, partSupportBottomZ(mParts[i]->mBody, mLastTransforms[i]));
        }
        return z;
    }

    float Ragdoll::findKickPart(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach,
        float minimumDot, std::size_t& part, osg::Vec3f& point) const
    {
        float best = -1.f;
        // Render interpolation intentionally trails physics. Target the latest
        // completed physical pose, then measure reach to its collision surface.
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies);
        const btVector3 from = Misc::Convert::toBullet(origin);
        for (std::size_t i = 0; i < mParts.size() && i < transforms.size(); ++i)
        {
            const osg::Vec3f offset = Misc::Convert::toOsg(transforms[i].getOrigin()) - origin;
            osg::Vec3f flat(offset.x(), offset.y(), 0.f);
            if (flat.normalize() < 1e-3f || flat * forward < minimumDot) continue;
            btTransform source = btTransform::getIdentity();
            source.setOrigin(from);
            auto contact = mTaskScheduler->getHitPoint(source, mParts[i]->mBody);
            if (!contact && mCreature)
            {
                // The player can walk into a corpse. A boot starting inside a big creature's
                // shape finds no surface to cross, yet it plainly touches that part.
                const btCollisionShape* shape = mParts[i]->mShape.get();
                if (shape->getShapeType() == CAPSULE_SHAPE_PROXYTYPE)
                {
                    const auto* capsule = static_cast<const btCapsuleShape*>(shape);
                    const btVector3 local = transforms[i].invXform(from);
                    const btScalar along = btClamped(local.y(), -capsule->getHalfHeight(), capsule->getHalfHeight());
                    if ((local - btVector3(0, along, 0)).length() <= capsule->getRadius())
                        contact = from;
                }
                else
                {
                    btVector3 lo, hi;
                    shape->getAabb(transforms[i], lo, hi);
                    if (from.x() >= lo.x() && from.x() <= hi.x() && from.y() >= lo.y() && from.y() <= hi.y()
                        && from.z() >= lo.z() && from.z() <= hi.z())
                        contact = from;
                }
            }
            if (!contact) continue;
            const float distance = (*contact - from).length();
            if (distance > reach || (best >= 0.f && distance >= best)) continue;
            // Ragdolls are dynamic bodies; only solid world geometry blocks the
            // boot-to-surface ray. A reachable corpse behind a wall is not a hit.
            btCollisionWorld::ClosestRayResultCallback obstruction(from, *contact);
            obstruction.m_collisionFilterGroup = CollisionType_Actor;
            obstruction.m_collisionFilterMask = CollisionType_World | CollisionType_Door | CollisionType_HeightMap;
            mTaskScheduler->rayTest(from, *contact, obstruction);
            if (obstruction.hasHit() && obstruction.m_closestHitFraction < btScalar(.999)) continue;
            best = distance;
            part = i;
            point = Misc::Convert::toOsg(*contact);
        }
        return best;
    }

    bool Ragdoll::isDetachedHeadPart(std::size_t part) const
    {
        return mHeadDetached && fragmentIndex(part) == 6;
    }

    unsigned Ragdoll::fragmentIndex(std::size_t part) const
    {
        return part < mPartFragment.size() ? mPartFragment[part] : 0u;
    }

    unsigned Ragdoll::detachedFragment(const btCollisionObject* body) const
    {
        const auto found = std::find(mBodies.begin(), mBodies.end(), body);
        if (found == mBodies.end())
            return 0;
        const auto part = static_cast<std::size_t>(std::distance(mBodies.begin(), found));
        const unsigned frag = fragmentIndex(part);
        if (frag >= 1 && frag <= 4)
            return 1u << (frag - 1);
        return frag == 6 ? HeadFragment : 0;
    }

    std::vector<btRigidBody*> Ragdoll::detachedBodies(unsigned fragment) const
    {
        std::vector<btRigidBody*> bodies;
        if (fragment)
            for (auto* body : mBodies)
                if (detachedFragment(body) == fragment)
                    bodies.push_back(body);
        return bodies;
    }

    std::vector<btTypedConstraint*> Ragdoll::detachedJoints(unsigned fragment) const
    {
        std::vector<btTypedConstraint*> result;
        if (fragment)
            for (auto* joint : mConstraints)
                if (detachedFragment(&joint->getRigidBodyA()) == fragment
                    && detachedFragment(&joint->getRigidBodyB()) == fragment)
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
            const auto part = std::distance(mBodies.begin(), std::find(mBodies.begin(), mBodies.end(), bodies[i]));
            const auto& pose = transforms[i];
            if (static_cast<std::size_t>(part) < mLastTransforms.size())
                mLastTransforms[part] = pose;
            poses.emplace_back(mParts[part]->mBone, mParts[part]->mRenderFromBody
                * osg::Matrixf::rotate(Misc::Convert::toOsg(pose.getRotation()))
                * osg::Matrixf::translate(Misc::Convert::toOsg(pose.getOrigin())));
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
            if (mPartFragment[i] == 0u)
                continue;
            const float distSq = (Misc::Convert::toOsg(mLastTransforms[i].getOrigin()) - from).length2();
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
            const float distSq = (Misc::Convert::toOsg(mLastTransforms[i].getOrigin()) - from).length2();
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
        if (!fragment)
            return false;
        if (!mCreature)
            return true;
        const auto bodies = detachedBodies(fragment);
        if (bodies.empty())
            return false;
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(bodies);
        if (transforms.size() != bodies.size())
            return false;
        const btTransform rootInverse = transforms.front().inverse();
        btVector3 lower(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT), upper = -lower;
        float mass = 0.f;
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const btScalar invMass = bodies[i]->getInvMass();
            if (invMass <= 0)
                return false;
            mass += float(btScalar(1) / invMass);
            btVector3 lo, hi;
            bodies[i]->getCollisionShape()->getAabb(rootInverse * transforms[i], lo, hi);
            lower.setMin(lo);
            upper.setMax(hi);
        }
        const btVector3 ext = upper - lower;
        const float maxExtent = float(btMax(ext.x(), btMax(ext.y(), ext.z())));
        const float radius = float(ext.length() * btScalar(0.5));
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
        auto* control = static_cast<JointFriction*>(mJointFriction.get());
        if (!mTaskScheduler->applyRagdollKick(mJointFriction.get(), part, Misc::Convert::toBullet(point),
                Misc::Convert::toBullet(velocity * mKickScale), (std::uint64_t(1) << 63) | ++control->mSerial)) return false;
        ++mKickCount;
        return true;
    }

    bool Ragdoll::applyCorpseImpulse(std::size_t part, const osg::Vec3f& point,
        const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee)
    {
        if (!mRegistered || part >= mParts.size()) return false;
        return mTaskScheduler->applyRagdollCorpseImpulse(mJointFriction.get(), part,
            Misc::Convert::toBullet(point), Misc::Convert::toBullet(localDeltaV * mKickScale),
            Misc::Convert::toBullet(carryDeltaV * mKickScale), isMelee);
    }

    bool Ragdoll::applyCorpseImpulseAtPoint(const osg::Vec3f& point,
        const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee,
        unsigned ignoredFragmentMask)
    {
        if (!mRegistered || mParts.empty()) return false;
        return mTaskScheduler->applyRagdollCorpseImpulseAtPoint(mJointFriction.get(),
            Misc::Convert::toBullet(point), Misc::Convert::toBullet(localDeltaV * mKickScale),
            Misc::Convert::toBullet(carryDeltaV * mKickScale), isMelee, ignoredFragmentMask);
    }

    bool Ragdoll::applyGroundFinisherImpulse(const osg::Vec3f& point, float strength, bool pullOut)
    {
        if (!mRegistered || mParts.empty()) return false;
        return mTaskScheduler->applyRagdollGroundFinisherImpulse(mJointFriction.get(),
            Misc::Convert::toBullet(point), btScalar(strength * mKickScale), pullOut);
    }

    bool Ragdoll::startSuperKick(std::uint64_t token, std::uint64_t kickId, const osg::Vec3f& velocity,
        const btCollisionObject* attacker)
    {
        if (!mRegistered || mHeadDetached || mTorsoDetached || mSeveredLimbsMask
            || (!mCreature && mBodies.size() != 11)) return false;
        mTaskScheduler->startSuperKick(token, kickId, mBodies, velocity * mKickScale, attacker);
        mSuperKickToken = token;
        if (Settings::game().mRagdollEnhancement && velocity.length2() > 0.f && !mParts.empty())
        {
            // startSuperKick overwrote per-part velocities cleanly; re-apply the bounded
            // inertial limb-lag torques so shoulders & hips snap back into the flight pose.
            const float totalMass = mTotalMass;
            const std::size_t chestIdx = findPartByCanonicalBone("Bip01 Spine1").value_or(mParts.size() > 1 ? 1 : 0);
            const osg::Vec3f point = Misc::Convert::toOsg(
                mTaskScheduler->readRigidBodyTransforms({ mBodies[chestIdx] }).front().getOrigin());
            applyImpact(chestIdx, point, (velocity * mKickScale) * totalMass, 0, true);
        }
        getBonePoses(1.f);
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
        config.selfCollision = game.mRagdollSelfCollision && (!mCreature || mHumanoidEnhancement || mCreatureSelfCollision);
        config.softStrength = game.mRagdollSoftStrength; config.toneStrength = game.mRagdollToneStrength;
        config.impactStrength = game.mRagdollImpactStrength;
        config.waterEnabled = mWaterEnabled;
        config.waterHeight = mWaterHeight;
        if (!std::isfinite(config.softStrength) || !std::isfinite(config.toneStrength)
            || !std::isfinite(config.impactStrength))
            throw std::runtime_error("Non-finite ragdoll profile strength");
        if (mAppliedConfig && *mAppliedConfig == config)
            return;
        mTaskScheduler->configureRagdoll(mJointFriction.get(), config);
        mAppliedConfig = config;
    }

    std::map<std::string, double> Ragdoll::getEnhancementState() const
    {
        auto state = mTaskScheduler->readRagdollControl(mJointFriction.get(), mBodies);
        state["limbsMask"] = mSeveredLimbsMask;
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
            btScalar distance = BT_LARGE_FLOAT;
            for (std::size_t i = 0; i < transforms.size(); ++i)
            {
                const auto delta = transforms[i].getOrigin() - Misc::Convert::toBullet(point);
                if (delta.length2() < distance) { distance = delta.length2(); part = i; }
            }
        }
        if (!id)
            id = (std::uint64_t(1) << 62) | ++static_cast<JointFriction*>(mJointFriction.get())->mSerial;
        if (mCreature)
        {
            if (part >= mParts.size()) return false;
            if (!Settings::game().mRagdollEnhancement)
            {
                if (alreadyApplied) return false;
                const btScalar mass = mTotalMass;
                if (!std::isfinite(mass) || mass <= 0) return false;
                const bool applied = mTaskScheduler->applyRagdollKick(mJointFriction.get(), part,
                    Misc::Convert::toBullet(point), Misc::Convert::toBullet(impulse) / mass, id);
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
                const btScalar mass = mTotalMass;
                if (!std::isfinite(mass) || mass <= 0) return false;
                const float lightScale = std::clamp(static_cast<float>(mass) / 64.f, 0.12f, 1.f);
                effectiveImpulse *= lightScale;
            }
            const bool applied = mTaskScheduler->applyRagdollImpact(mJointFriction.get(),
                { id, part, Misc::Convert::toBullet(point), Misc::Convert::toBullet(effectiveImpulse), alreadyApplied });
            if (applied && !alreadyApplied && getEnhancementState().at("simulatedAge") == 0)
            {
                mLastTransforms = mTaskScheduler->readRigidBodyTransforms(mBodies, &mLinearVelocities, &mAngularVelocities);
                mInitialCOMVelocity = getDynamics()[1];
                mImpulse = effectiveImpulse;
                mContact = point;
            }
            return applied;
        }
        const bool applied = mTaskScheduler->applyRagdollImpact(mJointFriction.get(),
            { id, part, Misc::Convert::toBullet(point), Misc::Convert::toBullet(impulse), alreadyApplied });
        if (applied && !alreadyApplied && getEnhancementState().at("simulatedAge") == 0)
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
        std::vector<btVector3> velocities, spins;
        const auto transforms = mTaskScheduler->readRigidBodyTransforms(mBodies, &velocities, &spins);
        const auto& transform = transforms[index];
        frame = osg::Matrixf::rotate(Misc::Convert::toOsg(transform.getRotation()))
            * osg::Matrixf::translate(Misc::Convert::toOsg(transform.getOrigin()));
        linear = Misc::Convert::toOsg(velocities[index]);
        angular = Misc::Convert::toOsg(spins[index]);
        return true;
    }

    std::vector<btRigidBody*> Ragdoll::getEquipmentGripBodies() const
    {
        if (mCreature)
        {
            std::vector<btRigidBody*> bodies;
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
        for (size_t i=0; i<mParts.size(); ++i)
        {
            const auto* body = mParts[i]->mBody;
            const float inverseMass = body->getInvMass();
            if (inverseMass <= 0.f || body->isStaticOrKinematicObject())
                continue;
            const float m = 1.f / inverseMass;
            mass += m;
            center += Misc::Convert::toOsg(mLastTransforms[i].getOrigin())*m;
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
        if (mLastTransforms.size() != mParts.size())
            return 0.f;
        float result = 0.f;
        for (const auto& joint : mJoints)
        {
            const auto* cone = static_cast<const btConeTwistConstraint*>(joint.get());
            const auto a = std::find(mBodies.begin(), mBodies.end(), &joint->getRigidBodyA());
            const auto b = std::find(mBodies.begin(), mBodies.end(), &joint->getRigidBodyB());
            const btVector3 anchorA = mLastTransforms[a - mBodies.begin()] * cone->getAFrame().getOrigin();
            const btVector3 anchorB = mLastTransforms[b - mBodies.begin()] * cone->getBFrame().getOrigin();
            result = std::max(result, static_cast<float>((anchorA - anchorB).length()));
        }
        return result;
    }

    std::optional<osg::Vec3f> Ragdoll::getActorPosition()
    {
        if (mLastTransforms.empty())
            return std::nullopt;
        const auto& body = mLastTransforms.front();
        return (mParts.front()->mRenderFromBody
            * osg::Matrixf::rotate(Misc::Convert::toOsg(body.getRotation()))
            * osg::Matrixf::translate(Misc::Convert::toOsg(body.getOrigin()))).getTrans() + mActorOffset;
    }

    MWWorld::Ptr Ragdoll::getPtr() const
    {
        return mParts.front()->getPtr();
    }

    void Ragdoll::updatePtr(const MWWorld::Ptr& updated)
    {
        for (const auto& part : mParts)
            part->updatePtr(updated);
    }
}
