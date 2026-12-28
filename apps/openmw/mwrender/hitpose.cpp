#include "actoranimation.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <osg/NodeCallback>

#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>

#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"

namespace MWRender
{
    namespace
    {
        using Vec = osg::Vec3f;

        Vec limit(Vec v, float maximum)
        {
            const float length = v.length();
            return length > maximum ? v * (maximum / length) : v;
        }

        // World-space rotation vector in degrees. The two coefficients evolve as
        // exp(-t) * (a cos(t) + b sin(t)). A blow adds angular velocity without
        // resetting the current displacement, even on consecutive frames.
        struct Spring
        {
            Vec angle, phase;

            void impulse(Vec peak)
            {
                // exp(-t) sin(t) peaks at pi/4, with amplitude 0.3224.
                phase = limit(phase + peak * 3.102f, 65.f);
            }

            void advance(float t)
            {
                const float decay = std::exp(-t);
                const float c = decay * std::cos(t), s = decay * std::sin(t);
                const Vec previous = angle;
                angle = previous * c + phase * s;
                phase = phase * c - previous * s;
            }
        };

        constexpr float poseDuration = .69f;

        // A heavy blow carries the torso through one broad arc. The return
        // starts during the initial bend and has no separate release trigger.
        struct Lean
        {
            Vec angle, velocity, peak, offset, slope;
            float age = poseDuration;

            void push(Vec tilt)
            {
                // Start the next arc at the current displacement and velocity.
                peak = limit(tilt, 48.f);
                offset = angle - peak;
                slope = velocity + offset * rate;
                age = 0.f;
            }

            void advance(float dt)
            {
                if (age >= poseDuration)
                    return;
                age += dt;
                const float t = std::min(age, poseDuration);
                const float x = t / poseDuration;
                // Multiply a critically damped rise by (1 - x^3)^3. This
                // brings angle, speed and acceleration to zero at the end.
                const float u = 1.f - x * x * x;
                const float weight = u * u * u;
                const float derivative = -9.f * x * x * u * u / poseDuration;
                const float decay = std::exp(-rate * t);
                const Vec delta = (offset + slope * t) * decay;
                angle = (peak + delta) * weight;
                velocity = (peak + delta) * derivative + (slope * decay - delta * rate) * weight;
            }

            static constexpr float rate = 70.f;
        };

        bool canReact(const MWMechanics::CreatureStats& stats)
        {
            return Settings::game().mBrutalEnabled && Settings::game().mBrutalHitPose
                && !stats.isDead() && !stats.getKnockedDown() && !stats.isParalyzed()
                && !stats.inPairedAnimation() && !stats.mBrutalBackstabVictim && !stats.mBrutalAdrenalineFinisherVictim
                && !stats.mWristWound.active();
        }

        bool pairedGrip(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            const auto& inv = actor.getClass().getInventoryStore(actor);
            const auto item = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            return item != inv.end() && item->getType() == ESM::Weapon::sRecordId
                && (MWMechanics::getWeaponType(item->get<ESM::Weapon>()->mBase->mData.mType)->mFlags
                    & ESM::WeaponType::TwoHanded);
        }

        float segmentDistance(const Vec& point, const Vec& a, const Vec& b)
        {
            const Vec edge = b - a;
            const float t = std::clamp(((point - a) * edge) / std::max(.001f, edge.length2()), 0.f, 1.f);
            return (point - a - edge * t).length();
        }
    }

    struct ActorAnimation::HitPose
    {
        struct Callback : osg::NodeCallback
        {
            osg::observer_ptr<ActorAnimation> owner;
            explicit Callback(ActorAnimation* animation)
                : owner(animation)
            {
            }

            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                osg::ref_ptr<ActorAnimation> actor;
                if (visitor->getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR && owner.lock(actor))
                    actor->restoreGuardAndHitPoses();
                traverse(node, visitor);
                // Evaluate after the keyframes, blend and aim controllers, before skinning.
                if (actor)
                    actor->applyHitPose();
            }
        };

        struct Bone
        {
            osg::observer_ptr<osg::MatrixTransform> node;
            std::optional<osg::Matrixf> source;

            std::optional<Vec> position() const
            {
                osg::ref_ptr<osg::MatrixTransform> locked;
                if (!node.lock(locked))
                    return {};
                const auto paths = locked->getParentalNodePaths();
                if (paths.empty())
                    return {};
                return SceneUtil::computeLocalToWorldUnmasked(paths.front()).getTrans();
            }

            void rotate(Vec degrees)
            {
                osg::ref_ptr<osg::MatrixTransform> locked;
                if (!node.lock(locked) || locked->getNumParents() != 1)
                    return;
                if (!std::isfinite(degrees.x()) || !std::isfinite(degrees.y()) || !std::isfinite(degrees.z()))
                    return;
                const float angle = degrees.normalize();
                if (!std::isfinite(angle) || angle < .001f)
                    return;
                const auto paths = locked->getParent(0)->getParentalNodePaths();
                if (paths.empty())
                    return;
                const auto parent = SceneUtil::computeLocalToWorldUnmasked(paths.front());
                osg::Matrixd invParent;
                if (!invParent.invert(osg::Matrixd(parent)))
                    return;
                Vec axis = osg::Vec3f(osg::Matrixd::transform3x3(osg::Vec3d(degrees), invParent));
                if (!std::isfinite(axis.x()) || !std::isfinite(axis.y()) || !std::isfinite(axis.z())
                    || axis.normalize() < .001f)
                    return;
                source = locked->getMatrix();
                auto local = *source * osg::Matrixf::rotate(osg::DegreesToRadians(angle), axis);
                local.setTrans(source->getTrans());
                locked->setMatrix(local);
            }

            void restore()
            {
                osg::ref_ptr<osg::MatrixTransform> locked;
                if (source && node.lock(locked))
                    locked->setMatrix(*source);
                source.reset();
            }
        };

        enum Joint
        {
            Waist,
            Chest,
            Neck,
            Head,
            LeftArm,
            RightArm,
            LeftLeg,
            RightLeg,
            LeftFoot,
            RightFoot,
            Count
        };
        std::array<Bone, Count> bones;
        Spring torso, head, headLag;
        Lean lean;
        std::array<Spring, 2> arm, leg;
        float age = 0.f;
        bool applied = false;
        bool braced = false;
        bool paired = false;
        osg::observer_ptr<osg::Node> root;
        osg::ref_ptr<Callback> callback;

        explicit HitPose(ActorAnimation& actor)
            : root(actor.mObjectRoot.get())
            , callback(new Callback(&actor))
        {
            const auto& nodes = actor.getNodeMap();
            constexpr std::array<std::string_view, Count> names
                = { "Bip01 Spine1", "Bip01 Spine2", "Bip01 Neck", "Bip01 Head", "Bip01 L UpperArm", "Bip01 R UpperArm",
                      "Bip01 L Thigh", "Bip01 R Thigh", "Bip01 L Foot", "Bip01 R Foot" };
            for (unsigned i = 0; i < Count; ++i)
                for (const auto& name : MWPhysics::humanoidBoneCandidates(names[i]))
                    if (const auto found = nodes.find(name); found != nodes.end())
                    {
                        bones[i].node = found->second.get();
                        break;
                    }
            // Some creature rigs use plain names (for example the cliff racer).
            if (!bones[Head].node)
                if (const auto it = nodes.find("Head"); it != nodes.end())
                    bones[Head].node = it->second.get();
            if (!bones[Neck].node)
                if (const auto it = nodes.find("Neck"); it != nodes.end())
                    bones[Neck].node = it->second.get();
        }

        void strike(const ActorAnimation& actor, const Vec& point, const Vec& direction, int part, float force,
            const std::optional<Vec>& heavySource)
        {
            const auto neck = bones[Neck].position();
            const auto waist = bones[Waist].position();
            const auto skull = bones[Head].position();
            const Vec up(0, 0, 1);
            // The original Bip01 Spine also parents the thighs. Bend above that fork.
            // On a horizontal or incomplete rig confine the response to the head and neck.
            Vec spine = neck && waist ? *neck - *waist : Vec();
            const float span = spine.normalize();
            if (!(span >= 1.f) || !(spine.z() >= .55f) || !bones[Chest].node)
            {
                Vec axis = skull && neck ? *skull - *neck : up;
                const float length = axis.normalize();
                const Vec lever = skull ? limit((point - *skull) / std::max(1.f, length), 1.f) : Vec();
                head.impulse(((axis + lever * .5f + up * .65f) ^ direction) * (force * 11.f));
                return;
            }

            const Vec offset = (point - *waist) / span;
            const float height = offset * spine;
            const bool headHit = part == ESM::PRT_Head || part == ESM::PRT_Hair || part == ESM::PRT_Neck
                || (part < 0 && height >= .97f);
            int side = -1;
            if (part == ESM::PRT_LPauldron || part == ESM::PRT_LUpperarm || part == ESM::PRT_LForearm
                || part == ESM::PRT_LHand || part == ESM::PRT_LWrist)
                side = 0;
            else if (part == ESM::PRT_RPauldron || part == ESM::PRT_RUpperarm || part == ESM::PRT_RForearm
                || part == ESM::PRT_RHand || part == ESM::PRT_RWrist)
                side = 1;
            // A single skinned creature mesh has no equipment part IDs. Compare
            // the actual bent arms to the trunk, including hands crossing the chest.
            if (part < 0 && !headHit)
            {
                float best = std::min(span * .32f, segmentDistance(point, *waist, *neck) - span * .10f);
                for (int i = 0; i < 2; ++i)
                {
                    const auto shoulder = bones[LeftArm + i].position();
                    const auto elbow = actor.getBoneWorldMatrix(i ? "Bip01 R Forearm" : "Bip01 L Forearm");
                    const auto hand = actor.getBoneWorldMatrix(i ? "Bip01 R Hand" : "Bip01 L Hand");
                    if (!shoulder || !elbow || !hand)
                        continue;
                    const float distance = std::min(segmentDistance(point, *shoulder, elbow->getTrans()),
                        segmentDistance(point, elbow->getTrans(), hand->getTrans()));
                    if (distance < best)
                    {
                        side = i;
                        best = distance;
                    }
                }
            }

            const bool low
                = side < 0 && !headHit && ((part >= ESM::PRT_RFoot && part <= ESM::PRT_LLeg) || height < -.42f);
            const Vec lateral = limit(offset - spine * height, .85f);
            const Vec bend = spine ^ direction;
            const Vec torque = lateral ^ direction;
            // The higher the contact above the belt, the longer the lever.
            const float leverage = 7.f + 8.f * std::clamp(height, 0.f, 1.f);
            Vec response = bend * (headHit ? 7.f : side >= 0 ? 9.f : leverage) + torque * 17.f;
            if (low)
            {
                // A low impact turns the knee, with the upper body balancing the other way.
                response = bend * -6.f + torque * 12.f + (spine ^ lateral) * 8.f;
                const auto left = bones[LeftLeg].position(), right = bones[RightLeg].position();
                if (left && right)
                {
                    const bool hitRight = part >= ESM::PRT_RFoot && part <= ESM::PRT_LLeg
                        ? (part - ESM::PRT_RFoot) % 2 == 0
                        : (point - *right).length2() < (point - *left).length2();
                    leg[hitRight ? 1 : 0].impulse(direction * (force * 14.f));
                }
            }
            else if (side >= 0)
            {
                if (const auto shoulder = bones[LeftArm + side].position())
                {
                    const Vec lever = limit((point - *shoulder) / span, 1.f) - spine * .35f;
                    arm[side].impulse((lever ^ direction) * (force * 14.f));
                }
            }
            // A descending chop can pass straight through the spine pivot.
            // The compressive component still curls the shoulders and chin.
            const float compression = std::max(0.f, -direction.z());
            if (!low && compression > 0.f)
            {
                const float yaw = actor.mPtr.getRefData().getPosition().rot[2];
                const Vec curl = (spine ^ Vec(std::sin(yaw), std::cos(yaw), 0.f)) * compression;
                response += curl * 5.f;
                head.impulse(curl * (force * 10.f));
            }
            if (heavySource)
            {
                // Carry the shoulders along the swing. A lateral slash bends the
                // spine sideways, while a thrust retains its forward direction.
                Vec reach = *heavySource - *waist;
                reach.z() = 0.f;
                reach.normalize();
                const Vec tangent = up ^ reach;
                const Vec sweep = (spine ^ tangent) * (tangent * direction);
                const Vec tilt = low ? response * 1.45f : response * 1.65f + sweep * leverage + bend * 5.f;
                lean.push(tilt * force);
            }
            else
                torso.impulse(response * force);
            if (headHit)
                head.impulse((bend * 16.f + torque * 19.f) * force);
            // Slower secondary motion lets the head lag behind the ribs.
            headLag.impulse(response * (force * .45f));
        }

        void apply(ActorAnimation& actor)
        {
            if (!actor.mPtr.isEmpty() && actor.mPtr.getClass().isActor())
            {
                const auto& stats = actor.mPtr.getClass().getCreatureStats(actor.mPtr);
                braced |= stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing;
            }
            const Vec initial = limit(torso.angle, 18.f);
            const Vec body = limit(initial + lean.angle, 48.f);
            const Vec nod = limit(head.angle + headLag.angle - initial * .33f - lean.angle * .18f, 21.f);
            applied = true;
            // A blow can get past a raised shield. Leave both hands and their
            // common ancestors to guard IK until it releases the weapon.
            if (braced)
                bones[Head].rotate(limit(nod + body, 21.f));
            else
            {
                bones[Waist].rotate(body * .56f);
                bones[Chest].rotate(body * .44f);
                bones[Neck].rotate(bones[Head].node.valid() ? nod * .28f : nod);
                bones[Head].rotate(bones[Neck].node.valid() ? nod * .72f : nod);
            }
            for (int i = 0; i < 2; ++i)
            {
                if (!braced && !paired)
                    bones[LeftArm + i].rotate(limit(arm[i].angle, 14.f));
                if (leg[i].angle.length2() < .0001f)
                    continue;
                // Rotate around hip-to-ankle, undo the rotation at the ankle.
                // The planted foot stays in place and retains its orientation.
                const auto hip = bones[LeftLeg + i].position(), ankle = bones[LeftFoot + i].position();
                const auto knee = actor.getBoneWorldMatrix(i ? "Bip01 R Calf" : "Bip01 L Calf");
                if (!hip || !ankle || !knee)
                    continue;
                Vec axis = *ankle - *hip;
                if (axis.normalize() < .01f)
                    continue;
                const Vec tangent = axis ^ (knee->getTrans() - *hip);
                const Vec turn
                    = axis * std::clamp(tangent * leg[i].angle / std::max(4.f, tangent.length()), -12.f, 12.f);
                bones[LeftLeg + i].rotate(turn);
                bones[LeftFoot + i].rotate(-turn);
            }
            if (actor.mSkeleton)
                actor.mSkeleton->bumpPoseVersion();
        }
    };

    void ActorAnimation::applyHitPose()
    {
        osg::ref_ptr<osg::Node> root;
        if (mHitPose && !mHitPose->applied && !isRagdollPose() && mHitPose->root.lock(root)
            && root.get() == mObjectRoot.get())
            mHitPose->apply(*this);
    }

    void ActorAnimation::restoreTransientPose()
    {
        if (!mHitPose || !mHitPose->applied)
            return;
        mHitPose->applied = false;
        for (auto& bone : mHitPose->bones)
            bone.restore();
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
    }

    void ActorAnimation::restoreGuardAndHitPoses()
    {
        restoreGuardPoses();
        ActorAnimation::restoreTransientPose();
    }

    void ActorAnimation::clearHitPose()
    {
        if (!mHitPose)
            return;
        restoreGuardAndHitPoses();
        osg::ref_ptr<osg::Node> root;
        if (mHitPose->root.lock(root))
            root->removeUpdateCallback(mHitPose->callback);
        mHitPose.reset();
    }

    void ActorAnimation::addHitImpulse(const Vec& point, const Vec& direction, int part, float force,
        const std::optional<Vec>& heavySource)
    {
        const auto finiteVec = [](const Vec& v) {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        if (!finiteVec(point) || !finiteVec(direction) || (heavySource && !finiteVec(*heavySource)))
            return;
        Vec stroke = direction;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!mObjectRoot || isRagdollPose() || isRagdollRecovering() || !canReact(stats) || !std::isfinite(force)
            || stroke.normalize() < .001f)
            return;
        if (mHitPose)
        {
            osg::ref_ptr<osg::Node> root;
            if (!mHitPose->root.lock(root) || root.get() != mObjectRoot.get())
                clearHitPose();
        }
        if (!mHitPose)
        {
            mHitPose = std::make_shared<HitPose>(*this);
            if (!mHitPose->bones[HitPose::Head].node && !mHitPose->bones[HitPose::Neck].node)
            {
                mHitPose.reset();
                return;
            }
            mObjectRoot->addUpdateCallback(mHitPose->callback);
        }
        mHitPose->age = 0.f;
        mHitPose->paired = pairedGrip(mPtr);
        mHitPose->braced = stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing;
        mHitPose->strike(*this, point, stroke, part, force, heavySource);
    }

    void ActorAnimation::updateHitPose(float dt)
    {
        if (!std::isfinite(dt) || dt < 0.f)
            return;
        restoreGuardAndHitPoses();
        auto& pose = *mHitPose;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        pose.age += dt;
        osg::ref_ptr<osg::Node> root;
        if (pose.age >= poseDuration || !pose.root.lock(root) || root.get() != mObjectRoot.get() || isRagdollPose()
            || isRagdollRecovering() || !canReact(stats))
        {
            clearHitPose();
            return;
        }
        // Do not suddenly transfer residual rotation back to the hands on release.
        pose.braced |= stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing;
        pose.torso.advance(10.f * dt);
        pose.lean.advance(dt);
        pose.head.advance(15.f * dt);
        pose.headLag.advance(8.f * dt);
        for (auto& arm : pose.arm)
            arm.advance(13.f * dt);
        for (auto& leg : pose.leg)
            leg.advance(12.f * dt);
    }
}
