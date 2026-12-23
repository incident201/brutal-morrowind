#include "playershadow.hpp"

#include "npcanimation.hpp"

#include <components/misc/strings/algorithm.hpp>

#include <algorithm>
#include <cmath>

namespace MWRender
{
    namespace
    {
        using Bone = osg::MatrixTransform;

        // The three rigs share this parent. Stay in its coordinates to avoid
        // cancellation at large world positions and building node paths every frame.
        osg::Matrix toPlayer(const osg::Node* node, const osg::Group& parent)
        {
            osg::Matrix result;
            while (node && node != &parent)
            {
                if (const auto* transform = node->asTransform())
                {
                    osg::Matrix local;
                    transform->computeLocalToWorldMatrix(local, nullptr);
                    result.postMult(local);
                }
                node = node->getNumParents() ? node->getParent(0) : nullptr;
            }
            return result;
        }

        // Preserve the animated roll. Swing the segment so the caster's own
        // child offset reaches the solved joint, without stretching either bone.
        osg::Matrix fitSegment(
            const osg::Matrix& source, const osg::Vec3d& offset, const osg::Vec3d& start, const osg::Vec3d& end)
        {
            osg::Matrix result = osg::Matrix::orthoNormal(source);
            osg::Quat swing;
            swing.makeRotate(osg::Matrix::transform3x3(offset, result), end - start);
            result.postMultRotate(swing);
            result.setTrans(start);
            return result;
        }

        // A part can be replaced without replacing the skeleton. Read its current
        // first-person mount and any extra grip transform, writing only to the
        // dedicated equipment bone on the shadow.
        void copyEquipment(const NpcAnimation& player, NpcAnimation& shadow, ESM::PartReferenceType slot,
            const osg::Group& parent, const std::array<osg::Vec3d, 2>& wristShift)
        {
            const auto* source = player.getPart(slot);
            const auto* target = shadow.getPart(slot);
            if (!source || !target || source->getModel() != target->getModel())
                return;
            const osg::Node* from = source->getNode();
            osg::Node* to = target->getNode();
            if (from == to || !from->getNumParents() || !to->getNumParents())
                return;
            auto* mount = dynamic_cast<Bone*>(to->getParent(0));
            if (!mount || !mount->getNumParents())
                return;
            const auto& name = mount->getName();
            if (mount == from->getParent(0)
                || (name != "Weapon Bone" && name != "Shield Bone" && name != "Brutal Left Weapon"))
                return;
            osg::Matrix pose = toPlayer(from->getParent(0), parent);
            // The first-person handle, bow and shield fits wrap the same
            // model in one extra transform. Do not apply a shared NIF offset twice.
            if (const auto* grip = dynamic_cast<const Bone*>(from); grip && grip->getName().empty()
                && grip->getNumChildren() == 1 && grip->getChild(0)->getName() == to->getName()
                && grip->getChild(0)->isSameKindAs(to))
                pose.preMult(grip->getMatrix());
            pose.postMultTranslate(wristShift[name == "Weapon Bone" ? 1 : 0]);
            mount->setMatrix(pose * osg::Matrix::inverse(toPlayer(mount->getParent(0), parent)));
            if (to->getNodeMask() != from->getNodeMask())
                to->setNodeMask(from->getNodeMask());
        }
    }

    bool PlayerShadowPose::bind(
        const Animation::NodeMap& body, const Animation::NodeMap& arms, const Animation::NodeMap& shadow)
    {
        const auto find = [](const Animation::NodeMap& map, std::string_view name) -> Bone* {
            const auto it = map.find(name);
            return it == map.end() ? nullptr : it->second.get();
        };
        if (!find(body, "Bip01 Pelvis") || !find(shadow, "Bip01 Pelvis"))
            return false;
        for (const auto& [name, node] : body)
        {
            if (!Misc::StringUtils::ciStartsWith(name, "Bip01"))
                continue;
            Bone* dest = find(shadow, name);
            if (!dest)
                continue;
            const Bone* source = node.get();
            if (Misc::StringUtils::ciStartsWith(name, "Bip01 L Finger")
                || Misc::StringUtils::ciStartsWith(name, "Bip01 R Finger"))
                if (const Bone* finger = find(arms, name))
                    source = finger;
            if (source == dest)
                return false;
            mBody.push_back({ source, dest });
        }

        for (std::size_t i = 0; i < mArms.size(); ++i)
        {
            const std::string prefix = i == 0 ? "Bip01 L " : "Bip01 R ";
            auto joint = [&](std::string_view name) { return Copy{ find(arms, name), find(shadow, name) }; };
            Arm& arm = mArms[i];
            arm = { joint(prefix + "UpperArm"), joint(prefix + "Forearm"), joint(prefix + "Hand") };
            for (const auto& [src, dst] : { arm.mUpper, arm.mForearm, arm.mHand })
                if (!src || !dst || src == dst || !dst->getNumParents() || !find(body, dst->getName()))
                    return false;
            if (!arm.mForearm.mSource->getNumParents() || !arm.mHand.mSource->getNumParents()
                || arm.mForearm.mSource->getParent(0) != arm.mUpper.mSource
                || arm.mHand.mSource->getParent(0) != arm.mForearm.mSource
                || arm.mForearm.mTarget->getParent(0) != arm.mUpper.mTarget
                || arm.mHand.mTarget->getParent(0) != arm.mForearm.mTarget)
                return false;
        }
        return true;
    }

    void PlayerShadowPose::apply(const osg::Group& parent, const NpcAnimation& player, NpcAnimation& shadow) const
    {
        for (const auto& [source, target] : mBody)
            target->setMatrix(source->getMatrix());

        std::array<osg::Vec3d, 2> wristShift{};
        for (std::size_t i = 0; i < mArms.size(); ++i)
        {
            const auto& [upper, forearm, hand] = mArms[i];
            const auto clavicle = toPlayer(upper.mTarget->getParent(0), parent);
            const auto shoulder = upper.mTarget->getMatrix().getTrans() * clavicle;
            const auto elbowOffset = forearm.mTarget->getMatrix().getTrans();
            const auto wristOffset = hand.mTarget->getMatrix().getTrans();
            const auto upperPose = toPlayer(upper.mSource, parent);
            const auto forearmPose = forearm.mSource->getMatrix() * upperPose;
            const auto handPose = hand.mSource->getMatrix() * forearmPose;
            const auto goal = handPose.getTrans();
            osg::Vec3d axis = goal - shoulder;
            const double distance = axis.normalize();
            const double a = elbowOffset.length(), b = wristOffset.length();
            if (!(distance > 1e-4 && a > 1e-4 && b > 1e-4))
                continue;

            // Use the animated elbow as the pole of a two-bone solve. Clamp
            // unreachable viewmodel poses and move the held item with the wrist.
            osg::Vec3d bend = forearmPose.getTrans() - shoulder;
            bend -= axis * (bend * axis);
            if (bend.normalize() < 1e-4)
            {
                bend = axis ^ osg::Vec3d(0, 0, 1);
                if (bend.normalize() < 1e-4)
                    bend.set(1, 0, 0);
            }
            const double reach = std::clamp(distance, std::max(1e-4, std::abs(a - b)), a + b);
            const double along = (a * a - b * b + reach * reach) / (2 * reach);
            const auto elbow = shoulder + axis * along + bend * std::sqrt(std::max(0., a * a - along * along));
            const auto wrist = shoulder + axis * reach;
            wristShift[i] = wrist - goal;
            const auto upperWorld = fitSegment(upperPose, elbowOffset, shoulder, elbow);
            const auto forearmWorld = fitSegment(forearmPose, wristOffset, elbow, wrist);
            auto handWorld = osg::Matrix::orthoNormal(handPose);
            handWorld.setTrans(wrist);
            upper.mTarget->setMatrix(upperWorld * osg::Matrix::inverse(clavicle));
            forearm.mTarget->setMatrix(forearmWorld * osg::Matrix::inverse(upperWorld));
            hand.mTarget->setMatrix(handWorld * osg::Matrix::inverse(forearmWorld));
        }
        copyEquipment(player, shadow, ESM::PRT_Weapon, parent, wristShift);
        copyEquipment(player, shadow, ESM::PRT_Shield, parent, wristShift);
    }
}
