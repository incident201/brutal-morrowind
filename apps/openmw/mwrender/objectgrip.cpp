#include "npcanimation.hpp"

#include <osg/FrameStamp>

#include <cmath>

#include <components/sceneutil/skeleton.hpp>

#include "../mwphysics/physicssystem.hpp"

#include "griparms.hpp"

namespace MWRender
{
    namespace
    {
        struct Palm
        {
            osg::Vec3f center;
            osg::Vec3f forward;
            osg::Vec3f normal;
            float width;
        };

        Palm palmGeometry(const Animation::NodeMap& nodes, const char* prefix, bool shaft, bool fist)
        {
            const auto finger = [&](int i) {
                const auto it = nodes.find(std::string(prefix) + std::to_string(i));
                return it == nodes.end() ? osg::Vec3f() : osg::Vec3f(it->second->getMatrix().getTrans());
            };
            const osg::Vec3f knuckles = (finger(1) + finger(2) + finger(3) + finger(4)) * .25f;
            osg::Vec3f forward = knuckles;
            if (forward.normalize() < .001f)
                forward.set(1, 0, 0);
            osg::Vec3f normal(0, 1, 0);
            normal -= forward * (normal * forward);
            normal.normalize();
            // Rest a broad object in the palm. A narrow handle crosses the
            // base of the fingers so the fingers can close over its far side.
            return { knuckles * (fist ? .88f : shaft ? 1.09f : .80f)
                    + normal * (fist ? .70f : shaft ? .85f : .55f), forward, normal,
                std::max(2.f, (finger(4) - finger(1)).length()) };
        }

        osg::Vec3f direction(const osg::Vec3f& axis, const osg::Matrixf& matrix)
        {
            auto result = osg::Matrixf::transform3x3(axis, matrix);
            result.normalize();
            return result;
        }

        osg::Matrixf turnPalmAroundHandle(const osg::Matrixf& hand, const Palm& palm, osg::Vec3f shaft,
            osg::Vec3f normal, const osg::Vec3f& ahead)
        {
            normal -= shaft * (normal * shaft);
            if (normal.normalize() < .001f)
                return hand;
            if ((normal ^ shaft) * ahead < 0.f)
                shaft = -shaft;
            osg::Quat align;
            align.makeRotate(direction(palm.forward ^ palm.normal, hand), shaft);
            auto turned = hand * osg::Matrixf::rotate(align);
            const auto updated = direction(palm.normal, turned);
            const float roll = std::atan2(shaft * (updated ^ normal), updated * normal);
            return turned * osg::Matrixf::rotate(roll, shaft);
        }

        struct GripClearance
        {
            osg::Vec3f center, axis;
            float radius = 0.f;
            bool plane = false;

            float overlap(const osg::Vec3f& start, const osg::Vec3f& along, float length) const
            {
                const auto delta = start - center;
                if (plane)
                    return std::max(0.f, delta * axis + std::max(0.f, along * axis) * length + .35f);
                const auto radial = delta - axis * (delta * axis);
                const auto travel = along - axis * (along * axis);
                const float closest = std::clamp(-float(radial * travel) / std::max(.001f, travel.length2()), 0.f, length);
                return std::max(0.f, radius - (radial + travel * closest).length());
            }
        };

        template <class Apply>
        void curlGripFingers(const Animation::NodeMap& nodes, const char* prefix, const osg::Matrixf& hand,
            const Palm& palm, float curl, const GripClearance& clearance, const Apply& apply)
        {
            const auto forward = direction(palm.forward, hand);
            const auto normal = direction(palm.normal, hand);
            const auto lateral = forward ^ normal;
            const std::array<float, 3> open{ 9.f, 20.f, 31.f }, closed{ 63.f, 121.f, 172.f };
            for (unsigned finger = 1; finger <= 4; ++finger)
            {
                const std::string root = std::string(prefix) + std::to_string(finger);
                osg::Matrixf parent = hand;
                for (unsigned joint = 0; joint < 3; ++joint)
                {
                    const auto bone = nodes.find(joint ? root + std::to_string(joint) : root);
                    if (bone == nodes.end())
                        break;
                    const osg::Matrixf local = bone->second->getMatrix();
                    const osg::Matrixf world = local * parent;
                    const auto child = nodes.find(root + std::to_string(joint + 1));
                    const osg::Vec3f segment = child != nodes.end()
                        ? osg::Vec3f(child->second->getMatrix().getTrans()) : osg::Vec3f(1, 0, 0);
                    const auto axis = direction(segment, world);
                    const float current = std::atan2(axis * normal, axis * forward);
                    const float target = osg::DegreesToRadians(open[joint] + (closed[joint] - open[joint]) * curl);
                    const auto ideal = std::clamp(std::remainder(target - current, float(2 * osg::PI)), -.9f, .9f);
                    float delta = ideal;
                    if (clearance.radius > 0.f || clearance.plane)
                    {
                        const float length = osg::Matrixf::transform3x3(segment, world).length() + .55f;
                        float bestScore = std::numeric_limits<float>::infinity();
                        for (int step = -6; step <= 6; ++step)
                        {
                            const float trial = std::clamp(ideal + float(step) * .12f, -.9f, .9f);
                            const auto along = osg::Quat(trial, lateral) * axis;
                            const float score = std::abs(trial - ideal)
                                + 5.f * clearance.overlap(world.getTrans(), along, length);
                            if (score < bestScore)
                            {
                                bestScore = score;
                                delta = trial;
                            }
                        }
                    }
                    osg::Matrixf bent = world * osg::Matrixf::rotate(delta, lateral);
                    bent.setTrans(world.getTrans());
                    osg::Matrixf result = bent * osg::Matrixf::inverse(parent);
                    result.setTrans(local.getTrans());
                    apply(bone->second.get(), result);
                    parent = bent;
                }
            }
        }

        template <class Apply>
        void closeGripThumb(const Animation::NodeMap& nodes, const char* prefix, const osg::Matrixf& hand,
            const Palm& palm, float thickness, float maxTurn, const GripClearance& clearance, const Apply& apply)
        {
            const auto normal = direction(palm.normal, hand);
            const auto along = direction(palm.forward, hand);
            const auto axis = along ^ normal;
            const auto thumb = nodes.find(std::string(prefix) + "0");
            if (thumb == nodes.end())
                return;
            const auto side = (osg::Vec3f(thumb->second->getMatrix().getTrans()) - palm.center)
                    * (palm.forward ^ palm.normal) > 0.f ? 1.f : -1.f;
            const auto knuckles = palm.center * hand;
            const auto shaftAtHand
                = clearance.center + clearance.axis * ((knuckles - clearance.center) * clearance.axis);
            const osg::Vec3f target = (clearance.plane ? knuckles + along * 2.f + normal * .45f
                : shaftAtHand + normal * (thickness * .56f + .1f) + along * (thickness * .74f))
                + axis * (side * 1.45f);
            osg::Matrixf parent = hand;
            const std::array<std::string, 3> names{ std::string(prefix) + "0",
                std::string(prefix) + "01", std::string(prefix) + "02" };
            for (unsigned joint = 0; joint < names.size(); ++joint)
            {
                const auto bone = nodes.find(names[joint]);
                if (bone == nodes.end())
                    break;
                const osg::Matrixf local = bone->second->getMatrix();
                const osg::Matrixf world = local * parent;
                auto desired = target - world.getTrans();
                if (desired.normalize() < .001f)
                    break;
                const auto child = joint + 1 < names.size() ? nodes.find(names[joint + 1]) : nodes.end();
                const osg::Vec3f segment = child != nodes.end()
                    ? osg::Vec3f(child->second->getMatrix().getTrans()) : osg::Vec3f(1, 0, 0);
                const auto axisTurn = direction(segment, world);
                osg::Quat alignment, turn;
                alignment.makeRotate(axisTurn, desired);
                const float angle = std::acos(std::clamp(axisTurn * desired, -1.f, 1.f));
                const float ideal = std::min(1.f, maxTurn / std::max(.001f, angle));
                const float length = osg::Matrixf::transform3x3(segment, world).length() + .55f;
                float bestScore = std::numeric_limits<float>::infinity(), weight = ideal;
                for (unsigned step = 0; step <= 6; ++step)
                {
                    const float trial = ideal * (1.f - float(step) / 6.f);
                    osg::Quat sample;
                    sample.slerp(trial, osg::Quat(), alignment);
                    const float score = (ideal - trial) * angle
                        + 5.f * clearance.overlap(world.getTrans(), sample * axisTurn, length);
                    if (score < bestScore)
                    {
                        bestScore = score;
                        weight = trial;
                    }
                }
                turn.slerp(weight, osg::Quat(), alignment);
                osg::Matrixf bent = world * osg::Matrixf::rotate(turn);
                bent.setTrans(world.getTrans());
                osg::Matrixf result = bent * osg::Matrixf::inverse(parent);
                result.setTrans(local.getTrans());
                apply(bone->second.get(), result);
                parent = bent;
            }
        }

        osg::Quat alignObject(const MWPhysics::HeldObjectGrip& grip, osg::Vec3f length, osg::Vec3f depth)
        {
            length.normalize();
            depth -= length * (length * depth);
            depth.normalize();
            std::array<osg::Vec3f, 3> axes;
            const int a = grip.lengthAxis, b = grip.depthAxis, c = 3 - a - b;
            axes[a] = length;
            axes[b] = depth;
            axes[c] = (a + 1) % 3 == b ? length ^ depth : depth ^ length;
            return osg::Matrixf(axes[0].x(), axes[0].y(), axes[0].z(), 0.f,
                axes[1].x(), axes[1].y(), axes[1].z(), 0.f,
                axes[2].x(), axes[2].y(), axes[2].z(), 0.f, 0.f, 0.f, 0.f, 1.f)
                .getRotate();
        }

        osg::Matrixf limitGripWrist(osg::Matrixf hand, const osg::Matrixf& forearm,
            const osg::Matrixf& authoredHand, const Palm& palm, bool holdsStrap)
        {
            const osg::Vec3f wrist = hand.getTrans();
            auto fore = wrist - osg::Vec3f(forearm.getTrans());
            if (fore.normalize() < .001f)
                return hand;
            const auto along = direction(palm.forward, hand);
            const auto normal = direction(palm.normal, hand);
            const auto side = along ^ normal;
            const float maxFlex = holdsStrap ? .52f : .63f;
            const float maxSideways = holdsStrap ? .29f : .36f;
            const float flex = std::clamp(std::atan2(fore * normal, fore * along), -maxFlex, maxFlex);
            const float sideways = std::clamp(std::asin(std::clamp(fore * side, -1.f, 1.f)), -maxSideways, maxSideways);
            const auto feasible = (along * std::cos(flex) + normal * std::sin(flex)) * std::cos(sideways)
                + side * std::sin(sideways);
            osg::Quat swing;
            swing.makeRotate(feasible, fore);
            hand *= osg::Matrixf::rotate(swing);
            auto from = direction(palm.normal, authoredHand);
            auto to = direction(palm.normal, hand);
            from -= fore * (fore * from);
            to -= fore * (fore * to);
            if (from.normalize() > .001f && to.normalize() > .001f)
            {
                const float twist = std::atan2(fore * (from ^ to), from * to);
                hand *= osg::Matrixf::rotate(std::clamp(twist, -.76f, .76f) - twist, fore);
            }
            hand.setTrans(wrist);
            return hand;
        }

        osg::Matrixf fitPalmToUprightShaft(const osg::Matrixf& authoredHand, const osg::Matrixf& forearm,
            const Palm& palm, const osg::Vec3f& shaft)
        {
            const osg::Vec3f wrist = authoredHand.getTrans();
            auto forward = wrist - osg::Vec3f(forearm.getTrans());
            auto normal = shaft ^ forward;
            if (forward.normalize() < .001f || normal.normalize() < .001f)
                return authoredHand;

            // A neutral wrist can turn about the forearm to put its palm across the shaft.
            osg::Quat align;
            align.makeRotate(direction(palm.forward, authoredHand), forward);
            auto hand = authoredHand * osg::Matrixf::rotate(align);
            const auto authoredNormal = direction(palm.normal, hand);
            if (normal * authoredNormal < 0.f)
                normal = -normal;
            const float twist = std::atan2(forward * (authoredNormal ^ normal), authoredNormal * normal);
            hand *= osg::Matrixf::rotate(std::clamp(twist, -.99f, .99f), forward);
            hand.setTrans(wrist);
            return hand;
        }
    }

    NpcAnimation::HeldGripResult NpcAnimation::fitHeldObjectGrip(const MWPhysics::HeldObjectGrip& grip,
        const osg::Matrixf& pickupTransform,
        const osg::Vec3f& eye, const osg::Quat& view,
        const std::function<float(const osg::Vec3f&, const osg::Vec3f&, const osg::Quat&)>& sweep,
        const std::function<bool(const osg::Vec3f&, const osg::Quat&)>& clear,
        const osg::FrameStamp& frameStamp, osg::Vec3f& position, osg::Quat& rotation, bool& lifted)
    {
        if (mViewMode != VM_FirstPerson || !mObjectRoot)
            return HeldGripResult::Waiting;

        const auto updateBounds = [&] {
            if (mSkeleton)
                mSkeleton->markDirty();
            osg::NodeVisitor bounds(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
            bounds.setVisitorType(osg::NodeVisitor::UPDATE_VISITOR);
            bounds.setTraversalNumber(frameStamp.getFrameNumber());
            bounds.setFrameStamp(new osg::FrameStamp(frameStamp));
            bounds.setNodeMaskOverride(~0u);
            mObjectRoot->accept(bounds);
        };

        const std::string throwAnim = grip.meleeWeapon ? "brutal_throw_weapon"
            : (grip.dual ? "brutal_throw_dual" : "brutal_throw_solo");
        const bool throwing = isPlaying(throwAnim);
        const std::string grab = grip.meleeWeapon ? "brutal_grab_weapon"
            : (grip.dual ? "brutal_grab_dual" : "brutal_grab_solo");
        const float time = getCurrentTime(grab);
        const float pickupStart = getTextKeyTime(grab + ": pickup start");
        const float pickupContact = getTextKeyTime(grab + ": pickup contact");
        const float pickupStop = getTextKeyTime(grab + ": pickup stop");
        const bool animatedPickup = pickupStart >= 0.f && pickupContact > pickupStart && pickupStop > pickupContact;
        if (animatedPickup && time < pickupStart && !throwing)
        {
            // After pocket-take cancels its grab clip, keep the already-stowed item
            // hidden during the one-frame handoff until BrutalTakeCommit removes it.
            if (grip.pocketTake && mHeldGripPocketStowDone)
            {
                mHeldGripVisibility = 0.f;
                setHeldGripHidden(true);
            }
            return HeldGripResult::Waiting;
        }
        const auto ease = [](float value) {
            const float t = std::clamp(value, 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };
        const bool picking = animatedPickup && time < pickupStop && !throwing;
        const float pickupWeight = picking ? ease((time - pickupContact) / (pickupStop - pickupContact)) : 1.f;
        const float reachWeight = picking
            ? ease((time - pickupStart) / (pickupContact - pickupStart)) * (1.f - pickupWeight) : 0.f;
        const float graspWeight = picking ? ease((time - pickupStart) / (pickupContact - pickupStart) - .5f) : 1.f;
        lifted = !picking || time > pickupContact;

        // Pocket-take (Activate / E): seamlessly continue pulling the item inward and
        // downward into the body/pocket right out of the lift arc with zero pause.
        const float stowStart = animatedPickup ? pickupContact + (pickupStop - pickupContact) * .72f : 0.f;
        constexpr float stowDuration = .26f;
        const float stowWeight = grip.pocketTake && animatedPickup && !throwing
            ? ease((time - stowStart) / stowDuration) : 0.f;
        const bool stowing = grip.pocketTake && stowWeight > 0.f;
        if (picking || stowing)
        {
            mHeldGripVisibility = 1.f;
            mHeldGripVisibilityTarget = 1.f;
            mHeldGripHidden = false;
        }
        mHeldGripPocketStowed = grip.pocketTake && stowWeight >= .85f;
        if (mHeldGripPocketStowed)
            mHeldGripPocketStowDone = true;
        else if (!grip.pocketTake || picking)
            mHeldGripPocketStowDone = false;

        const float raise = getTextKeyTime(grab + ": raise start");
        const float raised = getTextKeyTime(grab + ": raise stop");
        const float raiseWeight = raise >= 0.f && raised > raise && time >= raise && time <= raised + .001f
            ? ease((time - raise) / (raised - raise)) : 0.f;
        const float holdWeight = throwing ? 0.f : (1.f - raiseWeight) * pickupWeight;
        const float overheadWeight = throwing ? 1.f : raiseWeight;
        const bool overheadTilt = grip.dual && !grip.shaft && !grip.shieldStraps && !grip.meleeWeapon;
        constexpr float maxOverheadSpan = 20.f;
        const float dualSpan = overheadTilt
            ? grip.span + (std::min(grip.span, maxOverheadSpan) - grip.span) * overheadWeight
            : grip.span;
        float overheadSupport = 0.f;
        if (overheadTilt && !grip.shield && overheadWeight > 0.f)
        {
            const float ratio = grip.span > .001f ? std::clamp(dualSpan / grip.span, 0.f, 1.f) : 1.f;
            const float underSurface = grip.half[grip.depthAxis] * std::sqrt(std::max(0.f, 1.f - ratio * ratio));
            const float bulkClearance = std::max(0.f, grip.half[grip.depthAxis] - 18.f);
            overheadSupport = std::max(underSurface, bulkClearance) * overheadWeight;
        }
        const auto& nodes = getNodeMap();
        const bool wrapsShaft = grip.narrowEnd || grip.shaft;
        const bool fists = grip.shaft || grip.shieldStraps;
        const float shaftOffset = grip.shaft ? grip.thickness + (grip.uprightShaft ? .65f : 1.21f) : 0.f;
        const float shaftSign = grip.uprightShaft && grip.contact[grip.lengthAxis] > grip.center[grip.lengthAxis]
            ? -1.f : 1.f;
        const float shieldOffset = grip.shield && !grip.shieldStraps ? grip.shieldDepth + 1.65f : 0.f;
        const auto& strapRadius = grip.shieldGripRadii;
        const auto shieldCenter = (grip.shieldGrips[0] + grip.shieldGrips[1]) * .5f;
        const auto pivot = grip.meleeWeapon ? grip.weaponHandle : (grip.shieldStraps ? shieldCenter : grip.contact);
        const std::array<Palm, 2> palms{
            palmGeometry(nodes, "Bip01 R Finger", wrapsShaft || grip.meleeWeapon, fists || grip.meleeWeapon),
            palmGeometry(nodes, "Bip01 L Finger", wrapsShaft && !grip.meleeWeapon, fists && !grip.meleeWeapon) };
        const auto rightHand = getBoneWorldMatrix("Bip01 R Hand");
        const auto leftHand = grip.dual ? getBoneWorldMatrix("Bip01 L Hand") : std::optional<osg::Matrixf>();
        if (!rightHand || (grip.dual && !leftHand))
            return HeldGripResult::Waiting;

        std::array<osg::Matrixf, 2> original{ *rightHand, leftHand.value_or(osg::Matrixf()) }, goals = original;
        const osg::Vec3f up = view * osg::Vec3f(0, 0, 1);
        const osg::Vec3f ahead = view * osg::Vec3f(0, 1, 0);
        const osg::Vec3f screenRight = view * osg::Vec3f(1, 0, 0);
        osg::Vec3f lateral, depth, center;
        const auto soloPose = [&](const osg::Matrixf& hand) {
            const auto normal = direction(palms[0].normal, hand);
            if (grip.head)
            {
                // Keep the neck supported by the solved palm and use the eye
                // and its screen-up direction to orient the visible face.
                const auto support = palms[0].center * hand + normal * .35f;
                auto facing = eye - (support + up * (grip.center - grip.contact).length());
                if (facing.normalize() < .001f || std::abs(facing * up) > .98f)
                    facing = -ahead;
                osg::Quat look;
                look.makeRotate(grip.headForward, facing);
                const auto crown = look * grip.headUp;
                const float roll = std::atan2(facing * (crown ^ up), crown * up);
                rotation = look * osg::Quat(roll, facing);
                position = support - rotation * grip.contact;
                return;
            }
            const auto along = direction(palms[0].forward, hand);
            osg::Vec3f length = along;
            if (grip.narrowEnd)
            {
                length = along ^ normal;
                if (grip.contact[grip.lengthAxis] < grip.center[grip.lengthAxis])
                    length = -length;
            }
            rotation = alignObject(grip, length, normal);
            position = palms[0].center * hand + normal * (grip.narrowEnd ? grip.thickness + .35f : .35f)
                - rotation * grip.contact;
        };

        const auto poseMeleeWeapon = [&](const std::array<osg::Matrixf, 2>& handMats) {
            const auto rNormal = direction(palms[0].normal, handMats[0]);
            const auto lNormal = direction(palms[1].normal, handMats[1]);
            // Seat the measured handle axis cleanly inside the closed right fist, and seat
            // the measured underside of the blade/shaft (+Z flat) flush on top of the open left palm.
            const auto rightAnchor = palms[0].center * handMats[0] + rNormal * (grip.weaponHandleRadius + .55f);
            const auto leftPalmSurface = palms[1].center * handMats[1]
                + lNormal * 2.15f + direction(palms[1].forward, handMats[1]) * .35f;
            const auto leftContact = leftPalmSurface + lNormal * (grip.weaponSupportThickness + .25f);

            auto holdDir = leftContact - rightAnchor;
            if (holdDir.normalize() < .001f)
                holdDir = -screenRight;
            // Pitch the tip clearly upward during windup so perspective shows a level/high-aimed
            // spear silhouette instead of drooping downward; snap onto the sightline during throw.
            auto aimDir = ahead + up * (throwing ? .04f : .22f);
            aimDir.normalize();

            osg::Quat swing, partial;
            swing.makeRotate(holdDir, aimDir);
            partial.slerp(overheadWeight, osg::Quat(), swing);
            osg::Vec3f axisY = partial * holdDir;
            if (axisY.normalize() < .001f)
                axisY = aimDir;

            // During hold, align the weapon's flat normal (+Z) directly with the open left palm
            // normal so the thin flat rests flush on the palm (cutting edge +X pointing forward-away).
            // During spear windup/throw, smoothly turn +X upright.
            osg::Vec3f holdFlat = lNormal;
            holdFlat -= holdDir * (holdDir * holdFlat);
            if (holdFlat.normalize() < .001f)
                holdFlat = up;
            osg::Vec3f holdEdge = holdDir ^ holdFlat;
            if (holdEdge.normalize() < .001f)
                holdEdge = ahead;
            auto edgeHint = holdEdge * (1.f - overheadWeight) + up * overheadWeight;
            edgeHint -= axisY * (axisY * edgeHint);
            if (edgeHint.normalize() < .001f)
            {
                edgeHint = std::abs(axisY * up) < .9f ? up : screenRight;
                edgeHint -= axisY * (axisY * edgeHint);
                edgeHint.normalize();
            }
            const osg::Vec3f axisZ = edgeHint ^ axisY;
            rotation = osg::Matrixf(
                edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                axisY.x(), axisY.y(), axisY.z(), 0.f,
                axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                0.f, 0.f, 0.f, 1.f).getRotate();
            // Account for any slight local X/Z offset between handle and support slice on asymmetric meshes.
            const osg::Vec3f modelSpan = grip.weaponSupport - grip.weaponHandle;
            if (modelSpan.length2() > 1.f)
            {
                osg::Vec3f modelAxis = modelSpan;
                modelAxis.normalize();
                if (std::abs(modelAxis.y()) < .999f)
                {
                    osg::Quat fine;
                    fine.makeRotate(rotation * modelAxis, axisY);
                    rotation *= fine;
                }
            }
            position = rightAnchor - rotation * grip.weaponHandle;
        };

        if (grip.meleeWeapon)
        {
            // Model-driven two-handed binding (like shieldStraps):
            // 1) Measure the right-hand grip anchor and left-hand blade/shaft support span
            //    from the weapon's actual geometry.
            // 2) Turn the right palm squarely around the handle axis and seat the left palm
            //    flat under the blade/shaft at the measured separation.
            const auto rNormal = direction(palms[0].normal, original[0]);
            const auto lNormal = direction(palms[1].normal, original[1]);
            const auto rAnchor = palms[0].center * original[0] + rNormal * (grip.weaponHandleRadius + .55f);
            const auto lContact = palms[1].center * original[1]
                + lNormal * (2.15f + grip.weaponSupportThickness + .25f)
                + direction(palms[1].forward, original[1]) * .35f;
            const osg::Vec3f rToL = lContact - rAnchor;
            const float mocapDist = rToL.length();
            const float modelSpan = std::max(7.f, (grip.weaponSupport - grip.weaponHandle).length());
            osg::Vec3f shaftDir = mocapDist > .5f ? (rToL / mocapDist) : -screenRight;
            if (mocapDist > .5f && std::abs(mocapDist - modelSpan) > 1.f && holdWeight > 0.f)
            {
                const float clampedSpan = std::clamp(modelSpan, 10.f, 34.f);
                const osg::Vec3f shift = shaftDir * ((clampedSpan - mocapDist) * holdWeight);
                goals[1].setTrans(goals[1].getTrans() + shift);
            }
            // Align the right fist's grip axis squarely along the weapon handle/aim axis
            // while keeping its authored palm-facing direction.
            auto aimDir = ahead + up * (throwing ? .04f : .22f);
            aimDir.normalize();
            osg::Quat swing, partial;
            swing.makeRotate(shaftDir, aimDir);
            partial.slerp(overheadWeight, osg::Quat(), swing);
            osg::Vec3f rightAxis = partial * shaftDir;
            if (rightAxis.normalize() < .001f)
                rightAxis = shaftDir;
            goals[0] = turnPalmAroundHandle(original[0], palms[0], rightAxis, rNormal, ahead);
            const auto rAlignedNormal = direction(palms[0].normal, goals[0]);
            goals[0].setTrans(rAnchor - rAlignedNormal * (grip.weaponHandleRadius + .55f)
                - osg::Matrixf::transform3x3(palms[0].center, goals[0]));

            poseMeleeWeapon(goals);
            center = (rAnchor + lContact) * .5f;
            depth = ahead;
            lateral = rAnchor - lContact;
            if (lateral.normalize() < .001f)
                lateral = screenRight;
        }
        else if (grip.dual)
        {
            const auto right = palms[0].center * original[0], left = palms[1].center * original[1];
            lateral = right - left;
            if (lateral.normalize() < .001f)
                lateral = screenRight;
            if (grip.shaft)
            {
                const auto carryAxis = grip.uprightShaft ? screenRight * .58f + up * .81f + ahead * .22f
                                                        : screenRight + up * .26f + ahead * .16f;
                lateral += (carryAxis - lateral) * ((grip.uprightShaft ? .94f : .82f) * holdWeight);
                lateral.normalize();
            }
            depth = ahead;
            if (overheadTilt && overheadWeight > 0.f)
            {
                const float tilt = overheadWeight * float(osg::PI_2);
                depth = ahead * std::cos(tilt) + up * std::sin(tilt);
            }
            if (std::abs(lateral * depth) > .94f)
                depth = up;
            if (grip.shieldStraps)
                depth -= up * (.72f * holdWeight);
            rotation = alignObject(grip, lateral * shaftSign, depth);
            const int widthAxis = 3 - grip.lengthAxis - grip.depthAxis;
            center = (right + left) * .5f;
            if (grip.uprightShaft)
                center += (ahead * 12.f + screenRight * 2.5f - up * 1.8f) * holdWeight;
            else
            {
                center += (ahead * 12.f - up * (grip.shaft ? 4.f : 7.f + grip.half[widthAxis] * .24f)) * holdWeight;
                if (grip.shaft)
                    center -= screenRight * (3.7f * holdWeight);
            }
            if (overheadTilt && raiseWeight > 0.f && !throwing)
                center += ahead * (6.f * std::sin(float(osg::PI) * raiseWeight));
            position = center + depth * (shaftOffset + shieldOffset + overheadSupport) - rotation * pivot;
        }
        else
        {
            goals[0].setTrans(original[0].getTrans()
                + (ahead * 15.f + screenRight * 10.f + up * (grip.narrowEnd ? 1.f : -8.f)) * holdWeight);
            if (!grip.narrowEnd && holdWeight > 0.f)
            {
                const auto normal = direction(palms[0].normal, original[0]);
                osg::Quat towardUp, turn;
                towardUp.makeRotate(normal, up);
                turn.slerp(.65f * holdWeight, osg::Quat(), towardUp);
                const osg::Vec3f wrist = goals[0].getTrans();
                goals[0] = original[0] * osg::Matrixf::rotate(turn);
                goals[0].setTrans(wrist);
            }
            soloPose(goals[0]);
        }

        if (stowing)
        {
            const osg::Vec3f tuck = grip.meleeWeapon
                ? (screenRight * 4.f - ahead * 24.f - up * 38.f) * stowWeight
                : (grip.dual ? (-ahead * 24.f - up * 40.f) * stowWeight
                             : (screenRight * 5.f - ahead * 20.f - up * 36.f) * stowWeight);
            position += tuck;
            center += tuck;
            for (unsigned i = 0; i < (grip.dual ? 2u : 1u); ++i)
                goals[i].setTrans(goals[i].getTrans() + tuck);
        }

        if (!picking && !throwing && !stowing)
        {
            // Measure room for the natural grip, before lowering it. This keeps
            // avoidance tied to approaching/leaving scenery instead of fading
            // a stationary pose only after every placement has failed.
            const auto naturalCenter = position + rotation * grip.center;
            const auto aheadAtEyeHeight = position + up * ((eye - naturalCenter) * up);
            const auto probeTarget = aheadAtEyeHeight + (position - aheadAtEyeHeight) * raiseWeight;
            const float fraction = sweep(eye - rotation * grip.center, probeTarget, rotation);
            const float obstruction = std::clamp((1.f - fraction) / .65f, 0.f, 1.f);
            mHeldGripVisibilityTarget = 1.f - obstruction;
            mHeldGripHidden = obstruction >= .999f;
            const auto lower = up * (52.f * (1.f - getHeldGripOpacity()) * (1.f - raiseWeight));
            position -= lower;
            center -= lower;
            for (unsigned i = 0; i < (grip.dual ? 2u : 1u); ++i)
                goals[i].setTrans(goals[i].getTrans() - lower);
        }

        osg::Vec3f avoidanceOffset;
        const auto retreat = [&] {
            const auto offset = rotation * grip.center;
            const auto from = eye + avoidanceOffset - offset;
            const float fraction = sweep(from, position, rotation);
            const auto delta = from - position;
            return delta * std::min(1.f, 1.f - fraction + (fraction < 1.f ? .65f / std::max(delta.length(), 1.f) : 0.f));
        };
        // Reach towards the prop's actual contact point before pulling it in.
        // The arm solver limits extension for props near the edge of pickup range.
        const osg::Vec3f startingContact = picking ? pivot * pickupTransform : osg::Vec3f();
        osg::Vec3f reachOffset;
        if (reachWeight > 0.f)
        {
            reachOffset = startingContact - (position + rotation * pivot);
            if (const float distance = reachOffset.length(); distance > 38.f)
                reachOffset *= 38.f / distance;
            reachOffset *= reachWeight;
            position += reachOffset;
        }
        const unsigned count = grip.dual ? 2 : 1;
        std::array<GripArm, 2> arms;
        std::array<osg::Matrixf, 2> hands;
        GripClearance heldClearance;
        const auto desiredPosition = position;
        const auto desiredRotation = rotation;
        const auto desiredCenter = center;
        const auto desiredDepth = depth;
        const auto desiredGoals = goals;
        const auto cameraClear = [&] {
            // Keep the eye outside the prop's oriented render envelope. A
            // world-axis AABB grows as the player turns and can falsely reject
            // an unchanged grip, forcing a sudden switch to another pose.
            const auto delta = rotation.inverse() * (eye - position) - grip.center;
            osg::Vec3f outside;
            for (unsigned axis = 0; axis < 3; ++axis)
                outside[axis] = std::max(0.f, std::abs(delta[axis]) - grip.half[axis]);
            return outside.length2() >= 36.f;
        };
        const double elapsed = frameStamp.getSimulationTime() - mHeldGripSimulationTime;
        const bool history = !picking && mHeldGripSimulationTime >= 0. && elapsed >= 0. && elapsed <= .15
            && pickupTransform == mHeldGripPickupTransform;
        osg::Vec3f fittedRetreat;
        bool solvable = true;
        const auto fitGoals = [&] {
            std::array<osg::Matrixf, 2> corrections;
            hands = goals;
            GripArmLimits limits;
            limits.minElbowBend = .16f + holdWeight * .36f;
            limits.maxElbowBend = 2.55f;
            limits.elbows[0] = { screenRight * .55f - up, .28f * holdWeight };
            limits.elbows[1] = { screenRight * -.55f - up, .28f * holdWeight };
            std::array<osg::Vec3f, 2> contact;
            for (unsigned i = 0; i < count; ++i)
                contact[i] = palms[i].center * goals[i];
            float clamped = 0.f;
            for (unsigned pass = 0; pass < 2; ++pass)
            {
                for (unsigned i = 0; i < count; ++i)
                {
                    const auto wrist = contact[i] - osg::Matrixf::transform3x3(palms[i].center, hands[i]);
                    corrections[i] = osg::Matrixf::translate(wrist - osg::Vec3f(original[i].getTrans()));
                }
                bool degenerateGoal = false;
                if (!solveGripArms(nodes, osg::Matrixf(), [](osg::MatrixTransform* bone) { return bone->getMatrix(); },
                        arms, clamped, limits, &corrections, count, &degenerateGoal))
                {
                    // A wrist coinciding with its shoulder invalidates only this
                    // candidate. Missing or malformed bones invalidate the rig.
                    solvable = degenerateGoal;
                    return false;
                }
                for (unsigned i = 0; i < count; ++i)
                {
                    auto& arm = arms[i];
                    const osg::Matrixf forearm = arm.result[1] * arm.result[0] * arm.parent;
                    const osg::Matrixf authoredHand = arm.source[2] * forearm;
                    auto desired = goals[i];
                    desired.setTrans(authoredHand.getTrans());
                    hands[i] = grip.meleeWeapon
                        ? (i == 0 ? limitGripWrist(desired, forearm, authoredHand, palms[i], true) : authoredHand)
                        : (grip.uprightShaft ? fitPalmToUprightShaft(authoredHand, forearm, palms[i], lateral)
                                             : limitGripWrist(desired, forearm, authoredHand, palms[i], grip.shieldStraps));
                    arm.result[2] = hands[i] * osg::Matrixf::inverse(forearm);
                    arm.result[2].setTrans(arm.source[2].getTrans());
                }
            }

            std::array<osg::Vec3f, 2> solved;
            for (unsigned i = 0; i < count; ++i)
            {
                hands[i] = arms[i].result[2] * arms[i].result[1] * arms[i].result[0] * arms[i].parent;
                solved[i] = palms[i].center * hands[i];
            }

            heldClearance = {};
            if (grip.meleeWeapon)
                poseMeleeWeapon(hands);
            else if (grip.dual)
            {
                auto anchors = solved;
                if (grip.shaft)
                {
                    const auto right = direction(palms[0].normal, hands[0]);
                    const auto left = direction(palms[1].normal, hands[1]);
                    anchors[0] += right * shaftOffset;
                    // The supporting palm carries the shaft across the pad below the fingers.
                    anchors[1] += left * (shaftOffset + .52f);
                    if ((right + left).length2() > .01f)
                        depth = right + left;
                }
                if (grip.shieldStraps)
                    for (unsigned i = 0; i < 2; ++i)
                        anchors[i] += direction(palms[i].normal, hands[i]) * (strapRadius[i] + .65f);
                osg::Vec3f midpoint = (anchors[0] + anchors[1]) * .5f;
                auto span = anchors[0] - anchors[1];
                if (span.normalize() > .001f)
                {
                    if (grip.shieldStraps)
                    {
                        auto modelSpan = grip.shieldGrips[0] - grip.shieldGrips[1];
                        modelSpan.normalize();
                        osg::Quat align;
                        align.makeRotate(rotation * modelSpan, span);
                        rotation *= align;
                    }
                    else
                    {
                        if ((span ^ depth).length2() < .01f)
                            depth = std::abs(span * up) < .9f ? up : ahead;
                        rotation = alignObject(grip, span * shaftSign, depth);
                    }
                }
                else
                    span = lateral;
                if (grip.shield && !grip.shieldStraps)
                {
                    osg::Vec3f normal;
                    normal[grip.depthAxis] = 1.f;
                    depth = rotation * normal;
                    midpoint += depth * shieldOffset;
                    heldClearance = { midpoint - depth * grip.shieldDepth, depth, 0.f, true };
                }
                else if (overheadSupport > 0.f)
                {
                    osg::Vec3f normal;
                    normal[grip.depthAxis] = 1.f;
                    midpoint += (rotation * normal) * overheadSupport;
                }
                position = midpoint - rotation * pivot;
                if (grip.shaft)
                    heldClearance = { midpoint, span, grip.thickness + .32f, false };
            }
            else
                soloPose(hands[0]);
            return picking || stowing || (cameraClear() && clear(position, rotation));
        };
        // Evaluate candidates without changing the displayed skeleton. The
        // collision predicate applies to the final, joint-limited hand pose.
        const auto evaluate = [&](const osg::Vec3f& offset) {
            avoidanceOffset = screenRight * offset.x() + ahead * offset.y() + up * offset.z();
            position = desiredPosition + avoidanceOffset;
            rotation = desiredRotation;
            center = desiredCenter + avoidanceOffset;
            depth = desiredDepth;
            goals = desiredGoals;
            for (unsigned i = 0; i < count; ++i)
                goals[i].setTrans(goals[i].getTrans() + avoidanceOffset);
            auto wallCorrection = stowing ? osg::Vec3f() : retreat();
            fittedRetreat = wallCorrection;
            const auto correction = reachOffset + wallCorrection;
            position += wallCorrection;
            if (grip.meleeWeapon)
            {
                for (unsigned i = 0; i < 2; ++i)
                    goals[i].setTrans(goals[i].getTrans() + correction);
            }
            else if (grip.dual)
            {
                center += correction;
                for (unsigned i = 0; i < 2; ++i)
                {
                    const auto out = lateral * (i == 0 ? 1.f : -1.f);
                    osg::Vec3f point = center + out * dualSpan;
                    if (grip.shieldStraps)
                    {
                        const auto bar = rotation * osg::Vec3f(0, 1, 0);
                        goals[i] = turnPalmAroundHandle(original[i], palms[i], bar, depth * .62f - out, ahead);
                        point = center + rotation * (grip.shieldGrips[i] - shieldCenter)
                            - direction(palms[i].normal, goals[i]) * (strapRadius[i] + .65f);
                    }
                    else if (grip.shaft)
                    {
                        auto across = up;
                        if (grip.uprightShaft)
                        {
                            across = lateral ^ ahead;
                            if (across.normalize() < .001f)
                                across = up;
                        }
                        const auto support = i == 0 ? ahead * .85f - across * .3f : across * .82f + ahead * .53f;
                        goals[i] = turnPalmAroundHandle(original[i], palms[i], lateral, support, ahead);
                    }
                    else
                    {
                        osg::Quat align, turn;
                        auto support = grip.shield
                            ? (ahead * (1.f - overheadWeight) - out * (.55f + .45f * overheadWeight))
                            : -out;
                        support.normalize();
                        align.makeRotate(direction(palms[i].normal, original[i]), support);
                        turn.slerp(.85f, osg::Quat(), align);
                        goals[i] = original[i] * osg::Matrixf::rotate(turn);
                    }
                    goals[i].setTrans(point
                        - osg::Matrixf::transform3x3(palms[i].center, goals[i]));
                }
            }
            else
                goals[0].setTrans(goals[0].getTrans() + correction);

            return fitGoals();
        };
        // Refine a collision boundary instead of displaying the coarse search
        // samples. Always reevaluate the accepted side so hands and item share
        // one tested pose; interpolating their final transforms could clip.
        const auto refine = [&](osg::Vec3f blocked, osg::Vec3f safe) {
            for (unsigned step = 0; step < 8 && solvable; ++step)
            {
                const auto midpoint = (blocked + safe) * .5f;
                if (evaluate(midpoint))
                    safe = midpoint;
                else
                    blocked = midpoint;
            }
            return evaluate(safe);
        };
        bool placed = false;
        osg::Vec3f previous;
        if (history)
        {
            previous = mHeldGripPose.offset;
            if (evaluate(previous))
            {
                // Release the avoidance gradually as room opens up. Its view
                // space history follows the player while walking and looking.
                auto goal = previous * float(std::exp(-8. * elapsed));
                if (goal.length2() < .0001f)
                    goal = {};
                placed = evaluate(goal) || refine(goal, previous);
            }
        }
        if (!placed && solvable)
        {
            osg::Vec3f blocked = history ? previous : osg::Vec3f();
            placed = evaluate(blocked);
            if (!placed && history && evaluate(osg::Vec3f()))
                placed = refine(previous, osg::Vec3f());
            if (!placed && solvable && overheadWeight > .25f)
            {
                // While raising or throwing overhead, clear the head/ceiling by
                // shifting forward and upward instead of plunging into the body
                // or teleporting sideways across the view.
                const std::array<osg::Vec3f, 16> overheadCandidates{
                    osg::Vec3f(0.f, 6.f, 0.f), osg::Vec3f(0.f, 12.f, 0.f), osg::Vec3f(0.f, 18.f, 0.f),
                    osg::Vec3f(0.f, 4.f, 6.f), osg::Vec3f(0.f, 10.f, 8.f), osg::Vec3f(0.f, 16.f, 10.f),
                    osg::Vec3f(0.f, 0.f, 6.f), osg::Vec3f(0.f, 0.f, 12.f), osg::Vec3f(0.f, 0.f, 18.f),
                    osg::Vec3f(0.f, 8.f, -4.f), osg::Vec3f(0.f, 14.f, -6.f), osg::Vec3f(0.f, 20.f, -8.f),
                    osg::Vec3f(0.f, 14.f, -12.f), osg::Vec3f(0.f, 20.f, -14.f),
                    osg::Vec3f(0.f, -6.f, 6.f), osg::Vec3f(0.f, -6.f, 12.f)
                };
                for (const auto& candidate : overheadCandidates)
                {
                    if (!solvable)
                        break;
                    if (evaluate(candidate))
                    {
                        placed = refine(osg::Vec3f(), candidate);
                        break;
                    }
                }
            }
            else if (!placed && solvable)
            {
                const osg::Vec3f base = history ? previous : osg::Vec3f();
                osg::Vec3f downBlocked = base;
                for (unsigned attempt = 1; !placed && solvable && attempt <= 16; ++attempt)
                {
                    osg::Vec3f candidate = base;
                    candidate.z() = std::max(-64.f, candidate.z() - float(attempt * 4));
                    if (candidate == downBlocked)
                        break;
                    if (evaluate(candidate))
                        placed = refine(downBlocked, candidate);
                    else
                        downBlocked = candidate;
                }
                // Keep two-handed side avoidance modest so turning near scenery does
                // not pull the far arm across the screen or ping-pong sides.
                const unsigned sideSteps = grip.dual ? 2u : 4u;
                const float firstSide = (history && previous.x() < -.5f) ? -1.f : 1.f;
                for (float side : { firstSide, -firstSide })
                    for (unsigned row = 0; !placed && solvable && row < 2; ++row)
                    {
                        const float z = -12.f - 12.f * float(row);
                        osg::Vec3f sideBlocked(0.f, 0.f, z);
                        for (unsigned col = 0; !placed && solvable && col < sideSteps; ++col)
                        {
                            const osg::Vec3f candidate(side * (12.f + 8.f * float(col)), 0.f, z);
                            if (evaluate(candidate))
                                placed = refine(sideBlocked, candidate);
                            else
                                sideBlocked = candidate;
                        }
                    }
            }
        }
        if (!solvable)
            return HeldGripResult::Waiting;
        if (!placed)
        {
            // Fade the last fitted grip as a whole. Restoring the authored hold
            // here would visibly snap the wrists away from the prop before the
            // opacity reaches zero. Keep the hidden item following the view too.
            if (pickupTransform == mHeldGripPickupTransform && !mHeldGripDisplayPose.empty()
                && std::all_of(mHeldGripDisplayPose.begin(), mHeldGripDisplayPose.end(),
                    [](const auto& entry) { return entry.first.valid(); }))
            {
                for (const auto& [bone, pose] : mHeldGripDisplayPose)
                {
                    mHeldGripSourcePose.emplace_back(bone, bone->getMatrix());
                    bone->setMatrix(pose);
                }
                position = eye + view * mHeldGripPose.item;
                rotation = view * mHeldGripViewRotation;
                updateBounds();
            }
            else
            {
                position = pickupTransform.getTrans();
                rotation = pickupTransform.getRotate();
            }
            return HeldGripResult::Occluded;
        }

        if (history && !throwing)
        {
            // Smooth the solved hand goals, not the prop transform. Retraction
            // and collision-search branches can change even after refining an
            // offset. Refit the arms and revalidate the prop at every trial.
            const auto target = hands;
            const auto targetArms = arms;
            const auto targetPosition = position;
            const auto targetRotation = rotation;
            const auto targetDepth = depth;
            const auto targetClearance = heldClearance;
            const auto viewToWorld = osg::Matrixf::rotate(view) * osg::Matrixf::translate(eye);
            std::array<osg::Matrixf, 2> previousHands;
            float distance = 0.f;
            for (unsigned i = 0; i < count; ++i)
            {
                previousHands[i] = mHeldGripHands[i] * viewToWorld;
                distance = std::max(distance,
                    (osg::Vec3f(target[i].getTrans()) - osg::Vec3f(previousHands[i].getTrans())).length());
            }
            const auto blend = [&](float weight) {
                rotation = targetRotation;
                depth = targetDepth;
                for (unsigned i = 0; i < count; ++i)
                {
                    osg::Quat orientation;
                    orientation.slerp(weight, previousHands[i].getRotate(), target[i].getRotate());
                    goals[i] = osg::Matrixf::rotate(orientation);
                    goals[i].setTrans(previousHands[i].getTrans() * (1.f - weight) + target[i].getTrans() * weight);
                }
                return fitGoals();
            };
            const float maxSpeed = (raiseWeight > 0.f || stowing) ? 320.f : 90.f;
            const float weight = std::min(float(1. - std::exp(-16. * elapsed)),
                float(maxSpeed * elapsed) / std::max(distance, .001f));
            if (!blend(weight))
            {
                // Walking into an obstacle can require faster correction.
                // Keep the nearest tested safe blend instead of easing through
                // a wall. The full target was already found to fit above.
                float blocked = weight, safe = 1.f;
                for (unsigned step = 0; step < 8; ++step)
                {
                    const float midpoint = (blocked + safe) * .5f;
                    if (blend(midpoint))
                        safe = midpoint;
                    else
                        blocked = midpoint;
                }
                if (!blend(safe))
                {
                    // Re-solving an already clamped wrist can differ slightly
                    // at a contact boundary. Preserve the validated target if
                    // no intermediate refit survives that numerical change.
                    arms = targetArms;
                    hands = target;
                    position = targetPosition;
                    rotation = targetRotation;
                    heldClearance = targetClearance;
                }
            }
        }

        const auto setPose = [&](osg::MatrixTransform* bone, const osg::Matrixf& pose) {
            mHeldGripSourcePose.emplace_back(bone, bone->getMatrix());
            bone->setMatrix(pose);
        };
        for (unsigned i = 0; i < count; ++i)
            for (unsigned joint = 0; joint < arms[i].bones.size(); ++joint)
                setPose(arms[i].bones[joint], arms[i].result[joint]);

        if (grip.meleeWeapon)
        {
            // Right hand: dynamically wrap fingers and thumb around the measured handle cylinder
            // (same clearance solver as shieldStraps) so every weapon grip fits cleanly.
            const GripClearance handleClearance{
                position + rotation * grip.weaponHandle,
                rotation * osg::Vec3f(0, 1, 0),
                grip.weaponHandleRadius + .22f,
                false
            };
            const float rightCurl = std::clamp(1.25f - (grip.weaponHandleRadius / palms[0].width) * .55f, .70f, 1.f);
            curlGripFingers(nodes, "Bip01 R Finger", hands[0], palms[0], rightCurl * graspWeight,
                handleClearance, setPose);
            closeGripThumb(nodes, "Bip01 R Finger", hands[0], palms[0], grip.weaponHandleRadius,
                .82f * graspWeight, handleClearance, setPose);

            // Left hand: keep fingers gently open underneath the blade/shaft support plane
            // so fingers never clip through the blade during hold.
            if (count > 1 && holdWeight > .05f)
            {
                const auto lNormal = direction(palms[1].normal, hands[1]);
                const auto leftBladeUnder = palms[1].center * hands[1]
                    + lNormal * 2.15f + direction(palms[1].forward, hands[1]) * .35f;
                const GripClearance bladePlane{ leftBladeUnder, lNormal, 0.f, true };
                curlGripFingers(nodes, "Bip01 L Finger", hands[1], palms[1], .06f * holdWeight,
                    bladePlane, setPose);
            }
        }
        else
            for (unsigned i = 0; i < count; ++i)
            {
                const auto& hand = hands[i];
            const float relativeThickness = grip.thickness / palms[i].width;
            const float curl = fists ? 1.f : grip.shield ? .24f : grip.dual ? .05f : wrapsShaft
                ? std::clamp(1.37f - relativeThickness * .65f, .60f, 1.f)
                : std::clamp(.80f - .20f * relativeThickness, .27f, .64f);
            const char* prefix = i == 0 ? "Bip01 R Finger" : "Bip01 L Finger";
            GripClearance clearance = heldClearance;
            const float thickness = grip.shieldStraps ? strapRadius[i] : grip.thickness;
            if (grip.shieldStraps)
                clearance = { position + rotation * grip.shieldGrips[i],
                    rotation * osg::Vec3f(0, 1, 0), thickness + .38f, false };
            if (grip.narrowEnd)
            {
                osg::Vec3f axis;
                axis[grip.lengthAxis] = 1.f;
                clearance = { position + rotation * grip.contact, rotation * axis, grip.thickness + .43f, false };
            }
            curlGripFingers(nodes, prefix, hand, palms[i], curl * graspWeight, clearance, setPose);
            if (wrapsShaft || grip.shield)
                closeGripThumb(nodes, prefix, hand, palms[i], thickness, (fists ? .84f : .65f) * graspWeight,
                    clearance, setPose);
        }
        if (picking)
        {
            // Leave the item on its surface until the reach arrives, then
            // take it smoothly from its resting pose to the fitted hands.
            const auto carriedContact = position + rotation * pivot;
            const auto pickupPoint = startingContact + (carriedContact - startingContact) * pickupWeight;
            const auto carriedRotation = rotation;
            rotation.slerp(pickupWeight, pickupTransform.getRotate(), carriedRotation);
            position = pickupPoint - rotation * pivot;
        }
        updateBounds();
        mHeldGripDisplayPose.clear();
        for (const auto& [bone, source] : mHeldGripSourcePose)
            if (bone.valid() && std::none_of(mHeldGripDisplayPose.begin(), mHeldGripDisplayPose.end(),
                    [&](const auto& entry) { return entry.first == bone; }))
                mHeldGripDisplayPose.emplace_back(bone, bone->getMatrix());
        mHeldGripViewRotation = view.inverse() * rotation;
        // Cache the completed fit: a later animation transition may restore the
        // source bones before a Lua audit runs on the following frame.
        const auto worldToView = osg::Matrixf::translate(-eye) * osg::Matrixf::rotate(view.inverse());
        for (unsigned i = 0; i < count; ++i)
            mHeldGripHands[i] = hands[i] * worldToView;
        mHeldGripSimulationTime = frameStamp.getSimulationTime();
        mHeldGripPickupTransform = pickupTransform;
        const auto inverseView = view.inverse();
        mHeldGripPose = { frameStamp.getFrameNumber(), time, picking,
            inverseView * avoidanceOffset, inverseView * fittedRetreat,
            inverseView * (osg::Vec3f(hands[0].getTrans()) - eye),
            count > 1 ? inverseView * (osg::Vec3f(hands[1].getTrans()) - eye) : osg::Vec3f(),
            inverseView * (position - eye) };
        return HeldGripResult::Placed;
    }
}
