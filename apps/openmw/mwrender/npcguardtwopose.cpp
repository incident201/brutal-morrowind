#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "griparms.hpp"
#include "actorutil.hpp"
#include "animblendcontroller.hpp"
#include "npcanimation.hpp"
#include "npcguardik.hpp"
#include <components/esm3/loadweap.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>
#include <osg/FrameStamp>
#include <osg/NodeCallback>

namespace MWRender
{
    using namespace NpcGuardIk;
    namespace
    {
        // Measured with the actual native solver: 384 pair evaluations take
        // about 2.2 ms in the release SDK. Remaining work is the final step.
        constexpr unsigned sPairedGoalBudget = 384;

        std::string_view pairedGroup(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return {};
            const auto& inv = actor.getClass().getInventoryStore(actor);
            const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot == inv.end() || slot->getType() != ESM::Weapon::sRecordId)
                return {};
            const auto* type = MWMechanics::getWeaponType(slot->get<ESM::Weapon>()->mBase->mData.mType);
            if (type->mWeaponClass != ESM::WeaponType::Melee || !(type->mFlags & ESM::WeaponType::TwoHanded))
                return {};
            return type->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c";
        }

        struct PairedArmReference
        {
            std::array<osg::Matrixf, 3> rotation;
            osg::Matrixf foreZero;
            osg::Vec3f upperHinge, foreHinge, palmForward, palmLateral, palmMcp;
        };

        bool makePairedRig(const Animation::NodeMap& nodes, const GripArm& original, bool left,
            const osg::Matrixd& actorInverseD, const std::vector<GuardJointSource::Capsule>& body,
            const osg::Vec3f& torso, PairedArmReference& reference, bool calibrate, GuardJointSource& rig,
            osg::Matrixd& metricToWorldD)
        {
            rig.arm = original;
            metricToWorldD = NpcGuardIk::metricToWorldD(original);
            rig.metricToWorld = osg::Matrixf(metricToWorldD);
            rig.metricToActor = osg::Matrixf(metricToWorldD * actorInverseD);
            // captureGuardArm verified a direct chain. Build it in shoulder-parent space:
            // rounding through distant world positions can exceed the grip tolerance
            // and force a new search even for the authored pose.
            rig.arm.world[0] = original.source[0];
            for (unsigned joint = 1; joint < rig.arm.world.size(); ++joint)
                rig.arm.world[joint] = original.source[joint] * rig.arm.world[joint - 1];
            rig.arm.parent.makeIdentity();
            rig.parentInverse.makeIdentity();
            if (calibrate)
            {
                for (unsigned joint = 0; joint < 3; ++joint)
                    reference.rotation[joint] = rotationOnly(original.source[joint]);
                osg::Vec3f upper = original.source[1].getTrans();
                upper.normalize();
                auto fore
                    = osg::Matrixf::transform3x3(osg::Vec3f(original.source[2].getTrans()), reference.rotation[1]);
                fore.normalize();
                auto hinge = upper ^ fore;
                const float flex = std::acos(std::clamp(upper * fore, -1.f, 1.f));
                if (hinge.normalize() < .001f || flex < osg::DegreesToRadians(5.f)
                    || flex > osg::DegreesToRadians(145.f))
                    return false;
                reference.upperHinge = hinge;
                reference.foreHinge = osg::Matrixf::transform3x3(hinge, osg::Matrixf::inverse(reference.rotation[1]));
                reference.foreZero = reference.rotation[1] * osg::Matrixf::rotate(-flex, hinge);
                std::vector<osg::Vec3f> mcp;
                const std::string prefix = left ? "Bip01 L Finger" : "Bip01 R Finger";
                for (int finger = 1; finger <= 4; ++finger)
                    if (const auto found = nodes.find(prefix + std::to_string(finger)); found != nodes.end()
                        && found->second->getNumParents() && found->second->getParent(0) == original.bones[2])
                        mcp.push_back(found->second->getMatrix().getTrans());
                reference.palmForward = {};
                reference.palmLateral = {};
                if (mcp.size() >= 2)
                {
                    for (const auto& point : mcp)
                        reference.palmForward += point;
                    reference.palmMcp = reference.palmForward / float(mcp.size());
                    if (reference.palmForward.normalize() < .001f)
                        return false;
                    reference.palmLateral = mcp.back() - mcp.front();
                }
                else
                {
                    reference.palmForward = osg::Matrixf::transform3x3(
                        rig.arm.world[2].getTrans() - rig.arm.world[1].getTrans(),
                        osg::Matrixf::inverse(rig.arm.world[2]));
                    if (reference.palmForward.normalize() < .001f)
                        reference.palmForward = osg::Vec3f(1, 0, 0);
                    reference.palmMcp = reference.palmForward * 4.f;
                    reference.palmLateral = osg::Vec3f(0, 1, 0);
                }
                reference.palmLateral -= reference.palmForward * (reference.palmLateral * reference.palmForward);
                if (reference.palmLateral.normalize() < .001f)
                {
                    reference.palmLateral = reference.palmForward ^ osg::Vec3f(0, 0, 1);
                    if (reference.palmLateral.normalize() < .001f)
                        reference.palmLateral = reference.palmForward ^ osg::Vec3f(1, 0, 0);
                    if (reference.palmLateral.normalize() < .001f)
                        return false;
                }
            }
            rig.handRotation = reference.rotation[2];
            rig.upperRotation = reference.rotation[0];
            rig.foreZeroRotation = reference.foreZero;
            rig.upperHingeLocal = reference.upperHinge;
            rig.foreHingeLocal = reference.foreHinge;
            rig.palmForward = reference.palmForward;
            rig.palmLateral = reference.palmLateral;
            rig.wristAxis = original.source[2].getTrans();
            if (rig.wristAxis.normalize() < .001f)
                return false;
            rig.upperAxis = osg::Matrixf::transform3x3(osg::Vec3f(original.source[1].getTrans()), rig.upperRotation);
            if (rig.upperAxis.normalize() < .001f)
                return false;
            rig.upperLength = osg::Vec3f(rig.arm.world[1].getTrans() - rig.arm.world[0].getTrans()).length();
            rig.foreLength = osg::Vec3f(rig.arm.world[2].getTrans() - rig.arm.world[1].getTrans()).length();
            rig.body = body;
            auto outward = osg::Vec3f(osg::Vec3d(original.world[0].getTrans()) * actorInverseD) - torso;
            outward.z() = 0.f;
            if (outward.normalize() < .001f)
                outward = osg::Vec3f(left ? -1.f : 1.f, 0, 0);
            rig.outward = osg::Matrixf::transform3x3(outward, osg::Matrixf::inverse(rig.metricToActor));
            rig.outward.normalize();
            return rig.upperLength > .001f && rig.foreLength > .001f;
        }

        osg::Matrixf interpolateItem(const osg::Matrixf& from, const osg::Matrixf& to, float amount)
        {
            osg::Quat rotation;
            rotation.slerp(amount, rotationOnly(from).getRotate(), rotationOnly(to).getRotate());
            auto result = osg::Matrixf::scale(from.getScale()) * osg::Matrixf::rotate(rotation);
            const osg::Vec3f a = from.getTrans(), b = to.getTrans();
            result.setTrans(a + (b - a) * amount);
            return result;
        }

        struct PairedSolution
        {
            std::array<GuardJointPose, 2> arms;
            std::array<float, 2> swivel{ 0.f, 0.f }, pronation{ 0.f, 0.f };
            osg::Matrixf itemActor;
            float gripError = 0.f;
            bool reachable = false, natural = false;
        };

        // With a finite pair limit, zero means that every swivel was ruled
        // out. Unbounded callers count the trials for the refinement budget.
        unsigned solvePairedArm(PairedSolution& result, unsigned side, const GuardJointSource& rig,
            const osg::Matrixf& handFromItem, float swivel, std::optional<float> pronation, float swivelStep,
            double pairLimit = std::numeric_limits<double>::infinity())
        {
            unsigned calls = 0;
            const auto goal = handFromItem * result.itemActor * osg::Matrixf::inverse(rig.metricToActor);
            // The pair is scored without the swivel penalty. Leave room for
            // the largest such penalty when comparing options within one arm.
            constexpr double swivelCost = .005;
            const double limit = pairLimit + 3. * std::abs(swivelStep) * swivelCost;
            double best = std::numeric_limits<double>::infinity();
            for (float step : { 0.f, -1.f, 1.f, -2.f, 2.f, -3.f, 3.f })
            {
                if (swivelStep == 0.f && step != 0.f)
                    break;
                const float offset = step * swivelStep;
                const float angle = swivel + offset;
                const auto fit = prepareGuardJoint(rig, goal, angle);
                ++calls;
                GuardJointPose solution;
                if (pronation)
                    solution = fit.solve(*pronation);
                else if (!fit.trySolve(solution, static_cast<float>(std::min(limit, best))))
                    continue;
                const double score = double(solution.metrics.score()) + std::abs(double(offset)) * swivelCost;
                const bool feasible = solution.metrics.natural() && solution.metrics.reach < .01f;
                if (feasible || score < best)
                {
                    best = score;
                    result.arms[side] = solution;
                    result.swivel[side] = angle;
                    result.pronation[side] = solution.metrics.foreTwist;
                }
                if (feasible)
                    break;
            }
            if (std::isfinite(pairLimit) && !std::isfinite(best))
                return 0;
            return calls;
        }

        void measurePairedGrip(PairedSolution& result, const std::array<GuardJointSource, 2>& rigs,
            const std::array<osg::Matrixf, 2>& handFromItem)
        {
            const auto actualItem = rigs[0].itemToHand * result.arms[0].world[2] * rigs[0].metricToActor;
            const auto actualLeft = result.arms[1].world[2] * rigs[1].metricToActor;
            result.gripError = matrixError(actualLeft * osg::Matrixf::inverse(actualItem), handFromItem[1]);
            result.reachable
                = result.arms[0].metrics.reach < .02f && result.arms[1].metrics.reach < .02f && result.gripError < .02f;
            result.natural = result.reachable && result.arms[0].metrics.natural() && result.arms[1].metrics.natural();
        }

        PairedSolution solvePaired(const std::array<GuardJointSource, 2>& rigs, const osg::Matrixf& itemActor,
            const std::array<osg::Matrixf, 2>& handFromItem, const std::array<float, 2>& swivel,
            const std::optional<std::array<float, 2>>& pronation = {}, float swivelStep = 0.f,
            unsigned* evaluations = nullptr)
        {
            unsigned calls = 0;
            PairedSolution result;
            result.itemActor = itemActor;
            result.swivel = swivel;
            for (unsigned side = 0; side < 2; ++side)
                calls += solvePairedArm(result, side, rigs[side], handFromItem[side], swivel[side],
                    pronation ? std::optional<float>((*pronation)[side]) : std::nullopt, swivelStep);
            measurePairedGrip(result, rigs, handFromItem);
            if (evaluations)
                *evaluations += (calls + 1) / 2;
            return result;
        }

        // Breathe around the actual intercept before applying the impact.
        // Each candidate moves the rigid weapon and solves both hands.
        float moveInterception(const std::array<GuardJointSource, 2>& rigs,
            const std::array<osg::Matrixf, 2>& handFromItem, const osg::Matrixf& reference, const osg::Matrixf& source,
            const osg::Vec3f& witness, const osg::Vec3f& shaft, const osg::Vec3f& incoming, const osg::Vec3f& stroke,
            GuardImpact& impact, float strength, std::array<float, 2>* recoilSwivel, PairedSolution& goal,
            unsigned& evaluations)
        {
            const auto follow = (osg::Matrixf::inverse(rotationOnly(reference)) * rotationOnly(source)).getRotate();
            const float angle = rotationDistanceDegrees(osg::Quat(), follow);
            // The authored guard keeps breathing under the impact. Fade that
            // drift out at peak load so it cannot cancel the blade turn or
            // push the wrists past the limit chosen at first contact.
            const float idle = 1.f - strength;
            const float weight = idle * std::min(1.f, 10.f / std::max(angle, .01f));
            const osg::Vec3f anchor = witness * goal.itemActor;
            const float travel
                = std::clamp(osg::Vec3f(source.getTrans() - reference.getTrans()) * incoming, -1.5f, 1.5f);
            for (float scale : { 1.f, .5f, .25f })
            {
                osg::Quat turn;
                turn.slerp(weight * scale, osg::Quat(), follow);
                const auto rotation = osg::Matrixf::rotate(turn);
                const float offset = idle * travel * scale;
                const auto item = goal.itemActor * osg::Matrixf::translate(-anchor) * rotation
                    * osg::Matrixf::translate(anchor + incoming * offset);
                auto pose = solvePaired(rigs, item, handFromItem, goal.swivel, goal.pronation, 0.f, &evaluations);
                if (pose.natural)
                {
                    goal = pose;
                    break;
                }
            }
            if (strength > 0.f)
            {
                const auto grip = (osg::Vec3f(handFromItem[0].getTrans()) + handFromItem[1].getTrans()) * .5f;
                impact.deflect(
                    strength, witness * goal.itemActor, grip * goal.itemActor,
                    osg::Matrixf::transform3x3(shaft, goal.itemActor), incoming, stroke, 12.f,
                    [&](const osg::Matrixf& delta, float fraction) {
                        // At low intercepts the two wrists can be at opposite
                        // limits. Test a small elbow swivel at the peak once.
                        // Follow that same path back, without changing poles.
                        auto swivel = goal.swivel;
                        if (recoilSwivel)
                            for (unsigned side = 0; side < 2; ++side)
                                swivel[side] += (*recoilSwivel)[side] * fraction;
                        const float step = recoilSwivel && fraction == 0.f ? 4.f : 0.f;
                        auto pose = solvePaired(
                            rigs, goal.itemActor * delta, handFromItem, swivel, goal.pronation, step, &evaluations);
                        if (!pose.natural)
                            return false;
                        if (fraction > 0.f)
                            goal = pose;
                        else if (recoilSwivel)
                            for (unsigned side = 0; side < 2; ++side)
                                (*recoilSwivel)[side] = pose.swivel[side] - goal.swivel[side];
                        return true;
                    },
                    10.f);
            }
            return (witness * goal.itemActor - anchor) * incoming;
        }

        struct WideHeadStyle
        {
            bool active = false;
            std::array<osg::Vec3f, 2> palmMcp;
        };

        float wideHeadElbowHeight(const GuardJointSource& rig, const GuardJointPose& pose)
        {
            return (osg::Vec3f(pose.world[1].getTrans()) * rig.metricToActor).z()
                - (osg::Vec3f(pose.world[0].getTrans()) * rig.metricToActor).z();
        }

        float wideHeadPalmAngle(const GuardJointSource& rig, const GuardJointPose& pose, const osg::Vec3f& palmMcp)
        {
            const osg::Vec3f elbow = pose.world[1].getTrans() * rig.metricToActor,
                             wrist = pose.world[2].getTrans() * rig.metricToActor,
                             grip = palmMcp * pose.world[2] * rig.metricToActor;
            auto fore = wrist - elbow;
            auto palm = grip - wrist;
            if (fore.normalize() < .001f || palm.normalize() < .001f)
                return 180.f;
            return osg::RadiansToDegrees(std::acos(std::clamp(fore * palm, -1.f, 1.f)));
        }

        bool wideHeadArmPreferred(const GuardJointSource& rig, const GuardJointPose& pose, const osg::Vec3f& palmMcp)
        {
            const osg::Vec3f elbow = pose.world[1].getTrans() * rig.metricToActor,
                             shoulder = pose.world[0].getTrans() * rig.metricToActor,
                             grip = palmMcp * pose.world[2] * rig.metricToActor;
            return wideHeadElbowHeight(rig, pose) <= 4.f && pose.metrics.wristSwing <= 30.f
                && std::abs(pose.metrics.palmFlex) <= 40.f && wideHeadPalmAngle(rig, pose, palmMcp) <= 40.f
                && (grip.z() <= shoulder.z() - 3.f || elbow.z() <= grip.z() + 1.f);
        }

        double wideHeadArmCost(const GuardJointSource& rig, const GuardJointPose& pose, const osg::Vec3f& palmMcp)
        {
            const float high = std::max(wideHeadElbowHeight(rig, pose) - 2.f, 0.f);
            const float bent = std::max(wideHeadPalmAngle(rig, pose, palmMcp) - 30.f, 0.f);
            return high * high * 3. + bent * bent * .03;
        }

        // Rank the actual palm and elbow, rather than accepting the first
        // anatomically legal swivel with the elbow folded over the forehead.
        // The zero/explicit calls are counted together as one pair evaluation.
        std::optional<PairedSolution> solveWideHeadEndpoint(const std::array<GuardJointSource, 2>& rigs,
            const osg::Matrixf& itemActor, const std::array<osg::Matrixf, 2>& handFromItem, const WideHeadStyle& style,
            unsigned& evaluations, unsigned limit, bool coarseOnly = false)
        {
            PairedSolution result;
            result.itemActor = itemActor;
            result.gripError = 1000.f;
            for (unsigned side = 0; side < 2; ++side)
            {
                const auto goal = handFromItem[side] * itemActor * osg::Matrixf::inverse(rigs[side].metricToActor);
                float best = std::numeric_limits<float>::infinity();
                bool selected = false, bestFeasible = false, bestPreferred = false;
                const float sign = side ? 1.f : -1.f;
                unsigned sampled = 0;
                for (float angle : { 60.f, 75.f, 45.f, 90.f, 30.f, 15.f, 0.f, 105.f, -30.f, -60.f, -90.f })
                {
                    if (coarseOnly && sampled++ >= 4)
                        break;
                    if (evaluations >= limit)
                        break;
                    const float swivel = angle * sign;
                    const auto fit = prepareGuardJoint(rigs[side], goal, swivel);
                    const auto zero = fit.solve(0.f);
                    ++evaluations;
                    const float lower = std::max(-39.9f, zero.metrics.wristTwist - 44.9f),
                                upper = std::min(39.9f, zero.metrics.wristTwist + 44.9f);
                    if (lower > upper)
                        continue;
                    const float pronation = std::clamp(0.f, lower, upper);
                    const auto pose = pronation == 0.f ? zero : fit.solve(pronation);
                    const bool feasible = pose.metrics.natural() && pose.metrics.reach < .02f;
                    const bool preferred = feasible && wideHeadArmPreferred(rigs[side], pose, style.palmMcp[side]);
                    const float cost = pose.metrics.score() + wideHeadArmCost(rigs[side], pose, style.palmMcp[side]);
                    if (!selected || (preferred && !bestPreferred)
                        || (preferred == bestPreferred
                            && ((feasible && !bestFeasible) || (feasible == bestFeasible && cost < best))))
                    {
                        selected = true;
                        best = cost;
                        bestFeasible = feasible;
                        bestPreferred = preferred;
                        result.arms[side] = pose;
                        result.swivel[side] = swivel;
                        result.pronation[side] = pronation;
                    }
                    if (preferred)
                        break;
                }
                if (!selected || (coarseOnly && !bestPreferred))
                    return std::nullopt;
            }
            const auto actual = rigs[0].itemToHand * result.arms[0].world[2] * rigs[0].metricToActor;
            result.gripError = matrixError(
                result.arms[1].world[2] * rigs[1].metricToActor * osg::Matrixf::inverse(actual), handFromItem[1]);
            result.reachable
                = result.arms[0].metrics.reach < .02f && result.arms[1].metrics.reach < .02f && result.gripError < .02f;
            result.natural = result.reachable && result.arms[0].metrics.natural() && result.arms[1].metrics.natural();
            return result;
        }

        // Continue each elbow from the last published pose while both hands
        // follow the rigid item. Elbow swivel need not interpolate linearly.
        bool solvePairedStep(const std::array<GuardJointSource, 2>& rigs, const osg::Matrixf& itemActor,
            const std::array<osg::Matrixf, 2>& handFromItem, const WideHeadStyle& style, const PairedSolution& previous,
            const std::array<std::array<osg::Quat, 3>, 2>& previousRotations, float duration, bool urgent,
            bool clashGuard, unsigned& evaluations, PairedSolution& result)
        {
            const float upperSpeed = clashGuard ? 680.f : urgent ? 420.f : 240.f;
            const float lowerSpeed = clashGuard ? 940.f : urgent ? 600.f : 360.f;
            result.itemActor = itemActor;
            unsigned calls = 0;
            for (unsigned side = 0; side < 2; ++side)
            {
                const auto goal = handFromItem[side] * itemActor * osg::Matrixf::inverse(rigs[side].metricToActor);
                float best = std::numeric_limits<float>::infinity();
                bool selected = false;
                // Drift of the torso may temporarily move an existing pose
                // outside the style preference. Permit a continuous recovery;
                // all actual joint/body limits remain mandatory.
                const float heightLimit = std::max(4.f, wideHeadElbowHeight(rigs[side], previous.arms[side]));
                const float palmLimit
                    = std::max(45.f, wideHeadPalmAngle(rigs[side], previous.arms[side], style.palmMcp[side]));
                // Try the previous elbow angle first. A stationary guard often
                // already has a zero-cost solution for both arms.
                float shoulderDistance = 0.f;
                const float speedLimit = upperSpeed * duration + .05f;
                float swivelLimit = 12.f;
                for (int step = 0; step <= 24; ++step)
                {
                    const int offset = step % 2 == 0 ? step / 2 : -(step + 1) / 2;
                    if (std::abs(offset) > swivelLimit)
                        break;
                    const float swivel = previous.swivel[side] + offset;
                    const auto fit = prepareGuardJoint(rigs[side], goal, swivel);
                    const auto zero = fit.solve(0.f);
                    ++calls;
                    if (step == 0)
                    {
                        // At fixed reach the entire upper arm rotates around
                        // the shoulder-wrist axis by exactly the swivel offset.
                        // Triangle inequality bounds which offsets can still
                        // meet the speed limit or improve the current score.
                        shoulderDistance
                            = rotationDistanceDegrees(previousRotations[side][0], zero.local[0].getRotate());
                        swivelLimit = shoulderDistance + speedLimit + .1f;
                        if (zero.metrics.reach > .03f)
                            break;
                    }
                    const float lower = std::max(-39.9f, zero.metrics.wristTwist - 44.9f),
                                upper = std::min(39.9f, zero.metrics.wristTwist + 44.9f);
                    if (lower > upper)
                        continue;
                    const float pronation = std::clamp(previous.pronation[side], lower, upper);
                    const auto pose = pronation == 0.f ? zero : fit.solve(pronation);
                    if (pronation != 0.f)
                        ++calls;
                    if (!pose.metrics.natural() || pose.metrics.reach >= .02f
                        || (style.active && (wideHeadElbowHeight(rigs[side], pose) > heightLimit
                            || wideHeadPalmAngle(rigs[side], pose, style.palmMcp[side]) > palmLimit)))
                        continue;
                    float cost = 0.f;
                    bool speedOk = true;
                    for (unsigned joint = 0; joint < 3; ++joint)
                    {
                        const float change
                            = rotationDistanceDegrees(previousRotations[side][joint], pose.local[joint].getRotate());
                        speedOk = speedOk && change <= (joint ? lowerSpeed : upperSpeed) * duration + .05f;
                        cost += change * change;
                    }
                    // Leave the wrist a little room for torso motion. Hugging
                    // the hard limit can strand the next step outside it even
                    // when the final two-handed pose is reachable.
                    const float margin = std::min(40.f - pose.metrics.wristSwing, 60.f - std::abs(pose.metrics.palmFlex));
                    const float excess = std::max(0.f, 3.f - margin);
                    cost += excess * excess;
                    if (speedOk && cost < best)
                    {
                        best = cost;
                        swivelLimit = shoulderDistance + std::min(speedLimit, std::sqrt(best)) + .1f;
                        selected = true;
                        result.arms[side] = pose;
                        result.swivel[side] = swivel;
                        result.pronation[side] = pronation;
                        if (cost < .001f)
                            break;
                    }
                }
                if (!selected)
                {
                    evaluations += (calls + 1) / 2;
                    return false;
                }
            }
            evaluations += (calls + 1) / 2;
            const auto actual = rigs[0].itemToHand * result.arms[0].world[2] * rigs[0].metricToActor;
            result.gripError = matrixError(
                result.arms[1].world[2] * rigs[1].metricToActor * osg::Matrixf::inverse(actual), handFromItem[1]);
            result.reachable
                = result.arms[0].metrics.reach < .02f && result.arms[1].metrics.reach < .02f && result.gripError < .02f;
            result.natural = result.reachable && result.arms[0].metrics.natural() && result.arms[1].metrics.natural();
            return result.natural;
        }

        double pairedViolation(const PairedSolution& pose)
        {
            double result = double(pose.gripError) * pose.gripError * 1000.;
            for (const auto& arm : pose.arms)
            {
                for (float violation : arm.metrics.hardViolations())
                    result += double(violation) * violation;
                result += double(arm.metrics.reach) * arm.metrics.reach * 10000.;
            }
            return result;
        }

        float pairedHeadStyle(const std::array<GuardJointSource, 2>& rigs, const osg::Vec3f& targetActor)
        {
            float shoulderHeight = 0.f;
            for (const auto& rig : rigs)
                shoulderHeight += (osg::Vec3f(rig.arm.world[0].getTrans()) * rig.metricToActor).z() * .5f;
            return std::clamp((targetActor.z() - shoulderHeight + 5.f) / 10.f, 0.f, 1.f);
        }

        float pairedForearmHeadGap(const GuardJointSource& rig, const GuardJointPose& arm)
        {
            if (rig.body.empty())
                return 100.f;
            const auto& head = rig.body.back();
            const auto axis = head.to - head.from;
            const osg::Vec3f elbow = arm.world[1].getTrans() * rig.metricToActor;
            const osg::Vec3f wrist = arm.world[2].getTrans() * rig.metricToActor;
            float result = 100.f;
            for (float fraction : { .25f, .5f, .75f })
            {
                const auto point = elbow + (wrist - elbow) * fraction;
                const float along = std::clamp((point - head.from) * axis / std::max(axis.length2(), .001f), 0.f, 1.f);
                result = std::min(result, (point - head.from - axis * along).length() - head.radius - 2.5f);
            }
            return result;
        }

        double pairedStyleCost(const std::array<GuardJointSource, 2>& rigs, const PairedSolution& pose, float headStyle,
            const WideHeadStyle* wideStyle = nullptr)
        {
            double result = 0.;
            for (unsigned side = 0; side < 2; ++side)
            {
                const auto& arm = pose.arms[side];
                const auto& m = arm.metrics;
                result += m.wristSwing * m.wristSwing * .02 + m.wristTwist * m.wristTwist * .005
                    + m.upperTwist * m.upperTwist * .002 + m.palmFlex * m.palmFlex * .005;
                const float lateral = std::max(std::abs(m.palmSide) - 20.f, 0.f);
                const float clearance = std::max(4.f - m.clearance, 0.f);
                result += lateral * lateral * .03 + clearance * clearance * .2;
                const osg::Vec3f elbow = arm.world[1].getTrans() * rigs[side].metricToActor;
                const osg::Vec3f wrist = arm.world[2].getTrans() * rigs[side].metricToActor;
                const float fold = std::max(elbow.z() - wrist.z() + 2.f, 0.f);
                const float face = std::max(3.f - pairedForearmHeadGap(rigs[side], arm), 0.f);
                result += headStyle * .5 * (fold * fold + face * face);
                if (wideStyle && wideStyle->active)
                    result += headStyle * wideHeadArmCost(rigs[side], arm, wideStyle->palmMcp[side]);
            }
            return result;
        }

        bool pairedPreferredStyle(const std::array<GuardJointSource, 2>& rigs, const PairedSolution& pose,
            float headStyle, const WideHeadStyle* wideStyle = nullptr)
        {
            if (!pose.natural)
                return false;
            if (headStyle <= 0.f)
                return true;
            // This is a goal preference for high guards, not a relaxation of
            // the anatomical limiter. Hold a safe partial guard while refining
            // instead of folding a forearm over the face to get exact contact.
            for (unsigned side = 0; side < 2; ++side)
            {
                const auto& arm = pose.arms[side];
                const osg::Vec3f elbow = arm.world[1].getTrans() * rigs[side].metricToActor;
                const osg::Vec3f wrist = arm.world[2].getTrans() * rigs[side].metricToActor;
                if (wideStyle && wideStyle->active)
                {
                    if (!wideHeadArmPreferred(rigs[side], arm, wideStyle->palmMcp[side]))
                        return false;
                }
                else if (elbow.z() > wrist.z() || arm.metrics.wristSwing > 30.f
                    || std::abs(arm.metrics.palmFlex) > 40.f)
                    return false;
            }
            return true;
        }

        struct PairedGoalQuality
        {
            PairedSolution pose;
            double cost = 0.;
            bool ready = false;
        };

        PairedGoalQuality assessPairedGoal(const std::array<GuardJointSource, 2>& rigs, const osg::Matrixf& itemActor,
            const std::array<osg::Matrixf, 2>& handFromItem, const std::array<float, 2>& swivel,
            const std::array<float, 2>& pronation, const osg::Matrixf& fromItem, const std::array<float, 2>& fromSwivel,
            const std::array<float, 2>& fromPronation, float headStyle, unsigned& evaluations,
            const WideHeadStyle* wideStyle, bool useElbowContinuation)
        {
            PairedGoalQuality result;
            result.pose = solvePaired(rigs, itemActor, handFromItem, swivel, pronation);
            ++evaluations;
            result.cost
                = pairedViolation(result.pose) * 10000. + pairedStyleCost(rigs, result.pose, headStyle, wideStyle);
            if (useElbowContinuation)
            {
                // Validate the actual elbow continuation when publishing each step.
                // A linear swivel corridor is not a constraint of that motion.
                result.ready = pairedPreferredStyle(rigs, result.pose, headStyle, wideStyle);
                return result;
            }
            bool connected = true;
            // Endpoints alone do not prove that both arms can follow the same
            // rigid item. Include the actual interpolation family in the fit.
            for (float fraction : { .125f, .25f, .375f, .5f, .625f, .75f, .875f })
            {
                std::array<float, 2> pathSwivel, pathPronation;
                for (unsigned side = 0; side < 2; ++side)
                {
                    pathSwivel[side] = fromSwivel[side] + (swivel[side] - fromSwivel[side]) * fraction;
                    pathPronation[side] = fromPronation[side] + (pronation[side] - fromPronation[side]) * fraction;
                }
                const auto path = solvePaired(
                    rigs, interpolateItem(fromItem, itemActor, fraction), handFromItem, pathSwivel, pathPronation);
                ++evaluations;
                connected = connected && path.natural;
                result.cost += pairedViolation(path) * 10000.;
            }
            result.ready = connected && pairedPreferredStyle(rigs, result.pose, headStyle, wideStyle);
            return result;
        }
    }

    struct WeaponActorAnimation::NpcTwoHandGuardPose
    {
        struct Callback : osg::NodeCallback
        {
            osg::observer_ptr<WeaponActorAnimation> owner;
            explicit Callback(WeaponActorAnimation* animation)
                : owner(animation)
            {
            }
            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                osg::ref_ptr<WeaponActorAnimation> animation;
                const bool update
                    = visitor && visitor->getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR && owner.lock(animation);
                if (update)
                    animation->restoreNpcTwoHandGuardPose();
                traverse(node, visitor);
                if (update)
                {
                    animation->applyHitPose();
                    animation->fitNpcTwoHandGuardPose(*visitor);
                }
            }
        };
        bool enabled = false, urgent = false, releasing = false, published = false, referenceReady = false;
        bool snapshot = false, cache = false, cachedNatural = false, wideHeadMode = false;
        bool cachedExplicitPronation = false, refining = false, refinementFinished = false;
        bool refinementSweepImproved = false;
        float pendingDuration = 0.f, pendingElapsed = 0.f, weight = 0.f, releaseElapsed = 0.f;
        osg::Vec3f target, incoming, stroke, cachedTarget, cachedDirection, axis;
        osg::observer_ptr<osg::Node> root, item;
        osg::ref_ptr<Callback> callback;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> source;
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        GuardSurfaces surfaces;
        std::vector<osg::Vec3f> witnesses, material;
        std::array<PairedArmReference, 2> reference;
        osg::Matrixf referenceItemActor, leftFromItem, currentItemActor, lastSourceItemActor, releaseDelta;
        osg::Matrixf snapshotItemWorld, snapshotItemActor;
        unsigned snapshotFrame = 0, cachedWitness = 0;
        osg::Quat cachedTurn;
        osg::Quat refinementBaseTurn;
        std::array<float, 8> refinementParameters{};
        unsigned refinementStep = 0, refinementCoordinate = 0, refinementIteration = 0;
        std::array<osg::Matrixf, 2> cachedMetricToActor;
        float cachedOffset = 8.f, maxOffset = 40.f, cachedMaxOffset = 40.f;
        GuardImpact impact;
        struct HeldContact
        {
            osg::Matrixf item, source;
            std::array<float, 2> swivel, pronation;
            unsigned witness;
            std::array<float, 2> recoilSwivel{};
        };
        std::optional<HeldContact> heldContact;
        std::array<float, 2> currentSwivel{ 0.f, 0.f }, currentPronation{ 0.f, 0.f }, cachedSwivel{ 0.f, 0.f };
        std::array<float, 2> cachedPronation{ 0.f, 0.f };
        std::array<std::array<osg::Quat, 3>, 2> publishedRotations;
        explicit NpcTwoHandGuardPose(WeaponActorAnimation* animation)
            : callback(new Callback(animation))
        {
        }
    };

    bool WeaponActorAnimation::usesNpcTwoHandGuard() const
    {
        return !pairedGroup(mPtr).empty();
    }

    void WeaponActorAnimation::requestNpcGuardRigAudit()
    {
        clearNpcGuardRigAudit(false);
        mNpcGuardRigAuditRequested.store(true, std::memory_order_release);
    }

    std::optional<WeaponActorAnimation::NpcGuardRigAudit> WeaponActorAnimation::getNpcGuardRigForAudit() const
    {
        std::lock_guard<std::mutex> lock(mNpcGuardRigAuditMutex);
        return mNpcGuardRigAudit;
    }

    void WeaponActorAnimation::setNpcTwoHandGuardTarget(bool enabled, const osg::Vec3f& point, const osg::Vec3f& direction,
        const osg::Vec3f& stroke)
    {
        const bool urgent = gPendingTwoHandGuardUrgent;
        enabled = enabled && finite(point) && finite(direction) && direction.length2() > .01f;
        if (!mNpcTwoHandGuardPose)
        {
            if (!enabled)
                return;
            mNpcTwoHandGuardPose = std::make_shared<NpcTwoHandGuardPose>(this);
        }
        auto& pose = *mNpcTwoHandGuardPose;
        if (!enabled && pose.enabled && pose.published)
        {
            pose.refining = false;
            pose.releasing = true;
            pose.releaseElapsed = 0.f;
            pose.releaseDelta = osg::Matrixf::inverse(pose.lastSourceItemActor) * pose.currentItemActor;
        }
        if (enabled)
        {
            if (!pose.enabled)
                pose.impact = { mPtr.getClass().getCreatureStats(mPtr).mBrutalGuardBlocks };
            if (!pose.enabled && !pose.published && !pose.releasing)
            {
                // A completed release belongs to ordinary native animation.
                // Re-enter from the next fully blended authored paired pose,
                // rather than reusing a finished attack's item/arm state.
                pose.referenceReady = pose.cache = pose.refining = pose.refinementFinished = false;
                pose.cachedExplicitPronation = false;
                pose.weight = 0.f;
                clearNpcGuardRigAudit(false);
            }
            pose.releasing = false;
            pose.urgent = urgent;
            pose.target = point;
            pose.incoming = direction;
            pose.stroke = finite(stroke) ? stroke : osg::Vec3f();
            // Leave room between the interception and the attacker's head.
            // Re-evaluate the distance even on a cached guard as they close.
            pose.maxOffset = std::clamp(pose.incoming.normalize() - 28.f, 8.f, 40.f);
        }
        else
            pose.urgent = false;
        pose.enabled = enabled;
        updateNpcTwoHandGuardPose(0.f);
    }

    void WeaponActorAnimation::updateNpcTwoHandGuardPose(float duration)
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool wristWoundEligible = stats.mWristWound.active() && isWorldActor()
            && mPtr != MWMechanics::getPlayer() && Settings::game().mDarkMessiahNpcCombat
            && !Settings::game().mBrutalClassicNpcAnimations && !stats.isDead() && !stats.getKnockedDown()
            && !isRagdollPose() && !stats.isParalyzed() && !stats.inPairedAnimation();
        if (wristWoundEligible)
        {
            clearNpcGuardPose();
            if (!mNpcTwoHandGuardPose)
                mNpcTwoHandGuardPose = std::make_shared<NpcTwoHandGuardPose>(this);
        }
        if (!mNpcTwoHandGuardPose)
            return;
        auto& pose = *mNpcTwoHandGuardPose;
        if (!pose.referenceReady && !pose.enabled && !pose.releasing && !wristWoundEligible)
        {
            clearNpcTwoHandGuardPose();
            return;
        }
        pose.pendingDuration += std::clamp(duration, 0.f, .05f);
        pose.pendingElapsed += std::max(duration, 0.f);
        if (osg::ref_ptr<osg::Node> oldRoot; !pose.root.lock(oldRoot) || oldRoot.get() != mObjectRoot.get())
        {
            clearNpcGuardRigAudit();
            restoreNpcTwoHandGuardPose();
            if (oldRoot)
                oldRoot->removeUpdateCallback(pose.callback);
            pose.root = mObjectRoot.get();
            pose.item = nullptr;
            pose.referenceReady = pose.published = pose.cache = pose.releasing = false;
            pose.refining = pose.refinementFinished = pose.cachedExplicitPronation = false;
            pose.weight = 0.f;
            if (mObjectRoot)
                mObjectRoot->addUpdateCallback(pose.callback);
        }
    }

    void WeaponActorAnimation::restoreNpcTwoHandGuardPose()
    {
        if (!mNpcTwoHandGuardPose)
            return;
        for (const auto& [bone, matrix] : mNpcTwoHandGuardPose->source)
            if (osg::ref_ptr<osg::MatrixTransform> ref; bone.lock(ref))
                ref->setMatrix(matrix);
        if (!mNpcTwoHandGuardPose->source.empty() && mSkeleton)
            mSkeleton->bumpPoseVersion();
        mNpcTwoHandGuardPose->source.clear();
    }

    void WeaponActorAnimation::clearNpcTwoHandGuardPose()
    {
        if (!mNpcTwoHandGuardPose)
            return;
        clearNpcGuardRigAudit();
        restoreNpcTwoHandGuardPose();
        if (osg::ref_ptr<osg::Node> root; mNpcTwoHandGuardPose->root.lock(root))
            root->removeUpdateCallback(mNpcTwoHandGuardPose->callback);
        mNpcTwoHandGuardPose.reset();
        mNpcGuardGeometry = {};
    }

    void WeaponActorAnimation::fitNpcTwoHandGuardPose(osg::NodeVisitor& visitor)
    {
        if (!mNpcTwoHandGuardPose)
            return;
        auto& pose = *mNpcTwoHandGuardPose;
        auto& audit = mNpcGuardGeometry;
        audit = {};
        audit.twoHanded = true;
        audit.enabled = pose.enabled;
        audit.frame = visitor.getTraversalNumber();
        pose.snapshot = false;
        const float duration = std::exchange(pose.pendingDuration, 0.f),
                    elapsed = std::exchange(pose.pendingElapsed, 0.f);
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.mWristWound.active())
        {
            // The same post-blend callback that owns a two-handed guard now
            // owns the recoil. No guard release or weapon IK may follow it.
            pose.enabled = pose.releasing = pose.published = false;
            if (mPtr == MWMechanics::getPlayer() || !isWorldActor()
                || !Settings::game().mDarkMessiahNpcCombat || Settings::game().mBrutalClassicNpcAnimations
                || stats.isDead() || stats.getKnockedDown() || isRagdollPose() || stats.isParalyzed()
                || stats.inPairedAnimation())
                return;
            const float age = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime()
                - stats.mWristWound.mStart;
            const float t = std::clamp((age - .25f) / .95f, 0.f, 1.f);
            if (t <= 0.f)
                return;
            const float close = t * t * (3.f - 2.f * t);
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0);
            const osg::Vec3f right(forward.y(), -forward.x(), 0), up(0, 0, 1);
            const auto finishWristPose = [&] {
                if (!pose.source.empty())
                {
                    if (mSkeleton)
                        mSkeleton->bumpPoseVersion();
                    refreshBoundsAfterPose(mObjectRoot.get(), visitor);
                }
            };
            const auto pitch = [&](const char* name, float angle) {
                const auto bone = getNodeMap().find(name);
                const auto matrix = getBoneWorldMatrix(name);
                if (bone == getNodeMap().end() || !matrix)
                    return;
                pose.source.emplace_back(bone->second, bone->second->getMatrix());
                const auto pivot = matrix->getTrans();
                setBoneWorldMatrix(name, *matrix * osg::Matrixf::translate(-pivot)
                    * osg::Matrixf::rotate(-angle * close, right) * osg::Matrixf::translate(pivot));
            };
            pitch("Bip01 Spine1", .14f + .035f * std::sin(age * 5.f));
            pitch("Bip01 Head", .33f + .12f * std::sin(age * 2.4f));
            const auto l = getBoneWorldMatrix("Bip01 L UpperArm"), r = getBoneWorldMatrix("Bip01 R UpperArm");
            if (!l || !r)
            {
                finishWristPose();
                return;
            }
            const osg::Vec3f center = (l->getTrans() + r->getTrans()) * .5f;
            const float scale = std::clamp(float((l->getTrans() - r->getTrans()).length()) / 23.f, .75f, 1.35f);
            const float recoil = std::clamp(1.7f - age, 0.f, 1.f);
            const auto hold = center + (forward * (17.f + recoil * 5.f)
                - up * (11.f + 1.f * std::sin(5.f * age) - recoil * 4.f)
                + right * (.9f * std::sin(3.2f * age))) * scale;
            std::array<osg::Matrixf, 2> goals;
            GripArmLimits limits;
            for (unsigned i = 0; i < 2; ++i)
            {
                const auto wrist = getBoneWorldMatrix(i ? "Bip01 L Hand" : "Bip01 R Hand");
                if (!wrist)
                {
                    finishWristPose();
                    return;
                }
                const float sign = i ? -1.f : 1.f;
                const auto target = hold + (right * (sign * -.7f) + up * (sign * (1.7f + .24f * std::sin(age * 21.f)))) * scale;
                goals[i].makeTranslate((target - wrist->getTrans()) * close);
                limits.elbows[i] = { right * (sign * .7f) - up - forward * .3f, 3.14f * close };
            }
            float clamp = 0;
            std::array<GripArm, 2> arms;
            if (solveGripArms(getNodeMap(), {}, [](auto* bone) { return bone->getMatrix(); },
                    arms, clamp, limits, &goals))
                for (auto& arm : arms)
                    for (unsigned j = 0; j < 3; ++j)
                    {
                        pose.source.emplace_back(arm.bones[j], arm.source[j]);
                        arm.bones[j]->setMatrix(arm.result[j]);
                    }
            finishWristPose();
            return;
        }
        if (!pose.enabled && !pose.releasing)
            return;
        if (mPtr == MWMechanics::getPlayer() || !isWorldActor()
            || !Settings::game().mDarkMessiahNpcCombat || Settings::game().mBrutalClassicNpcAnimations || stats.isDead()
            || stats.getKnockedDown() || stats.isParalyzed() || isRagdollPose() || stats.inPairedAnimation()
            || (stats.getHitRecovery() && !stats.mBrutalNpcGuardRequested))
        {
            pose.enabled = pose.releasing = pose.published = false;
            pose.weight = 0.f;
            audit.enabled = false;
            clearNpcGuardRigAudit();
            return;
        }
        osg::Node* item = getWeaponsShown() ? getWeaponNode() : nullptr;
        const auto itemWorldD = nodeWorldD(item), actorWorldD = nodeWorldD(mPtr.getRefData().getBaseNode());
        if (!itemWorldD || !actorWorldD)
        {
            pose.published = false;
            return;
        }
        osg::Matrixd actorInverseD;
        if (!actorInverseD.invert(*actorWorldD))
        {
            pose.published = false;
            return;
        }
        const std::optional<osg::Matrixf> itemWorld(*itemWorldD), actorWorld(*actorWorldD);
        const osg::Matrixf actorInverse(actorInverseD);
        if (pose.item.get() != item)
        {
            clearNpcGuardRigAudit();
            pose.item = item;
            pose.referenceReady = pose.published = pose.cache = pose.releasing = false;
            pose.refining = pose.refinementFinished = pose.cachedExplicitPronation = false;
            pose.weight = 0.f;
            GuardMeshVisitor mesh(item);
            item->accept(mesh);
            pose.triangles = std::move(mesh.triangles);
            pose.surfaces = std::move(mesh.surfaces);
            pose.witnesses.clear();
            pose.material.clear();
            if (!mesh.bounds.valid() || pose.triangles.empty())
                return;
            const auto span = mesh.bounds._max - mesh.bounds._min;
            unsigned axis = 0;
            for (unsigned i = 1; i < 3; ++i)
                if (span[i] > span[axis])
                    axis = i;
            pose.axis = {};
            pose.axis[axis] = 1.f;
            const bool wide = pairedGroup(mPtr) == "brutal_weapon_guard_2w";
            const float low = mesh.bounds._min[axis], high = mesh.bounds._max[axis];
            const float tip = std::abs(high) >= std::abs(low) ? high : low;
            if (tip < 0.f)
                pose.axis[axis] = -1.f;
            for (float fraction : { .5f, .35f, .65f, .2f, .8f, .1f, .9f })
            {
                auto desired = mesh.bounds.center();
                desired[axis] = wide ? low + (high - low) * fraction : tip * fraction;
                if (const auto witness = materialWitness(pose.triangles, desired, pose.axis,
                        -std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()))
                    pose.witnesses.push_back(*witness);
            }
            pose.material = pose.witnesses;
            for (unsigned coordinate = 0; coordinate < 3; ++coordinate)
                for (float value : { mesh.bounds._min[coordinate], mesh.bounds._max[coordinate] })
                {
                    auto desired = mesh.bounds.center();
                    desired[coordinate] = value;
                    if (const auto point = materialWitness(pose.triangles, desired, pose.axis,
                            -std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()))
                        pose.material.push_back(*point);
                }
        }
        if (pose.enabled)
            audit.impactWeight = pose.impact.advance(stats.mBrutalGuardBlocks, elapsed);
        if (audit.impactWeight == 0.f || !pose.published)
            pose.heldContact.reset();
        if (pose.witnesses.empty())
            return;
        pose.snapshot = true;
        pose.snapshotItemWorld = *itemWorld;
        pose.snapshotItemActor = osg::Matrixf(*itemWorldD * actorInverseD);
        pose.snapshotFrame = audit.frame;
        audit.meshAvailable = true;
        std::array<GripArm, 2> original;
        if (!captureGuardArm(getNodeMap(), false, original[0]) || !captureGuardArm(getNodeMap(), true, original[1]))
            return;
        const auto group = pairedGroup(mPtr);
        audit.sourceGroupMatches = !group.empty() && isPlaying(group) && getActiveGroup(BoneGroup_RightArm) == group
            && getActiveGroup(BoneGroup_LeftArm) == group && getActiveGroup(BoneGroup_Torso) == group;
        audit.sourceTime = getCurrentTime(group);
        audit.sourceHoldTime = getTextKeyTime(std::string(group) + ": brutal guard hold");
        float speed = 1.f;
        getInfo(group, nullptr, &speed);
        const bool movingGuard = audit.sourceGroupMatches && !getNpcPairedSource(BoneGroup_RightArm).empty();
        audit.sourceHoldReached = audit.sourceHoldTime >= 0.f
            && (movingGuard ? audit.sourceTime >= audit.sourceHoldTime && speed > 0.f
                            : std::abs(audit.sourceTime - audit.sourceHoldTime) < .0005f && std::abs(speed) < .0001f);
        const auto inspectBlend = [&](osg::Node* node) {
            const osg::ref_ptr<osg::Node> key = node;
            const auto active = [&](osg::Callback* callback) {
                return std::any_of(mActiveControllers.begin(), mActiveControllers.end(),
                    [&](const auto& entry) { return entry.first.get() == node && entry.second.get() == callback; });
            };
            if (const auto c = mAnimBlendControllers.find(key); c != mAnimBlendControllers.end())
                audit.sourceBlendActive
                    = audit.sourceBlendActive || (active(c->second->getAsCallback()) && c->second->isBlending());
            if (const auto c = mBoneAnimBlendControllers.find(key); c != mBoneAnimBlendControllers.end())
                audit.sourceBlendActive
                    = audit.sourceBlendActive || (active(c->second->getAsCallback()) && c->second->isBlending());
        };
        for (const auto& arm : original)
            for (auto* bone : arm.bones)
                inspectBlend(bone);
        // When the previous solve failed, the renderer used the authored
        // arms. Continuing from the rejected item transform can trap both
        // wrists outside the limits for the remainder of this guard.
        if (pose.enabled && !pose.published && pose.referenceReady)
        {
            pose.referenceReady = pose.cache = pose.refining = pose.refinementFinished = false;
            pose.cachedExplicitPronation = false;
        }
        if (!pose.referenceReady)
            for (const auto& arm : original)
                for (osg::Node* parent = arm.bones[0]->getNumParents() ? arm.bones[0]->getParent(0) : nullptr;
                    parent && parent != mObjectRoot.get()
                    && !Misc::StringUtils::ciEqual(parent->getName(), "Bip01 Spine")
                    && !Misc::StringUtils::ciEqual(parent->getName(), "Bip01 Pelvis");
                    parent = parent->getNumParents() ? parent->getParent(0) : nullptr)
                    inspectBlend(parent);
        if (!pose.referenceReady && (!audit.sourceGroupMatches || !audit.sourceHoldReached || audit.sourceBlendActive))
            return;
        const auto boneActor = [&](std::string_view name, const osg::Vec3f& fallback) -> osg::Vec3f {
            const auto matrix = getBoneWorldMatrix(name);
            return matrix ? osg::Vec3f(matrix->getTrans() * actorInverse) : fallback;
        };
        const osg::Vec3f spine = boneActor("Bip01 Spine2", osg::Vec3f(0, 0, 90)),
                         waist = boneActor("Bip01 Spine1", spine - osg::Vec3f(0, 0, 20));
        const osg::Vec3f pelvis = boneActor("Bip01 Pelvis", waist - osg::Vec3f(0, 0, 12)),
                         head = boneActor("Bip01 Head", spine + osg::Vec3f(0, 0, 20));
        const std::vector<GuardJointSource::Capsule> body{ { waist, spine, 9.f },
            { pelvis - osg::Vec3f(0, 0, 4), pelvis + osg::Vec3f(0, 0, 8), 10.f },
            { head, head + osg::Vec3f(0, 0, 7), 7.5f } };
        std::array<GuardJointSource, 2> rigs;
        std::array<osg::Matrixd, 2> metricToWorldD;
        const bool calibrate = !pose.referenceReady;
        for (unsigned side = 0; side < 2; ++side)
            if (!makePairedRig(getNodeMap(), original[side], side != 0, actorInverseD, body, spine, pose.reference[side],
                    calibrate, rigs[side], metricToWorldD[side]))
                return;
        const auto rightHandWorldD = nodeWorldD(original[0].bones[2]);
        const auto leftHandWorldD = nodeWorldD(original[1].bones[2]);
        if (!rightHandWorldD || !leftHandWorldD)
            return;
        osg::Matrixd invRightHandD, invItemWorldD;
        if (!invRightHandD.invert(*rightHandWorldD) || !invItemWorldD.invert(*itemWorldD))
            return;
        rigs[0].itemToHand = osg::Matrixf(*itemWorldD * invRightHandD);
        rigs[0].itemPoints = pose.material;
        const auto sourceItemActor = osg::Matrixf(*itemWorldD * actorInverseD);
        std::array<osg::Matrixf, 2> handFromItem{ osg::Matrixf::inverse(rigs[0].itemToHand), pose.leftFromItem };
        if (calibrate)
        {
            for (unsigned side = 0; side < 2; ++side)
                if (!rigs[side].measure(rigs[side].arm.source, rigs[side].arm.world, 0.f).natural())
                    return;
            pose.referenceItemActor = sourceItemActor;
            pose.leftFromItem = osg::Matrixf(*leftHandWorldD * invItemWorldD);
            handFromItem[1] = pose.leftFromItem;
            pose.currentItemActor = sourceItemActor;
            pose.referenceReady = true;
            pose.currentSwivel = { 0.f, 0.f };
            pose.currentPronation = { 0.f, 0.f };
        }
        else if (pose.published && !pose.releasing && audit.sourceGroupMatches && audit.sourceHoldReached
            && !audit.sourceBlendActive)
        {
            // Carry the rigid grip with the animated torso before applying
            // this frame's joint-limited correction in actor space.
            pose.currentItemActor = pose.currentItemActor * osg::Matrixf::inverse(pose.lastSourceItemActor)
                * sourceItemActor;
        }
        audit.referenceReady = pose.referenceReady;
        if (mNpcGuardRigAuditRequested.load(std::memory_order_acquire))
        {
            NpcGuardRigAudit capture;
            capture.frame = audit.frame;
            capture.matrices["actorWorld"] = *actorWorld;
            capture.matrices["itemWorld"] = *itemWorld;
            capture.matrices["referenceItemActor"] = pose.referenceItemActor;
            capture.matrices["leftFromItem"] = pose.leftFromItem;
            capture.matrices["currentItemActor"] = pose.currentItemActor;
            capture.matrices["lastSourceItemActor"] = pose.lastSourceItemActor;
            capture.matrices["releaseDelta"] = pose.releaseDelta;
            capture.matrices["cachedTurn"] = osg::Matrixf::rotate(pose.cachedTurn);
            capture.vectors["target"] = pose.target;
            capture.vectors["incoming"] = pose.incoming;
            capture.vectors["cachedTarget"] = pose.cachedTarget;
            capture.vectors["cachedDirection"] = pose.cachedDirection;
            capture.vectors["itemAxis"] = pose.axis;
            capture.scalars["enabled"] = pose.enabled;
            capture.scalars["releasing"] = pose.releasing;
            capture.scalars["published"] = pose.published;
            capture.scalars["referenceReady"] = pose.referenceReady;
            capture.scalars["sourceGroupMatches"] = audit.sourceGroupMatches;
            capture.scalars["sourceHoldReached"] = audit.sourceHoldReached;
            capture.scalars["sourceBlendActive"] = audit.sourceBlendActive;
            capture.scalars["duration"] = duration;
            capture.scalars["elapsed"] = elapsed;
            capture.scalars["weight"] = pose.weight;
            capture.scalars["releaseElapsed"] = pose.releaseElapsed;
            capture.scalars["cache"] = pose.cache;
            capture.scalars["cachedNatural"] = pose.cachedNatural;
            capture.scalars["cachedExplicitPronation"] = pose.cachedExplicitPronation;
            capture.scalars["refining"] = pose.refining;
            capture.scalars["refinementFinished"] = pose.refinementFinished;
            capture.scalars["refinementStep"] = pose.refinementStep;
            capture.scalars["refinementCoordinate"] = pose.refinementCoordinate;
            capture.matrices["refinementBaseTurn"] = osg::Matrixf::rotate(pose.refinementBaseTurn);
            for (unsigned parameter = 0; parameter < pose.refinementParameters.size(); ++parameter)
                capture.scalars["refinementParameter" + std::to_string(parameter)]
                    = pose.refinementParameters[parameter];
            capture.scalars["cachedWitness"] = pose.cachedWitness;
            capture.scalars["cachedOffset"] = pose.cachedOffset;
            capture.scalars["witnessCount"] = pose.witnesses.size();
            capture.scalars["wide"] = group == "brutal_weapon_guard_2w";
            capture.scalars["wideHeadMode"] = pose.wideHeadMode;
            for (unsigned index = 0; index < pose.witnesses.size(); ++index)
                capture.vectors["witness" + std::to_string(index)] = pose.witnesses[index];
            for (unsigned side = 0; side < 2; ++side)
            {
                const auto& rig = rigs[side];
                const std::string prefix = side ? "left." : "right.";
                for (unsigned joint = 0; joint < 3; ++joint)
                {
                    const auto index = std::to_string(joint);
                    capture.matrices[prefix + "source" + index] = rig.arm.source[joint];
                    capture.matrices[prefix + "world" + index] = rig.arm.world[joint];
                    capture.matrices[prefix + "sourceWorld" + index] = original[side].world[joint];
                    capture.matrices[prefix + "referenceRotation" + index] = pose.reference[side].rotation[joint];
                }
                capture.matrices[prefix + "parent"] = rig.arm.parent;
                capture.matrices[prefix + "parentInverse"] = rig.parentInverse;
                capture.matrices[prefix + "handRotation"] = rig.handRotation;
                capture.matrices[prefix + "upperRotation"] = rig.upperRotation;
                capture.matrices[prefix + "foreZeroRotation"] = rig.foreZeroRotation;
                capture.matrices[prefix + "metricToWorld"] = rig.metricToWorld;
                capture.matrices[prefix + "metricToActor"] = rig.metricToActor;
                capture.matrices[prefix + "itemToHand"] = rig.itemToHand;
                capture.vectors[prefix + "wristAxis"] = rig.wristAxis;
                capture.vectors[prefix + "upperAxis"] = rig.upperAxis;
                capture.vectors[prefix + "upperHingeLocal"] = rig.upperHingeLocal;
                capture.vectors[prefix + "foreHingeLocal"] = rig.foreHingeLocal;
                capture.vectors[prefix + "palmForward"] = rig.palmForward;
                capture.vectors[prefix + "palmMcp"] = pose.reference[side].palmMcp;
                capture.vectors[prefix + "palmLateral"] = rig.palmLateral;
                capture.vectors[prefix + "outward"] = rig.outward;
                capture.vectors[prefix + "itemCenter"] = rig.itemCenter;
                capture.vectors[prefix + "torsoActor"] = rig.torsoActor;
                capture.vectors[prefix + "pelvisActor"] = rig.pelvisActor;
                capture.vectors[prefix + "forwardActor"] = rig.forwardActor;
                for (unsigned tangent = 0; tangent < 2; ++tangent)
                    capture.vectors[prefix + "shieldTangent" + std::to_string(tangent)] = rig.shieldTangents[tangent];
                capture.scalars[prefix + "shieldNormalSign"] = rig.shieldNormalSign;
                capture.scalars[prefix + "minimumShieldHeight"] = rig.minimumShieldHeight;
                capture.scalars[prefix + "shield"] = rig.shield;
                capture.scalars[prefix + "upperLength"] = rig.upperLength;
                capture.scalars[prefix + "foreLength"] = rig.foreLength;
                capture.scalars[prefix + "cachedSwivel"] = pose.cachedSwivel[side];
                capture.scalars[prefix + "cachedPronation"] = pose.cachedPronation[side];
                capture.scalars[prefix + "currentSwivel"] = pose.currentSwivel[side];
                capture.scalars[prefix + "currentPronation"] = pose.currentPronation[side];
                capture.scalars[prefix + "bodyCount"] = rig.body.size();
                capture.scalars[prefix + "itemPointCount"] = rig.itemPoints.size();
                for (unsigned capsule = 0; capsule < rig.body.size(); ++capsule)
                {
                    const auto name = prefix + "body" + std::to_string(capsule);
                    capture.vectors[name + ".from"] = rig.body[capsule].from;
                    capture.vectors[name + ".to"] = rig.body[capsule].to;
                    capture.scalars[name + ".radius"] = rig.body[capsule].radius;
                }
                for (unsigned point = 0; point < rig.itemPoints.size(); ++point)
                    capture.vectors[prefix + "itemPoint" + std::to_string(point)] = rig.itemPoints[point];
            }
            storeNpcGuardRigAudit(std::move(capture));
        }
        osg::Vec3f targetActor = pose.target * actorInverse;
        osg::Vec3f directionActor = osg::Matrixf::transform3x3(pose.incoming, actorInverse);
        directionActor.normalize();
        // The hammer and axe share the compact guard with the greatsword.
        // Both elbows must be free to continue along the rigid grip path.
        const bool closeGrip = group == "brutal_weapon_guard_2c";
        const float targetHeight = pairedHeadStyle(rigs, targetActor);
        // On a compact guard the low-elbow head preference starts above
        // shoulder height. A chest interception may require a raised elbow.
        const float headStyle = closeGrip && targetHeight <= .5f ? 0.f : targetHeight;
        const WideHeadStyle wideStyle{ group == "brutal_weapon_guard_2w" && headStyle > 0.f,
            { pose.reference[0].palmMcp, pose.reference[1].palmMcp } };
        const bool useElbowContinuation = wideStyle.active || closeGrip;
        if (!pose.releasing && pose.wideHeadMode != wideStyle.active)
        {
            // A low goal is not a seed for the supported high-shaft stance.
            // Keep the actual pose and its finite release, discard only the
            // endpoint search when crossing between the two strategies.
            pose.cache = pose.refining = pose.refinementFinished = pose.cachedExplicitPronation = false;
            pose.wideHeadMode = wideStyle.active;
        }
        osg::Vec3f interceptWorld = pose.target - pose.incoming * 8.f;
        float interceptMotion = 0.f;
        unsigned witnessIndex = pose.cache ? pose.cachedWitness : 0;
        PairedSolution desired;
        bool found = false;
        if (pose.releasing)
        {
            pose.releaseElapsed += elapsed;
            audit.releasing = true;
            audit.releaseTimeLeft = std::max(.20f - pose.releaseElapsed, 0.f);
            const float remain = std::clamp(1.f - pose.releaseElapsed / .20f, 0.f, 1.f),
                        envelope = remain * remain * (3.f - 2.f * remain);
            audit.weight = pose.weight * envelope;
            handFromItem[1] = osg::Matrixf(*leftHandWorldD * invItemWorldD);
            for (unsigned side = 0; side < 2; ++side)
            {
                auto temporary = pose.reference[side];
                if (!makePairedRig(getNodeMap(), original[side], side != 0, actorInverseD, body, spine, temporary, true,
                        rigs[side], metricToWorldD[side]))
                {
                    pose.releasing = pose.published = false;
                    return;
                }
            }
            rigs[0].itemToHand = osg::Matrixf(*itemWorldD * invRightHandD);
            rigs[0].itemPoints = pose.material;
            for (float attenuation : { 1.f, .75f, .5f, .25f, 0.f })
            {
                osg::Quat turn;
                turn.slerp(envelope * attenuation, osg::Quat(), rotationOnly(pose.releaseDelta).getRotate());
                auto delta = osg::Matrixf::rotate(turn);
                delta.setTrans(osg::Vec3f(pose.releaseDelta.getTrans()) * (envelope * attenuation));
                desired = solvePaired(
                    rigs, sourceItemActor * delta, handFromItem, { 0.f, 0.f }, std::array<float, 2>{ 0.f, 0.f });
                if (desired.reachable)
                {
                    found = true;
                    break;
                }
            }
            if (pose.releaseElapsed >= .20f || !found)
            {
                pose.releasing = pose.published = false;
                pose.weight = 0.f;
                audit.releasing = false;
                return;
            }
        }
        else
        {
            const bool clashGuard = stats.mBrutalAdrenalineClashGuard;
            pose.weight = std::clamp(
                pose.weight + duration / (clashGuard ? .032f : pose.urgent ? .045f : .09f), 0.f, 1.f);
            audit.weight = pose.weight * pose.weight * (3.f - 2.f * pose.weight);
            // A blow can hit the actual crossguard even when the ideal
            // intercept is out of reach, especially on a shot at the hands.
            // React about the last reachable grip. Keeping an unperturbed
            // baseline avoids feeding each frame's recoil into the next.
            if (movingGuard && pose.published && audit.impactWeight > 0.f && !pose.heldContact)
            {
                const auto gap = [&](const osg::Vec3f& point) {
                    return ((point * pose.currentItemActor - targetActor) ^ directionActor).length2();
                };
                const auto closest = std::min_element(pose.witnesses.begin(), pose.witnesses.end(),
                    [&](const auto& a, const auto& b) { return gap(a) < gap(b); });
                pose.heldContact
                    = NpcTwoHandGuardPose::HeldContact{ pose.currentItemActor, sourceItemActor, pose.currentSwivel,
                          pose.currentPronation, static_cast<unsigned>(closest - pose.witnesses.begin()) };
            }
            if (pose.heldContact)
            {
                const auto& held = *pose.heldContact;
                auto contact = solvePaired(
                    rigs, held.item, handFromItem, held.swivel, held.pronation, 0.f, &audit.searchCandidates);
                if (contact.natural)
                {
                    desired = contact;
                    found = true;
                }
                else
                    pose.heldContact.reset();
            }
            const auto candidateItem = [&](unsigned witness, const osg::Quat& turn, float offset) {
                const auto anchor = (pose.target - pose.incoming * std::min(offset, pose.maxOffset)) * actorInverse;
                return pose.referenceItemActor
                    * osg::Matrixf::translate(-(pose.witnesses[witness] * pose.referenceItemActor))
                    * osg::Matrixf::rotate(turn) * osg::Matrixf::translate(anchor);
            };
            bool same = pose.cache && (targetActor - pose.cachedTarget).length2() < 4.f
                && directionActor * pose.cachedDirection > .995f;
            if (same && pose.refinementFinished && !pose.cachedNatural)
            {
                // Compare against the last exhausted search, not the preceding frame.
                // Breathing moves the shoulders more than the tolerance for the basis
                // vectors. A change in the available interception distance also matters.
                same = std::abs(pose.maxOffset - pose.cachedMaxOffset) < 1.f;
                for (unsigned side = 0; same && side < 2; ++side)
                {
                    auto frame = rigs[side].metricToActor;
                    const auto& cached = pose.cachedMetricToActor[side];
                    same = (frame.getTrans() - cached.getTrans()).length2() < 1.f;
                    frame.setTrans(cached.getTrans());
                    same = same && matrixError(frame, cached) < .05f;
                }
            }
            const bool changedRefinementTarget = pose.refining
                && ((targetActor - pose.cachedTarget).length2() > 256.f
                    || directionActor * pose.cachedDirection < .95f);
            if (pose.cache && ((!same && !pose.cachedNatural && !pose.refining) || changedRefinementTarget))
            {
                pose.cache = pose.refining = pose.refinementFinished = pose.cachedExplicitPronation = false;
            }
            if (!found && pose.cache)
            {
                desired = solvePaired(rigs, candidateItem(pose.cachedWitness, pose.cachedTurn, pose.cachedOffset),
                    handFromItem, pose.cachedSwivel,
                    pose.cachedExplicitPronation ? std::optional(pose.cachedPronation) : std::nullopt,
                    pose.cachedExplicitPronation ? 0.f : 30.f, wideStyle.active ? &audit.searchCandidates : nullptr);
                if (!wideStyle.active)
                    ++audit.searchCandidates;
                if (desired.natural)
                {
                    found = true;
                    audit.cacheUsed = true;
                }
                else if (!pose.cachedNatural && same && pose.refinementFinished)
                {
                    audit.cacheUsed = true;
                    audit.cacheNegative = true;
                }
            }
            if (!found && !audit.cacheNegative && !pose.refining)
            {
                // A new coarse seed has not exhausted refinement, even when
                // the previous successful cached goal just became infeasible.
                pose.refinementFinished = false;
                audit.fullSearch = true;
                double best = std::numeric_limits<double>::infinity();
                const auto search = [&] {
                    // The four possible distances and the arm frames are shared by every orientation.
                    constexpr std::array offsets{ 8.f, 16.f, 24.f, 40.f };
                    std::array<osg::Vec3f, offsets.size()> anchors;
                    unsigned count = 0;
                    while (count < offsets.size() && offsets[count] <= pose.maxOffset)
                    {
                        anchors[count] = (pose.target - pose.incoming * offsets[count]) * actorInverse;
                        ++count;
                    }
                    const std::array<osg::Matrixf, 2> actorToMetric{ osg::Matrixf::inverse(rigs[0].metricToActor),
                        osg::Matrixf::inverse(rigs[1].metricToActor) };
                    std::array<float, 2> minimum, maximum;
                    for (unsigned side = 0; side < 2; ++side)
                    {
                        const float upper = rigs[side].upperLength, fore = rigs[side].foreLength;
                        minimum[side] = std::sqrt(std::max(0.f,
                            upper * upper + fore * fore + 2.f * upper * fore * std::cos(osg::DegreesToRadians(145.f))));
                        maximum[side] = upper + fore - .01f;
                    }
                    const auto reachable = [&](unsigned side, const osg::Vec3f& hand, float& travel) {
                        const osg::Vec3f point = hand * actorToMetric[side];
                        const float distance = osg::Vec3f(point - rigs[side].arm.world[0].getTrans()).length();
                        if (!(distance >= minimum[side] && distance <= maximum[side]))
                            return false;
                        travel += osg::Vec3f(point - rigs[side].arm.world[2].getTrans()).length();
                        return true;
                    };
                    if (wideStyle.active)
                    {
                        auto sourceAxis = osg::Matrixf::transform3x3(pose.axis, pose.referenceItemActor);
                        if (sourceAxis.normalize() < .001f)
                            sourceAxis = osg::Vec3f(0, 1, 0);
                        auto forward = directionActor;
                        forward.z() = 0.f;
                        if (forward.normalize() < .001f)
                            forward = osg::Vec3f(0, 1, 0);
                        auto lateral = forward ^ osg::Vec3f(0, 0, 1);
                        if (lateral.normalize() < .001f)
                            lateral = osg::Vec3f(1, 0, 0);
                        if (lateral * sourceAxis < 0.f)
                            lateral = -lateral;
                        desired = solvePaired(rigs, candidateItem(0, osg::Quat(), 8.f), handFromItem, { 0.f, 0.f },
                            std::array<float, 2>{ 0.f, 0.f });
                        ++audit.searchCandidates;
                        witnessIndex = 0;
                        pose.cachedTurn = {};
                        pose.cachedSwivel = desired.swivel;
                        pose.cachedOffset = 8.f;
                        best
                            = pairedViolation(desired) * 10000. + pairedStyleCost(rigs, desired, headStyle, &wideStyle);
                        struct Choice
                        {
                            unsigned witness, orientation;
                            osg::Quat turn;
                            float offset, travel;
                        };
                        std::vector<Choice> choices;

                        const std::array<osg::Vec3f, 2> sourceHands{
                            (handFromItem[0] * pose.referenceItemActor).getTrans(),
                            (handFromItem[1] * pose.referenceItemActor).getTrans()
                        };
                        unsigned orientation = 0;
                        const auto addOrientation = [&](float slope, float front, float roll) {
                            auto axis = lateral * std::cos(osg::DegreesToRadians(slope))
                                - osg::Vec3f(0, 0, 1) * std::sin(osg::DegreesToRadians(slope)) - forward * front;
                            axis.normalize();
                            osg::Quat alignment;
                            alignment.makeRotate(sourceAxis, axis);
                            const auto rotation = osg::Matrixf::rotate(alignment)
                                * osg::Matrixf::rotate(osg::DegreesToRadians(roll), axis);
                            const auto turn = rotation.getRotate();
                            for (unsigned witness = 0; witness < pose.witnesses.size(); ++witness)
                            {
                                const auto contact = pose.witnesses[witness] * pose.referenceItemActor;
                                const auto right = osg::Matrixf::transform3x3(sourceHands[0] - contact, rotation);
                                const auto left = osg::Matrixf::transform3x3(sourceHands[1] - contact, rotation);
                                for (unsigned i = 0; i < count; ++i)
                                {
                                    float travel = 0.f;
                                    if (reachable(0, right + anchors[i], travel)
                                        && reachable(1, left + anchors[i], travel))
                                    {
                                        // Prefer a contact supported between the two grips
                                        // when hand travel is nearly tied across anchors.
                                        travel += .1f * (contact - (sourceHands[0] + sourceHands[1]) * .5f).length();
                                        choices.push_back({ witness, orientation, turn, offsets[i], travel });
                                    }
                                }
                            }
                            ++orientation;
                        };
                        // Breadth first in pitch, forward cant and axial roll.
                        // Nearby material anchors never starve another orientation.
                        for (int radius = 0; radius <= 3; ++radius)
                            for (int pitch : { 0, 1, -1 })
                                for (int front : { 0, 1, -1 })
                                    for (int roll : { 0, 1, -1 })
                                        if (std::abs(pitch) + std::abs(front) + std::abs(roll) == radius)
                                            addOrientation(
                                                40.f + pitch * 10.f, .25f + front * .25f, -60.f + roll * 15.f);
                        // Keep wider orientations after the neutral neighbourhood.
                        for (float slope : { 40.f, 30.f, 50.f, 45.f, 20.f, 60.f })
                            for (float front : { .25f, 0.f, .5f })
                                for (float roll : { -60.f, -45.f, -75.f, -30.f, 60.f, 45.f, 75.f, 0.f, 90.f })
                                    if (!((slope == 40.f || slope == 30.f || slope == 50.f)
                                            && (roll == -60.f || roll == -45.f || roll == -75.f)))
                                        addOrientation(slope, front, roll);
                        std::stable_sort(choices.begin(), choices.end(), [](const Choice& a, const Choice& b) {
                            if (a.orientation != b.orientation)
                                return a.orientation < b.orientation;
                            return a.travel < b.travel;
                        });
                        const auto evaluate = [&](const Choice& c, bool coarseOnly) {
                            if (audit.searchCandidates >= 192)
                                return;
                            auto maybeSolution = solveWideHeadEndpoint(rigs, candidateItem(c.witness, c.turn, c.offset),
                                handFromItem, wideStyle, audit.searchCandidates, 192, coarseOnly);
                            if (!maybeSolution)
                                return;
                            const auto& solution = *maybeSolution;
                            const bool preferred = pairedPreferredStyle(rigs, solution, headStyle, &wideStyle);
                            const double score = pairedViolation(solution) * 10000.
                                + pairedStyleCost(rigs, solution, headStyle, &wideStyle);
                            if (preferred || (solution.natural && !desired.natural)
                                || (solution.natural == desired.natural && score < best))
                            {
                                best = score;
                                desired = solution;
                                witnessIndex = c.witness;
                                pose.cachedTurn = c.turn;
                                pose.cachedSwivel = solution.swivel;
                                pose.cachedPronation = solution.pronation;
                                pose.cachedOffset = c.offset;
                            }
                            found = preferred;
                        };
                        std::vector<bool> visited(orientation, false);
                        for (unsigned index = 0; index < choices.size(); ++index)
                        {
                            if (visited[choices[index].orientation])
                                continue;
                            visited[choices[index].orientation] = true;
                            evaluate(choices[index], true);
                            if (found)
                                return;
                            if (audit.searchCandidates >= 120)
                                break;
                        }
                        for (unsigned index = 0; index < choices.size(); ++index)
                        {
                            evaluate(choices[index], false);
                            if (found || audit.searchCandidates >= 192)
                                break;
                        }
                        if (found || desired.natural)
                            return;
                        // Fall through to the general paired orientation search when the
                        // diagonal wide-head family could not find any natural interception.
                        // Convert best into GuardJointMetrics::score() units so the general
                        // search compares apples-to-apples instead of pruning every candidate.
                        best = desired.arms[0].metrics.score() + desired.arms[1].metrics.score()
                            + desired.gripError * 1000.f;
                    }
                    // Prefer a cross-body intercept near the authored diagonal.
                    // Presenting the shaft end-on can put the tip through an
                    // attacker at close range even when the grip is reachable.
                    auto sourceAxis = osg::Matrixf::transform3x3(pose.axis, pose.referenceItemActor);
                    sourceAxis.normalize();
                    osg::Vec3f lateral = directionActor ^ osg::Vec3f(0, 0, 1);
                    if (lateral.normalize() < .001f)
                        lateral = osg::Vec3f(1, 0, 0);
                    const osg::Vec3f up(0, 0, 1);
                    auto transverse = sourceAxis - directionActor * (sourceAxis * directionActor);
                    if (transverse.normalize() < .001f)
                        transverse = lateral;
                    const std::array<osg::Vec3f, 10> axes{ transverse, sourceAxis, up, -up, lateral, -lateral,
                        lateral + up, lateral - up, -lateral + up, -lateral - up };
                    struct Choice
                    {
                        unsigned witness;
                        osg::Quat turn;
                        float offset, score;
                        unsigned orientation;
                    };
                    std::vector<Choice> choices;
                    unsigned orientation = 0;
                    // Screen just the two wrist positions. Keep the same transform order as
                    // candidateItem and construct full hand matrices only for selected goals.
                    const osg::Vec3f right = handFromItem[0].getTrans(), left = handFromItem[1].getTrans();
                    std::vector<osg::Matrixf> centered;
                    centered.reserve(pose.witnesses.size());
                    for (const auto& witness : pose.witnesses)
                        centered.push_back(
                            pose.referenceItemActor * osg::Matrixf::translate(-(witness * pose.referenceItemActor)));
                    for (auto axis : axes)
                    {
                        axis.normalize();
                        osg::Quat align;
                        align.makeRotate(sourceAxis, axis);
                        for (float roll : { 0.f, -30.f, 30.f, -60.f, 60.f, -90.f, 90.f })
                        {
                            const auto turn = (osg::Matrixf::rotate(align)
                                * osg::Matrixf::rotate(osg::DegreesToRadians(roll), axis))
                                                  .getRotate();
                            const auto rotation = osg::Matrixf::rotate(turn);
                            const float angleCost = rotationDistanceDegrees(osg::Quat(), turn) * .08f;
                            const float axisCost = 11.f * std::abs(axis * directionActor);
                            for (unsigned witness = 0; witness < centered.size(); ++witness)
                            {
                                auto itemGoal = centered[witness] * rotation;
                                const osg::Vec3f origin = itemGoal.getTrans();
                                for (unsigned i = 0; i < count; ++i)
                                {
                                    itemGoal.setTrans(origin + anchors[i]);
                                    float travel = 0.f;
                                    if (reachable(0, right * itemGoal, travel) && reachable(1, left * itemGoal, travel))
                                        choices.push_back({ witness, turn, offsets[i],
                                            travel + angleCost + axisCost + .18f * offsets[i], orientation });
                                }
                            }
                            ++orientation;
                        }
                    }
                    std::stable_sort(choices.begin(), choices.end(),
                        [](const Choice& a, const Choice& b) { return a.score < b.score; });
                    const auto evaluate = [&](const Choice& choice) {
                        if (audit.searchCandidates >= 260)
                            return;
                        ++audit.searchCandidates;
                        PairedSolution solution;
                        solution.itemActor = candidateItem(choice.witness, choice.turn, choice.offset);
                        // Test the support hand first. The other arm and grip error
                        // only add cost. Never prune a potentially natural pair:
                        // it wins even over a cheaper, infeasible alternative.
                        if (solvePairedArm(solution, 1, rigs[1], handFromItem[1], 0.f, {}, 30.f, best) == 0)
                            return;
                        const auto& support = solution.arms[1].metrics;
                        if ((!support.natural() || support.reach >= .02f) && support.score() >= best)
                            return;
                        if (solvePairedArm(solution, 0, rigs[0], handFromItem[0], 0.f, {}, 30.f, best) == 0)
                            return;
                        measurePairedGrip(solution, rigs, handFromItem);
                        const double score = double(solution.arms[0].metrics.score())
                            + double(solution.arms[1].metrics.score()) + double(solution.gripError) * 1000.;
                        if (solution.natural || (!desired.natural && score < best))
                        {
                            best = score;
                            desired = solution;
                            witnessIndex = choice.witness;
                            pose.cachedTurn = choice.turn;
                            pose.cachedSwivel = solution.swivel;
                            pose.cachedPronation = solution.pronation;
                            pose.cachedOffset = choice.offset;
                        }
                        found = solution.natural;
                    };
                    // Give every orientation its best reachable material point
                    // before refining neighbours. No near-hilt witness or roll
                    // is starved by a long sequence of impossible tip goals.
                    std::vector<bool> tested(choices.size(), false), visited(orientation, false);
                    for (unsigned index = 0; index < choices.size(); ++index)
                        if (!visited[choices[index].orientation])
                        {
                            visited[choices[index].orientation] = true;
                            tested[index] = true;
                            evaluate(choices[index]);
                            if (found || audit.searchCandidates >= 260)
                                return;
                        }
                    for (unsigned index = 0; index < choices.size(); ++index)
                        if (!tested[index])
                        {
                            evaluate(choices[index]);
                            if (found || audit.searchCandidates >= 260)
                                return;
                        }
                };
                search();
                pose.cache = true;
                pose.cachedNatural = found;
                pose.cachedWitness = witnessIndex;
                pose.cachedTarget = targetActor;
                pose.cachedDirection = directionActor;
                pose.cachedExplicitPronation = false;
                for (unsigned side = 0; side < 2; ++side)
                    pose.cachedMetricToActor[side] = rigs[side].metricToActor;
            }
            else if (found)
                witnessIndex = pose.cachedWitness;
            // Refine a common rigid item pose and both arm configurations.
            // A coarse endpoint may need a lower elbow or a different route
            // from the current pose. The bounded search resumes next frame.
            // The struck weapon already has a contact. Do not spend the
            // interception budget chasing a new aim point during its return.
            if (pose.heldContact)
                witnessIndex = pose.heldContact->witness;
            // A previously failed endpoint may now pass the live two-arm solve.
            else if (!audit.cacheNegative && audit.searchCandidates + 8 <= sPairedGoalBudget)
            {
                const bool continuing = pose.refining;
                if (!continuing)
                {
                    pose.refinementBaseTurn = pose.cachedTurn;
                    pose.refinementParameters = { 0.f, 0.f, 0.f, pose.cachedOffset, pose.cachedSwivel[0],
                        pose.cachedSwivel[1], std::clamp(desired.pronation[0], -39.9f, 39.9f),
                        std::clamp(desired.pronation[1], -39.9f, 39.9f) };
                    pose.refinementStep = pose.refinementCoordinate = pose.refinementIteration = 0;
                    pose.refinementSweepImproved = false;
                    pose.refinementFinished = false;
                }
                const auto refinedTurn = [&](const std::array<float, 8>& parameters) {
                    return (osg::Matrixf::rotate(pose.refinementBaseTurn)
                        * osg::Matrixf::rotate(osg::DegreesToRadians(parameters[0]), osg::Vec3f(1, 0, 0))
                        * osg::Matrixf::rotate(osg::DegreesToRadians(parameters[1]), osg::Vec3f(0, 1, 0))
                        * osg::Matrixf::rotate(osg::DegreesToRadians(parameters[2]), osg::Vec3f(0, 0, 1)))
                        .getRotate();
                };
                const auto assess = [&](const std::array<float, 8>& parameters) {
                    return assessPairedGoal(rigs,
                        candidateItem(pose.cachedWitness, refinedTurn(parameters), parameters[3]), handFromItem,
                        { parameters[4], parameters[5] }, { parameters[6], parameters[7] }, pose.currentItemActor,
                        pose.currentSwivel, pose.currentPronation, headStyle, audit.searchCandidates, &wideStyle,
                        useElbowContinuation);
                };
                auto quality = assess(pose.refinementParameters);
                found = quality.ready;
                pose.refining = !found;
                const std::array<float, 7> steps{ 30.f, 15.f, 7.5f, 3.f, 1.f, .3f, .1f };
                while (pose.refining && audit.searchCandidates + 8 <= sPairedGoalBudget)
                {
                    if (pose.refinementStep >= steps.size())
                    {
                        pose.refining = false;
                        pose.refinementFinished = true;
                        break;
                    }
                    const unsigned dimension = pose.refinementCoordinate / 2;
                    const float sign = pose.refinementCoordinate % 2 ? 1.f : -1.f;
                    auto parameters = pose.refinementParameters;
                    parameters[dimension] += sign * steps[pose.refinementStep] * (dimension == 3 ? .25f : 1.f);
                    if (dimension == 3)
                        parameters[dimension] = std::clamp(parameters[dimension], 8.f, pose.maxOffset);
                    else if (dimension == 4 || dimension == 5)
                        parameters[dimension] = std::clamp(parameters[dimension], -180.f, 180.f);
                    else if (dimension == 6 || dimension == 7)
                        // Keep the target inside the unchanged 40-degree hard
                        // bound despite float roundoff as the torso moves.
                        parameters[dimension] = std::clamp(parameters[dimension], -39.9f, 39.9f);
                    const auto candidate = assess(parameters);
                    if (candidate.ready || candidate.cost + 1e-8 < quality.cost)
                    {
                        pose.refinementParameters = parameters;
                        pose.refinementSweepImproved = true;
                        quality = candidate;
                    }
                    found = quality.ready;
                    if (found)
                    {
                        pose.refining = false;
                        pose.refinementFinished = true;
                        break;
                    }
                    if (++pose.refinementCoordinate == 16)
                    {
                        pose.refinementCoordinate = 0;
                        if (!pose.refinementSweepImproved || ++pose.refinementIteration >= 20)
                        {
                            ++pose.refinementStep;
                            pose.refinementIteration = 0;
                        }
                        pose.refinementSweepImproved = false;
                    }
                }
                desired = quality.pose;
                witnessIndex = pose.cachedWitness;
                pose.cachedNatural = found || desired.natural;
                if (found || pose.refinementFinished)
                {
                    pose.cachedTurn = refinedTurn(pose.refinementParameters);
                    pose.cachedOffset = pose.refinementParameters[3];
                    pose.cachedSwivel = { pose.refinementParameters[4], pose.refinementParameters[5] };
                    pose.cachedPronation = { pose.refinementParameters[6], pose.refinementParameters[7] };
                    pose.cachedExplicitPronation = true;
                    pose.refinementFinished = true;
                    pose.cachedTarget = targetActor;
                    pose.cachedDirection = directionActor;
                    pose.cachedMaxOffset = pose.maxOffset;
                    for (unsigned side = 0; side < 2; ++side)
                        pose.cachedMetricToActor[side] = rigs[side].metricToActor;
                }
            }
            else
                found = false;
            if (movingGuard && found && desired.natural)
            {
                const auto& rest = pose.heldContact ? pose.heldContact->source : pose.referenceItemActor;
                interceptMotion
                    = moveInterception(rigs, handFromItem, rest, sourceItemActor, pose.witnesses[witnessIndex],
                        pose.axis, directionActor, osg::Matrixf::transform3x3(pose.stroke, actorInverse), pose.impact,
                        audit.impactWeight, pose.heldContact ? &pose.heldContact->recoilSwivel : nullptr, desired,
                        audit.searchCandidates);
                interceptMotion *= osg::Matrixf::transform3x3(directionActor, *actorWorld).length();
            }
            audit.goalNatural = desired.natural;
            audit.goalWorking = found;
            // The pair goal reports the more constrained arm, before any safe
            // authored fallback replaces it. Published left/right metrics below
            // continue to describe the actual rendered pose separately.
            const auto& goal = desired.arms[0].metrics.score() >= desired.arms[1].metrics.score()
                ? desired.arms[0].metrics
                : desired.arms[1].metrics;
            audit.goalReachClamp = std::max(desired.arms[0].metrics.reach, desired.arms[1].metrics.reach);
            audit.goalWristSwingDegrees = goal.wristSwing;
            audit.goalWristTwistDegrees = goal.wristTwist;
            audit.goalPalmFlexDegrees = goal.palmFlex;
            audit.goalPalmSideDegrees = goal.palmSide;
            audit.goalForearmTwistDegrees = goal.foreTwist;
            audit.goalUpperSwingDegrees = goal.upperSwing;
            audit.goalUpperTwistDegrees = goal.upperTwist;
            audit.goalSignedElbowFlexDegrees = goal.signedElbowFlex;
            audit.goalElbowHingeErrorDegrees = goal.elbowHingeError;
            audit.goalBodyClearance = std::min(desired.arms[0].metrics.clearance, desired.arms[1].metrics.clearance);
            audit.goalInwardError = std::max(desired.arms[0].metrics.inward, desired.arms[1].metrics.inward);
            audit.goalWrist = desired.arms[0].world[2].getTrans() * rigs[0].metricToWorld;
            const auto goalItemWorld = rigs[0].itemToHand * desired.arms[0].world[2] * rigs[0].metricToWorld;
            audit.goalContact = pose.witnesses[witnessIndex] * goalItemWorld;
            const float goalOffset
                = std::min(pose.refining ? pose.refinementParameters[3] : pose.cachedOffset, pose.maxOffset);
            audit.goalContactError
                = (audit.goalContact - (pose.target - pose.incoming * (goalOffset - interceptMotion))).length();
            if (!found && !desired.natural)
            {
                bool retained = false;
                if (pose.published)
                {
                    desired = solvePaired(
                        rigs, pose.currentItemActor, handFromItem, pose.currentSwivel, pose.currentPronation);
                    ++audit.searchCandidates;
                    retained = desired.natural;
                }
                if (!retained)
                {
                    desired = solvePaired(rigs, pose.referenceItemActor, handFromItem, { 0.f, 0.f }, {}, 30.f,
                        wideStyle.active ? &audit.searchCandidates : nullptr);
                    if (!wideStyle.active)
                        ++audit.searchCandidates;
                }
                audit.goalFromSafe = true;
                audit.jointLimited = true;
                if (!desired.natural)
                {
                    pose.published = false;
                    return;
                }
            }
            const auto targetItem = desired.itemActor;
            const float angular = rotationDistanceDegrees(
                rotationOnly(pose.currentItemActor).getRotate(), rotationOnly(targetItem).getRotate());
            const float travel = osg::Vec3f(targetItem.getTrans() - pose.currentItemActor.getTrans()).length();
            const float upperSpeed = clashGuard ? 680.f : pose.urgent ? 420.f : 240.f;
            const float lowerSpeed = clashGuard ? 940.f : pose.urgent ? 600.f : 360.f;
            const float travelSpeed = clashGuard ? 520.f : pose.urgent ? 315.f : 180.f;
            float amount = 1.f;
            if (angular > .001f)
                amount = std::min(amount, upperSpeed * duration / angular);
            if (travel > .001f)
                amount = std::min(amount, travelSpeed * duration / travel);
            amount *= audit.weight;
            bool accepted = false;
            const auto full = desired;
            // The load and return already have a reachable pair of elbow
            // paths. Re-optimising the elbows here can oppose the fixed arc
            // and stop a high guard halfway through its recoil. Interpolate
            // that arc under the same joint, clearance and speed limits.
            const bool continueElbows = useElbowContinuation && !(pose.heldContact && pose.impact.arc != 0.f);
            PairedSolution previous;
            auto previousRotations = pose.publishedRotations;
            if (continueElbows)
            {
                previous
                    = solvePaired(rigs, pose.currentItemActor, handFromItem, pose.currentSwivel, pose.currentPronation);
                ++audit.searchCandidates;
                if (!pose.published)
                    for (unsigned side = 0; side < 2; ++side)
                        for (unsigned joint = 0; joint < 3; ++joint)
                            previousRotations[side][joint] = previous.arms[side].local[joint].getRotate();
            }
            const auto tryStep = [&](float fraction, PairedSolution& candidate) {
                if (continueElbows)
                    return solvePairedStep(rigs, interpolateItem(pose.currentItemActor, targetItem, fraction),
                        handFromItem, wideStyle, previous, previousRotations, duration, pose.urgent, clashGuard,
                        audit.searchCandidates, candidate);
                std::array<float, 2> swivel, pronation;
                for (unsigned side = 0; side < 2; ++side)
                {
                    swivel[side] = pose.currentSwivel[side] + (full.swivel[side] - pose.currentSwivel[side]) * fraction;
                    pronation[side]
                        = pose.currentPronation[side] + (full.pronation[side] - pose.currentPronation[side]) * fraction;
                }
                candidate = solvePaired(rigs, interpolateItem(pose.currentItemActor, targetItem, fraction),
                    handFromItem, swivel, pronation);
                ++audit.searchCandidates;
                bool candidateSpeedOk = true;
                if (pose.published)
                    for (unsigned side = 0; side < 2; ++side)
                        for (unsigned joint = 0; joint < 3; ++joint)
                            candidateSpeedOk = candidateSpeedOk
                                && rotationDistanceDegrees(pose.publishedRotations[side][joint],
                                       candidate.arms[side].local[joint].getRotate())
                                    <= (joint ? lowerSpeed : upperSpeed) * duration + .05f;
                return candidate.natural && candidateSpeedOk;
            };
            if (continueElbows)
            {
                // Six bounded continuation trials cost at most 300 pair
                // evaluations. They use exactly the existing speed limits.
                float lower = 0.f, upper = amount;
                for (unsigned trial = 0; trial < 6; ++trial)
                {
                    const float fraction = trial ? (lower + upper) * .5f : upper;
                    PairedSolution candidate;
                    if (tryStep(fraction, candidate))
                    {
                        desired = candidate;
                        accepted = true;
                        lower = fraction;
                        if (trial == 0)
                            break;
                    }
                    else
                        upper = fraction;
                }
                amount = lower;
            }
            else
            {
                float invalidAmount = amount;
                for (unsigned attempt = 0; attempt < 12; ++attempt)
                {
                    PairedSolution candidate;
                    if (tryStep(amount, candidate))
                    {
                        desired = candidate;
                        accepted = true;
                        // Halving locates a safe bracket. Refine within it instead
                        // of leaving most of the unchanged angular speed budget
                        // unused. Every published candidate passes both arm limits.
                        if (attempt > 0)
                        {
                            float lower = amount, upper = invalidAmount;
                            for (unsigned refinement = 0; refinement < 5; ++refinement)
                            {
                                const float middle = (lower + upper) * .5f;
                                PairedSolution refined;
                                if (tryStep(middle, refined))
                                {
                                    lower = middle;
                                    desired = refined;
                                }
                                else
                                    upper = middle;
                            }
                            amount = lower;
                        }
                        break;
                    }
                    invalidAmount = amount;
                    amount *= .5f;
                }
            }
            audit.pathAccepted = accepted;
            audit.pathFraction = accepted ? amount : 0.f;
            if (!accepted)
            {
                desired
                    = solvePaired(rigs, pose.currentItemActor, handFromItem, pose.currentSwivel, pose.currentPronation);
                ++audit.searchCandidates;
                audit.jointLimited = true;
                if (!desired.natural)
                {
                    pose.published = false;
                    return;
                }
            }
            pose.currentSwivel = desired.swivel;
            pose.currentPronation = desired.pronation;
        }
        if (pose.cache)
            interceptWorld
                = pose.target - pose.incoming * (std::min(pose.cachedOffset, pose.maxOffset) - interceptMotion);
        pose.snapshot = false;
        for (unsigned side = 0; side < 2; ++side)
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                pose.source.emplace_back(original[side].bones[joint], original[side].source[joint]);
                original[side].bones[joint]->setMatrix(desired.arms[side].local[joint]);
            }
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        refreshBoundsAfterPose(mObjectRoot.get(), visitor);
        const auto actualItemD = nodeWorldD(item);
        if (!actualItemD)
            return;
        const osg::Matrixf actualItemVal(*actualItemD);
        const osg::Matrixd renderActorD = nodeWorldD(mPtr.getRefData().getBaseNode()).value_or(*actorWorldD);
        const osg::Matrixf renderActor(renderActorD);
        osg::Matrixd invRenderActorD;
        if (!invRenderActorD.invert(renderActorD))
            return;
        pose.snapshot = true;
        pose.snapshotItemWorld = actualItemVal;
        pose.snapshotItemActor = osg::Matrixf(*actualItemD * invRenderActorD);
        pose.snapshotFrame = audit.frame;
        pose.currentItemActor = pose.snapshotItemActor;
        pose.lastSourceItemActor = sourceItemActor;
        pose.published = true;
        audit.active = true;
        audit.interceptPoint = interceptWorld;
        audit.requestedTarget = pose.target;
        const auto witness = pose.witnesses[std::min(witnessIndex, unsigned(pose.witnesses.size() - 1))];
        audit.materialPoint = witness;
        audit.itemContact = witness * actualItemVal;
        audit.contactError = (audit.itemContact - interceptWorld).length();
        audit.itemAxis = osg::Matrixf::transform3x3(pose.axis, actualItemVal);
        audit.itemAxis.normalize();
        audit.requestedAxis = audit.itemAxis;
        audit.renderActorOrigin = renderActor.getTrans();
        audit.renderActorRight = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), renderActor);
        audit.renderActorForward = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), renderActor);
        audit.renderActorUp = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), renderActor);
        audit.guardPelvis = pelvis * *actorWorld;
        audit.guardTorso = spine * *actorWorld;
        std::array<GuardJointMetrics, 2> metrics;
        std::array<std::array<osg::Matrixf, 3>, 2> actualWorld;
        std::array<std::array<osg::Matrixd, 3>, 2> actualWorldD;
        for (unsigned side = 0; side < 2; ++side)
        {
            osg::Matrixd invMetricD;
            if (!invMetricD.invert(metricToWorldD[side]))
                return;
            std::array<osg::Matrixf, 3> local, metric;
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                local[joint] = original[side].bones[joint]->getMatrix();
                const auto worldD = nodeWorldD(original[side].bones[joint]);
                if (!worldD)
                    return;
                actualWorldD[side][joint] = *worldD;
                actualWorld[side][joint] = osg::Matrixf(*worldD);
                metric[joint] = osg::Matrixf(*worldD * invMetricD);
                pose.publishedRotations[side][joint] = local[joint].getRotate();
                const float ortho = orthogonalityError(local[joint]),
                            translation
                    = osg::Vec3f(local[joint].getTrans() - original[side].source[joint].getTrans()).length();
                if (side)
                {
                    audit.leftMaxLocalOrthoError = std::max(audit.leftMaxLocalOrthoError, ortho);
                    audit.leftMaxLocalTranslationError = std::max(audit.leftMaxLocalTranslationError, translation);
                }
                else
                {
                    audit.maxLocalOrthoError = std::max(audit.maxLocalOrthoError, ortho);
                    audit.maxLocalTranslationError = std::max(audit.maxLocalTranslationError, translation);
                    if (joint == 0)
                        audit.upperLocalOrthoError = ortho;
                    else if (joint == 1)
                        audit.foreLocalOrthoError = ortho;
                    else
                        audit.handLocalOrthoError = ortho;
                }
                audit.overlayCorrectionDegrees = std::max(audit.overlayCorrectionDegrees,
                    rotationDistanceDegrees(original[side].source[joint].getRotate(), local[joint].getRotate()));
            }
            metrics[side] = rigs[side].measure(local, metric, 0.f);
        }
        audit.sourceWrist = original[0].world[2].getTrans();
        audit.sourceUpperLength
            = osg::Vec3f(original[0].world[1].getTrans() - original[0].world[0].getTrans()).length();
        audit.sourceForeLength = osg::Vec3f(original[0].world[2].getTrans() - original[0].world[1].getTrans()).length();
        audit.shoulder = actualWorld[0][0].getTrans();
        audit.elbow = actualWorld[0][1].getTrans();
        audit.wrist = actualWorld[0][2].getTrans();
        audit.shoulderError = (audit.shoulder - osg::Vec3f(original[0].world[0].getTrans())).length();
        audit.finalUpperLength = (audit.elbow - audit.shoulder).length();
        audit.finalForeLength = (audit.wrist - audit.elbow).length();
        audit.leftSourceWrist = original[1].world[2].getTrans();
        audit.leftShoulder = actualWorld[1][0].getTrans();
        audit.leftElbow = actualWorld[1][1].getTrans();
        audit.leftWrist = actualWorld[1][2].getTrans();
        audit.leftShoulderError = (audit.leftShoulder - osg::Vec3f(original[1].world[0].getTrans())).length();
        osg::Matrixd invActualRightHandD, invActualItemD;
        audit.gripError = invActualRightHandD.invert(actualWorldD[0][2])
            ? matrixError(osg::Matrixf(*actualItemD * invActualRightHandD), rigs[0].itemToHand)
            : matrixError(actualItemVal * osg::Matrixf::inverse(actualWorld[0][2]), rigs[0].itemToHand);
        audit.leftGripError = invActualItemD.invert(*actualItemD)
            ? matrixError(osg::Matrixf(actualWorldD[1][2] * invActualItemD), handFromItem[1])
            : matrixError(actualWorld[1][2] * osg::Matrixf::inverse(actualItemVal), handFromItem[1]);
        audit.sourceUpperLengthUnscaled = rigs[0].upperLength;
        audit.sourceForeLengthUnscaled = rigs[0].foreLength;
        audit.leftSourceUpperLengthUnscaled = rigs[1].upperLength;
        audit.leftSourceForeLengthUnscaled = rigs[1].foreLength;
        audit.skeletonShoulder = audit.shoulder * actorInverse;
        audit.skeletonElbow = audit.elbow * actorInverse;
        audit.skeletonWrist = audit.wrist * actorInverse;
        audit.finalUpperLengthUnscaled = (audit.skeletonElbow - audit.skeletonShoulder).length();
        audit.finalForeLengthUnscaled = (audit.skeletonWrist - audit.skeletonElbow).length();
        audit.leftFinalUpperLengthUnscaled
            = ((audit.leftElbow * actorInverse) - (audit.leftShoulder * actorInverse)).length();
        audit.leftFinalForeLengthUnscaled
            = ((audit.leftWrist * actorInverse) - (audit.leftElbow * actorInverse)).length();
        const auto& r = metrics[0];
        const auto& l = metrics[1];
        audit.wristSwingDegrees = r.wristSwing;
        audit.wristTwistDegrees = r.wristTwist;
        audit.palmFlexDegrees = r.palmFlex;
        audit.palmSideDegrees = r.palmSide;
        audit.forearmTwistDegrees = r.foreTwist;
        audit.upperSwingDegrees = r.upperSwing;
        audit.upperTwistDegrees = r.upperTwist;
        audit.signedElbowFlexDegrees = r.signedElbowFlex;
        audit.elbowHingeErrorDegrees = r.elbowHingeError;
        audit.bodyClearance = r.clearance;
        audit.elbowFlexDegrees = r.elbowFlex;
        audit.palmForward = r.palmForward;
        audit.palmLateral = r.palmLateral;
        audit.palmNormal = r.palmNormal;
        audit.totalPronationDegrees = r.foreTwist + r.wristTwist;
        audit.leftWristSwingDegrees = l.wristSwing;
        audit.leftWristTwistDegrees = l.wristTwist;
        audit.leftPalmFlexDegrees = l.palmFlex;
        audit.leftPalmSideDegrees = l.palmSide;
        audit.leftForearmTwistDegrees = l.foreTwist;
        audit.leftUpperSwingDegrees = l.upperSwing;
        audit.leftUpperTwistDegrees = l.upperTwist;
        audit.leftSignedElbowFlexDegrees = l.signedElbowFlex;
        audit.leftElbowHingeErrorDegrees = l.elbowHingeError;
        audit.leftBodyClearance = l.clearance;
        audit.leftNatural = l.natural();
        audit.jointLimited
            = audit.jointLimited || (pose.enabled && (!r.natural() || !l.natural() || audit.leftGripError > .02f));
        audit.clamped = audit.jointLimited;
        audit.fitted = pose.enabled && !audit.jointLimited && audit.contactError < 1.f && audit.leftGripError < .02f;
    }

    bool WeaponActorAnimation::hasNpcTwoHandGuardMeshForCombat() const
    {
        osg::ref_ptr<osg::Node> item;
        return mNpcTwoHandGuardPose && mNpcTwoHandGuardPose->snapshot && getWeaponsShown()
            && mNpcTwoHandGuardPose->item.lock(item) && getPartNode(ESM::PRT_Weapon) == item.get();
    }

    bool WeaponActorAnimation::applyPublishedTwoHandGuardPoseForCapture(GuardPoseBackup& backup) const
    {
        if (!mNpcTwoHandGuardPose || !mNpcTwoHandGuardPose->published || !mNpcTwoHandGuardPose->source.empty())
            return false;
        std::array<GripArm, 2> arms;
        if (!captureGuardArm(getNodeMap(), false, arms[0]) || !captureGuardArm(getNodeMap(), true, arms[1]))
            return false;
        for (unsigned side = 0; side < 2; ++side)
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                auto* bone = arms[side].bones[joint];
                const osg::Matrixf saved = bone->getMatrix();
                backup.emplace_back(bone, saved);
                osg::Matrixf mat = osg::Matrixf::rotate(mNpcTwoHandGuardPose->publishedRotations[side][joint]);
                mat.setTrans(saved.getTrans());
                bone->setMatrix(mat);
            }
        return true;
    }

    bool WeaponActorAnimation::commitPublishedTwoHandGuardPoseToBlendStart() const
    {
        if (!mNpcTwoHandGuardPose || !mNpcTwoHandGuardPose->published)
            return false;
        std::array<GripArm, 2> arms;
        if (!captureGuardArm(getNodeMap(), false, arms[0]) || !captureGuardArm(getNodeMap(), true, arms[1]))
            return false;
        for (unsigned side = 0; side < 2; ++side)
            for (unsigned joint = 0; joint < 3; ++joint)
                if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(arms[side].bones[joint]))
                {
                    const osg::Matrix savedMat = nif->getMatrix();
                    nif->setRotation(mNpcTwoHandGuardPose->publishedRotations[side][joint]);
                    nif->setMatrix(savedMat);
                }
        return true;
    }

    bool NpcAnimation::getMeleeWrists(osg::Vec3f& left, osg::Vec3f& right, bool armed) const
    {
        // Draw state can change before the animation attaches or hides the weapon.
        const bool showingWeapon = mShowWeapons && mObjectParts[ESM::PRT_Weapon];
        if (showingWeapon != armed || isRagdollPose())
            return false;
        // A balancing hand can pass close to the other wrist while the
        // shaft is in one hand. It is not a two-wrist target until regrip.
        const auto group = getActiveGroup(BoneGroup_RightArm);
        if (hasNpcPairedGroup(group))
        {
            const float time = getCurrentTime(group);
            if (group == "brutal_npc_kick" || group == "brutal_npc_kick_swing")
            {
                if (time >= getTextKeyTime(group, "release support") && time < getTextKeyTime(group, "grip support"))
                    return false;
            }
            else if (group == "weapontwohand" || group == "blunttwohand" || group == "weapontwowide")
            {
                if (time < getTextKeyTime(group, "unequip stop"))
                    return false;
            }
        }
        // The animation controller restores its source pose ahead of combat
        // text keys. Use the same rendered guard snapshot as the blade trace.
        if (hasNpcTwoHandGuardMeshForCombat() && mNpcGuardGeometry.active && mNpcGuardGeometry.twoHanded)
        {
            const auto& pose = *mNpcTwoHandGuardPose;
            const auto actor = nodeWorld(mPtr.getRefData().getBaseNode());
            if (actor && pose.snapshotFrame == mNpcGuardGeometry.frame)
            {
                const auto delta = osg::Matrixf::inverse(pose.snapshotItemWorld) * pose.snapshotItemActor * *actor;
                left = mNpcGuardGeometry.leftWrist * delta;
                right = mNpcGuardGeometry.wrist * delta;
                return true;
            }
        }
        const auto l = getBoneWorldMatrix("Bip01 L Hand"), r = getBoneWorldMatrix("Bip01 R Hand");
        if (!l || !r)
            return false;
        left = l->getTrans();
        right = r->getTrans();
        return true;
    }

    std::optional<WeaponActorAnimation::NpcGuardMeshTrace> WeaponActorAnimation::traceNpcTwoHandGuardMeshForAudit(
        const osg::Vec3f& origin, const osg::Vec3f& end, bool combat) const
    {
        if (!mNpcTwoHandGuardPose || !mNpcTwoHandGuardPose->snapshot || !finite(origin) || !finite(end))
            return {};
        const auto& pose = *mNpcTwoHandGuardPose;
        if (pose.snapshotFrame != mNpcGuardGeometry.frame)
            return {};
        auto itemWorld = pose.snapshotItemWorld;
        if (combat)
        {
            if (!hasNpcTwoHandGuardMeshForCombat())
                return {};
            const auto actor = nodeWorld(mPtr.getRefData().getBaseNode());
            if (!actor)
                return {};
            itemWorld = pose.snapshotItemActor * *actor;
        }
        const auto contact = traceGuardTriangles(origin, end, itemWorld, pose.triangles);
        if (!contact)
            return {};
        return NpcGuardMeshTrace{ pose.snapshotFrame, contact->hit, contact->gap, contact->point,
            pose.surfaces.texture(contact->face) };
    }

    bool WeaponActorAnimation::prepareNpcTwoHandGuardMeshForCombat(PreparedNpcGuardMesh& out, float padding) const
    {
        out.triangles.clear();
        out.bounds.init();
        out.twoHand = true;
        if (!mNpcTwoHandGuardPose || !mNpcTwoHandGuardPose->snapshot || !hasNpcTwoHandGuardMeshForCombat())
            return false;
        const auto& pose = *mNpcTwoHandGuardPose;
        if (pose.snapshotFrame != mNpcGuardGeometry.frame)
            return false;
        const auto actor = nodeWorld(mPtr.getRefData().getBaseNode());
        if (!actor)
            return false;
        const osg::Matrixf itemWorld = pose.snapshotItemActor * *actor;
        return buildPreparedGuardMesh(out, pose.triangles, itemWorld, padding);
    }

    std::string WeaponActorAnimation::getNpcTwoHandGuardSurfaceTexture(std::size_t face) const
    {
        return mNpcTwoHandGuardPose ? mNpcTwoHandGuardPose->surfaces.texture(face) : std::string();
    }
}
