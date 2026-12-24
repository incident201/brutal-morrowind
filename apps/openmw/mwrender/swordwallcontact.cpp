#include <components/settings/values.hpp>
#include "npcanimation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <set>

#include <osg/Geometry>
#include <osg/FrameStamp>
#include <osg/TriangleIndexFunctor>
#include <components/debug/debuglog.hpp>
#include <components/esm/defs.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/convert.hpp>
#include <Jolt/Geometry/ConvexHullBuilder.h>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/skeleton.hpp>

#include "camera.hpp"
#include "griparms.hpp"
#include "renderingmanager.hpp"
#include "vismask.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"

namespace MWRender
{
    namespace
    {
        struct Triangles
        {
            std::vector<std::array<unsigned int, 3>> triangles;
            void operator()(unsigned int a, unsigned int b, unsigned int c) { triangles.push_back({ a, b, c }); }
        };

        // Cache the real rendered blade, including its tip and width. There is no reach
        // extension, contact sphere, eye ray or invented side of the swing here.
        class BladeMeshVisitor : public osg::NodeVisitor
        {
            osg::Matrixf mRootInverse;
        public:
            std::vector<std::pair<osg::Vec3f, osg::Vec3f>> edges;
            float tip = 0.f;
            explicit BladeMeshVisitor(osg::Node* root)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mRootInverse(osg::Matrixf::inverse(osg::computeLocalToWorld(osg::NodePath{ root })))
            {
                setTraversalMask(~(Mask_UpdateVisitor | Mask_Effect | Mask_ParticleSystem));
            }
            // Edge sampling can miss a rounded guard or the corner of a broad
            // head. Plane clearance only needs the convex hull of the mesh.
            // Build it once per mount, keeping the real edges for hit detection.
            std::vector<osg::Vec3f> buildRecoilHull() const
            {
                if (edges.size() < 3 || edges.size() > 100000)
                    return {};
                JPH::ConvexHullBuilder::Positions points;
                points.reserve(edges.size() * 2);
                for (const auto& [a, b] : edges)
                {
                    points.push_back(Misc::Convert::toJolt<JPH::Vec3>(a));
                    points.push_back(Misc::Convert::toJolt<JPH::Vec3>(b));
                }
                JPH::ConvexHullBuilder hull(points);
                const char* error = nullptr;
                const auto result = hull.Initialize(128, .01f, error);
                if (result != JPH::ConvexHullBuilder::EResult::Success
                    && result != JPH::ConvexHullBuilder::EResult::MaxVerticesReached)
                    return {};
                std::vector<osg::Vec3f> support;
                support.reserve(hull.GetNumVerticesUsed());
                std::vector<bool> used(points.size());
                for (const auto* face : hull.GetFaces())
                {
                    const auto* edge = face->mFirstEdge;
                    do
                    {
                        const int index = edge->mStartIdx;
                        if (!used[index])
                        {
                            support.push_back(Misc::Convert::toOsg(points[index]));
                            used[index] = true;
                        }
                        edge = edge->mNextEdge;
                    } while (edge != face->mFirstEdge);
                }
                return support;
            }

            void limitSamples()
            {
                // Keep real material edges, including all six coordinate
                // extrema. Dense replacement meshes must not make every swing
                // trace tens of thousands of almost identical segments.
                constexpr std::size_t limit = 64;
                if (edges.size() <= limit)
                    return;
                std::vector<std::pair<osg::Vec3f, osg::Vec3f>> selected;
                std::vector<bool> used(edges.size(), false);
                std::vector<float> distance(edges.size(), std::numeric_limits<float>::infinity());
                const auto take = [&](std::size_t index) {
                    if (used[index]) return;
                    used[index] = true;
                    const auto edge = edges[index];
                    selected.push_back(edge);
                    for (std::size_t i = 0; i < edges.size(); ++i)
                    {
                        const auto center = (edges[i].first + edges[i].second) * .5f;
                        distance[i] = std::min(distance[i], std::min((center - edge.first).length2(),
                            (center - edge.second).length2()));
                    }
                };
                for (unsigned axis = 0; axis < 3; ++axis)
                    for (const float sign : { -1.f, 1.f })
                    {
                        std::size_t best = 0;
                        float support = -std::numeric_limits<float>::infinity();
                        for (std::size_t i = 0; i < edges.size(); ++i)
                        {
                            const float value = std::max(edges[i].first[axis] * sign, edges[i].second[axis] * sign);
                            if (value > support) { support = value; best = i; }
                        }
                        take(best);
                    }
                while (selected.size() < limit)
                {
                    std::size_t best = edges.size();
                    float farthest = -1.f;
                    for (std::size_t i = 0; i < edges.size(); ++i)
                        if (!used[i] && distance[i] > farthest) { best = i; farthest = distance[i]; }
                    if (best == edges.size()) break;
                    take(best);
                }
                edges = std::move(selected);
            }
            void apply(osg::Geometry& geometry) override
            {
                const auto* array = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
                if (!array)
                    return;
                const osg::Matrixf local = osg::computeLocalToWorld(getNodePath()) * mRootInverse;
                std::vector<osg::Vec3f> points;
                for (const auto& vertex : *array)
                {
                    const osg::Vec3f point = vertex * local;
                    points.push_back(point);
                    if (std::isfinite(point.y()))
                        tip = std::max(tip, point.y());
                }
                osg::TriangleIndexFunctor<Triangles> triangles;
                geometry.accept(triangles);
                std::set<std::pair<unsigned int, unsigned int>> unique;
                for (const auto& triangle : triangles.triangles)
                    for (unsigned int i = 0; i < 3; ++i)
                    {
                        auto a = triangle[i], b = triangle[(i + 1) % 3];
                        if (a >= points.size() || b >= points.size() || a == b)
                            continue;
                        if (a > b)
                            std::swap(a, b);
                        const auto finite = [](const osg::Vec3f& point) {
                            return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
                        };
                        if (finite(points[a]) && finite(points[b]) && unique.emplace(a, b).second)
                            edges.emplace_back(points[a], points[b]);
                    }
            }
        };

        struct Pose
        {
            osg::Vec3f translation, scale;
            osg::Quat rotation, scaleRotation;
            explicit Pose(const osg::Matrixf& matrix)
            {
                matrix.decompose(translation, rotation, scale, scaleRotation);
            }
        };

        constexpr float sGuideTravel = 21.f;

        // A thrust can recoil through the open guide, just as on the drive.
        // Keep its wrist near the authored station and cap the slide at the
        // intersection of the shaft with the arm's reach sphere.
        osg::Vec3f guideSlide(const osg::Vec3f& wrist, const osg::Vec3f& shoulder, float reach,
            const osg::Matrixf& correction, osg::Vec3f shaft)
        {
            shaft.normalize();
            const osg::Vec3f target = wrist * correction;
            const osg::Vec3f offset = target - shoulder;
            const float along = offset * shaft;
            const float room = std::sqrt(std::max(0.f, reach * reach - offset.length2() + along * along)) - along;
            return shaft * std::clamp((wrist - target) * shaft, 0.f, std::clamp(room, 0.f, sGuideTravel));
        }

        bool isSpearRecoil(std::string_view key)
        {
            return key == "bouncejab" || key == "bouncehigh";
        }

        osg::Matrixf between(const Pose& a, const Pose& b, float t)
        {
            osg::Quat rotation, scaleRotation;
            rotation.slerp(t, a.rotation, b.rotation);
            scaleRotation.slerp(t, a.scaleRotation, b.scaleRotation);
            return osg::Matrixf::rotate(scaleRotation.inverse())
                * osg::Matrixf::scale(a.scale * (1.f - t) + b.scale * t)
                * osg::Matrixf::rotate(scaleRotation) * osg::Matrixf::rotate(rotation)
                * osg::Matrixf::translate(a.translation * (1.f - t) + b.translation * t);
        }
    }


    void NpcAnimation::configureSwordWallSweep(std::uint64_t swing, std::string_view group, std::string_view key)
    {
        auto& contact = mSwordWallContact;
        if (contact.swing != swing)
        {
            contact.swing = swing;
            contact.pending = false;
            contact.samples = 0;
            mSwordWallStruck = false;
            for (auto& weapon : mWallWeapons)
                weapon.recoilAge = -1.f;
        }
        contact.armed = !key.empty() && !mSwordWallStruck;
        mSwordWallGroup = group;
        mSwordWallKey = key;
        if (key.empty())
            contact.pending = false;
    }

    bool NpcAnimation::consumeSwordWallContact(std::uint64_t swing, std::string& key)
    {
        auto& contact = mSwordWallContact;
        if (!contact.pending)
            return false;
        contact.pending = false;
        if (contact.swing != swing || (mWallStruckMount == 0 ? getWeaponNode()
                : mShowCarriedLeft && mObjectParts[ESM::PRT_Shield] ? mObjectParts[ESM::PRT_Shield]->getNode().get() : nullptr)
                != mWallWeapons[mWallStruckMount].node.get())
            return false;
        key = contact.key;
        return true;
    }

    bool NpcAnimation::applySwordWallCorrection(
        const osg::Matrixf& correction, const osg::FrameStamp& frameStamp, osg::Matrixf* applied)
    {
        struct CorrectedBone
        {
            osg::MatrixTransform* node;
            osg::Matrixf sourceWorld, published;
        };
        std::vector<CorrectedBone> checked;
        osg::Matrixf sourceGrip;
        float checkedClamp = 0.f;
        const bool paired = hasPairedViewmodel();
        const bool polearm = hasPolearmViewmodel();
        const bool highJab = mViewmodelSet == BrutalViewmodel_Spear && mSwordWallContact.key == "bouncehigh";
        const bool twoHanded = paired || (polearm && !highJab);
        const bool leftOnly = !twoHanded && mWallStruckMount == 1u;
        unsigned armCount = twoHanded ? 2u : 1u;
        const bool auditArms = std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS") != nullptr;
        // Keep the authored pose for restoring, also when the clinch fit moved this bone first.
        const auto authored = [&](osg::MatrixTransform* bone) {
            const auto clinch = std::find_if(mClinchSourcePose.begin(), mClinchSourcePose.end(),
                [bone](const auto& entry) { return entry.first.get() == bone; });
            return clinch == mClinchSourcePose.end() ? osg::Matrixf(bone->getMatrix()) : clinch->second;
        };
        const auto remember = [&](osg::MatrixTransform* bone) {
            if (std::none_of(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
                    [bone](const auto& entry) { return entry.first.get() == bone; }))
                mSwordWallSourcePose.emplace_back(bone, authored(bone));
        };
        if (applied)
            *applied = correction;
        // Always solve anchored two-bone arm IK rather than detaching clavicles from the spine.
        // One-handed weapons and dual daggers only solve the arm holding the struck blade; the
        // opposite arm keeps its authored bounce animation untouched.
        const char* primaryHandName = leftOnly ? "Bip01 L Hand" : "Bip01 R Hand";
        const auto primaryHandIt = getNodeMap().find(primaryHandName);
        if (primaryHandIt == getNodeMap().end() || primaryHandIt->second->getParentalNodePaths().empty())
            return false;
        const bool composeWithTail = std::any_of(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
            [bone = primaryHandIt->second.get()](const auto& entry) { return entry.first.get() == bone; });
        const osg::Matrixf total = composeWithTail ? mSwordWallAppliedTail * correction : correction;
        const auto sourceLocal = [&](osg::MatrixTransform* bone) {
            const auto found = std::find_if(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
                [bone](const auto& entry) { return entry.first.get() == bone; });
            return found == mSwordWallSourcePose.end() ? osg::Matrixf(bone->getMatrix()) : found->second;
        };
        osg::Vec3f pivot = osg::computeLocalToWorld(primaryHandIt->second->getParentalNodePaths().front()).getTrans();
        if (twoHanded)
        {
            const auto leftHandIt = getNodeMap().find("Bip01 L Hand");
            if (leftHandIt != getNodeMap().end() && !leftHandIt->second->getParentalNodePaths().empty())
                pivot = (pivot
                            + osg::computeLocalToWorld(leftHandIt->second->getParentalNodePaths().front()).getTrans())
                    * .5f;
        }
        std::array<GripArm, 2> arms;
        osg::Matrixf fitted;
        GripArmLimits limits;
        const bool jab = mViewmodelSet == BrutalViewmodel_Spear && isSpearRecoil(mSwordWallContact.key);
        if (jab)
        {
            // The rear wrist can pass directly beside the shoulder on a
            // deep withdrawal. Keep the elbow out along the guard's bend
            // plane until the correction has eased back to the authored pose.
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            const osg::Vec3f right(std::cos(yaw), -std::sin(yaw), 0.f);
            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
            const float weight = std::min((pivot * total - pivot).length() / 4.f, 1.f);
            limits.elbows[0] = { right + forward * .23f - osg::Z_AXIS * .76f, float(osg::PI) * weight };
        }
        if (!solveSharedGripArms(getNodeMap(), total, pivot, sourceLocal, arms, fitted, limits, armCount, leftOnly))
            return false;
        if (applied)
            *applied = fitted;
        float catchWeight = 1.f;
        if (highJab && !mSwordWallContact.pending)
        {
            // The left palm is free until the shaft drops back to the hip.
            // Ease it onto the corrected grip during the authored catch,
            // including the correction tail that carries over into idle.
            const float time = getCurrentTime(mSwordWallGroup);
            const float start = getTextKeyTime(mSwordWallGroup + ": bouncehigh catch");
            const float stop = getTextKeyTime(mSwordWallGroup + ": bouncehigh stop");
            if (start >= 0.f && stop > start && (time > start || mSwordWallTailAge >= 0.f))
            {
                const float t = time > start ? std::min((time - start) / (stop - start), 1.f) : 1.f;
                catchWeight = t * t * (3.f - 2.f * t);
                std::array<GripArm, 2> left;
                float clamp = 0.f;
                if (solveGripArms(getNodeMap(), {}, sourceLocal, left, clamp, {}, nullptr, 1, nullptr, true))
                {
                    arms[1] = left[0];
                    armCount = 2;
                }
            }
        }
        if (armCount == 2 && (auditArms || jab))
        {
            const auto* weaponNode = getWeaponNode();
            if (weaponNode && !weaponNode->getParentalNodePaths().empty())
            {
                const osg::Matrixf item = osg::computeLocalToWorld(weaponNode->getParentalNodePaths().front());
                const osg::Matrixf currentHand = osg::computeLocalToWorld(arms[0].bones[2]->getParentalNodePaths().front());
                const osg::Matrixf sourceItem = item * osg::Matrixf::inverse(currentHand) * arms[0].world[2];
                sourceGrip = arms[1].world[2] * osg::Matrixf::inverse(sourceItem);
                if (jab)
                {
                    const auto& arm = arms[1].world;
                    const float reach = (arm[1].getTrans() - arm[0].getTrans()).length()
                        + (arm[2].getTrans() - arm[1].getTrans()).length() - .05f;
                    const auto slide = guideSlide(arm[2].getTrans(), arm[0].getTrans(), reach, fitted,
                        osg::Matrixf::transform3x3(osg::Y_AXIS, sourceItem * fitted));
                    osg::Matrixf guide = fitted * osg::Matrixf::translate(slide);
                    if (catchWeight < 1.f)
                    {
                        const auto wrist = arm[2].getTrans();
                        osg::Quat turn;
                        turn.slerp(catchWeight, osg::Quat(), guide.getRotate());
                        guide = osg::Matrixf::translate(-wrist) * osg::Matrixf::rotate(turn)
                            * osg::Matrixf::translate(wrist + (wrist * guide - wrist) * catchWeight);
                    }
                    const std::array<osg::Matrixf, 2> goals{ fitted, guide };
                    std::array<GripArm, 2> guided;
                    float clamp = 0.f;
                    if (solveGripArms(getNodeMap(), fitted, sourceLocal, guided, clamp, limits, &goals) && clamp < .005f)
                    {
                        arms[1] = guided[1];
                        sourceGrip = arm[2] * goals[1] * osg::Matrixf::inverse(sourceItem * fitted);
                    }
                }
            }
        }
        if (auditArms)
        {
            for (unsigned side = 0; side < armCount; ++side)
                for (unsigned joint = 0; joint < arms[side].bones.size(); ++joint)
                    checked.push_back({ arms[side].bones[joint], arms[side].world[joint], arms[side].result[joint] });
        }
        // All validation and IK solves finish before any bone is modified.
        for (unsigned side = 0; side < armCount; ++side)
            for (unsigned joint = 0; joint < arms[side].bones.size(); ++joint)
            {
                remember(arms[side].bones[joint]);
                arms[side].bones[joint]->setMatrix(arms[side].result[joint]);
            }
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        osg::NodeVisitor bounds(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
        bounds.setVisitorType(osg::NodeVisitor::UPDATE_VISITOR);
        bounds.setTraversalNumber(frameStamp.getFrameNumber());
        bounds.setFrameStamp(new osg::FrameStamp(frameStamp));
        bounds.setNodeMaskOverride(~0u);
        mObjectRoot->accept(bounds);
        if (!checked.empty())
        {
            double anchorError = 0., lengthError = 0., callbackError = 0.;
            std::array<osg::Matrixf, 6> actual;
            for (unsigned i = 0; i < checked.size(); ++i)
            {
                actual[i] = osg::computeLocalToWorld(checked[i].node->getParentalNodePaths().front());
                if (i % 3 == 0)
                    anchorError = std::max(anchorError,
                        (actual[i].getTrans() - checked[i].sourceWorld.getTrans()).length());
                else
                    lengthError = std::max(lengthError, std::abs(
                        (actual[i].getTrans() - actual[i - 1].getTrans()).length()
                        - (checked[i].sourceWorld.getTrans() - checked[i - 1].sourceWorld.getTrans()).length()));
                const auto& local = checked[i].node->getMatrix();
                for (unsigned element = 0; element < 16; ++element)
                    callbackError = std::max(callbackError,
                        std::abs(local.ptr()[element] - checked[i].published.ptr()[element]));
            }
            float gripError = 0.f;
            if (armCount == 2 && checked.size() == 6)
            {
                if (const auto* item = getWeaponNode(); item && !item->getParentalNodePaths().empty())
                {
                    const osg::Matrixf itemWorld = osg::computeLocalToWorld(item->getParentalNodePaths().front());
                    const osg::Matrixf actualGrip = actual[5] * osg::Matrixf::inverse(itemWorld);
                    gripError = (actualGrip.getTrans() - sourceGrip.getTrans()).length();
                }
            }
            Log(Debug::Info) << (paired ? "Paired recoil audit: anchorError="
                                        : polearm ? "Polearm recoil audit: anchorError="
                                                  : "Single-arm recoil audit: anchorError=")
                             << anchorError << " lengthError=" << lengthError << " gripError=" << gripError
                             << " reachClamp=" << checkedClamp << " callbackError=" << callbackError;
        }
        return true;
    }

    bool NpcAnimation::sampleSwordWallContact(float duration, const osg::FrameStamp& frameStamp)
    {
        mSwordWallAppliedTail.makeIdentity();
        // Disabled/third-person actors never resolve animation keys or item mounts.
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalWallBounce
            || mViewMode != VM_FirstPerson || !mShowWeapons || mBodyAwareness || useFullBodyFirstPerson())
        {
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
            for (auto& weapon : mWallWeapons)
            {
                weapon.history = false;
                weapon.recoilAge = -1.f;
            }
            return false;
        }
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0)
        {
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
            for (auto& weapon : mWallWeapons)
            {
                weapon.history = false;
                weapon.recoilAge = -1.f;
            }
            return false;
        }
        osg::Node* left = mViewmodelSet == BrutalViewmodel_Dagger && mShowCarriedLeft
            && carriesLeftWeapon() && mObjectParts[ESM::PRT_Shield]
            ? mObjectParts[ESM::PRT_Shield]->getNode().get() : nullptr;
        const std::array<osg::Node*, 2> nodes{ getWeaponNode(), left };
        const auto& struck = mWallWeapons[mWallStruckMount];
        if (struck.node.get() != nodes[mWallStruckMount])
        {
            // A replacement weapon/rig cannot inherit the outgoing model's recovery.
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
        }
        bool active = false;
        if (mSwordWallCorrectionValid)
        {
            const auto& contact = mSwordWallContact;
            const float time = mSwordWallGroup.empty() ? -1.f : getCurrentTime(mSwordWallGroup);
            const float start = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " start");
            const float stop = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " stop");
            active = struck.materialWitness && struck.recoilAge >= 0.f
                && struck.recoilAge + std::max(duration, 0.f) <= .45f
                && (contact.pending || (time >= start && time <= stop));
        }
        if (mSwordWallCorrectionValid && !active)
        {
            // The clearance fold does not become zero when the extra retreat
            // envelope ends. Carry the actual last correction into the incoming
            // idle/attack pose and release it continuously, also on a new swing.
            mSwordWallTailAge = mSwordWallTailAge < 0.f ? 0.f : mSwordWallTailAge + std::max(duration, 0.f);
            const float t = std::clamp(mSwordWallTailAge / .28f, 0.f, 1.f);
            // Interpolate in a nearby frame. A world-space rotation about an
            // exterior pivot has a huge cancelling translation; interpolating
            // those independently sends the hands thousands of units away.
            const float blend = t * t * (3.f - 2.f * t);
            osg::Matrixf tail = osg::Matrixf::translate(-mSwordWallCorrectionOrigin)
                * between(Pose(mSwordWallLastCorrection), Pose(osg::Matrixf()), blend)
                * osg::Matrixf::translate(mSwordWallCorrectionOrigin);
            if (mViewmodelSet == BrutalViewmodel_Spear && isSpearRecoil(mSwordWallContact.key))
            {
                // A deep pull puts the rear fist behind the shoulder. Route
                // the grip back below the socket so the elbow never folds
                // through full flexion on the way back to middle guard.
                const float withdrawn = mSwordWallLastCorrection.getTrans().length();
                const float dip = std::clamp((withdrawn - 4.f) * .65f, 0.f, 10.f);
                tail.setTrans(tail.getTrans() - osg::Z_AXIS * (4.f * blend * (1.f - blend) * dip));
            }
            applySwordWallCorrection(tail, frameStamp, &mSwordWallAppliedTail);
            if (t >= 1.f)
            {
                mSwordWallCorrectionValid = false;
                mSwordWallTailAge = -1.f;
            }
        }
        // Both real dagger mounts participate. A shield is never treated as a blade.
        // The first certified contact owns the swing, the effect and the recoil.
        bool hit = false;
        for (unsigned mount = 0; mount < nodes.size(); ++mount)
        {
            if (mSwordWallStruck && mount != mWallStruckMount)
            {
                // Its arm also recoils, although only the struck item owns the
                // response. Never sweep this sibling from a pre-recoil pose.
                mWallWeapons[mount].history = false;
                continue;
            }
            hit = sampleWeaponWallContact(mount, nodes[mount], duration, frameStamp) || hit;
        }
        return hit;
    }

    bool NpcAnimation::sampleWeaponWallContact(unsigned mount, osg::Node* node, float duration,
        const osg::FrameStamp& frameStamp)
    {
        auto& weapon = mWallWeapons[mount];
        auto& contact = mSwordWallContact;
        auto world = MWBase::Environment::get().getWorld();
        auto* camera = world->getCamera();
        if (mPtr != MWMechanics::getPlayer() || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mBodyAwareness || !mShowWeapons || !camera)
        {
            weapon.history = false;
            return false;
        }
        if (node != weapon.node.get())
        {
            weapon.node = node;
            weapon.history = false;
            weapon.materialWitness = false;
            weapon.recoilAge = -1.f;
            contact.pending = false;
            weapon.vertices.clear();
            weapon.recoilHull.clear();
            weapon.edges.clear();
            if (node)
            {
                BladeMeshVisitor mesh(node);
                node->accept(mesh);
                if (hasPairedViewmodel() || mViewmodelSet == BrutalViewmodel_Halberd)
                    weapon.recoilHull = mesh.buildRecoilHull();
                mesh.limitSamples();
                weapon.tip = mesh.tip;
                weapon.base = 0.f;
                const auto vertex = [&](const osg::Vec3f& point) {
                    const auto found = std::find_if(weapon.vertices.begin(), weapon.vertices.end(),
                        [&](const osg::Vec3f& v) { return (point - v).length2() < 1e-8f; });
                    if (found != weapon.vertices.end())
                        return std::size_t(found - weapon.vertices.begin());
                    weapon.vertices.push_back(point);
                    return weapon.vertices.size() - 1;
                };
                std::set<std::pair<std::size_t, std::size_t>> unique;
                if (std::isfinite(mesh.tip))
                    for (auto [a, b] : mesh.edges)
                    {
                        // The heel and guard are real sword geometry too. Cropping a
                        // guessed percentage discarded the only crossing when pressed
                        // against a wall, leaving every retained blade point inside it.
                        weapon.base = std::min({ weapon.base, a.y(), b.y() });
                        auto i = vertex(a), j = vertex(b);
                        if (i > j)
                            std::swap(i, j);
                        if (i != j && unique.emplace(i, j).second)
                            weapon.edges.emplace_back(i, j);
                    }
            }
        }
        if (!node || weapon.vertices.empty())
            return false;
        const auto paths = node->getParentalNodePaths();
        if (paths.empty())
            return false;
        const osg::Matrixf raw = osg::computeLocalToWorld(paths.front());
        const auto* root = mPtr.getRefData().getBaseNode();
        const auto rootPaths = root->getParentalNodePaths();
        if (rootPaths.empty())
            return false;
        const osg::Vec3f rootScale = root->getScale(), rootPosition = root->getPosition();
        const osg::Quat rootAttitude = root->getAttitude();
        const osg::Matrixf rootLocal = osg::Matrixf::scale(rootScale) * osg::Matrixf::rotate(rootAttitude)
            * osg::Matrixf::translate(rootPosition);
        const osg::Matrixf rootWorld = osg::computeLocalToWorld(rootPaths.front());
        const osg::Matrixf parent = osg::Matrixf::inverse(rootLocal) * rootWorld;
        const osg::Matrixf previousRoot = osg::Matrixf::scale(weapon.previousRootScale)
            * osg::Matrixf::rotate(weapon.previousRootAttitude)
            * osg::Matrixf::translate(weapon.previousRootPosition) * parent;

        // Match the FP cull projection. Its shared near/far and jitter cancel in
        // P_fp * inverse(P_world), leaving a view-space XY scale. Interpolate the
        // raw weapon, race root and camera separately: decomposing the FOV-scaled
        // world matrix would permute scale axes and invent a different blade.
        const osg::Matrixf view = camera->getViewMatrix();
        const osg::Matrixf cameraWorld = osg::Matrixf::inverse(view);
        double fov = mFirstPersonFieldOfView, aspect = 1., near = 1., far = 8192.;
        float fovRatio = 1.f;
        if (camera->getProjectionMatrix().getPerspective(fov, aspect, near, far))
            fovRatio = std::tan(osg::DegreesToRadians(fov) * .5) / std::tan(osg::DegreesToRadians(mFirstPersonFieldOfView) * .5f);
        const auto projected = [](const osg::Matrixf& pose, const osg::Matrixf& cameraMatrix, float ratio) {
            if (std::abs(ratio - 1.f) < 1e-5f)
                return pose;
            return pose * osg::Matrixf::inverse(cameraMatrix)
                * osg::Matrixf::scale(ratio, ratio, 1.f) * cameraMatrix;
        };
        const osg::Matrixf matrix = projected(raw, cameraWorld, fovRatio);
        const osg::Matrixf previous = projected(weapon.previousMatrix,
            weapon.previousCamera, weapon.previousFovRatio);
        const Pose a(weapon.previousMatrix * osg::Matrixf::inverse(previousRoot));
        const Pose b(raw * osg::Matrixf::inverse(rootWorld));
        const Pose cameraA(weapon.previousCamera), cameraB(cameraWorld);
        const auto angleBetween = [](const osg::Quat& x, const osg::Quat& y) {
            return float(2. * std::acos(std::clamp(std::abs(x.asVec4() * y.asVec4()), 0., 1.)));
        };
        const float rootAngle = angleBetween(weapon.previousRootAttitude, rootAttitude);
        const float angle = angleBetween(a.rotation, b.rotation) + rootAngle
            + (std::abs(fovRatio - 1.f) > 1e-5f ? angleBetween(cameraA.rotation, cameraB.rotation) : 0.f);
        const auto uniform = [](const osg::Vec3f& scale) {
            return std::abs(scale.x() - scale.y()) < .002f && std::abs(scale.x() - scale.z()) < .002f;
        };
        const float time = mSwordWallGroup.empty() ? -1.f : getCurrentTime(mSwordWallGroup);
        const osg::Vec3f position = mPtr.getRefData().getPosition().asVec3();
        const bool history = weapon.history && duration > 0.f && duration <= .15f && uniform(a.scale) && uniform(b.scale)
            && (position - weapon.previousPosition).length2() < 128.f * 128.f
            && !(time >= 0.f && weapon.previousTime >= 0.f && time < weapon.previousTime - .001f)
            && angle <= osg::DegreesToRadians(100.f);
        const osg::Vec3f previousRootScale = weapon.previousRootScale;
        const osg::Vec3f previousRootPosition = weapon.previousRootPosition;
        const osg::Quat previousRootAttitude = weapon.previousRootAttitude;
        const float previousFovRatio = weapon.previousFovRatio;
        const osg::Matrixf previousRaw = weapon.previousMatrix;
        weapon.previousMatrix = raw;
        weapon.previousCamera = cameraWorld;
        weapon.previousRootScale = rootScale;
        weapon.previousRootPosition = rootPosition;
        weapon.previousRootAttitude = rootAttitude;
        weapon.previousFovRatio = fovRatio;
        weapon.previousPosition = position;
        weapon.previousTime = time;
        weapon.history = true;
        contact.currentBase = osg::Vec3f(0, weapon.base, 0) * matrix;
        contact.currentTip = osg::Vec3f(0, weapon.tip, 0) * matrix;
        if (weapon.materialWitness)
            contact.currentContactPoint = weapon.materialPoint * matrix;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const bool shortBlade = right != inventory.end() && right->getType() == ESM::Weapon::sRecordId
            && right->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
        // Broad axe heads need hull clearance and a bounded change of pose,
        // including the halberd even though its rig is a polearm.
        const bool halberd = mViewmodelSet == BrutalViewmodel_Halberd;
        const bool paired = hasPairedViewmodel() || halberd;
        const bool pairedGrasp = hasPolearmViewmodel() || paired;
        const auto recoil = [&](bool fresh) {
            if (!weapon.materialWitness || weapon.recoilAge < 0.f || stats.isDead()
                || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0)
                return;
            if (!fresh)
            {
                weapon.recoilAge += std::max(duration, 0.f);
                const float start = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " start");
                const float stop = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " stop");
                if (!contact.pending && (time < start || time > stop))
                {
                    weapon.recoilAge = -1.f;
                    return;
                }
            }
            if (weapon.recoilAge > .45f)
            {
                weapon.recoilAge = -1.f;
                return;
            }
            const bool jab = mViewmodelSet == BrutalViewmodel_Spear && isSpearRecoil(contact.key);
            const bool highJab = jab && contact.key == "bouncehigh";
            const auto smooth = [](float t) { t = std::clamp(t, 0.f, 1.f); return t * t * (3.f - 2.f * t); };
            const float age = weapon.recoilAge;
            const float retreat = age < .1f ? 8.f * smooth(age / .1f)
                : age < .25f ? 8.f : 8.f * (1.f - smooth((age - .25f) / .2f));
            const osg::Matrixf inverseProjection = view * osg::Matrixf::scale(1.f / fovRatio, 1.f / fovRatio, 1.f) * cameraWorld;
            struct Reach
            {
                osg::Vec3f shoulder, wrist;
                float minimum, maximum;
                bool constrainDepth;
            };
            std::vector<Reach> reaches;
            const auto addReach = [&](const char* prefix, bool constrainDepth = true) {
                std::array<osg::Vec3f, 3> joints;
                unsigned index = 0;
                for (const char* suffix : { "UpperArm", "Forearm", "Hand" })
                {
                    const auto found = getNodeMap().find(std::string(prefix) + suffix);
                    if (found == getNodeMap().end() || found->second->getParentalNodePaths().empty())
                        break;
                    joints[index++] = osg::computeLocalToWorld(found->second->getParentalNodePaths().front()).getTrans();
                }
                if (index == 3)
                {
                    const float upperLength = (joints[1] - joints[0]).length();
                    const float foreLength = (joints[2] - joints[1]).length();
                    const float currentDist = (joints[2] - joints[0]).length();
                    const float naturalMin = std::sqrt(std::max(0.f,
                        upperLength * upperLength + foreLength * foreLength
                            + 2.f * upperLength * foreLength * std::cos(osg::DegreesToRadians(150.f))));
                    const float minimum = std::min(std::max(std::abs(upperLength - foreLength) + .05f, naturalMin),
                        std::max(std::abs(upperLength - foreLength) + .01f, currentDist - .01f));
                    reaches.push_back({ joints[0], joints[2], minimum, upperLength + foreLength - .05f, constrainDepth });
                }
            };
            if (pairedGrasp)
            {
                addReach("Bip01 R ", !jab);
                if (!highJab)
                    addReach("Bip01 L ");
            }
            else
                addReach(mount == 0 ? "Bip01 R " : "Bip01 L ");

            // Rotate about the gripping wrist(s) instead of the distant blade contact point:
            // pivoting 60 units out at the tip swings the wrist out of arm reach in tight corners,
            // whereas folding at the wrist clears the blade while keeping the arm anchored.
            osg::Vec3f pivot = contact.position * inverseProjection;
            if (reaches.size() == 2)
                pivot = (reaches[0].wrist + reaches[1].wrist) * .5f;
            else if (reaches.size() == 1)
                pivot = reaches[0].wrist;

            osg::Vec3f bladeDirection = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), raw);
            bladeDirection.normalize();
            osg::Vec3f up = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), cameraWorld);
            up -= contact.normal * (up * contact.normal);
            if (up.normalize() < .01f)
                up = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), cameraWorld);
            // The right hand can withdraw beside the head as the point
            // glances up and left. Keep this motion in the contact plane.
            osg::Vec3f lateralWithdrawal;
            if (highJab)
            {
                const osg::Vec3f screenRight = osg::Matrixf::transform3x3(osg::X_AXIS, cameraWorld);
                osg::Vec3f lateral = screenRight - contact.normal * (screenRight * contact.normal);
                if (lateral.normalize() > .1f)
                {
                    up -= lateral * 1.6f;
                    lateralWithdrawal = osg::Matrixf::transform3x3(lateral, inverseProjection) * (10.f * smooth(age / .16f));
                }
            }
            // Turn the long axe head back along the incident plane.
            osg::Vec3f axis = bladeDirection ^ (halberd ? contact.normal : up);
            float axisLength = axis.normalize();
            if (axisLength < .01f)
            {
                axis = bladeDirection ^ (halberd ? up : contact.normal);
                axisLength = axis.normalize();
            }
            if (!fresh && weapon.recoilFoldValid)
            {
                // A stable plane and bounded per-frame angular step avoid sign/plane
                // flips when tight corner geometry leaves only compromise solutions.
                axis = weapon.recoilFoldAxis;
                axisLength = axis.length();
            }
            osg::Matrixf correction;
            float bestPenalty = std::numeric_limits<float>::infinity();
            int selectedDegrees = 0;
            osg::Vec3f selectedAxis = axis;
            float selectedRequired = 0.f, selectedDepth = 0.f;
            constexpr int maxDegrees = 95;
            const float maximumWithdrawal = shortBlade || pairedGrasp ? 32.f : 24.f;
            const float fallbackWithdrawal = shortBlade || pairedGrasp ? 44.f : 32.f;
            // Build the clearance margin with the withdrawal. A full margin on the
            // first frame would force a large rotation of an already extended spear.
            const float margin = highJab ? 5.f + 5.f * smooth(age / .16f) : 10.f;
            const float minimumDepth = std::max(float(near) + 2.f, margin);
            float minAuthoredHandDepth = std::numeric_limits<float>::infinity();
            for (const auto& reach : reaches)
                minAuthoredHandDepth = std::min(minAuthoredHandDepth, -(reach.wrist * view).z());
            // The rear fist pulls back beside the body. Give it room to
            // withdraw before rotating the axe to make up the difference.
            const float handDepth = halberd ? 12.f : 17.f;
            const float minimumHandDepth = std::max(float(near) + 4.f,
                std::isfinite(minAuthoredHandDepth) ? std::min(handDepth, minAuthoredHandDepth - 2.f) : 12.f);
            const osg::Vec3f normalRaw = osg::Matrixf::transform3x3(contact.normal, inverseProjection);
            const float normalTowardEye = osg::Matrixf::transform3x3(normalRaw, view).z();
            float bestMovement = std::numeric_limits<float>::infinity();
            const auto fitStarted = std::chrono::steady_clock::now();
            const auto& envelope = weapon.recoilHull.empty() ? weapon.vertices : weapon.recoilHull;
            // Vertex travel alone misses a roll about the long shaft. Compare
            // the complete rotation against the last displayed pose, including
            // when the clearance solver tries a different fold plane.
            const osg::Quat lastFold = (halberd || jab) && !fresh
                ? Pose(raw).rotation.inverse() * Pose(previousRaw).rotation : osg::Quat();
            const auto consider = [&](const osg::Vec3f& foldAxis, int degrees, float budget) {
                const osg::Matrixf turn = osg::Matrixf::translate(-pivot)
                    * osg::Matrixf::rotate(osg::DegreesToRadians(float(degrees)), foldAxis)
                    * osg::Matrixf::translate(pivot);
                const osg::Matrixf candidate = projected(raw * turn, cameraWorld, fovRatio);
                float clearance = std::numeric_limits<float>::infinity();
                for (const auto& vertex : envelope)
                    clearance = std::min(clearance, (vertex * candidate - contact.position) * contact.normal);
                const float required = std::max(.25f + retreat - clearance, 0.f);
                // Never pull the wrist into the camera face even in a tight corner:
                // cap normal withdrawal so the hand stays clear of the near plane and let
                // the wrist fold clear the remaining blade span.
                float safeBudget = budget;
                if (normalTowardEye > .05f)
                    for (const auto& reach : reaches)
                    {
                        // The rear fist already lies beside the eye or hip.
                        // Clamping its depth forces an axial jab to rotate upright.
                        if (!reach.constrainDepth)
                            continue;
                        const float turnedDepth = -((reach.wrist * turn) * view).z() + (jab ? sGuideTravel : 0.f);
                        safeBudget = std::min(
                            safeBudget, std::max(turnedDepth - minimumHandDepth, 0.f) / normalTowardEye);
                    }
                const float withdrawal = std::min(required, safeBudget);
                osg::Vec3f delta = normalRaw * withdrawal;
                if (highJab)
                    delta += lateralWithdrawal * smooth((withdrawal - 10.f) / 22.f);
                const osg::Matrixf adjusted = turn * osg::Matrixf::translate(delta);
                const osg::Matrixf visible = projected(raw * adjusted, cameraWorld, fovRatio);
                float nearest = std::numeric_limits<float>::infinity(), movement = 0.f, travel2 = 0.f;
                if (highJab)
                {
                    // The hull can have vertices only at the two ends of
                    // the haft. Check the segment itself against the eye.
                    const osg::Matrixf shaft = visible * view;
                    osg::Vec3f line = osg::Matrixf::transform3x3(osg::Y_AXIS, shaft);
                    const float scale = line.normalize();
                    const osg::Vec3f origin = shaft.getTrans();
                    const float station = std::clamp(-(origin * line), weapon.base * scale, weapon.tip * scale);
                    nearest = (origin + line * station).length();
                }
                for (const auto& vertex : envelope)
                {
                    const auto point = vertex * visible;
                    // The ends of a halberd can pass beside or behind the
                    // camera. Keep the whole hull clear of the eye and wall
                    // without levering the shaft upright to keep it on screen.
                    const osg::Vec3f inView = point * view;
                    nearest = std::min(nearest, (halberd || jab) ? inView.length() : -inView.z());
                    movement += (point - vertex * matrix).length2();
                    if (!fresh)
                    {
                        const float step2 = (point - vertex * previous).length2();
                        travel2 = std::max(travel2, step2);
                        movement += step2 * 2.f;
                    }
                }
                float reachPenalty = 0.f;
                float handDepthPenalty = 0.f;
                for (const auto& reach : reaches)
                {
                    osg::Vec3f wristTarget = reach.wrist * adjusted;
                    if (jab && reach.constrainDepth)
                        wristTarget += guideSlide(reach.wrist, reach.shoulder, reach.maximum, adjusted,
                            osg::Matrixf::transform3x3(bladeDirection, adjusted));
                    const float distance = (wristTarget - reach.shoulder).length();
                    reachPenalty += std::max(distance - reach.maximum, 0.f)
                        + std::max(reach.minimum - distance, 0.f);
                    const float wristDepth = -(wristTarget * view).z();
                    if (reach.constrainDepth)
                        handDepthPenalty += std::max(minimumHandDepth - wristDepth, 0.f);
                }
                // A tiny improvement to the retreat envelope must not flip
                // the broad side of a hammer through the other hand.
                float jump = (paired || jab)
                    ? std::max(std::sqrt(travel2) - 720.f * duration, 0.f) : 0.f;
                if ((halberd || jab) && !fresh)
                {
                    const float turnStep = angleBetween(lastFold, turn.getRotate());
                    jump += 30.f * std::max(turnStep - osg::DegreesToRadians(600.f) * duration, 0.f);
                }
                const float shortage = std::max(required - safeBudget, 0.f);
                const float withdrawalPenalty = paired
                    ? 2.f * shortage + 35.f * std::max(shortage - retreat, 0.f)
                    : 10.f * shortage;
                const float penalty = withdrawalPenalty + std::max(minimumDepth - nearest, 0.f) * 20.f
                    + handDepthPenalty * 30.f + reachPenalty * (paired ? 60.f : 40.f) + jump * 3.f;
                if (penalty < bestPenalty
                    || (penalty < .001f && bestPenalty < .001f && movement < bestMovement))
                {
                    bestPenalty = penalty;
                    bestMovement = movement;
                    correction = adjusted;
                    selectedDegrees = degrees;
                    selectedAxis = foldAxis;
                    selectedRequired = required;
                    selectedDepth = nearest;
                }
                return std::pair(penalty, movement);
            };
            const auto search = [&](const osg::Vec3f& foldAxis, float budget, int center, int minDeg, int maxDeg) {
                if (maxDeg - minDeg <= 24)
                {
                    for (int degrees = minDeg; degrees <= maxDeg; ++degrees)
                        consider(foldAxis, degrees, budget);
                    return;
                }
                std::array<int, 2> coarseBest{ minDeg - 1, maxDeg + 1 };
                const std::pair<float, float> worst{ std::numeric_limits<float>::infinity(),
                    std::numeric_limits<float>::infinity() };
                std::array<std::pair<float, float>, 2> score{ worst, worst };
                // Coarse sweep followed by one-degree local refinement. The
                // previous fold is an exact candidate, keeping recoil stable.
                for (int option = 0; option <= 2 * (maxDeg - minDeg + 10) / 10 + 2; ++option)
                {
                    const int magnitude = ((option + 1) / 2) * 10;
                    const int degrees = center + (option % 2 ? magnitude : -magnitude);
                    if (degrees < minDeg || degrees > maxDeg) continue;
                    const auto candidate = consider(foldAxis, degrees, budget);
                    const unsigned side = degrees < center ? 0 : 1;
                    if (candidate < score[side]) { score[side] = candidate; coarseBest[side] = degrees; }
                }
                for (const int coarse : coarseBest)
                    if (coarse >= minDeg && coarse <= maxDeg)
                        for (int delta = -9; delta <= 9; ++delta)
                            if (delta && coarse + delta >= minDeg && coarse + delta <= maxDeg)
                                consider(foldAxis, coarse + delta, budget);
            };
            const bool lockFold = !fresh && weapon.recoilFoldValid;
            const int prevDegrees = lockFold ? std::clamp(weapon.recoilFoldDegrees, -maxDegrees, maxDegrees) : 0;
            // On a middle jab, keep the upward deflection as the wrist
            // comes back past the shoulder. Reduce the turn rate once the
            // extra retreat starts to unwind so the elbow follows smoothly.
            const bool upwardJab = lockFold && jab && !highJab && prevDegrees >= 0;
            const bool returning = upwardJab && age > .25f;
            const float maxRate = returning ? 240.f : (age <= .05f ? 600.f : 420.f);
            const int minStep = returning ? 3 : (age <= .05f ? 10 : 6);
            const int maxStep = std::max(minStep, int(std::ceil(std::max(duration, 1.f / 120.f) * maxRate)));
            const int lower = upwardJab ? 0 : -maxDegrees;
            const int minDeg = lockFold ? std::max(lower, prevDegrees - maxStep) : lower;
            const int maxDeg = lockFold ? std::min(maxDegrees, prevDegrees + maxStep) : maxDegrees;
            if (axisLength >= .01f)
                search(axis, maximumWithdrawal, prevDegrees, minDeg, maxDeg);
            else
                consider(axis, 0, maximumWithdrawal);
            if (bestPenalty > .001f && axisLength >= .01f)
            {
                if (lockFold)
                {
                    // Stay on the established fold plane and slew window during ongoing recoil;
                    // only allow the wider withdrawal budget so corners never snap 180 degrees.
                    search(axis, fallbackWithdrawal, prevDegrees, minDeg, maxDeg);
                }
                else
                {
                    // On impact (or initial bounce entry), search alternate fold planes if the
                    // primary plane is blocked by the wall, near plane, or shoulder reach.
                    osg::Vec3f crossAxis = bladeDirection ^ axis;
                    if (crossAxis.normalize() < .01f)
                    {
                        crossAxis = contact.normal ^ axis;
                        crossAxis.normalize();
                    }
                    osg::Vec3f diagonalA = axis + crossAxis, diagonalB = axis - crossAxis;
                    diagonalA.normalize();
                    diagonalB.normalize();
                    const std::array<osg::Vec3f, 4> axes{ axis, crossAxis, diagonalA, diagonalB };
                    const std::array<float, 2> budgets{ maximumWithdrawal, fallbackWithdrawal };
                    for (const float budget : budgets)
                    {
                        for (unsigned plane = budget == maximumWithdrawal ? 1u : 0u; plane < axes.size(); ++plane)
                            if (axes[plane].length2() > .01f)
                                search(axes[plane], budget, 0, -maxDegrees, maxDegrees);
                        if (bestPenalty < .001f)
                            break;
                    }
                }
            }
            // A vertical cut can turn edge-on to face-on and need another
            // fold plane. On a withdrawing jab this unrestricted search can
            // reverse the shaft in one frame, bypassing the slew limit above.
            if (bestPenalty > .001f && !(jab && lockFold))
            {
                osg::Vec3f outward = bladeDirection ^ normalRaw;
                if (outward.normalize() > .01f)
                    search(outward, fallbackWithdrawal, 0, -maxDegrees, maxDegrees);
            }
            if (bestPenalty > .001f && paired)
            {
                // A wide hammer head can straddle the wall even with the
                // shaft parallel to it. Try the two actual cross-section
                // axes, scoring the entire mesh and both arms as above.
                const osg::Matrixf projection = view * osg::Matrixf::scale(fovRatio, fovRatio, 1.f) * cameraWorld;
                osg::Vec3f plane = osg::Matrixf::transform3x3(contact.normal, projection);
                plane.normalize();
                const auto tryTurn = [&](osg::Quat turn, int spread) {
                    if (turn.w() < 0.)
                        turn = -turn;
                    double radians;
                    osg::Vec3f fold;
                    turn.getRotate(radians, fold);
                    const int center = std::lround(osg::RadiansToDegrees(radians));
                    for (int d = std::max(0, center - spread); d <= std::min(fresh ? maxDegrees : 175, center + spread); ++d)
                        consider(fold, d, fallbackWithdrawal);
                };
                for (const auto& local : { osg::X_AXIS, osg::Z_AXIS })
                {
                    osg::Vec3f face = osg::Matrixf::transform3x3(local, raw);
                    if (face.normalize() < .001f)
                        continue;
                    const osg::Vec3f ref = fresh ? face : osg::Matrixf::transform3x3(local, previousRaw);
                    if (ref * plane < 0.f)
                        face = -face;
                    osg::Quat align;
                    align.makeRotate(face, plane);
                    tryTurn(align, 5);
                    for (int spin = -60; spin <= 60; spin += 10)
                        if (spin != 0)
                            tryTurn(align * osg::Quat(osg::DegreesToRadians(float(spin)), plane), 0);
                }
                if (!fresh)
                {
                    // Retain the last orientation as the hands start their
                    // authored recoil. The grip still follows this frame's pose.
                    const osg::Quat previousTurn = Pose(raw).rotation.inverse() * Pose(previousRaw).rotation;
                    tryTurn(previousTurn, 5);
                    const osg::Quat target = correction.getRotate();
                    for (int step = 1; step <= 6; ++step)
                    {
                        osg::Quat partial;
                        partial.slerp(step / 8., previousTurn, target);
                        tryTurn(partial, 0);
                    }
                }
                // Refine a compromise about the fitted pose. A few degrees of
                // roll can clear a guard that the broad fold would otherwise
                // pull through the wall when the wrists reach their near limit.
                for (const float step : { 4.f, 2.f, 1.f })
                {
                    if (bestPenalty < .001f)
                        break;
                    const osg::Quat current = correction.getRotate();
                    for (const auto& local : { osg::X_AXIS, osg::Y_AXIS, osg::Z_AXIS })
                        for (const float sign : { -1.f, 1.f })
                            tryTurn(current * osg::Quat(osg::DegreesToRadians(step * sign), local), 0);
                }
            }
            if (bestPenalty > .001f && std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS"))
                Log(Debug::Info) << "Sword recoil clearance compromise: age=" << age
                    << " degrees=" << selectedDegrees << " required=" << selectedRequired
                    << " nearDepth=" << selectedDepth << " penalty=" << bestPenalty;
            if ((shortBlade || pairedGrasp) && std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS"))
                Log(Debug::Info) << "Blade recoil fit: age=" << age << " degrees=" << selectedDegrees
                    << " required=" << selectedRequired << " nearDepth=" << selectedDepth << " penalty=" << bestPenalty
                    << " fitMilliseconds=" << std::chrono::duration<float, std::milli>(
                        std::chrono::steady_clock::now() - fitStarted).count();
            weapon.recoilFoldAxis = selectedAxis;
            weapon.recoilFoldDegrees = selectedDegrees;
            weapon.recoilFoldValid = true;
            osg::Matrixf applied;
            if (!applySwordWallCorrection(correction, frameStamp, &applied))
                return;
            mSwordWallCorrectionOrigin = pivot;
            mSwordWallLastCorrection = osg::Matrixf::translate(mSwordWallCorrectionOrigin) * applied
                * osg::Matrixf::translate(-mSwordWallCorrectionOrigin);
            mSwordWallCorrectionValid = true;
            mSwordWallTailAge = -1.f;
            const osg::Matrixf finalRaw = osg::computeLocalToWorld(paths.front());
            const osg::Matrixf final = projected(finalRaw, cameraWorld, fovRatio);
            weapon.previousMatrix = finalRaw;
            contact.currentBase = osg::Vec3f(0, weapon.base, 0) * final;
            contact.currentTip = osg::Vec3f(0, weapon.tip, 0) * final;
            contact.currentContactPoint = weapon.materialPoint * final;
        };
        if (!contact.armed || mSwordWallStruck || stats.isDead() || stats.inPairedAnimation()
            || stats.mBrutalSlidePhase != 0)
        {
            recoil(false);
            return false;
        }

        contact.sourceTime = time;
        contact.frame = frameStamp.getFrameNumber();
        ++contact.samples;
        contact.bladeBase = contact.currentBase;
        contact.bladeTip = contact.currentTip;
        contact.previousBase = osg::Vec3f(0, weapon.base, 0) * previous;
        contact.previousTip = osg::Vec3f(0, weapon.tip, 0) * previous;
        if (!history || (contact.bladeTip - contact.previousTip).length2() > 200.f * 200.f)
            return false; // Replacement/load/teleport is a new pose, never a swing through the gap.
        const int steps = std::max(1, int(std::ceil(angle / osg::DegreesToRadians(5.f))));
        const auto matrixAt = [&](float t) {
            osg::Quat attitude;
            attitude.slerp(t, previousRootAttitude, rootAttitude);
            const osg::Matrixf actor = osg::Matrixf::scale(previousRootScale * (1.f - t) + rootScale * t)
                * osg::Matrixf::rotate(attitude)
                * osg::Matrixf::translate(previousRootPosition * (1.f - t) + rootPosition * t) * parent;
            return projected(between(a, b, t) * actor, between(cameraA, cameraB, t),
                previousFovRatio * (1.f - t) + fovRatio * t);
        };
        // The rendered weapon still follows camera motion. Determine which
        // way the player is attacking independently of the cosmetic head turn
        // during a swing, so it cannot make a side wall block an open lane.
        const osg::Vec3f eye(camera->getViewPosition());
        const osg::Quat aimRotation = osg::Quat(camera->getPitch(), osg::Vec3d(1, 0, 0))
            * osg::Quat(camera->getYaw(), osg::Vec3d(0, 0, 1));
        const osg::Vec3f camForward = aimRotation * osg::Vec3f(0, 1, 0);
        const osg::Vec3f aimRight = aimRotation * osg::Vec3f(1, 0, 0);
        const osg::Vec3f aimUp = aimRotation * osg::Vec3f(0, 0, 1);
        const float minContactDepth = std::max(float(near) + 4.f, 10.f);
        // Only solid scenery in the forward strike zone that actually opposes the
        // player's attack direction blocks a swing; hanging lights/clutter, overhead
        // ceilings, behind-camera arcs, and narrow corridor walls along an open aim
        // line are ignored.
        const float maxHorizTan = std::tan(osg::DegreesToRadians(40.f));
        const float maxUpTan = std::tan(osg::DegreesToRadians(35.f));
        const float maxDownTan = std::tan(osg::DegreesToRadians(38.f));
        constexpr float minSurfaceFacing = 0.65f;
        const auto isSolidScenery = [](const MWPhysics::RayCastingResult& hit) {
            const auto& ptr = hit.mHitObject;
            if (ptr.isEmpty())
                return true;
            if (!(hit.mCollisionGroup & MWPhysics::Layers::SCENERY))
                return false;
            const unsigned int type = ptr.getType();
            return type == ESM::REC_STAT || type == ESM::REC_DOOR || type == ESM::REC_ACTI || type == ESM::REC_CONT
                || type == ESM::REC_STAT4 || type == ESM::REC_DOOR4 || type == ESM::REC_ACTI4
                || type == ESM::REC_CONT4;
        };
        // Skip a decorative mesh without letting it mask a real wall behind it.
        // Reuse the exclusions for the remaining segments of this one sweep.
        std::vector<MWWorld::Ptr> decorations;
        const auto castSolid = [&](MWPhysics::RayCastingResult& hit, const osg::Vec3f& from, const osg::Vec3f& to) {
            while (world->castRenderingRay(hit, from, to, true, true, false, decorations))
            {
                if (isSolidScenery(hit))
                    return true;
                if (std::find(decorations.begin(), decorations.end(), hit.mHitObject) != decorations.end())
                    break;
                decorations.push_back(hit.mHitObject);
            }
            return false;
        };
        bool aimRaySampled = false;
        bool aimRayHit = false;
        float aimRayDistance = std::numeric_limits<float>::infinity();
        const auto isAimBlockedWithin = [&](float maxDistance) {
            if (!aimRaySampled)
            {
                aimRaySampled = true;
                MWPhysics::RayCastingResult aim{};
                constexpr float probeLength = 160.f;
                if (castSolid(aim, eye, eye + camForward * probeLength))
                {
                    aimRayHit = true;
                    aimRayDistance = (aim.mHitPos - eye) * camForward;
                }
            }
            return aimRayHit && aimRayDistance <= maxDistance;
        };
        float earliest = std::numeric_limits<float>::infinity();
        const auto test = [&](const osg::Vec3f& from, const osg::Vec3f& to, float t0, float t1, bool motion, const osg::Vec3f& localFrom, const osg::Vec3f& localTo) {
            if ((to - from).length2() < 1e-8f)
                return;
            MWPhysics::RayCastingResult hit{};
            if (!castSolid(hit, from, to))
                return;
            const float ratio = std::clamp(((hit.mHitPos - from) * (to - from)) / (to - from).length2(), 0.f, 1.f);
            const osg::Vec3f materialPoint = localFrom * (1.f - ratio) + localTo * ratio;
            // A back-step windup can leave the butt across the plane as the
            // head starts forward. Require an actual inward sweep behind the
            // grip. A static edge there cannot establish a new impact.
            if (halberd && !motion && materialPoint.y() < 0.f)
                return;
            const float when = motion ? t0 + ratio * (t1 - t0) : t1;
            if (when >= earliest)
                return;
            osg::Vec3f normal = hit.mHitNormal;
            if (normal.normalize() < 1e-4f)
                return;
            if (normal * (eye - hit.mHitPos) < 0.f)
                normal = -normal;
            // A blade vertex moving outward from geometry it started behind during
            // windup is leaving the surface, not striking into it.
            if (motion)
            {
                const osg::Vec3f delta = to - from;
                const float deltaLen = delta.length();
                if (deltaLen > 1e-4f && (delta * normal) >= -0.10f * deltaLen)
                    return;
            }
            const float normalFacing = -(normal * camForward);
            if (normalFacing < minSurfaceFacing)
                return;
            const osg::Vec3f delta = hit.mHitPos - eye;
            const float vz = delta * camForward;
            const float horizontal = std::abs(delta * aimRight);
            const float vertical = delta * aimUp;
            if (vz < minContactDepth)
                return;
            // The head of a long halberd reaches a close, frontal wall
            // outside the aim cone. Waiting for the haft to enter the cone
            // would require a large, instantaneous correction on contact.
            const bool outside = horizontal > vz * maxHorizTan || vertical > vz * maxUpTan
                || vertical < -vz * maxDownTan;
            if (outside && (!halberd || normalFacing < .80f))
                return;
            // When aiming down an open corridor or doorway, protruding wall ribs and
            // arch edges must not cancel swings unless a head-on obstacle intrudes
            // directly into the close central strike path.
            const float planeAimDist = ((hit.mHitPos - eye) * normal) / (camForward * normal);
            const bool aimObstructed = planeAimDist > 0.f && isAimBlockedWithin(std::min(planeAimDist, 130.f) + 24.f);
            if (outside && (!aimObstructed || std::abs(aimRayDistance - planeAimDist) > 12.f))
                return;
            const bool closeCentralObstacle
                = vz <= 60.f && horizontal <= 18.f && std::abs(vertical) <= 22.f && normalFacing >= 0.80f;
            if (!aimObstructed && !closeCentralObstacle)
                return;
            earliest = when;
            contact.position = hit.mHitPos;
            contact.normal = normal;
            contact.sweepFrom = from;
            contact.sweepTo = to;
            contact.sweepFraction = ratio;
            contact.kind = motion ? "motion" : "edge";
            weapon.materialPoint = materialPoint;
        };
        struct Segment
        {
            osg::Vec3f from, to, localFrom, localTo;
            float t0, t1;
            unsigned bucket;
            bool motion;
        };
        std::vector<Segment> segments;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        const auto add = [&](const osg::Vec3f& from, const osg::Vec3f& to, float t0, float t1,
                             bool motion, const osg::Vec3f& localFrom, const osg::Vec3f& localTo,
                             unsigned bucket) {
            if ((to - from).length2() < 1e-8f)
                return;
            segments.push_back({ from, to, localFrom, localTo, t0, t1, bucket, motion });
            rays.emplace_back(from, to);
            buckets.push_back(bucket);
        };
        osg::Matrixf p = previous;
        // Sweep the cached material samples; broad-phase bounds only select
        // candidates and the renderer still certifies each actual contact.
        for (const auto& [i, j] : weapon.edges)
            add(weapon.vertices[i] * previous, weapon.vertices[j] * previous, 0.f, 0.f, false,
                weapon.vertices[i], weapon.vertices[j], 0);
        for (int step = 1; step <= steps; ++step)
        {
            const float t0 = float(step - 1) / steps, t1 = float(step) / steps;
            const osg::Matrixf q = step == steps ? matrix : matrixAt(t1);
            if (history)
                for (const auto& vertex : weapon.vertices)
                    add(vertex * p, vertex * q, t0, t1, true, vertex, vertex, step);
            for (const auto& [i, j] : weapon.edges)
                add(weapon.vertices[i] * q, weapon.vertices[j] * q, t0, t1, false,
                    weapon.vertices[i], weapon.vertices[j], step);
            p = q;
        }
        const auto sweepStarted = std::chrono::steady_clock::now();
        const bool legacy = std::getenv("BRUTAL_SWORD_WALL_LEGACY") != nullptr;
        const std::vector<float> candidates = legacy ? std::vector<float>()
            : world->findRenderingSegmentCandidates(rays, buckets);
        contact.sweepSegments = static_cast<unsigned>(segments.size());
        contact.sweepCandidates = contact.sweepConfirmed = 0;
        unsigned currentBucket = 0;
        for (std::size_t index = 0; index < segments.size(); ++index)
        {
            const auto& segment = segments[index];
            if (segment.bucket != currentBucket && std::isfinite(earliest))
                break; // Preserve the first contacting interpolation step.
            currentBucket = segment.bucket;
            if (!legacy)
            {
                if (index >= candidates.size() || !std::isfinite(candidates[index]))
                    continue;
                ++contact.sweepCandidates;
                const float candidateTime = segment.motion
                    ? segment.t0 + candidates[index] * (segment.t1 - segment.t0) : segment.t1;
                // The candidate pass is deliberately conservative at triangle
                // boundaries. Only the existing renderer ray certifies contact.
                if (candidateTime > earliest + 1e-3f)
                    continue;
            }
            ++contact.sweepConfirmed;
            test(segment.from, segment.to, segment.t0, segment.t1, segment.motion,
                segment.localFrom, segment.localTo);
        }
        contact.sweepMilliseconds = std::chrono::duration<float, std::milli>(
            std::chrono::steady_clock::now() - sweepStarted).count();
        if (!std::isfinite(earliest))
            return false;
        // The side and back of a shelf can intersect a long blade before
        // its hit key. Let the normal prop strike run if the first surface
        // under the crosshair is a reachable loose item. Use a fresh ray
        // because castSolid skips loose objects.
        if (Settings::game().mBrutalDynamicProps && right != inventory.end()
            && right->getType() == ESM::Weapon::sRecordId)
        {
            const auto [origin, direction] = MWMechanics::getMeleeAim(mPtr);
            const float reach = MWMechanics::getMeleeWeaponReach(mPtr, *right) + world->getHalfExtents(mPtr).y();
            MWPhysics::RayCastingResult aim{};
            if (world->castRenderingRay(aim, origin, origin + direction * reach, true, false)
                && !aim.mHitObject.isEmpty() && aim.mHitObject.getClass().isItem(aim.mHitObject)
                && aim.mHitObject != world->getHeldObject() && world->canHoldObject(aim.mHitObject))
                return false;
        }
        mWallStruckMount = mount;
        contact.mount = mount == 0 ? "right" : "left";
        weapon.materialWitness = true;
        contact.currentContactPoint = weapon.materialPoint * matrix;
        ++contact.count;
        contact.key = mSwordWallKey;
        contact.pending = true;
        contact.armed = false;
        mSwordWallStruck = true;
        weapon.recoilAge = 0.f;
        recoil(true);
        return true;
    }
}
