#include "weaponactoranimation.hpp"
#include "../mwworld/inventorystore.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <osg/BoundingBox>
#include <osg/FrameStamp>
#include <osg/Geometry>
#include <osg/NodeCallback>
#include <osg/TriangleIndexFunctor>

#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/class.hpp"
#include "actorutil.hpp"
#include "animblendcontroller.hpp"
#include "camera.hpp"
#include "npcguardik.hpp"
#include "renderingmanager.hpp"
#include "vismask.hpp"

namespace MWRender
{
    using namespace NpcGuardIk;

    struct WeaponActorAnimation::NpcGuardPose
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
                    animation->restoreNpcGuardPose();
                traverse(node, visitor);
                // All keyframe, blend and aiming controllers have evaluated.
                // These are the same matrices that feed the following CULL.
                if (update)
                {
                    animation->applyHitPose();
                    animation->fitNpcGuardPose(*visitor);
                }
            }
        };

        bool enabled = false, shield = false, urgent = false, prepared = false;
        bool orientationPrepared = false, witnessPrepared = false, choicePrepared = false;
        bool published = false, cacheValid = false, cachedSafe = false, cachedExact = false;
        bool referencePrepared = false, releasing = false;
        float pendingDuration = 0.f, pendingElapsed = 0.f, weight = 0.f;
        float filteredOffset = 8.f, filteredSwivel = 0.f;
        GuardImpact impact;
        osg::Vec3f point, direction, stroke;
        osg::Vec3f localPoint, localDirection, localStroke;
        osg::observer_ptr<osg::Node> root, item;
        bool meshSnapshotValid = false, meshActorValid = false;
        unsigned meshFrame = 0;
        osg::Matrixf meshItemWorld, meshItemActor;
        osg::ref_ptr<Callback> callback;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> source;
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        GuardSurfaces surfaces;
        std::vector<osg::Vec3f> witnesses;
        std::vector<osg::Vec3f> clearancePoints;
        osg::Vec3f meshCenter;
        osg::Vec3f axis;
        std::array<osg::Vec3f, 2> shieldTangents;
        osg::Quat filteredTurn;
        osg::Vec3f filteredWitness;
        osg::Vec3f filteredGoal;
        std::array<osg::Quat, 3> publishedRotation;
        std::array<osg::Matrixf, 3> cachedSource;
        osg::Matrixf cachedMetricToActor;
        osg::Quat cachedTurn;
        osg::Vec3f cachedGoal, cachedPoint, cachedDirection, cachedStroke;
        float cachedOffset = 8.f, cachedSwivel = 0.f;
        float releaseElapsed = 0.f, releaseStartWeight = 0.f;
        std::array<osg::Quat, 3> publishedDelta, releaseDelta;
        std::array<osg::Matrixf, 3> referenceRotation;
        osg::Matrixf referenceForeZero, referenceHandActor;
        osg::Vec3f referenceUpperHinge, referenceForeHinge, referencePalmForward, referencePalmLateral;
        unsigned selectedWitness = 0;
        osg::Vec3f selectedAxis;
        float minimumMaterialCoordinate = -std::numeric_limits<float>::infinity();
        float maximumMaterialCoordinate = std::numeric_limits<float>::infinity();
        mutable std::mutex auditExtremaMutex;
        bool auditShieldExtremaDirty = false;
        osg::Matrixd meshItemWorldD;
        osg::Matrixd auditActorInverseD;
        osg::Vec3f auditSpine, auditForwardActor;

        explicit NpcGuardPose(WeaponActorAnimation* animation)
            : callback(new Callback(animation))
        {
        }
    };

    const WeaponActorAnimation::NpcGuardGeometry& WeaponActorAnimation::getNpcGuardGeometryForAudit() const
    {
        if (mNpcGuardPose)
        {
            std::lock_guard<std::mutex> lock(mNpcGuardPose->auditExtremaMutex);
            if (mNpcGuardPose->auditShieldExtremaDirty && mNpcGuardPose->shield && mNpcGuardPose->meshSnapshotValid)
            {
                auto& pose = *mNpcGuardPose;
                float low = std::numeric_limits<float>::infinity(), high = -low;
                float back = low, front = high;
                for (const auto& triangle : pose.triangles)
                    for (const auto& point : triangle)
                    {
                        const osg::Vec3d worldPointD = osg::Vec3d(point) * pose.meshItemWorldD;
                        const osg::Vec3f worldPoint(worldPointD);
                        const osg::Vec3f localPoint(worldPointD * pose.auditActorInverseD);
                        const float depth = (localPoint - pose.auditSpine) * pose.auditForwardActor;
                        if (localPoint.z() < low)
                        {
                            low = localPoint.z();
                            mNpcGuardGeometry.shieldBottom = worldPoint;
                        }
                        if (localPoint.z() > high)
                        {
                            high = localPoint.z();
                            mNpcGuardGeometry.shieldTop = worldPoint;
                        }
                        if (depth < back)
                        {
                            back = depth;
                            mNpcGuardGeometry.shieldBackPoint = worldPoint;
                        }
                        if (depth > front)
                        {
                            front = depth;
                            mNpcGuardGeometry.shieldFrontPoint = worldPoint;
                        }
                    }
                pose.auditShieldExtremaDirty = false;
            }
        }
        return mNpcGuardGeometry;
    }

    bool WeaponActorAnimation::hasNpcGuardMeshForCombat() const
    {
        if (mNpcTwoHandGuardPose)
            return hasNpcTwoHandGuardMeshForCombat();
        if (!mNpcGuardPose || !mNpcGuardPose->meshSnapshotValid || !mNpcGuardPose->meshActorValid)
            return false;
        const auto& pose = *mNpcGuardPose;
        osg::Node* current = pose.shield ? (getCarriedLeftShown() ? getPartNode(ESM::PRT_Shield) : nullptr)
                                         : (getWeaponsShown() ? getPartNode(ESM::PRT_Weapon) : nullptr);
        osg::ref_ptr<osg::Node> item;
        return current && pose.item.lock(item) && current == item.get();
    }

    std::optional<WeaponActorAnimation::NpcGuardMeshTrace> WeaponActorAnimation::traceNpcGuardMeshForAudit(
        const osg::Vec3f& origin, const osg::Vec3f& end) const
    {
        // A dodge or counter can expose the carried shield before its first
        // guard or after the brace ends. Audit that surface at its live transform.
        // This path is independent of the snapshot that grants an active block.
        if (getCarriedLeftShown() && finite(origin) && finite(end))
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (!(stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised) && !stats.mBrutalBlockAttackBracing)
            {
                if (auto* shield = getPartNode(ESM::PRT_Shield))
                {
                    const auto current = nodeWorld(shield);
                    if (!current)
                        return {};
                    GuardMeshVisitor mesh(shield);
                    shield->accept(mesh);
                    const auto contact = traceGuardTriangles(origin, end, *current, mesh.triangles);
                    if (!contact)
                        return {};
                    return NpcGuardMeshTrace{ mNpcGuardGeometry.frame, contact->hit, contact->gap, contact->point,
                        mesh.surfaces.texture(contact->face) };
                }
            }
        }
        return traceNpcGuardMeshSnapshot(origin, end, false);
    }

    std::optional<WeaponActorAnimation::NpcGuardMeshTrace> WeaponActorAnimation::traceNpcGuardMeshForCombat(
        const osg::Vec3f& origin, const osg::Vec3f& end) const
    {
        return traceNpcGuardMeshSnapshot(origin, end, true);
    }

    bool WeaponActorAnimation::prepareNpcGuardMeshForCombat(PreparedNpcGuardMesh& out, float padding) const
    {
        out.triangles.clear();
        out.bounds.init();
        out.twoHand = false;
        if (mNpcTwoHandGuardPose)
            return prepareNpcTwoHandGuardMeshForCombat(out, padding);
        if (!mNpcGuardPose || !hasNpcGuardMeshForCombat())
            return false;
        const auto& pose = *mNpcGuardPose;
        if (!pose.meshSnapshotValid || pose.meshFrame != mNpcGuardGeometry.frame)
            return false;
        const auto actorWorld = nodeWorld(mPtr.getRefData().getBaseNode());
        if (!actorWorld)
            return false;
        const osg::Matrixf itemWorld = pose.meshItemActor * *actorWorld;
        return buildPreparedGuardMesh(out, pose.triangles, itemWorld, padding);
    }

    std::string WeaponActorAnimation::getNpcGuardSurfaceTexture(std::size_t face, bool twoHand) const
    {
        if (twoHand)
            return getNpcTwoHandGuardSurfaceTexture(face);
        return mNpcGuardPose ? mNpcGuardPose->surfaces.texture(face) : std::string();
    }

    std::optional<WeaponActorAnimation::NpcGuardMeshTrace> WeaponActorAnimation::traceNpcGuardMeshSnapshot(
        const osg::Vec3f& origin, const osg::Vec3f& end, bool combat) const
    {
        if (mNpcTwoHandGuardPose)
            return traceNpcTwoHandGuardMeshForAudit(origin, end, combat);
        if (!mNpcGuardPose || !finite(origin) || !finite(end))
            return {};
        const auto& pose = *mNpcGuardPose;
        const auto frame = mNpcGuardGeometry.frame;
        if (!pose.meshSnapshotValid || pose.meshFrame != frame)
            return {};
        osg::Matrixf itemWorld;
        if (combat)
        {
            if (!hasNpcGuardMeshForCombat())
                return {};
            const auto actorWorld = nodeWorld(mPtr.getRefData().getBaseNode());
            if (!actorWorld)
                return {};
            itemWorld = pose.meshItemActor * *actorWorld;
        }
        else
            itemWorld = pose.meshItemWorld;
        const auto contact = traceGuardTriangles(origin, end, itemWorld, pose.triangles);
        if (!contact)
            return {};
        return NpcGuardMeshTrace{ frame, contact->hit, contact->gap, contact->point,
            pose.surfaces.texture(contact->face) };
    }

    std::optional<osg::Matrixf> WeaponActorAnimation::projectileShieldFrame(osg::Node& shield) const
    {
        if (mNpcGuardPose && mNpcGuardPose->shield && hasNpcGuardMeshForCombat())
            if (const auto actorWorld = nodeWorld(mPtr.getRefData().getBaseNode()))
                return mNpcGuardPose->meshItemActor * *actorWorld;
        auto frameD = nodeWorldD(&shield);
        if (!frameD)
            return {};
        const float viewmodelFov = shieldViewmodelFov();
        if (viewmodelFov <= 0.f)
            return osg::Matrixf(*frameD);

        // Put the viewmodel's silhouette in the same projection as the world projectile.
        // Compute in 64-bit double to avoid Matrixf inverse cancellation at large world coordinates (Narsis/TR).
        auto* rendering = MWBase::Environment::get().getWorld()->getRenderingManager();
        const auto* camera = rendering ? rendering->getCamera() : nullptr;
        if (!camera)
            return osg::Matrixf(*frameD);
        const osg::Matrixd viewD(camera->getViewMatrix());
        double fov, aspect, near, far;
        if (camera->getProjectionMatrix().getPerspective(fov, aspect, near, far))
        {
            const double ratio = std::tan(osg::DegreesToRadians(fov * .5))
                / std::tan(osg::DegreesToRadians(static_cast<double>(viewmodelFov) * .5));
            osg::Matrixd invView;
            if (invView.invert(viewD))
                *frameD = *frameD * viewD * osg::Matrixd::scale(ratio, ratio, 1.0) * invView;
        }
        return osg::Matrixf(*frameD);
    }

    std::vector<std::array<osg::Vec3f, 3>> WeaponActorAnimation::getProjectileShieldTriangles() const
    {
        osg::Node* shield = getPartNode(ESM::PRT_Shield);
        if (!getCarriedLeftShown() || !shield)
            return {};
        const auto frame = projectileShieldFrame(*shield);
        if (!frame)
            return {};
        const std::vector<std::array<osg::Vec3f, 3>>* source = nullptr;
        if (mNpcGuardPose && mNpcGuardPose->shield && hasNpcGuardMeshForCombat())
            source = &mNpcGuardPose->triangles;
        else
        {
            if (mCachedShieldNode.get() != shield)
            {
                GuardMeshVisitor mesh(shield);
                shield->accept(mesh);
                mCachedShieldTriangles = std::move(mesh.triangles);
                mCachedShieldNode = shield;
            }
            source = &mCachedShieldTriangles;
        }
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        triangles.reserve(source->size());
        for (const auto& triangle : *source)
            triangles.push_back({ triangle[0] * *frame, triangle[1] * *frame, triangle[2] * *frame });
        return triangles;
    }

    ProjectileAttachment WeaponActorAnimation::attachStuckProjectileToShield(VFS::Path::NormalizedView model,
        const osg::Vec3f& hitPosition, const osg::Vec3f& flight, const ESM::RefId& item)
    {
        osg::Node* part = getPartNode(ESM::PRT_Shield);
        osg::Group* shield = part != nullptr ? part->asGroup() : nullptr;
        if (shield == nullptr)
            return ProjectileAttachment::NoSurface;
        auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto held = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (held == inventory.end() || held->getType() != ESM::Armor::sRecordId)
            return ProjectileAttachment::NoSurface;
        const auto heldItem = *held;
        auto& saved = heldItem.getRefData().getAnimationState().mEquippedShieldProjectiles;
        if (!item.empty() && saved.size() >= ESM::AnimationState::MaxStuckProjectiles)
            return ProjectileAttachment::Crowded;

        const auto frame = projectileShieldFrame(*shield);
        if (!frame)
            return ProjectileAttachment::NoSurface;
        const auto result = addStuckProjectile(model, hitPosition + flight * 3.f, flight, item, *shield, *frame);
        if (result == ProjectileAttachment::Attached && !item.empty())
        {
            const auto transform = mStuckProjectiles.back().mNode->getMatrix();
            auto& entry = saved.emplace_back();
            entry.mItem = item;
            std::copy_n(transform.ptr(), entry.mTransform.size(), entry.mTransform.begin());
        }
        return result;
    }

    void WeaponActorAnimation::setNpcGuardTarget(bool enabled, bool shield, const osg::Vec3f& worldPoint,
        const osg::Vec3f& incomingDirection, const osg::Vec3f& strokeDirection, bool urgent)
    {
        if (mPtr.getClass().getCreatureStats(mPtr).mWristWound.active())
        {
            clearNpcGuardPose();
            return;
        }
        // A bash or block attack can start without a preceding held guard.
        // Track the animated shield for contact without applying guard IK.
        const bool brace = !enabled && mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing;
        if (brace)
            shield = true;
        if (!enabled && !brace && !mNpcGuardPose && !mNpcTwoHandGuardPose)
            return;
        if (!shield && usesNpcTwoHandGuard())
        {
            clearNpcGuardPose();
            ScopedUrgentGuard urgentScope(urgent);
            setNpcTwoHandGuardTarget(enabled, worldPoint, incomingDirection, strokeDirection);
            return;
        }
        clearNpcTwoHandGuardPose();
        enabled = enabled && finite(worldPoint) && finite(incomingDirection) && incomingDirection.length2() > .01f;
        if (!mNpcGuardPose)
        {
            if (!enabled && !brace)
                return;
            mNpcGuardPose = std::make_shared<NpcGuardPose>(this);
        }
        auto& pose = *mNpcGuardPose;
        if (pose.enabled && !enabled && pose.published)
        {
            pose.releasing = true;
            pose.releaseElapsed = 0.f;
            pose.releaseStartWeight = pose.weight * pose.weight * (3.f - 2.f * pose.weight);
            pose.releaseDelta = pose.publishedDelta;
        }
        if (enabled || (brace && !pose.shield))
        {
            pose.releasing = false;
            if (!pose.enabled || pose.shield != shield)
                pose.impact = { mPtr.getClass().getCreatureStats(mPtr).mBrutalGuardBlocks };
            if (!pose.enabled && pose.weight <= 0.f && !pose.published)
            {
                pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
                pose.cacheValid = false;
            }
            if (pose.shield != shield)
            {
                restoreNpcGuardPose();
                pose.item = nullptr;
                pose.weight = 0.f;
                pose.published = pose.cacheValid = false;
                pose.referencePrepared = pose.releasing = false;
                pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
            }
            pose.shield = shield;
            pose.urgent = urgent;
            pose.point = worldPoint;
            pose.direction = incomingDirection;
            pose.direction.normalize();
            pose.stroke = finite(strokeDirection) ? strokeDirection : osg::Vec3f();
        }
        pose.enabled = enabled;
        mNpcGuardGeometry.enabled = enabled;
        updateNpcGuardPose(0.f);
    }

    void WeaponActorAnimation::updateNpcGuardPose(float duration)
    {
        if (!mNpcGuardPose)
            return;
        if (mPtr.getClass().getCreatureStats(mPtr).mWristWound.active())
        {
            clearNpcGuardPose();
            return;
        }
        auto& pose = *mNpcGuardPose;
        pose.pendingDuration += std::clamp(duration, 0.f, .1f);
        pose.pendingElapsed += std::max(duration, 0.f);
        if (osg::ref_ptr<osg::Node> oldRoot; !pose.root.lock(oldRoot) || oldRoot.get() != mObjectRoot.get())
        {
            restoreNpcGuardPose();
            if (oldRoot)
                oldRoot->removeUpdateCallback(pose.callback);
            pose.root = mObjectRoot.get();
            pose.item = nullptr;
            pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
            pose.weight = 0.f;
            pose.published = pose.cacheValid = false;
            pose.referencePrepared = pose.releasing = false;
            if (mObjectRoot)
                mObjectRoot->addUpdateCallback(pose.callback);
        }
    }

    void WeaponActorAnimation::restoreNpcGuardPose()
    {
        if (!mNpcGuardPose || mNpcGuardPose->source.empty())
            return;
        for (const auto& [bone, matrix] : mNpcGuardPose->source)
            if (osg::ref_ptr<osg::MatrixTransform> ref; bone.lock(ref))
                ref->setMatrix(matrix);
        mNpcGuardPose->source.clear();
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
    }

    WeaponActorAnimation::GuardPoseBackup WeaponActorAnimation::applyPublishedGuardPoseForCapture() const
    {
        GuardPoseBackup backup;
        if (mNpcTwoHandGuardPose && applyPublishedTwoHandGuardPoseForCapture(backup))
        {
            if (!backup.empty() && mSkeleton)
                mSkeleton->bumpPoseVersion();
            return backup;
        }
        if (!mNpcGuardPose || !mNpcGuardPose->published || !mNpcGuardPose->source.empty())
            return backup;
        GripArm arm;
        if (!captureGuardArm(getNodeMap(), mNpcGuardPose->shield, arm))
            return backup;
        for (unsigned joint = 0; joint < 3; ++joint)
        {
            auto* bone = arm.bones[joint];
            const osg::Matrixf saved = bone->getMatrix();
            backup.emplace_back(bone, saved);
            osg::Matrixf mat = osg::Matrixf::rotate(mNpcGuardPose->publishedRotation[joint]);
            mat.setTrans(saved.getTrans());
            bone->setMatrix(mat);
        }
        if (!backup.empty() && mSkeleton)
            mSkeleton->bumpPoseVersion();
        return backup;
    }

    void WeaponActorAnimation::restorePublishedGuardPoseForCapture(const GuardPoseBackup& backup) const
    {
        if (backup.empty())
            return;
        for (const auto& [bone, matrix] : backup)
            if (osg::ref_ptr<osg::MatrixTransform> ref; bone.lock(ref))
                ref->setMatrix(matrix);
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
    }

    void WeaponActorAnimation::commitPublishedGuardPoseToBlendStart() const
    {
        if (mNpcTwoHandGuardPose && commitPublishedTwoHandGuardPoseToBlendStart())
            return;
        if (!mNpcGuardPose || !mNpcGuardPose->published)
            return;
        GripArm arm;
        if (!captureGuardArm(getNodeMap(), mNpcGuardPose->shield, arm))
            return;
        for (unsigned joint = 0; joint < 3; ++joint)
        {
            if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(arm.bones[joint]))
            {
                const osg::Matrix savedMat = nif->getMatrix();
                nif->setRotation(mNpcGuardPose->publishedRotation[joint]);
                nif->setMatrix(savedMat);
            }
        }
    }

    void WeaponActorAnimation::clearNpcGuardPose()
    {
        if (!mNpcGuardPose)
            return;
        restoreNpcGuardPose();
        if (osg::ref_ptr<osg::Node> root; mNpcGuardPose->root.lock(root))
            root->removeUpdateCallback(mNpcGuardPose->callback);
        mNpcGuardPose.reset();
        mNpcGuardGeometry = {};
        clearNpcGuardRigAudit();
    }

    void WeaponActorAnimation::fitNpcGuardPose(osg::NodeVisitor& visitor)
    {
        if (!mNpcGuardPose)
            return;
        auto& pose = *mNpcGuardPose;
        pose.meshSnapshotValid = false;
        pose.meshActorValid = false;
        pose.auditShieldExtremaDirty = false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.mWristWound.active())
        {
            pose.enabled = pose.prepared = false;
            pose.weight = 0.f;
            pose.published = pose.cacheValid = false;
            pose.releasing = false;
            return;
        }
        auto& audit = mNpcGuardGeometry;
        audit = {};
        audit.enabled = pose.enabled;
        audit.shield = pose.shield;
        audit.referenceReady = pose.referencePrepared;
        audit.frame = visitor.getTraversalNumber();
        const float duration = std::exchange(pose.pendingDuration, 0.f);
        const float elapsed = std::exchange(pose.pendingElapsed, 0.f);
        if (pose.enabled)
            audit.impactWeight = pose.impact.advance(stats.mBrutalGuardBlocks, elapsed);
        const bool braceOnly = !pose.enabled && !pose.releasing;
        if (braceOnly && !(pose.shield && stats.mBrutalBlockAttackBracing))
            return;
        if (mPtr == MWMechanics::getPlayer() || !isWorldActor()
            || !Settings::game().mDarkMessiahNpcCombat || Settings::game().mBrutalClassicNpcAnimations || stats.isDead()
            || stats.getKnockedDown() || stats.isParalyzed() || isRagdollPose() || stats.inPairedAnimation()
            || (stats.getHitRecovery() && !stats.mBrutalNpcGuardRequested))
        {
            pose.enabled = pose.prepared = false;
            pose.weight = 0.f;
            pose.published = pose.cacheValid = false;
            pose.releasing = false;
            clearNpcGuardRigAudit();
            audit.enabled = false;
            return;
        }
        osg::Node* item = pose.shield ? (getCarriedLeftShown() ? getPartNode(ESM::PRT_Shield) : nullptr)
                                      : (getWeaponsShown() ? getWeaponNode() : nullptr);
        const auto itemWorldD = nodeWorldD(item);
        const std::optional<osg::Matrixf> itemWorld = itemWorldD ? std::optional<osg::Matrixf>(*itemWorldD) : std::nullopt;
        if (!itemWorld)
        {
            pose.weight = 0.f;
            pose.published = pose.cacheValid = false;
            pose.releasing = false;
            pose.prepared = false;
            clearNpcGuardRigAudit();
            return;
        }
        if (pose.item.get() != item)
        {
            pose.item = item;
            pose.weight = 0.f;
            pose.published = pose.cacheValid = false;
            pose.referencePrepared = pose.releasing = false;
            pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
            pose.triangles.clear();
            pose.witnesses.clear();
            pose.clearancePoints.clear();
            GuardMeshVisitor mesh(item);
            item->accept(mesh);
            pose.triangles = std::move(mesh.triangles);
            pose.surfaces = std::move(mesh.surfaces);
            if (!mesh.bounds.valid() || pose.triangles.empty())
                return;
            const osg::Vec3f span = mesh.bounds._max - mesh.bounds._min;
            pose.meshCenter = mesh.bounds.center();
            unsigned axis = 0;
            for (unsigned i = 1; i < 3; ++i)
                if (pose.shield ? span[i] < span[axis] : span[i] > span[axis])
                    axis = i;
            pose.axis = {};
            pose.axis[axis] = 1.f;
            pose.minimumMaterialCoordinate = -std::numeric_limits<float>::infinity();
            pose.maximumMaterialCoordinate = std::numeric_limits<float>::infinity();
            const auto witness = [&](const osg::Vec3f& desired, float minimum, float maximum) {
                if (const auto result = materialWitness(pose.triangles, desired, pose.axis, minimum, maximum))
                    pose.witnesses.push_back(*result);
            };
            if (pose.shield)
            {
                osg::Vec3f normalSum;
                for (const auto& triangle : pose.triangles)
                {
                    const auto first = triangle[1] - triangle[0];
                    const auto second = triangle[2] - triangle[0];
                    auto normal = first ^ second;
                    const float area = normal.normalize();
                    const float alignment = normal * pose.axis;
                    if (std::abs(alignment) > .5f)
                        normalSum += normal * (area * (alignment >= 0.f ? 1.f : -1.f));
                }
                if (normalSum.normalize() < .001f)
                    normalSum = pose.axis;
                osg::Vec3f tangent;
                tangent[(axis + 1) % 3] = 1.f;
                tangent -= normalSum * (tangent * normalSum);
                tangent.normalize();
                pose.shieldTangents = { tangent, normalSum ^ tangent };
                witness(mesh.bounds.center(), -std::numeric_limits<float>::infinity(),
                    std::numeric_limits<float>::infinity());
                // A low blow can meet the lower face while the wrist stays
                // above it. Every anchor is projected onto real shield material;
                // no invented radius or unattached shield translation is used.
                const unsigned first = (axis + 1) % 3, second = (axis + 2) % 3;
                for (float u : { -1.f, -.5f, 0.f, .5f, 1.f })
                    for (float v : { -1.f, -.5f, 0.f, .5f, 1.f })
                    {
                        if (u == 0.f && v == 0.f)
                            continue;
                        auto desired = mesh.bounds.center();
                        desired[first] += span[first] * .5f * u;
                        desired[second] += span[second] * .5f * v;
                        witness(desired, pose.minimumMaterialCoordinate, pose.maximumMaterialCoordinate);
                    }
            }
            else
            {
                // Native blade meshes place their grip at the item origin. Use
                // only actual blade material, excluding the hilt and unstable
                // tip. Prefer its near-hilt part: using a far contact for a low
                // blow needlessly leaves the hand and elbow at head height.
                const float tip = std::abs(mesh.bounds._max[axis]) >= std::abs(mesh.bounds._min[axis])
                    ? mesh.bounds._max[axis]
                    : mesh.bounds._min[axis];
                pose.axis[axis] = tip >= 0.f ? 1.f : -1.f;
                const float reach = std::abs(tip);
                pose.minimumMaterialCoordinate = reach * .25f;
                pose.maximumMaterialCoordinate = reach * .75f;
                for (float fraction : { .25f, .3f, .4f, .5f, .6f, .7f })
                    witness(
                        pose.axis * (reach * fraction), pose.minimumMaterialCoordinate, pose.maximumMaterialCoordinate);
            }
            pose.clearancePoints = pose.witnesses;
            for (unsigned coordinate = 0; coordinate < 3; ++coordinate)
                for (float value : { mesh.bounds._min[coordinate], mesh.bounds._max[coordinate] })
                {
                    auto desired = mesh.bounds.center();
                    desired[coordinate] = value;
                    if (const auto point = materialWitness(pose.triangles, desired, pose.axis,
                            -std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()))
                        pose.clearancePoints.push_back(*point);
                }
        }
        audit.meshAvailable = !pose.witnesses.empty();
        if (pose.witnesses.empty())
            return;
        pose.meshItemWorld = *itemWorld;
        pose.meshItemWorldD = *itemWorldD;
        pose.meshFrame = audit.frame;
        pose.meshSnapshotValid = true;
        const auto actorWorldD = nodeWorldD(mPtr.getRefData().getBaseNode());
        osg::Matrixd actorInverseD;
        const bool actorWorldInvertible = actorWorldD && actorInverseD.invert(*actorWorldD);
        if (actorWorldInvertible)
        {
            pose.meshItemActor = osg::Matrixf(*itemWorldD * actorInverseD);
            pose.meshActorValid = true;
        }

        if (braceOnly)
            return; // Publish the authored shield transform without posing the arm.

        const unsigned side = pose.shield ? 1 : 0;
        GripArm arm;
        if (!captureGuardArm(getNodeMap(), pose.shield, arm))
            return;
        const std::string_view guardGroup = pose.shield ? "shield" : "brutal_weapon_guard";
        audit.sourceGroupMatches = isPlaying(guardGroup)
            && getActiveGroup(pose.shield ? BoneGroup_LeftArm : BoneGroup_RightArm) == guardGroup
            && getActiveGroup(BoneGroup_Torso) == guardGroup;
        audit.sourceTime = getCurrentTime(guardGroup);
        audit.sourceHoldTime = getTextKeyTime(std::string(guardGroup) + ": brutal guard hold");
        float sourceSpeed = 1.f;
        const bool sourceActive = getInfo(guardGroup, nullptr, &sourceSpeed);
        audit.sourceHoldReached = sourceActive && audit.sourceHoldTime >= 0.f
            && std::abs(audit.sourceTime - audit.sourceHoldTime) < .0005f && std::abs(sourceSpeed) < .0001f;
        const auto inspectBlend = [&](osg::Node* bone) {
            const osg::ref_ptr<osg::Node> node = bone;
            const auto isActive = [&](osg::Callback* callback) {
                return std::any_of(mActiveControllers.begin(), mActiveControllers.end(),
                    [&](const auto& active) { return active.first.get() == bone && active.second.get() == callback; });
            };
            if (const auto controller = mAnimBlendControllers.find(node); controller != mAnimBlendControllers.end())
                audit.sourceBlendActive = audit.sourceBlendActive
                    || (isActive(controller->second->getAsCallback()) && controller->second->isBlending());
            if (const auto controller = mBoneAnimBlendControllers.find(node);
                controller != mBoneAnimBlendControllers.end())
                audit.sourceBlendActive = audit.sourceBlendActive
                    || (isActive(controller->second->getAsCallback()) && controller->second->isBlending());
        };
        for (auto* bone : arm.bones)
            inspectBlend(bone);
        if (!pose.referencePrepared)
            for (osg::Node* parent = arm.bones[0]->getNumParents() ? arm.bones[0]->getParent(0) : nullptr;
                parent && parent != mObjectRoot.get()
                && !Misc::StringUtils::ciEqual(parent->getName(), "Bip01 Spine")
                && !Misc::StringUtils::ciEqual(parent->getName(), "Bip01 Pelvis");
                parent = parent->getNumParents() ? parent->getParent(0) : nullptr)
                inspectBlend(parent);
        if (!pose.referencePrepared && !pose.releasing
            && (!audit.sourceGroupMatches || !audit.sourceHoldReached || audit.sourceBlendActive))
        {
            // A frozen animation clock at the hold key does not imply that its
            // simulation-time crossfade has finished. Calibrate the reference
            // only from the actual authored guard, never its transient blend.
            pose.published = pose.cacheValid = false;
            pose.weight = 0.f;
            pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
            return;
        }
        const osg::Vec3f shoulder = arm.world[0].getTrans(), elbow = arm.world[1].getTrans();
        const osg::Vec3f wrist = arm.world[2].getTrans();
        const float upper = (elbow - shoulder).length(), fore = (wrist - elbow).length();
        audit.sourceUpperLength = upper;
        audit.sourceForeLength = fore;
        audit.sourceWrist = wrist;
        if (!actorWorldInvertible)
            return;
        const std::optional<osg::Matrixf> actorWorld(*actorWorldD);
        const osg::Matrixf actorInverse(actorInverseD);
        GuardJointSource rig;
        rig.arm = arm;
        const osg::Matrixd metricToWorldD = NpcGuardIk::metricToWorldD(arm);
        osg::Matrixd worldToMetricD;
        if (!worldToMetricD.invert(metricToWorldD))
            return;
        rig.metricToWorld = osg::Matrixf(metricToWorldD);
        const osg::Matrixf worldToMetric(worldToMetricD);
        rig.metricToActor = osg::Matrixf(metricToWorldD * actorInverseD);
        rig.arm.world[0] = arm.source[0];
        for (unsigned joint = 1; joint < rig.arm.world.size(); ++joint)
            rig.arm.world[joint] = arm.source[joint] * rig.arm.world[joint - 1];
        rig.arm.parent.makeIdentity();
        rig.parentInverse.makeIdentity();
        rig.upperLength = (rig.arm.world[1].getTrans() - rig.arm.world[0].getTrans()).length();
        rig.foreLength = (rig.arm.world[2].getTrans() - rig.arm.world[1].getTrans()).length();
        if (rig.upperLength < .001f || rig.foreLength < .001f)
            return;
        bool newReference = false;
        if (!pose.referencePrepared)
        {
            osg::Vec3f upperLocal = rig.arm.source[1].getTrans();
            auto foreLocal
                = osg::Matrixf::transform3x3(osg::Vec3f(rig.arm.source[2].getTrans()), rotationOnly(rig.arm.source[1]));
            upperLocal.normalize();
            foreLocal.normalize();
            auto hinge = upperLocal ^ foreLocal;
            const float flex = std::acos(std::clamp(upperLocal * foreLocal, -1.f, 1.f));
            // Calibrate once from a bent authored stance. A later straight arm
            // uses this same reference instead of redefining its hinge plane.
            if (hinge.normalize() < .001f || flex < osg::DegreesToRadians(15.f) || flex > osg::DegreesToRadians(145.f))
                return;
            for (unsigned joint = 0; joint < 3; ++joint)
                pose.referenceRotation[joint] = rotationOnly(rig.arm.source[joint]);
            pose.referenceUpperHinge = hinge;
            pose.referenceForeHinge
                = osg::Matrixf::transform3x3(hinge, osg::Matrixf::inverse(pose.referenceRotation[1]));
            pose.referenceForeZero = pose.referenceRotation[1] * osg::Matrixf::rotate(-flex, hinge);
            newReference = true;
        }
        rig.handRotation = pose.referenceRotation[2];
        rig.upperRotation = pose.referenceRotation[0];
        rig.foreZeroRotation = pose.referenceForeZero;
        rig.upperHingeLocal = pose.referenceUpperHinge;
        rig.foreHingeLocal = pose.referenceForeHinge;
        rig.wristAxis = rig.arm.source[2].getTrans();
        if (rig.wristAxis.normalize() < .001f)
            return;
        rig.upperAxis = osg::Matrixf::transform3x3(osg::Vec3f(rig.arm.source[1].getTrans()), rig.upperRotation);
        if (rig.upperAxis.normalize() < .001f)
            return;
        audit.sourceUpperLengthUnscaled = rig.upperLength;
        audit.sourceForeLengthUnscaled = rig.foreLength;
        const auto actualSourceItem = osg::Matrixf(*itemWorldD * worldToMetricD);
        rig.itemToHand = actualSourceItem * osg::Matrixf::inverse(rig.arm.world[2]);
        rig.itemPoints = pose.clearancePoints;
        const auto boneActor = [&](std::string_view name, const osg::Vec3f& fallback) -> osg::Vec3f {
            const auto matrix = getBoneWorldMatrix(name);
            return matrix ? osg::Vec3f(matrix->getTrans() * actorInverse) : fallback;
        };
        const auto shoulderActor = shoulder * actorInverse;
        const auto spine = boneActor("Bip01 Spine2", shoulderActor + osg::Vec3f(0, 0, -8));
        const auto waist = boneActor("Bip01 Spine1", spine + osg::Vec3f(0, 0, -20));
        const auto pelvis = boneActor("Bip01 Pelvis", waist + osg::Vec3f(0, 0, -12));
        const auto head = boneActor("Bip01 Head", spine + osg::Vec3f(0, 0, 20));
        rig.body = { { waist, spine, 9.f }, { pelvis + osg::Vec3f(0, 0, -4), pelvis + osg::Vec3f(0, 0, 8), 10.f },
            { head, head + osg::Vec3f(0, 0, 7), 7.5f } };
        rig.shield = pose.shield;
        rig.itemCenter = pose.meshCenter;
        rig.shieldTangents = pose.shieldTangents;
        rig.pelvisActor = pelvis;
        rig.torsoActor = spine;
        rig.minimumShieldHeight = std::max(waist.z() + 2.f, pelvis.z() + 18.f);
        auto outwardActor = shoulderActor - spine;
        outwardActor.z() = 0.f;
        if (outwardActor.normalize() < .001f)
            outwardActor = osg::Vec3f(side ? -1.f : 1.f, 0, 0);
        rig.outward = osg::Matrixf::transform3x3(outwardActor, osg::Matrixf::inverse(rig.metricToActor));
        rig.outward.normalize();
        if (newReference)
        {
            std::vector<osg::Vec3f> mcp;
            const std::string prefix = side ? "Bip01 L Finger" : "Bip01 R Finger";
            for (int finger = 1; finger <= 4; ++finger)
                if (const auto found = getNodeMap().find(prefix + std::to_string(finger)); found != getNodeMap().end()
                    && found->second->getNumParents() && found->second->getParent(0) == arm.bones[2])
                    mcp.push_back(found->second->getMatrix().getTrans());
            if (mcp.size() >= 2)
            {
                for (const auto& point : mcp)
                    rig.palmForward += point;
                rig.palmForward.normalize();
                rig.palmLateral = mcp.back() - mcp.front();
            }
            else
            {
                rig.palmForward = osg::Matrixf::transform3x3(
                    rig.arm.world[2].getTrans() - rig.arm.world[1].getTrans(), osg::Matrixf::inverse(rig.arm.world[2]));
                rig.palmForward.normalize();
                rig.palmLateral = osg::Vec3f(0, 1, 0);
            }
            rig.palmLateral -= rig.palmForward * (rig.palmLateral * rig.palmForward);
            if (rig.palmLateral.normalize() < .001f)
            {
                rig.palmLateral = rig.palmForward ^ osg::Vec3f(0, 0, 1);
                rig.palmLateral.normalize();
            }
            pose.referencePalmForward = rig.palmForward;
            pose.referencePalmLateral = rig.palmLateral;
        }
        rig.palmForward = pose.referencePalmForward;
        rig.palmLateral = pose.referencePalmLateral;
        if (!pose.published && !pose.releasing)
        {
            // A native crossfade can pass through an invalid transient wrist
            // frame. Let that animation reach its braced pose before fixing a
            // neutral reference or taking ownership of any joint.
            const auto authored = rig.measure(rig.arm.source, rig.arm.world, 0.f);
            bool pure = true;
            for (const auto& matrix : rig.arm.source)
                pure = pure && orthogonalityError(matrix) < .001f;
            if (!authored.natural() || !pure)
            {
                pose.cacheValid = false;
                return;
            }
            if (newReference)
            {
                pose.referenceHandActor = rig.arm.world[2] * rig.metricToActor;
                pose.referencePrepared = true;
            }
        }
        audit.referenceReady = pose.referencePrepared;
        const auto actorToMetric = osg::Matrixf::inverse(rig.metricToActor);
        const auto canonicalHand = pose.referenceHandActor * actorToMetric;
        const auto sourceItem = rig.itemToHand * canonicalHand;
        const auto canonicalItemWorld = sourceItem * rig.metricToWorld;
        const auto metricToActorRotation = rotationOnly(rig.metricToActor);
        const auto actorToMetricRotation = osg::Matrixf::inverse(metricToActorRotation);
        const auto turnToActor
            = [&](const osg::Matrixf& rotation) { return actorToMetricRotation * rotation * metricToActorRotation; };
        const auto turnToMetric = [&](const osg::Quat& rotation) {
            return metricToActorRotation * osg::Matrixf::rotate(rotation) * actorToMetricRotation;
        };
        const bool clashGuard = stats.mBrutalAdrenalineClashGuard;
        if (pose.enabled)
        {
            const auto localPoint = pose.point * actorInverse;
            auto localDirection = osg::Matrixf::transform3x3(pose.direction, actorInverse);
            if (localDirection.normalize() < 1e-5f)
                localDirection = osg::Vec3f(0.f, -1.f, 0.f);
            const auto localStroke = osg::Matrixf::transform3x3(pose.stroke, actorInverse);
            if (!pose.prepared)
            {
                pose.localPoint = localPoint;
                pose.localDirection = localDirection;
                pose.localStroke = localStroke;
                pose.prepared = true;
            }
            const float response = 1.f - std::exp(-duration / (clashGuard ? .012f : pose.urgent ? .020f : .055f));
            pose.localPoint += (localPoint - pose.localPoint) * response;
            pose.localDirection += (localDirection - pose.localDirection) * response;
            if (pose.localDirection.normalize() < 1e-4f)
                pose.localDirection = localDirection;
            // Snap discrete stroke plane directly so the IK solver converges on frame 1 and hits cache
            // on frames 2..N instead of re-searching 768 candidates across lagging intermediate angles;
            // filteredTurn + the anatomical joint-speed limiter still smooth the arm's actual motion!
            pose.localStroke = localStroke;
        }
        if (pose.enabled)
            pose.weight = std::clamp(pose.weight + duration / (clashGuard ? .032f : .09f), 0.f, 1.f);
        float weight = pose.weight * pose.weight * (3.f - 2.f * pose.weight);
        if (pose.releasing)
        {
            pose.releaseElapsed += elapsed;
            const float amount = std::clamp(1.f - pose.releaseElapsed / .20f, 0.f, 1.f);
            weight = pose.releaseStartWeight * amount * amount * (3.f - 2.f * amount);
            audit.releasing = true;
            audit.releaseTimeLeft = std::max(.20f - pose.releaseElapsed, 0.f);
        }
        audit.weight = weight;
        if (!pose.prepared || (weight <= .0001f && !pose.published))
            return;
        auto direction = osg::Matrixf::transform3x3(pose.localDirection, *actorWorld);
        if (direction.normalize() < 1e-5f)
            direction = pose.direction;
        const osg::Vec3f requested = pose.localPoint * *actorWorld;
        const auto rawAxis = [&](const osg::Matrixf& matrix) {
            osg::Vec3f result = osg::Matrixf::transform3x3(pose.axis, matrix);
            if (pose.shield)
                result = osg::Matrixf::transform3x3(pose.shieldTangents[0], matrix)
                    ^ osg::Matrixf::transform3x3(pose.shieldTangents[1], matrix);
            result.normalize();
            return result;
        };
        const float normalSign = pose.shield
                && rawAxis(canonicalItemWorld) * (pose.meshCenter * canonicalItemWorld - spine * *actorWorld) < 0.f
            ? -1.f
            : 1.f;
        rig.shieldNormalSign = normalSign;
        rig.forwardActor = osg::Matrixf::transform3x3(-direction, actorInverse);
        rig.forwardActor.z() = 0.f;
        if (rig.forwardActor.normalize() < 1e-5f)
            rig.forwardActor = osg::Vec3f(0.f, 1.f, 0.f);
        const auto worldAxis = [&](const osg::Matrixf& matrix) { return rawAxis(matrix) * normalSign; };
        const auto normalToMetric = [&](const osg::Vec3f& normal) {
            osg::Vec3f result;
            for (unsigned i = 0; i < 3; ++i)
                result[i] = normal.x() * rig.metricToWorld(i, 0) + normal.y() * rig.metricToWorld(i, 1)
                    + normal.z() * rig.metricToWorld(i, 2);
            result.normalize();
            return result;
        };
        const auto sourceAxis = worldAxis(sourceItem);
        osg::Vec3f desiredAxis;
        osg::Vec3f strokeUnit;
        bool hasRealStroke = false;
        if (pose.shield)
            desiredAxis = -direction;
        else
        {
            const auto stroke = osg::Matrixf::transform3x3(pose.localStroke, *actorWorld);
            strokeUnit = stroke;
            hasRealStroke = strokeUnit.normalize() > 0.1f;
            desiredAxis = direction ^ stroke;
            if (desiredAxis.normalize() < .01f)
            {
                hasRealStroke = false;
                const auto authoredAxis = worldAxis(canonicalItemWorld);
                desiredAxis = authoredAxis - direction * (authoredAxis * direction);
                if (desiredAxis.normalize() < .01f)
                    desiredAxis = direction ^ osg::Vec3f(0, 0, 1);
                desiredAxis.normalize();
            }
        }
        std::vector<osg::Vec3f> axisCandidates;
        const auto addAxis = [&](const osg::Vec3f& axis) {
            if (std::none_of(axisCandidates.begin(), axisCandidates.end(),
                    [&](const osg::Vec3f& existing) { return existing * axis > .9999f; }))
                axisCandidates.push_back(axis);
        };
        if (pose.shield)
        {
            addAxis(desiredAxis);
            auto upright = desiredAxis;
            upright.z() = 0.f;
            if (upright.normalize() > .01f)
                for (float amount : { .5f, 1.f })
                {
                    auto candidate = desiredAxis * (1.f - amount) + upright * amount;
                    candidate.normalize();
                    if (candidate * desiredAxis >= .7f)
                        addAxis(candidate);
                }
        }
        else
        {
            // With live WeaponSweep threat vectors, prioritize placing the blade PERPENDICULAR
            // to the incoming swing arc first (vertical/diagonal vs side slashes, horizontal vs overhead chops),
            // falling back to the authored guard pose only if joint limits require it.
            const auto authoredAxis = worldAxis(canonicalItemWorld);
            if (hasRealStroke)
            {
                addAxis(desiredAxis);
                for (float angle : { -15.f, 15.f, -30.f, 30.f })
                    addAxis(osg::Quat(osg::DegreesToRadians(angle), direction) * desiredAxis);
                auto projected = authoredAxis - direction * (authoredAxis * direction);
                if (projected.normalize() > .001f)
                    addAxis(projected);
                addAxis(authoredAxis);
            }
            else
            {
                addAxis(authoredAxis);
                for (float angle : { -15.f, 15.f })
                    addAxis(osg::Quat(osg::DegreesToRadians(angle), direction) * authoredAxis);
                auto projected = authoredAxis - direction * (authoredAxis * direction);
                if (projected.normalize() > .001f)
                    addAxis(projected);
                addAxis(desiredAxis);
                for (float angle : { -15.f, 15.f, -30.f, 30.f })
                    addAxis(osg::Quat(osg::DegreesToRadians(angle), direction) * desiredAxis);
            }
        }

        if (mNpcGuardRigAuditRequested.load(std::memory_order_acquire))
        {
            // Opt-in, one-frame copy of the actual solver inputs. Ordinary
            // guards never allocate these maps; the same schema as the paired
            // solver lets the standalone native driver replay the right arm.
            NpcGuardRigAudit capture;
            capture.frame = audit.frame;
            capture.matrices["actorWorld"] = *actorWorld;
            capture.matrices["itemWorld"] = *itemWorld;
            capture.matrices["canonicalHand"] = canonicalHand;
            capture.matrices["sourceItem"] = sourceItem;
            capture.matrices["referenceItemActor"] = sourceItem * rig.metricToActor;
            capture.matrices["currentItemActor"] = *itemWorld * actorInverse;
            capture.matrices["cachedTurn"] = osg::Matrixf::rotate(pose.cachedTurn);
            capture.vectors["target"] = requested;
            capture.vectors["incoming"] = direction;
            capture.vectors["stroke"] = pose.localStroke;
            capture.vectors["itemAxis"] = pose.axis;
            capture.vectors["desiredAxis"] = desiredAxis;
            capture.vectors["cachedTarget"] = pose.cachedPoint * *actorWorld;
            capture.vectors["cachedDirection"] = pose.cachedDirection;
            capture.scalars["enabled"] = pose.enabled;
            capture.scalars["releasing"] = pose.releasing;
            capture.scalars["published"] = pose.published;
            capture.scalars["referenceReady"] = pose.referencePrepared;
            capture.scalars["sourceGroupMatches"] = audit.sourceGroupMatches;
            capture.scalars["sourceHoldReached"] = audit.sourceHoldReached;
            capture.scalars["sourceBlendActive"] = audit.sourceBlendActive;
            capture.scalars["duration"] = duration;
            capture.scalars["elapsed"] = elapsed;
            capture.scalars["weight"] = pose.weight;
            capture.scalars["releaseElapsed"] = pose.releaseElapsed;
            capture.scalars["cache"] = pose.cacheValid;
            capture.scalars["cachedNatural"] = pose.cachedExact;
            capture.scalars["cachedWitness"] = pose.selectedWitness;
            capture.scalars["cachedOffset"] = pose.cachedOffset;
            capture.scalars["witnessCount"] = pose.witnesses.size();
            capture.scalars["axisCount"] = axisCandidates.size();
            capture.scalars["minimumMaterialCoordinate"] = pose.minimumMaterialCoordinate;
            capture.scalars["maximumMaterialCoordinate"] = pose.maximumMaterialCoordinate;
            for (unsigned index = 0; index < pose.witnesses.size(); ++index)
                capture.vectors["witness" + std::to_string(index)] = pose.witnesses[index];
            for (unsigned index = 0; index < axisCandidates.size(); ++index)
                capture.vectors["axisCandidate" + std::to_string(index)] = axisCandidates[index];
            const std::string prefix = pose.shield ? "left." : "right.";
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                const auto index = std::to_string(joint);
                capture.matrices[prefix + "source" + index] = rig.arm.source[joint];
                capture.matrices[prefix + "world" + index] = rig.arm.world[joint];
                capture.matrices[prefix + "sourceWorld" + index] = arm.world[joint];
                capture.matrices[prefix + "referenceRotation" + index] = pose.referenceRotation[joint];
                auto published = pose.published ? osg::Matrixf::rotate(pose.publishedRotation[joint])
                                                : rotationOnly(rig.arm.source[joint]);
                published.setTrans(rig.arm.source[joint].getTrans());
                capture.matrices[prefix + "publishedLocal" + index] = published;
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
            capture.scalars[prefix + "cachedSwivel"] = pose.cachedSwivel;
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
            storeNpcGuardRigAudit(std::move(capture));
        }

        const auto visualCost = [&](const GuardJointPose& solution) {
            if (pose.shield)
                return 0.f;
            const osg::Vec3f elbowActor = solution.world[1].getTrans() * rig.metricToActor;
            const osg::Vec3f wristActor = solution.world[2].getTrans() * rig.metricToActor;
            const bool high = (requested * actorInverse).z() >= shoulderActor.z() - 4.f;
            const auto squared = [](float value) { return value * value; };
            const auto excess = [](float value, float limit) { return std::max(std::abs(value) - limit, 0.f); };
            // This is a soft pose preference, not another joint limit. Support a
            // high guard from below; a low guard may put its wrist below its
            // elbow, but must not raise the elbow like a wing beside the head.
            float cost = squared(std::max(elbowActor.z() - shoulderActor.z() + 1.f, 0.f)) * .20f;
            if (high)
                cost += squared(std::max(elbowActor.z() - wristActor.z() + 3.f, 0.f)) * .20f;
            else
            {
                cost += squared(std::max((elbowActor - shoulderActor) * outwardActor - rig.upperLength * .65f, 0.f))
                    * .08f;
                // Keep a chest-level 1H parry hilt in front of the torso instead of shoving the
                // hand up behind the neck/shoulder with an inverted blade cutting across the throat.
                cost += squared(std::max(wristActor.z() - shoulderActor.z() + 2.f, 0.f)) * .16f;
            }
            cost += squared(excess(solution.metrics.palmFlex, 20.f)) * .012f
                + squared(excess(solution.metrics.palmSide, 15.f)) * .01f
                + squared(excess(solution.metrics.wristSwing, 20.f)) * .01f
                + squared(excess(solution.metrics.foreTwist, 25.f)) * .005f;
            // A lateral parry can stack forearm and wrist twist while each
            // individual joint still passes. Prefer a straighter palm without
            // exchanging that twist for a deeply folded wrist in another pose.
            cost += squared(excess(solution.metrics.palmSide, 10.f)) * .03f
                + squared(excess(solution.metrics.palmFlex, 30.f)) * .04f
                + squared(excess(solution.metrics.wristTwist, 20.f)) * .01f
                + squared(excess(solution.metrics.foreTwist + solution.metrics.wristTwist, 45.f)) * .01f;
            return cost;
        };

        const auto solveTarget = [&](const osg::Matrixf& hand, float swivel, unsigned* evaluations = nullptr) {
            if (evaluations)
                ++*evaluations;
            const auto fit = prepareGuardJoint(rig, hand, swivel);
            auto solution = fit.solve();
            if (!pose.shield && std::abs(solution.metrics.foreTwist) > 39.9f)
            {
                // Keep the target inside the unchanged hard 40-degree limit.
                // A quaternion round-trip at exactly 40 can measure 40.000004,
                // invalidating a published pose and repeatedly restarting entry.
                // Re-solve the same hand/grip target, rather than relaxing the
                // anatomical test or clipping a final joint after publication.
                if (evaluations)
                    ++*evaluations;
                solution = fit.solve(std::copysign(39.9f, solution.metrics.foreTwist));
            }
            return solution;
        };

        osg::Vec3f witness = pose.witnessPrepared ? pose.filteredWitness : pose.witnesses.front();
        osg::Vec3f chosenAxis = desiredAxis;
        osg::Vec3f intercept = requested - direction * pose.filteredOffset;
        osg::Vec3f handTargetWorld;
        GuardJointPose solved;
        if (pose.releasing)
        {
            const float amount = std::clamp(1.f - pose.releaseElapsed / .20f, 0.f, 1.f);
            const float envelope = amount * amount * (3.f - 2.f * amount);
            // Ownership has a fixed deadline. Apply a decaying correction to
            // each NEW native frame, never a guard-limited chase of that frame.
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                osg::Quat delta;
                delta.slerp(envelope, osg::Quat(), pose.releaseDelta[joint]);
                solved.local[joint] = rotationOnly(rig.arm.source[joint]) * osg::Matrixf::rotate(delta);
                solved.local[joint].setTrans(rig.arm.source[joint].getTrans());
                solved.world[joint] = solved.local[joint] * (joint ? solved.world[joint - 1] : rig.arm.parent);
            }
            handTargetWorld = solved.world[2].getTrans() * rig.metricToWorld;
            solved.metrics = rig.measure(solved.local, solved.world, 0.f);
            if (pose.releaseElapsed >= .20f)
            {
                pose.releasing = pose.published = false;
                pose.weight = 0.f;
                audit.releasing = false;
            }
        }
        else
        {
            float best = std::numeric_limits<float>::max();
            osg::Quat chosenTurn;
            unsigned chosenWitness = 0;
            float chosenOffset = 8.f, chosenSwivel = 0.f;
            bool fullGoalWorking = false, safeChoice = false, cached = false;
            bool bestExactCandidate = false, bestAlignedCandidate = false;
            std::optional<GuardJointPose> rawGoal;
            const float baseOffset = std::clamp((upper + fore) * .14f, 6.f, 12.f);
            osg::Vec3f chosenGoal = requested - direction * baseOffset;
            if (pose.cacheValid && pose.selectedWitness < pose.witnesses.size())
            {
                // Positive reuse is decided by today's FK and item geometry,
                // not equality of yesterday's moving animation matrices.
                const auto goalWorld
                    = pose.cachedSafe ? pose.cachedGoal * *actorWorld : requested - direction * pose.cachedOffset;
                witness = pose.witnesses[pose.selectedWitness];
                const auto correction = osg::Matrixf::translate(-(witness * sourceItem)) * turnToMetric(pose.cachedTurn)
                    * osg::Matrixf::translate(goalWorld * worldToMetric);
                const auto handGoal = canonicalHand * correction;
                const auto solution = solveTarget(handGoal, pose.cachedSwivel, &audit.searchCandidates);
                const auto goalItem = rig.itemToHand * solution.world[2] * rig.metricToWorld;
                const bool facing = !pose.shield || worldAxis(goalItem) * -direction >= .7f;
                const bool exact
                    = solution.metrics.working() && (witness * goalItem - goalWorld).length() < 1.f && facing;
                bool similarRig = rotationDistanceDegrees(rotationOnly(rig.metricToActor).getRotate(),
                                      rotationOnly(pose.cachedMetricToActor).getRotate())
                        < 10.f
                    && osg::Vec3f(rig.metricToActor.getTrans() - pose.cachedMetricToActor.getTrans()).length2() < 4.f;
                for (unsigned joint = 0; joint < 3; ++joint)
                    similarRig = similarRig
                        && rotationDistanceDegrees(
                               rig.arm.source[joint].getRotate(), pose.cachedSource[joint].getRotate())
                            < 10.f;
                const bool sameProblem = similarRig && (pose.localPoint - pose.cachedPoint).length2() < 4.f
                    && pose.localDirection * pose.cachedDirection > .995f
                    && (pose.localStroke - pose.cachedStroke).length2() < .01f;
                const bool sameFailedProblem = !pose.cachedExact && sameProblem;
                // An exact old orientation may still create a raised low elbow
                // after an aim change, or point along the wrong stroke axis after
                // an incoming swing direction switches. Re-solve once for the new
                // stroke plane and reuse the optimum cleanly on all subsequent frames;
                // `sameProblem` short-circuits so an anatomy-forced fallback never
                // repeats a 768-candidate search while the target is unchanged.
                const bool verticalChop = hasRealStroke && std::abs(strokeUnit.z()) > 0.65f;
                const float minSolvedBladeZ = verticalChop ? -0.08f : 0.15f;
                const bool uprightOk = pose.shield || worldAxis(goalItem).z() >= minSolvedBladeZ;
                const bool strokeAligned = pose.shield
                    || (hasRealStroke ? std::abs(worldAxis(goalItem) * strokeUnit) < 0.35f
                                      : (pose.localStroke - pose.cachedStroke).length2() < .01f);
                const float styleReuseCap = (!pose.urgent && !hasRealStroke) ? 3.5f : 1.f;
                const bool reuseExact = exact && uprightOk
                    && (pose.shield || sameProblem || (strokeAligned && visualCost(solution) < styleReuseCap));
                if (reuseExact || sameFailedProblem || (!pose.shield && exact && uprightOk))
                {
                    // Preserve the FK-validated exact guard as the incumbent
                    // while a changed target triggers a bounded style search.
                    // Failing to find a prettier goal must not lose that block.
                    cached = reuseExact || sameFailedProblem;
                    fullGoalWorking = solution.metrics.working();
                    safeChoice = pose.cachedSafe;
                    chosenGoal = goalWorld;
                    chosenAxis = worldAxis(goalItem);
                    chosenTurn = pose.cachedTurn;
                    chosenOffset = pose.cachedOffset;
                    chosenSwivel = pose.cachedSwivel;
                    chosenWitness = pose.selectedWitness;
                    best = solution.metrics.score();
                    if (!pose.shield)
                    {
                        auto incumbentMetricAxis = osg::Matrixf::transform3x3(chosenAxis, worldToMetric);
                        incumbentMetricAxis.normalize();
                        const float incumbentUpsideDown = !hasRealStroke ? 0.f
                            : chosenAxis.z() < 0.0f ? 6.0f
                            : chosenAxis.z() < 0.25f ? 1.5f
                            : 0.f;
                        const float incumbentAlign = hasRealStroke
                            ? (std::abs(chosenAxis * strokeUnit) * 1.8f
                                + (1.f - sourceAxis * incumbentMetricAxis) * .15f + incumbentUpsideDown)
                            : ((1.f - sourceAxis * incumbentMetricAxis) * .5f);
                        best += visualCost(solution) + (handGoal.getTrans() - canonicalHand.getTrans()).length() * .02f
                            + (witness - pose.witnesses.front()).length() * .06f
                            + std::max(chosenOffset - baseOffset, 0.f) * .025f + std::abs(chosenSwivel) * .003f
                            + incumbentAlign;
                    }
                    bestExactCandidate = exact;
                    bestAlignedCandidate = exact && strokeAligned;
                    rawGoal = solution;
                    audit.cacheUsed = cached;
                    audit.cacheNegative = cached && !exact;
                    if (exact)
                        pose.cachedExact = true;
                }
            }
            audit.fullSearch = !cached && weight > .0001f;
            if (audit.fullSearch)
            {
                // Cover the preferred authored orientations coarsely first.
                // Refine only the best branch, with a hard cold-search budget.
                constexpr unsigned maxCandidates = 768;
                // Reserve the shield fallback and the post-contact fits.
                const unsigned recoilBudget
                    = audit.impactWeight > 0.f ? (pose.shield ? 3u : GuardImpact::sMaxSingleFits) : 0u;
                const unsigned searchLimit = maxCandidates - (pose.shield ? 32u : 0u) - recoilBudget;
                bool suitableFound = false;
                const bool verticalChop = hasRealStroke && std::abs(strokeUnit.z()) > 0.65f;
                const float minBladeZ = verticalChop ? -0.05f : 0.25f;
                const float minSolvedBladeZ = verticalChop ? -0.08f : 0.15f;
                const auto tryCandidate = [&](const osg::Vec3f& axisWorld, int sign, float roll, unsigned i,
                                              float extraOffset, float swivel) {
                    // A one-handed target may need the interior-pronation
                    // re-solve above. Count both native evaluations, and reserve
                    // their slots before starting, within the same 768 budget.
                    if (audit.searchCandidates + (pose.shield ? 1u : 2u) > searchLimit)
                        return true;
                    if ((pose.shield && sign < 0) || (pose.shield && std::abs(roll) > 30.f))
                        return false;
                    const auto candidateWorldAxis = axisWorld * float(sign);
                    // Keep 1H parries upright / diagonal-up against slashes & thrusts, and never
                    // inverted downward against chops so guard-break recoils never whip across the face.
                    if (!pose.shield && candidateWorldAxis.z() < minBladeZ)
                        return false;
                    auto candidateAxis = pose.shield ? normalToMetric(candidateWorldAxis)
                                                     : osg::Matrixf::transform3x3(candidateWorldAxis, worldToMetric);
                    candidateAxis.normalize();
                    osg::Quat align;
                    align.makeRotate(sourceAxis, candidateAxis);
                    const auto rotation = osg::Matrixf::rotate(align)
                        * osg::Matrixf::rotate(osg::DegreesToRadians(roll), candidateAxis);
                    const auto& candidate = pose.witnesses[i];
                    const auto goalWorld = requested - direction * (baseOffset + extraOffset);
                    const auto correction = osg::Matrixf::translate(-(candidate * sourceItem)) * rotation
                        * osg::Matrixf::translate(goalWorld * worldToMetric);
                    const auto handGoal = canonicalHand * correction;
                    const float upsideDownPenalty = pose.shield ? 0.f
                        : candidateWorldAxis.z() < 0.05f ? 3.5f
                        : candidateWorldAxis.z() < 0.25f ? 1.5f
                        : 0.f;
                    const float alignPenalty = (!pose.shield && hasRealStroke)
                        ? (std::abs(candidateWorldAxis * strokeUnit) * 1.8f + (1.f - sourceAxis * candidateAxis) * .15f
                            + upsideDownPenalty)
                        : ((1.f - sourceAxis * candidateAxis) * .5f + upsideDownPenalty);
                    const float preference = (handGoal.getTrans() - canonicalHand.getTrans()).length() * .02f
                        + (candidate - pose.witnesses.front()).length() * .06f + extraOffset * .025f
                        + std::abs(roll) * .004f + alignPenalty;
                    const float outsideReach
                        = std::max(osg::Vec3f(handGoal.getTrans() - rig.arm.world[0].getTrans()).length()
                                - rig.upperLength - rig.foreLength,
                            0.f);
                    const bool axisSatisfied
                        = pose.shield || !hasRealStroke || std::abs(candidateWorldAxis * strokeUnit) < 0.35f;
                    if ((pose.shield || (bestExactCandidate && bestAlignedCandidate))
                        && best < 1e6f && outsideReach * 100.f + preference > best)
                        return false;
                    const auto solution = solveTarget(handGoal, swivel, &audit.searchCandidates);
                    const float style = visualCost(solution);
                    float score = solution.metrics.score() + preference + std::abs(swivel) * .003f + style;
                    if (pose.choicePrepared)
                    {
                        const bool prevStrokeAligned = pose.shield
                            || (hasRealStroke
                                    ? std::abs(pose.selectedAxis * strokeUnit) < 0.35f
                                    : (!pose.cacheValid || (pose.localStroke - pose.cachedStroke).length2() < .01f));
                        if (prevStrokeAligned)
                        {
                            const float axisDot = std::clamp(pose.selectedAxis * candidateWorldAxis, -1.f, 1.f);
                            score += (1.f - axisDot) * (hasRealStroke ? 0.35f : 1.25f);
                        }
                        if (i != pose.selectedWitness)
                            score += .15f;
                    }
                    const auto candidateItem = rig.itemToHand * solution.world[2] * rig.metricToWorld;
                    const bool solvedUpright = pose.shield || worldAxis(candidateItem).z() >= minSolvedBladeZ;
                    if (!solvedUpright)
                        score += 20.f;
                    const bool exactCandidate = solvedUpright && solution.metrics.working()
                        && (candidate * candidateItem - goalWorld).length() < 1.f;
                    const bool alignedExact = exactCandidate && axisSatisfied;
                    // Style ranks feasible guards; it must never let a pleasant
                    // but non-contacting or invalid arm displace a real block, and
                    // an exact stroke-aligned parry beats a stale misaligned incumbent.
                    const bool better = pose.shield ? score < best
                                                    : (alignedExact && !bestAlignedCandidate)
                            || (alignedExact == bestAlignedCandidate
                                && ((exactCandidate && !bestExactCandidate)
                                    || (exactCandidate == bestExactCandidate && score < best)));
                    if (better)
                    {
                        best = score;
                        bestExactCandidate = exactCandidate;
                        bestAlignedCandidate = alignedExact;
                        witness = candidate;
                        chosenTurn = turnToActor(rotation).getRotate();
                        chosenAxis = candidateWorldAxis;
                        chosenWitness = i;
                        chosenOffset = baseOffset + extraOffset;
                        chosenSwivel = swivel;
                        chosenGoal = goalWorld;
                        fullGoalWorking = solution.metrics.working();
                        rawGoal = solution;
                    }
                    if ((pose.shield || better) && exactCandidate && axisSatisfied && score < 20.f
                        && (pose.shield || style < 1.f))
                    {
                        suitableFound = true;
                        return true;
                    }
                    return false;
                };
                const auto coarse = [&] {
                    if (!pose.shield)
                    {
                        // Breadth before refinement: every blade direction and
                        // contact gets each already permitted stand-off with a
                        // neutral elbow pole. A short blade's low guard may need
                        // the far stand-off; refining only the first near goal
                        // previously exhausted the budget before reaching it.
                        for (unsigned i = 0; i < pose.witnesses.size(); ++i)
                            for (const auto& axis : axisCandidates)
                            {
                                const std::array<int, 2> signs
                                    = (hasRealStroke && axis.z() < 0.f) ? std::array<int, 2>{ -1, 1 }
                                                                        : std::array<int, 2>{ 1, -1 };
                                for (int sign : signs)
                                    for (float offset : { 0.f, 8.f, 16.f })
                                        if (tryCandidate(axis, sign, 0.f, i, offset, 0.f))
                                            return;
                            }
                        // Give near-hilt contacts real roll alternatives before
                        // refining only one orientation. Total search remains
                        // bounded by the same maxCandidates counter.
                        for (unsigned i = 0; i < std::min<unsigned>(2, pose.witnesses.size()); ++i)
                            for (const auto& axis : axisCandidates)
                            {
                                const std::array<int, 2> signs
                                    = (hasRealStroke && axis.z() < 0.f) ? std::array<int, 2>{ -1, 1 }
                                                                        : std::array<int, 2>{ 1, -1 };
                                for (int sign : signs)
                                    for (float roll : { -60.f, 60.f })
                                        for (float swivel : { 0.f, -60.f, 60.f })
                                            if (tryCandidate(axis, sign, roll, i, 0.f, swivel))
                                                return;
                            }
                        return;
                    }
                    for (const auto& axis : axisCandidates)
                        for (int sign : { 1, -1 })
                            for (unsigned i = 0; i < pose.witnesses.size(); ++i)
                                for (float offset : { 0.f, 8.f })
                                    for (float swivel : { 0.f, -30.f, 30.f })
                                        if (tryCandidate(axis, sign, 0.f, i, offset, swivel))
                                            return;
                };
                coarse();
                if (!suitableFound && rawGoal && audit.searchCandidates < searchLimit)
                {
                    const auto refineAxis = chosenAxis;
                    const unsigned anchorWitness = chosenWitness;
                    const float anchorOffset = chosenOffset - baseOffset;
                    std::vector<unsigned> order{ chosenWitness };
                    for (unsigned i = 0; i < pose.witnesses.size(); ++i)
                        if (i != chosenWitness)
                            order.push_back(i);
                    std::vector<float> offsets{ anchorOffset };
                    for (float offset : { 0.f, 8.f, 16.f })
                        if (std::none_of(offsets.begin(), offsets.end(),
                                [&](float existing) { return std::abs(existing - offset) < .001f; }))
                            offsets.push_back(offset);
                    const auto refine = [&] {
                        // Each roll, including zero, gets the selected contact
                        // and the full elbow circle before material neighbours.
                        for (float swivel :
                            { 0.f, -60.f, 60.f, -90.f, 90.f, -120.f, 120.f, 180.f, -20.f, 20.f, -40.f, 40.f })
                            for (float roll : { 0.f, -30.f, 30.f, -60.f, 60.f, -90.f, 90.f, 180.f })
                                if (tryCandidate(refineAxis, 1, roll, anchorWitness, anchorOffset, swivel))
                                    return;
                        for (float swivel :
                            { 0.f, -60.f, 60.f, -90.f, 90.f, -120.f, 120.f, 180.f, -20.f, 20.f, -40.f, 40.f })
                            for (unsigned i : order)
                                for (float offset : offsets)
                                {
                                    if (i == anchorWitness && std::abs(offset - anchorOffset) < .001f)
                                        continue;
                                    for (float roll : { 0.f, -30.f, 30.f, -60.f, 60.f, -90.f, 90.f, 180.f })
                                        if (tryCandidate(refineAxis, 1, roll, i, offset, swivel))
                                            return;
                                }
                    };
                    refine();
                }
            }
            if (!cached && !fullGoalWorking && pose.shield && weight > .0001f)
            {
                // Select a safe FULL guard goal before either entry/exit weighting
                // or final joint filtering. Working shield height is a requirement
                // of the raised stance, not of an idle shield at weight zero.
                auto centerActor = spine;
                centerActor.z() = std::max(rig.minimumShieldHeight + 4.f, spine.z() - 6.f);
                auto normalWorld = osg::Matrixf::transform3x3(rig.forwardActor, *actorWorld);
                normalWorld.normalize();
                const auto normal = normalToMetric(normalWorld);
                osg::Quat align;
                align.makeRotate(sourceAxis, normal);
                float safeBest = std::numeric_limits<float>::max();
                for (float advance : { 24.f, 32.f })
                    for (float roll : { 0.f, -30.f, 30.f })
                    {
                        const auto goalWorld = (centerActor + rig.forwardActor * advance) * *actorWorld;
                        const auto rotation
                            = osg::Matrixf::rotate(align) * osg::Matrixf::rotate(osg::DegreesToRadians(roll), normal);
                        const auto goal = canonicalHand
                            * osg::Matrixf::translate(-(pose.witnesses.front() * sourceItem)) * rotation
                            * osg::Matrixf::translate(goalWorld * worldToMetric);
                        for (float swivel : { 0.f, -20.f, 20.f, -40.f, 40.f })
                        {
                            ++audit.searchCandidates;
                            const auto safe = solveGuardJoint(rig, goal, swivel);
                            if (safe.metrics.working() && safe.metrics.score() < safeBest)
                            {
                                safeBest = safe.metrics.score();
                                fullGoalWorking = safeChoice = true;
                                witness = pose.witnesses.front();
                                chosenWitness = 0;
                                chosenTurn = turnToActor(rotation).getRotate();
                                chosenAxis = normalWorld;
                                chosenGoal = goalWorld;
                                chosenOffset = baseOffset;
                                chosenSwivel = swivel;
                                rawGoal = safe;
                            }
                        }
                    }
            }
            if (!cached && rawGoal)
            {
                pose.cacheValid = true;
                const auto goalItem = rig.itemToHand * rawGoal->world[2] * rig.metricToWorld;
                pose.cachedExact = rawGoal->metrics.working() && (witness * goalItem - chosenGoal).length() < 1.f
                    && (!pose.shield || worldAxis(goalItem) * -direction >= .7f);
                pose.cachedSafe = safeChoice;
                pose.cachedSource = rig.arm.source;
                pose.cachedMetricToActor = rig.metricToActor;
                pose.cachedGoal = chosenGoal * actorInverse;
                pose.cachedPoint = pose.localPoint;
                pose.cachedDirection = pose.localDirection;
                pose.cachedStroke = pose.localStroke;
                pose.cachedTurn = chosenTurn;
                pose.cachedOffset = chosenOffset;
                pose.cachedSwivel = chosenSwivel;
            }
            else if (!cached)
                pose.cacheValid = false;
            if (rawGoal)
            {
                const auto& metrics = rawGoal->metrics;
                audit.goalNatural = metrics.natural();
                audit.goalWorking = metrics.working();
                audit.goalFromSafe = safeChoice;
                audit.goalWrist = rawGoal->world[2].getTrans() * rig.metricToWorld;
                audit.goalContact = witness * rig.itemToHand * rawGoal->world[2] * rig.metricToWorld;
                audit.goalContactError = (audit.goalContact - (requested - direction * chosenOffset)).length();
                audit.goalTargetError = (audit.goalContact - chosenGoal).length();
                audit.goalReachClamp = metrics.reach;
                audit.goalWristSwingDegrees = metrics.wristSwing;
                audit.goalWristTwistDegrees = metrics.wristTwist;
                audit.goalPalmFlexDegrees = metrics.palmFlex;
                audit.goalPalmSideDegrees = metrics.palmSide;
                audit.goalForearmTwistDegrees = metrics.foreTwist;
                audit.goalUpperSwingDegrees = metrics.upperSwing;
                audit.goalUpperTwistDegrees = metrics.upperTwist;
                audit.goalSignedElbowFlexDegrees = metrics.signedElbowFlex;
                audit.goalElbowHingeErrorDegrees = metrics.elbowHingeError;
                audit.goalBodyClearance = metrics.clearance;
                audit.goalInwardError = metrics.inward;
                audit.goalStanceMargin = pose.shield ? metrics.stanceMargin : 0.f;
            }
            pose.choicePrepared = true;
            pose.selectedWitness = chosenWitness;
            pose.selectedAxis = chosenAxis;
            if (!pose.orientationPrepared)
            {
                pose.filteredTurn = chosenTurn;
                pose.filteredOffset = chosenOffset;
                pose.filteredSwivel = chosenSwivel;
                pose.filteredGoal = chosenGoal * actorInverse;
                pose.orientationPrepared = true;
            }
            else
            {
                const float response = 1.f - std::exp(-duration / (clashGuard ? .012f : pose.urgent ? .025f : .065f));
                osg::Quat filtered;
                filtered.slerp(response, pose.filteredTurn, chosenTurn);
                pose.filteredTurn = filtered;
                pose.filteredOffset += (chosenOffset - pose.filteredOffset) * response;
                pose.filteredSwivel += (chosenSwivel - pose.filteredSwivel) * response;
                pose.filteredGoal += (chosenGoal * actorInverse - pose.filteredGoal) * response;
            }
            if (!pose.witnessPrepared)
            {
                pose.filteredWitness = witness;
                pose.witnessPrepared = true;
            }
            else
                pose.filteredWitness += (witness - pose.filteredWitness)
                    * (1.f - std::exp(-duration / (clashGuard ? .012f : pose.urgent ? .025f : .055f)));
            if (const auto material = materialWitness(pose.triangles, pose.filteredWitness, pose.axis,
                    pose.minimumMaterialCoordinate, pose.maximumMaterialCoordinate))
                witness = *material;
            intercept = requested - direction * pose.filteredOffset;
            const auto sourceContact = witness * sourceItem;
            const auto goalMetric = pose.filteredGoal * *actorWorld * worldToMetric;
            auto fullTargetHand = canonicalHand * osg::Matrixf::translate(-sourceContact)
                * turnToMetric(pose.filteredTurn) * osg::Matrixf::translate(goalMetric);
            // Filtering the contact and the turn separately can lower a tall
            // shield below the waist as the pelvis rises. Constrain the full
            // goal in actor space before blending and solving the arm.
            if (pose.shield && audit.goalWorking)
            {
                const auto center = rig.itemCenter * rig.itemToHand * fullTargetHand * rig.metricToActor;
                if (center.z() < rig.minimumShieldHeight)
                {
                    const osg::Vec3f lift(0.f, 0.f, rig.minimumShieldHeight - center.z());
                    fullTargetHand.postMultTranslate(osg::Matrixf::transform3x3(lift, actorToMetric));
                }
            }
            const auto targetHand = [&](float amount) {
                osg::Quat turn;
                turn.slerp(weight * amount, rig.arm.world[2].getRotate(), fullTargetHand.getRotate());
                auto hand = osg::Matrixf::rotate(turn);
                const osg::Vec3f current = rig.arm.world[2].getTrans();
                const osg::Vec3f desired = fullTargetHand.getTrans();
                hand.setTrans(current + (desired - current) * (weight * amount));
                return hand;
            };
            handTargetWorld = targetHand(1.f).getTrans() * rig.metricToWorld;
            solved = solveTarget(targetHand(1.f), pose.filteredSwivel);
            if (!solved.metrics.natural())
            {
                audit.jointLimited = true;
                for (float amount : { .875f, .75f, .625f, .5f, .375f, .25f, .125f, 0.f })
                {
                    auto candidate = solveTarget(targetHand(amount), pose.filteredSwivel * amount);
                    if (candidate.metrics.natural() || amount == 0.f)
                    {
                        solved = candidate;
                        break;
                    }
                }
            }
            if (!solved.metrics.natural())
            {
                // The authored stance is preferable to manufacturing a broken
                // joint when all constrained goals are outside the feasible zone.
                audit.jointLimited = true;
                solved.local = rig.arm.source;
                solved.world = rig.arm.world;
                solved.metrics = rig.measure(solved.local, solved.world, 0.f);
            }
            // Work in the unscaled shoulder frame, leaving the resting
            // interception cached independently of this brief deflection.
            if (audit.impactWeight > 0.f && solved.metrics.natural())
            {
                const auto heldItem = rig.itemToHand * solved.world[2];
                const osg::Vec3f contact = witness * heldItem;
                auto incoming = osg::Matrixf::transform3x3(direction, worldToMetric);
                incoming.normalize();
                const auto fit = [&](const osg::Matrixf& delta, float fraction) {
                    const auto hand = solved.world[2] * delta;
                    // Reuse the parry's pronation along the blade arc. Picking
                    // a new split between wrist and forearm twist on each
                    // frame can spend the entire angular budget rolling the
                    // forearm just as a low guard turns into a counter.
                    ++audit.searchCandidates;
                    const auto candidate = pose.shield
                        ? solveGuardJoint(rig, hand, pose.filteredSwivel)
                        : solveGuardJoint(rig, hand, pose.filteredSwivel, solved.metrics.foreTwist);
                    if (!candidate.metrics.working() || candidate.metrics.reach >= .02f)
                        return false;
                    if (fraction > 0.f)
                    {
                        solved = candidate;
                        handTargetWorld = hand.getTrans() * rig.metricToWorld;
                        intercept += osg::Matrixf::transform3x3(
                            incoming * ((contact * delta - contact) * incoming), rig.metricToWorld);
                    }
                    return true;
                };
                if (pose.shield)
                {
                    const auto up = osg::Matrixf::transform3x3(osg::Z_AXIS, actorToMetricRotation);
                    auto hinge = up ^ incoming;
                    if (hinge.normalize() < .001f)
                        hinge = osg::Vec3f(1, 0, 0);
                    for (float scale : { 1.f, .5f, .25f })
                    {
                        const float amount = audit.impactWeight * scale * weight;
                        const auto recoil = osg::Matrixf::translate(-contact)
                            * osg::Matrixf::rotate(osg::DegreesToRadians(5.f * amount), hinge)
                            * osg::Matrixf::translate(contact + incoming * (4.5f * amount));
                        if (fit(recoil, 1.f))
                            break;
                    }
                }
                else
                    pose.impact.deflect(audit.impactWeight * weight, contact, solved.world[2].getTrans(),
                        osg::Matrixf::transform3x3(pose.axis, heldItem), incoming,
                        osg::Matrixf::transform3x3(pose.stroke, worldToMetric), 15.f, fit);
            }
            // Limit the actual published joints, rather than assuming independent
            // item-turn/material filters imply a continuous arm. Elbow flex and
            // pronation remain anatomical parameters during interpolation, so the
            // transition cannot turn the hinge into a free ball joint.
            GuardJointPose previous;
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                previous.local[joint] = pose.published ? osg::Matrixf::rotate(pose.publishedRotation[joint])
                                                       : rotationOnly(rig.arm.source[joint]);
                previous.local[joint].setTrans(rig.arm.source[joint].getTrans());
                previous.world[joint] = previous.local[joint] * (joint ? previous.world[joint - 1] : rig.arm.parent);
            }
            previous.metrics = rig.measure(previous.local, previous.world, 0.f);
            const float stepDuration = std::clamp(duration, 0.f, .05f);
            const std::array<float, 3> speed
                = clashGuard ? std::array<float, 3>{ 680.f, 940.f, 940.f }
                : pose.urgent ? std::array<float, 3>{ 420.f, 600.f, 600.f }
                              : std::array<float, 3>{ 240.f, 360.f, 360.f };
            const float handSpeed = clashGuard ? 940.f : pose.urgent ? 600.f : 360.f;
            const float handLinearSpeed = clashGuard ? 940.f : pose.urgent ? 600.f : 360.f;
            float fraction = 1.f;
            for (unsigned joint = 0; joint < 3; ++joint)
            {
                const float distance
                    = rotationDistanceDegrees(previous.local[joint].getRotate(), solved.local[joint].getRotate());
                if (distance > .001f)
                    fraction = std::min(fraction, speed[joint] * stepDuration / distance);
            }
            const float handDistance
                = rotationDistanceDegrees(previous.world[2].getRotate(), solved.world[2].getRotate());
            if (handDistance > .001f)
                fraction = std::min(fraction, handSpeed * stepDuration / handDistance);
            const float handLinearDistance
                = (solved.world[2].getTrans() - previous.world[2].getTrans()).length();
            if (handLinearDistance > .001f)
                fraction = std::min(fraction, handLinearSpeed * stepDuration / handLinearDistance);
            const auto desired = solved;
            bool accepted = false;
            for (unsigned attempt = 0; attempt < 12; ++attempt)
            {
                GuardJointPose candidate;
                osg::Quat upperRotation, handRotation;
                upperRotation.slerp(fraction, previous.local[0].getRotate(), desired.local[0].getRotate());
                handRotation.slerp(fraction, previous.local[2].getRotate(), desired.local[2].getRotate());
                candidate.local[0] = osg::Matrixf::rotate(upperRotation);
                candidate.local[0].setTrans(rig.arm.source[0].getTrans());
                candidate.world[0] = candidate.local[0] * rig.arm.parent;
                const float flex = osg::DegreesToRadians(previous.metrics.signedElbowFlex
                    + (desired.metrics.signedElbowFlex - previous.metrics.signedElbowFlex) * fraction);
                const float pronation = osg::DegreesToRadians(
                    previous.metrics.foreTwist + (desired.metrics.foreTwist - previous.metrics.foreTwist) * fraction);
                candidate.local[1] = rig.foreLocal(flex, pronation);
                candidate.world[1] = candidate.local[1] * candidate.world[0];
                candidate.local[2] = osg::Matrixf::rotate(handRotation);
                candidate.local[2].setTrans(rig.arm.source[2].getTrans());
                candidate.world[2] = candidate.local[2] * candidate.world[1];
                candidate.metrics = rig.measure(candidate.local, candidate.world, 0.f);
                bool withinSpeed
                    = rotationDistanceDegrees(previous.world[2].getRotate(), candidate.world[2].getRotate())
                        <= handSpeed * stepDuration + .01f
                    && (candidate.world[2].getTrans() - previous.world[2].getTrans()).length()
                        <= handLinearSpeed * stepDuration + .05f;
                for (unsigned joint = 0; joint < 3; ++joint)
                    withinSpeed = withinSpeed
                        && rotationDistanceDegrees(
                               previous.local[joint].getRotate(), candidate.local[joint].getRotate())
                            <= speed[joint] * stepDuration + .01f;
                const bool recovering = !previous.metrics.natural() && candidate.metrics.improves(previous.metrics);
                if ((candidate.metrics.natural() || recovering) && withinSpeed)
                {
                    solved = candidate;
                    accepted = true;
                    audit.recovering = recovering && !candidate.metrics.natural();
                    break;
                }
                fraction *= .5f;
            }
            if (!accepted)
            {
                if (!previous.metrics.natural())
                {
                    // Do not turn a transient or externally invalidated pose
                    // into an immortal owned guard. Native animation retains
                    // ownership until a valid entry exists again.
                    pose.published = pose.cacheValid = false;
                    pose.weight = 0.f;
                    pose.prepared = pose.orientationPrepared = pose.witnessPrepared = pose.choicePrepared = false;
                    return;
                }
                // A valid previous published pose is safer than teleporting to a
                // different endpoint when the path between the two is obstructed.
                solved = previous;
                audit.jointLimited = true;
            }
            audit.pathAccepted = accepted;
            audit.pathFraction = accepted ? fraction : 0.f;
        }
        audit.materialPoint = witness;
        audit.requestedAxis = chosenAxis;
        audit.requestedTarget = requested;
        audit.interceptPoint = intercept;
        audit.sourceContact = witness * *itemWorld;
        audit.handTarget = handTargetWorld;
        const auto sourceHandWorldD = nodeWorldD(arm.bones[2]);
        osg::Matrixd invSourceHandD;
        osg::Matrixf sourceGrip;
        if (sourceHandWorldD && invSourceHandD.invert(*sourceHandWorldD))
            sourceGrip = osg::Matrixf(*itemWorldD * invSourceHandD);
        else if (invSourceHandD.invert(osg::Matrixd(arm.world[2])))
            sourceGrip = osg::Matrixf(*itemWorldD * invSourceHandD);
        for (unsigned joint = 0; joint < arm.bones.size(); ++joint)
        {
            auto* bone = arm.bones[joint];
            if (pose.enabled || pose.releasing)
            {
                pose.source.emplace_back(bone, arm.source[joint]);
                bone->setMatrix(solved.local[joint]);
            }
        }
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        refreshBoundsAfterPose(mObjectRoot.get(), visitor);

        const auto actualItemD = nodeWorldD(item);
        const auto actualShoulderD = nodeWorldD(arm.bones[0]);
        const auto actualElbowD = nodeWorldD(arm.bones[1]);
        const auto actualHandD = nodeWorldD(arm.bones[2]);
        if (!actualItemD || !actualShoulderD || !actualElbowD || !actualHandD)
            return;
        const osg::Matrixf actualItemVal(*actualItemD);
        const osg::Matrixf actualShoulderVal(*actualShoulderD);
        const osg::Matrixf actualElbowVal(*actualElbowD);
        const osg::Matrixf actualHandVal(*actualHandD);
        pose.meshItemWorld = actualItemVal;
        pose.meshItemWorldD = *actualItemD;
        pose.meshFrame = audit.frame;
        pose.meshSnapshotValid = true;
        const osg::Matrixd renderActorD = nodeWorldD(mPtr.getRefData().getBaseNode()).value_or(*actorWorldD);
        const osg::Matrixf renderActor(renderActorD);
        osg::Matrixd invRenderActorD;
        if (invRenderActorD.invert(renderActorD))
        {
            pose.meshItemActor = osg::Matrixf(*actualItemD * invRenderActorD);
            pose.meshActorValid = true;
        }
        audit.renderActorOrigin = renderActor.getTrans();
        audit.renderActorRight = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), renderActor);
        audit.renderActorForward = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), renderActor);
        audit.renderActorUp = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), renderActor);
        audit.active = pose.enabled || pose.releasing;
        audit.itemAxis = worldAxis(actualItemVal);
        audit.itemContact = witness * actualItemVal;
        audit.shoulder = actualShoulderVal.getTrans();
        audit.elbow = actualElbowVal.getTrans();
        audit.wrist = actualHandVal.getTrans();
        audit.finalUpperLength = (audit.elbow - audit.shoulder).length();
        audit.finalForeLength = (audit.wrist - audit.elbow).length();
        audit.shoulderError = (audit.shoulder - shoulder).length();
        osg::Matrixd invActualHandD;
        if (invActualHandD.invert(*actualHandD))
            audit.gripError = matrixError(sourceGrip, osg::Matrixf(*actualItemD * invActualHandD));
        else
            audit.gripError = 0.f;
        audit.reachClamp = (audit.wrist - audit.handTarget).length();
        audit.contactError = (audit.itemContact - intercept).length();
        audit.skeletonShoulder = osg::Vec3f(actualShoulderD->getTrans() * actorInverseD);
        audit.skeletonElbow = osg::Vec3f(actualElbowD->getTrans() * actorInverseD);
        audit.skeletonWrist = osg::Vec3f(actualHandD->getTrans() * actorInverseD);
        audit.finalUpperLengthUnscaled = (audit.skeletonElbow - audit.skeletonShoulder).length();
        audit.finalForeLengthUnscaled = (audit.skeletonWrist - audit.skeletonElbow).length();
        std::array<osg::Matrixf, 3> actualLocal;
        for (unsigned joint = 0; joint < arm.bones.size(); ++joint)
        {
            actualLocal[joint] = arm.bones[joint]->getMatrix();
            pose.publishedRotation[joint] = actualLocal[joint].getRotate();
            pose.publishedDelta[joint]
                = (osg::Matrixf::inverse(rotationOnly(arm.source[joint])) * rotationOnly(actualLocal[joint]))
                      .getRotate();
            audit.overlayCorrectionDegrees = std::max(
                audit.overlayCorrectionDegrees, rotationDistanceDegrees(osg::Quat(), pose.publishedDelta[joint]));
            audit.maxLocalTranslationError = std::max(audit.maxLocalTranslationError,
                osg::Vec3f(actualLocal[joint].getTrans() - arm.source[joint].getTrans()).length());
        }
        pose.published = audit.active;
        audit.upperLocalOrthoError = orthogonalityError(actualLocal[0]);
        audit.foreLocalOrthoError = orthogonalityError(actualLocal[1]);
        audit.handLocalOrthoError = orthogonalityError(actualLocal[2]);
        audit.maxLocalOrthoError
            = std::max({ audit.upperLocalOrthoError, audit.foreLocalOrthoError, audit.handLocalOrthoError });
        const std::array<osg::Matrixf, 3> actualMetric{ osg::Matrixf(*actualShoulderD * worldToMetricD),
            osg::Matrixf(*actualElbowD * worldToMetricD), osg::Matrixf(*actualHandD * worldToMetricD) };
        const auto joints = rig.measure(actualLocal, actualMetric,
            osg::Vec3f(actualMetric[2].getTrans() - handTargetWorld * worldToMetric).length());
        audit.wristSwingDegrees = joints.wristSwing;
        audit.wristTwistDegrees = joints.wristTwist;
        audit.palmFlexDegrees = joints.palmFlex;
        audit.palmSideDegrees = joints.palmSide;
        audit.forearmTwistDegrees = joints.foreTwist;
        audit.totalPronationDegrees = joints.foreTwist + joints.wristTwist;
        audit.upperSwingDegrees = joints.upperSwing;
        audit.upperTwistDegrees = joints.upperTwist;
        audit.signedElbowFlexDegrees = joints.signedElbowFlex;
        audit.elbowHingeErrorDegrees = joints.elbowHingeError;
        audit.elbowFlexDegrees = joints.elbowFlex;
        audit.bodyClearance = joints.clearance;
        audit.palmForward = joints.palmForward;
        audit.palmLateral = joints.palmLateral;
        audit.palmNormal = joints.palmNormal;
        audit.shieldCenter = joints.shieldCenter * *actorWorld;
        audit.shieldCenterAbovePelvis = joints.shieldHeight;
        audit.shieldForwardDistance = joints.shieldForward;
        audit.shieldTiltDegrees = joints.shieldTilt;
        audit.guardPelvis = pelvis * *actorWorld;
        audit.guardTorso = spine * *actorWorld;
        pose.auditShieldExtremaDirty = pose.shield;
        if (pose.shield)
        {
            pose.auditActorInverseD = actorInverseD;
            pose.auditSpine = spine;
            pose.auditForwardActor = rig.forwardActor;
        }
        audit.jointLimited = audit.jointLimited || (pose.enabled && !joints.natural());
        audit.clamped = audit.reachClamp > .1f || audit.jointLimited || (weight > .99f && joints.stanceMargin < 0.f);
        audit.fitted = weight > .99f && audit.contactError < 1.f && audit.shoulderError < .01f && audit.gripError < .01f
            && !audit.jointLimited && joints.working() && audit.maxLocalOrthoError < .001f;
    }
}
