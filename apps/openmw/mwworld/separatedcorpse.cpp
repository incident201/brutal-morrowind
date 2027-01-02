#include "separatedcorpse.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/saverecovery.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwmechanics/creaturestats.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "../mwrender/actoranimation.hpp"
#include "../mwrender/cutlayout.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/vismask.hpp"

#include "cellstore.hpp"
#include "class.hpp"
#include "worldimp.hpp"

namespace MWWorld
{
    namespace
    {
        constexpr unsigned head = MWPhysics::Ragdoll::HeadFragment;
        using MWRender::CutLayout;
        constexpr unsigned limbBits = CutLayout::Limbs;
        static_assert(head == CutLayout::Head);

        bool isAssemblyPose(std::string_view pose)
        {
            return pose.starts_with("RGB1") || pose.starts_with("RGB2") || pose.starts_with("RGB3");
        }

        unsigned maskOf(std::string_view layout)
        {
            return layout.size() < 5 ? 0u : static_cast<unsigned char>(layout[4]);
        }

        bool validPose(const std::array<float, 7>& pose)
        {
            const float norm = pose[3] * pose[3] + pose[4] * pose[4] + pose[5] * pose[5] + pose[6] * pose[6];
            return std::abs(norm - 1.f) <= .001f
                && std::all_of(pose.begin(), pose.begin() + 3, [](float p) { return std::abs(p) < 1.e8f; });
        }

        bool validMotion(const std::array<float, 6>& motion)
        {
            return std::all_of(motion.begin(), motion.end(), [](float v) { return std::abs(v) < 1.e8f; });
        }

        bool validSnapshot(const SeparatedCorpse& record, ESM::FormId id)
        {
            const auto cut = record.limbs | (record.headCut.empty() ? 0u : head)
                | (maskOf(record.layout) & CutLayout::Waist);
            return id.isSet() && !record.ownerCell.empty() && !(record.limbs & ~limbBits)
                && record.assemblyPose.size() >= 36 && record.assemblyPose.size() <= MWPhysics::Ragdoll::MaxPoseBytes
                && isAssemblyPose(record.assemblyPose)
                && (record.headCut.empty() || (record.headCut.size() == 68 && record.headCut.starts_with("HCP1")))
                && (record.layout.empty() || CutLayout::decode(record.layout, cut))
                && !record.bodies.empty() && record.bodies.size() <= 64 && !record.destinations.empty()
                && std::all_of(record.bodies.begin(), record.bodies.end(), [](const auto& b) { return validPose(b.pose); })
                && std::all_of(record.destinations.begin(), record.destinations.end(), [&](const auto& entry) {
                    const auto& [bit, cell] = entry;
                    return (bit & cut) && !(bit & (bit - 1)) && !cell.empty() && cell != record.ownerCell;
                });
        }

        bool isCorpse(const Ptr& owner)
        {
            return !owner.isEmpty() && owner.isInCell() && owner.getClass().isActor() && !owner.mRef->isDeleted()
                && owner.getClass().getCreatureStats(owner).isDead();
        }

        // Both existing pose formats contain binary zeros.
        std::string readPose(ESM::ESMReader& reader, ESM::NAME tag, std::size_t limit)
        {
            reader.getSubNameIs(tag);
            reader.getSubHeader();
            if (reader.getSubSize() > limit)
                reader.fail("Oversized separated corpse pose");
            std::string data(reader.getSubSize(), '\0');
            reader.getExact(data.data(), data.size());
            return data;
        }
    }

    std::string SeparatedCorpse::encodeLocal() const
    {
        if (!CutLayout::decode(layout, maskOf(layout)) || !isAssemblyPose(assemblyPose)
            || assemblyPose.size() + localPose.size() + layout.size() + 6 > MWPhysics::Ragdoll::MaxPoseBytes
            || !localPose.starts_with("FSP1") || localPose.size() > 2048)
            return {};
        std::string bytes("CUT1");
        bytes.push_back(static_cast<char>(assemblyPose.size() & 255));
        bytes.push_back(static_cast<char>(assemblyPose.size() >> 8));
        bytes += layout;
        bytes += assemblyPose;
        bytes += localPose;
        return bytes;
    }

    std::optional<SeparatedCorpse> SeparatedCorpse::decodeLocal(std::string_view bytes)
    {
        if (!bytes.starts_with("CUT1") || bytes.size() < 11 || bytes.size() > MWPhysics::Ragdoll::MaxPoseBytes)
            return {};
        const unsigned assemblySize = static_cast<unsigned char>(bytes[4])
            | (static_cast<unsigned char>(bytes[5]) << 8);
        bytes.remove_prefix(6);
        const unsigned mask = maskOf(bytes);
        const std::size_t layoutSize = CutLayout::byteSize(mask);
        if (assemblySize < 36 || bytes.size() < layoutSize + assemblySize + 40
            || bytes.size() > layoutSize + assemblySize + 2048 || !CutLayout::decode(bytes.substr(0, layoutSize), mask))
            return {};
        SeparatedCorpse result;
        result.limbs = mask & limbBits;
        result.layout = bytes.substr(0, layoutSize);
        bytes.remove_prefix(layoutSize);
        result.assemblyPose = bytes.substr(0, assemblySize);
        result.localPose = bytes.substr(assemblySize);
        if (!isAssemblyPose(result.assemblyPose) || !result.localPose.starts_with("FSP1"))
            return {};
        return result;
    }

    std::string World::getNpcCutState(const Ptr& ptr) const
    {
        if (!isCorpse(ptr) || mSeparatedCorpses.contains(ptr.getCellRef().getRefNum()))
            return {};
        const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation)
            return {};
        SeparatedCorpse record;
        record.layout = animation->getCutLayout();
        if (record.layout.empty())
            return {};
        std::tie(record.assemblyPose, record.localPose) = mPhysics->getNpcCutPoses(ptr);
        return record.encodeLocal();
    }

    bool World::restoreNpcCutState(const Ptr& ptr, std::string_view bytes)
    {
        if (!isCorpse(ptr) || ptr == getPlayerPtr() || !Settings::game().mBrutalDismemberment
            || mSeparatedCorpses.contains(ptr.getCellRef().getRefNum()) || mPhysics->hasRagdoll(ptr)
            || ptr.getRefData().mBrutalCorpsePositionRepaired || !canStartNpcRagdoll(ptr))
            return false;
        const auto record = SeparatedCorpse::decodeLocal(bytes);
        if (record && restoreSeparatedCorpse(ptr, *record))
            return true;
        ESM::SaveRecovery::discard("Rejected local cut snapshot, retrying from the dead actor");
        return false;
    }

    bool World::captureSeparatedCorpse(const Ptr& owner, SeparatedCorpse& record) const
    {
        if (!isCorpse(owner))
            return false;
        const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(owner));
        if (!animation || !Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment
            || !mPhysics->captureSeparatedPose(owner, record, animation->getHeadCutPoseData()))
            return false;
        record.layout = animation->getCutLayout();
        record.ownerCell = owner.getCell()->getCell()->getId();
        std::erase_if(record.destinations, [&](const auto& entry) { return entry.second == record.ownerCell; });
        return true;
    }

    bool World::restoreSeparatedCorpse(const Ptr& owner, const SeparatedCorpse& record)
    {
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(owner));
        if (!animation)
            return false;
        const unsigned mask = maskOf(record.layout);
        if (mask)
        {
            const auto caps = MWPhysics::classifyDismemberment(owner, animation, MWPhysics::CutUse::Rebuild);
            if (mask & ~caps.mask())
                return false;
        }
        if (!startNpcRagdollImpl(owner, {}, std::nullopt, record.assemblyPose, true, false, 0, true))
            return false;
        if (mask)
        {
            // No intermediate pose or simulation tick may separate the skin
            // while its other joint boundaries are still being built.
            if (animation->restoreCutLayout(mask, record.layout)
                && (!(mask & head) || mPhysics->detachNpcRagdollHead(owner, {}, {}))
                && (!(mask & CutLayout::Waist) || mPhysics->detachNpcRagdollTorso(owner, {}, {}))
                && (!record.limbs || mPhysics->detachNpcRagdollLimbs(owner, record.limbs, {}, {}, {}))
                && (record.localPose.empty() ? mPhysics->restoreSeparatedPose(owner, record)
                                             : mPhysics->restoreNpcCutPose(owner, record.localPose)))
                return true;
            animation->clearCuts();
            mPhysics->stopNpcRagdoll(owner);
            return false;
        }
        // Recreate surfaces while the anatomy is connected. Apply the
        // physical pose only after removing the corresponding joints.
        if ((record.headCut.empty()
                || (animation->restoreHeadCutPoseData(record.headCut)
                    && startNpcDecapitation(owner, {}, {}, CutSource::Restore)))
            && (!record.limbs || startNpcLimbSevering(owner, record.limbs, {}, {}, {}, CutSource::Restore))
            && mPhysics->restoreSeparatedPose(owner, record))
            return true;
        animation->clearCuts();
        mPhysics->stopNpcRagdoll(owner);
        return false;
    }

    void World::removeFragmentDisplay(const Ptr& owner, SeparatedCorpse& record)
    {
        if (!record.displayOnly || owner.isEmpty())
            return;
        if (mPhysics->getHeldObject() == owner)
            clearHeldVisual();
        mPhysics->stopNpcRagdoll(owner);
        mRendering->removeObject(owner);
        record.displayOnly = false;
    }

    void World::setFragmentCell(const Ptr& owner, unsigned bit, ESM::RefId cell)
    {
        if (owner.isEmpty() || !owner.isInCell() || !(bit & MWRender::CutLayout::All))
            return;
        const auto id = owner.getCellRef().getRefNum();
        const auto source = owner.getCell()->getCell()->getId();
        auto it = mSeparatedCorpses.find(id);
        if (it == mSeparatedCorpses.end())
        {
            if (source == cell)
                return;
            SeparatedCorpse entry;
            if (!captureSeparatedCorpse(owner, entry))
                return;
            it = mSeparatedCorpses.emplace(id, std::move(entry)).first;
        }
        auto& record = it->second;
        const auto dest = record.destinations.find(bit);
        if (record.ownerCell == source && (dest == record.destinations.end() ? source : dest->second) == cell)
            return;

        // A grid crossing leaves the Jolt bodies in place until the
        // corresponding cells actually stream out.
        record.ownerCell = source;
        if (cell == source)
            record.destinations.erase(bit);
        else
            record.destinations[bit] = cell;
        if (record.destinations.empty())
            mSeparatedCorpses.erase(it);
        mFragmentCellsChanged = true;
    }

    void World::updateExteriorFragments()
    {
        const auto player = getPlayerPtr();
        if (!player.isInCell() || !player.getCell()->isExterior())
            return;
        const auto* cell = player.getCell()->getCell();
        const auto space = cell->getWorldSpace();
        const auto held = mPhysics->getHeldFragment();
        mPhysics->forEachResidentFragment([&](const Ptr& owner, unsigned bit, const osg::Vec3f& p) {
            // While held, follow the player even when the grip reaches
            // across a grid line. After release follow the physical root.
            if (bit == held && owner == mPhysics->getHeldObject())
                return setFragmentCell(owner, bit, cell->getId());
            const auto location = ESM::positionToExteriorCellLocation(p.x(), p.y(), space);
            if (space == ESM::Cell::sDefaultWorldspaceId)
                setFragmentCell(owner, bit, ESM::RefId::esm3ExteriorCell(location.mX, location.mY));
            else if (const CellStore* ext = mWorldModel.findExterior(location))
                setFragmentCell(owner, bit, ext->getCell()->getId());
        });
    }

    void World::changingFragmentCell(CellStore& cell, bool loading)
    {
        mAttachedShieldProjectilesDirty = true;
        if (mSeparatedCorpses.empty())
            return;
        mFragmentCellsChanged = true;
        const auto cellId = cell.getCell()->getId();
        for (auto& [id, record] : mSeparatedCorpses)
        {
            const bool ownerCell = cellId == record.ownerCell;
            if (loading ? (!ownerCell || !record.displayOnly)
                        : (!ownerCell
                              && std::none_of(record.destinations.begin(), record.destinations.end(),
                                  [&](const auto& entry) { return entry.second == cellId; })))
                continue;
            const auto owner = mWorldModel.getPtr(id);
            captureSeparatedCorpse(owner, record);
            if (ownerCell && !owner.isEmpty() && mPhysics->getHeldObject() == owner)
            {
                // A grid shift can unload the original torso while the
                // player is still walking with a detached part in hand.
                record.resumeGrip = mPhysics->getHeldFragment();
                clearHeldVisual();
                mPhysics->clearHeldObject();
            }
            if (loading)
                removeFragmentDisplay(owner, record);
        }
    }

    void World::updateSeparatedCorpses()
    {
        if (mSeparatedCorpses.empty())
            return;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment)
        {
            for (auto& [id, record] : mSeparatedCorpses)
                if (record.displayOnly)
                    removeFragmentDisplay(mWorldModel.getPtr(id), record);
            mFragmentCellsChanged = true;
            return;
        }
        const auto activeCell = [&](ESM::RefId cellId) {
            for (auto* cell : mWorldScene->getActiveCells())
                if (cell->getCell()->getId() == cellId)
                    return true;
            return false;
        };
        for (auto it = mSeparatedCorpses.begin(); it != mSeparatedCorpses.end();)
        {
            const auto id = it->first;
            auto& record = it->second;
            if (!mFragmentCellsChanged && !record.displayOnly)
            {
                ++it;
                continue;
            }
            auto owner = mWorldModel.getPtr(id);
            if (!owner.isEmpty() && owner.getClass().isActor() && !owner.mRef->isDeleted()
                && !owner.getClass().getCreatureStats(owner).isDead())
            {
                removeFragmentDisplay(owner, record);
                it = mSeparatedCorpses.erase(it);
                mFragmentCellsChanged = true;
                continue;
            }
            if (mFragmentCellsChanged)
            {
                const bool present = activeCell(record.ownerCell);
                unsigned absent = present ? 0u : CutLayout::All;
                for (const auto& [fragment, cell] : record.destinations)
                {
                    if (activeCell(cell))
                        absent &= ~fragment;
                    else
                        absent |= fragment;
                }
                if (!present && absent == CutLayout::All)
                {
                    removeFragmentDisplay(owner, record);
                    ++it;
                    continue;
                }

                // Loading references does not activate a cell. Keep even
                // the rendering node's user data on the canonical owner, so
                // picks, scripts and inventory operations agree on identity.
                if (owner.isEmpty())
                {
                    mWorldModel.findCell(record.ownerCell);
                    owner = mWorldModel.getPtr(id);
                }
                if (!owner.isEmpty() && owner.getClass().isActor() && !owner.mRef->isDeleted()
                    && !owner.getClass().getCreatureStats(owner).isDead())
                {
                    removeFragmentDisplay(owner, record);
                    it = mSeparatedCorpses.erase(it);
                    mFragmentCellsChanged = true;
                    continue;
                }
                if (!isCorpse(owner) || !owner.getRefData().isEnabled())
                {
                    removeFragmentDisplay(owner, record);
                    ++it;
                    continue;
                }
                if (!present && !record.displayOnly)
                {
                    owner.getClass().insertObjectRendering(
                        owner, owner.getClass().getCorrectedModel(owner), *mRendering);
                    if (owner.getRefData().getBaseNode())
                    {
                        const auto yaw = owner.getRefData().getPosition().rot[2];
                        mRendering->rotateObject(owner, osg::Quat(yaw, osg::Vec3f(0, 0, -1)));
                        record.displayOnly = true;
                    }
                }
                const bool rebuilding = !mPhysics->hasRagdoll(owner);
                if (rebuilding)
                {
                    if (!canStartNpcRagdoll(owner))
                    {
                        // Defer while the model is unavailable. A missing rig is not evidence of bad data.
                        removeFragmentDisplay(owner, record);
                        ++it;
                        continue;
                    }
                    bool restored = false;
                    try
                    {
                        restored = restoreSeparatedCorpse(owner, record);
                    }
                    catch (const std::runtime_error& error)
                    {
                        Log(Debug::Warning) << "Could not restore separated corpse " << id << ": " << error.what();
                    }
                    if (!restored)
                    {
                        ESM::SaveRecovery::discard("Rejected separated pose, keeping the original dead actor");
                        if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(owner)))
                            animation->clearCuts();
                        mPhysics->stopNpcRagdoll(owner);
                        removeFragmentDisplay(owner, record);
                        it = mSeparatedCorpses.erase(it);
                        if (present)
                            startNpcRagdollImpl(owner, {}, std::nullopt, {}, true, true, 0);
                        continue;
                    }
                }
                mPhysics->setResidentFragments(owner, present, absent, record, rebuilding);
                if (const auto bit = std::exchange(record.resumeGrip, 0u))
                {
                    if (!mPhysics->holdObject(owner, getPlayerPtr(), nullptr, bit))
                        Log(Debug::Warning) << "Could not resume grip on streamed fragment " << id;
                }
                if (record.eraseOnRestore && record.destinations.empty())
                {
                    it = mSeparatedCorpses.erase(it);
                    continue;
                }
            }

            // The usual Actor controller handles visibility in the owner's
            // cell. Elsewhere only the loaded parts of the rig are visible.
            if (record.displayOnly && !owner.isEmpty())
            {
                if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(owner)))
                {
                    const auto player = getPlayerPtr().getRefData().getPosition().asVec3();
                    auto visibility = mPhysics->getDetachedFragmentDistances(owner, player);
                    bool visible = false;
                    for (auto& part : visibility)
                    {
                        part.value = actorFade(part.value, Settings::game().mActorsProcessingRange);
                        visible |= part.value > 0.f;
                    }
                    if (auto* baseNode = owner.getRefData().getBaseNode())
                        baseNode->setNodeMask(visible ? MWRender::Mask_Actor : 0u);
                    animation->setDetachedVisibility(0.f, visibility);
                }
            }
            ++it;
        }
        mFragmentCellsChanged = false;
    }

    void World::writeSeparatedCorpses(ESM::ESMWriter& writer) const
    {
        for (const auto& [id, previous] : mSeparatedCorpses)
        {
            const auto owner = mWorldModel.getPtr(id);
            if (!owner.isEmpty() && !isCorpse(owner))
                continue;
            auto record = previous;
            std::erase_if(record.destinations, [](const auto& entry) {
                return !(entry.first & MWRender::CutLayout::All);
            });
            captureSeparatedCorpse(owner, record);
            std::erase_if(record.destinations, [&](const auto& entry) { return entry.second == record.ownerCell; });
            if (record.destinations.empty())
                continue;
            if (!validSnapshot(record, id))
            {
                ESM::SaveRecovery::discard("Invalid separated corpse snapshot on save");
                continue;
            }
            record.save(writer, id);
        }
    }

    void SeparatedCorpse::save(ESM::ESMWriter& writer, ESM::FormId id) const
    {
        writer.startRecord(SeparatedCorpse::sRecord);
        writer.writeFormId(id, true);
        writer.writeHNRefId("CELL", ownerCell);
        writer.writeHNT("MASK", limbs);
        writer.writeHNT("RIGP", assemblyPose.at(0), assemblyPose.size());
        if (!headCut.empty())
            writer.writeHNT("HEAD", headCut.front(), headCut.size());
        if (!layout.empty())
            writer.writeHNT("CPLN", layout.front(), layout.size());
        for (const auto& [bit, destination] : destinations)
        {
            writer.writeHNT("FRAG", bit);
            writer.writeHNRefId("DEST", destination);
        }
        for (const auto& body : bodies)
        {
            writer.writeHNT("BODY", body.pose);
            if (body.motion && validMotion(*body.motion))
                writer.writeHNT("MOTN", *body.motion);
            else if (body.motion)
                ESM::SaveRecovery::discard("Invalid separated body velocity on save");
        }
        writer.endRecord(sRecord);
    }

    std::optional<ESM::FormId> SeparatedCorpse::load(ESM::ESMReader& reader)
    {
        auto id = reader.getFormId(true);
        if (!reader.applyContentFileMapping(id))
        {
            reader.skipRecord();
            return std::nullopt;
        }
        ownerCell = reader.getHNRefId("CELL");
        reader.getHNT(limbs, "MASK");
        assemblyPose = readPose(reader, "RIGP", MWPhysics::Ragdoll::MaxPoseBytes);
        if (reader.peekNextSub("HEAD"))
            headCut = readPose(reader, "HEAD", 68);
        if (!id.isSet() || ownerCell.empty() || (limbs & ~limbBits) || assemblyPose.size() < 36
            || !isAssemblyPose(assemblyPose)
            || (!headCut.empty() && (headCut.size() != 68 || !headCut.starts_with("HCP1"))))
            reader.fail("Invalid separated corpse record");
        auto cut = limbs | (headCut.empty() ? 0u : head);
        if (reader.peekNextSub("CPLN"))
        {
            layout = readPose(reader, "CPLN", CutLayout::MaxBytes);
            cut |= maskOf(layout) & CutLayout::Waist;
            if (!CutLayout::decode(layout, cut))
                reader.fail("Invalid separated cut geometry");
        }
        unsigned bit = 0;
        while (reader.getHNOT("FRAG", bit))
        {
            auto cell = reader.getHNRefId("DEST");
            if (!(bit & cut) || (bit & (bit - 1)) || cell.empty() || cell == ownerCell
                || !destinations.emplace(bit, cell).second)
                reader.fail("Invalid separated fragment location");
        }
        std::array<float, 7> pose;
        while (reader.getHNOT("BODY", pose))
        {
            if (bodies.size() >= 64 || !validPose(pose))
                reader.fail("Invalid separated body pose");
            Body& body = bodies.emplace_back();
            body.pose = pose;
            std::array<float, 6> motion;
            if (reader.getHNOT("MOTN", motion))
            {
                if (validMotion(motion))
                    body.motion = motion;
                else
                    ESM::SaveRecovery::discard("Invalid separated body velocity");
            }
        }
        if (bodies.empty() || destinations.empty() || reader.hasMoreSubs())
            reader.fail("Incomplete separated corpse data");
        return id;
    }

    void World::readSeparatedCorpse(ESM::ESMReader& reader)
    {
        SeparatedCorpse record;
        std::optional<ESM::FormId> id;
        if (!ESM::SaveRecovery::readTransient(reader, [&] { id = record.load(reader); }) || !id)
            return;
        if (!mSeparatedCorpses.emplace(*id, std::move(record)).second)
            ESM::SaveRecovery::discard("Duplicate separated corpse data, keeping the first valid snapshot");
        mFragmentCellsChanged = true;
    }
}
