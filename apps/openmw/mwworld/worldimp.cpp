#include "worldimp.hpp"

#include <charconv>
#include <array>
#include <cstdlib>
#include <iomanip>
#include <locale>
#include <sstream>
#include <vector>

#include <osg/Group>
#include <osg/MatrixTransform>

#include <MyGUI_TextIterator.h>

#include <Jolt/Jolt.h>
#include <Jolt/Geometry/RayAABox.h>

#include <components/debug/debuglog.hpp>
#include <components/esm3/releasedequipmentstate.hpp>

#include <components/esm3/cellref.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/loadclas.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/esm3/loadench.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadlevlist.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadregn.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm4/loadcell.hpp>
#include <components/esm4/loaddoor.hpp>
#include <components/esm4/loadstat.hpp>
#include <components/esm4/loadwrld.hpp>

#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/pathhelpers.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>

#include <components/files/collections.hpp>

#include <components/resource/physicsshape.hpp>
#include <components/resource/resourcesystem.hpp>

#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/workqueue.hpp>

#include <components/detournavigator/agentbounds.hpp>
#include <components/detournavigator/debug.hpp>
#include <components/detournavigator/navigator.hpp>
#include <components/detournavigator/settings.hpp>
#include <components/detournavigator/stats.hpp>
#include <components/detournavigator/updateguard.hpp>

#include <components/files/conversion.hpp>
#include <components/loadinglistener/loadinglistener.hpp>

#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/scriptmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"

#include "actiontake.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/aiavoiddoor.hpp" //Used to tell actors to avoid doors
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/levelledlist.hpp"
#include "../mwmechanics/npcstats.hpp"
#include "../mwmechanics/spellcasting.hpp"
#include "../mwmechanics/spellutil.hpp"
#include "../mwmechanics/summoning.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "../mwrender/animation.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/postprocessor.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/sky.hpp"
#include "../mwrender/vismask.hpp"
#include "../mwrender/weaponsweepdebug.hpp"

#include "../mwscript/globalscripts.hpp"

#include "../mwclass/door.hpp"

#include "../mwphysics/actor.hpp"
#include "../mwphysics/joltlayers.hpp"
#include "../mwphysics/object.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/projectile.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/ragdoll.hpp"

#include "../mwsound/constants.hpp"

#include "actionteleport.hpp"
#include "cellstore.hpp"
#include "sceneryplacement.hpp"
#include "../mwphysics/scenery.hpp"
#include "../mwrender/sackskin.hpp"
#include "containerstore.hpp"
#include "datetimemanager.hpp"
#include "inventorystore.hpp"
#include "manualref.hpp"
#include "player.hpp"
#include "projectilemanager.hpp"
#include "surfacematerial.hpp"
#include "weather.hpp"

#include "contentloader.hpp"
#include "esmloader.hpp"

namespace MWWorld
{
    namespace
    {
        osg::Matrixf shieldTransform(float scale, const osg::Quat& rotation, const osg::Vec3f& position)
        {
            return osg::Matrixf::scale(scale, scale, scale) * osg::Matrixf::rotate(rotation)
                * osg::Matrixf::translate(position);
        }

        ESM::Position embeddedProjectilePose(const osg::Matrixf& transform)
        {
            ESM::Position pose;
            const osg::Vec3f origin = transform.getTrans();
            const auto angles = Misc::toEulerAnglesZYX(transform.getRotate());
            for (int axis = 0; axis < 3; ++axis)
            {
                pose.pos[axis] = origin[axis];
                pose.rot[axis] = angles[axis];
            }
            return pose;
        }

        std::vector<std::pair<GlobalVariableName, ESM::Variant>> generateDefaultGlobals()
        {
            return {
                // vanilla Morrowind does not define dayspassed.
                { Globals::sDaysPassed, ESM::Variant(1) }, // but the addons start counting at 1 :(
                { Globals::sWerewolfClawMult, ESM::Variant(25.f) },
                { Globals::sPCKnownWerewolf, ESM::Variant(0) },
                // following should exist in all versions of MW, but not necessarily in TCs
                { Globals::sGameHour, ESM::Variant(0.f) },
                { Globals::sTimeScale, ESM::Variant(30.f) },
                { Globals::sDay, ESM::Variant(1) },
                { Globals::sMonth, ESM::Variant(1) },
                { Globals::sYear, ESM::Variant(1) },
                { Globals::sPCRace, ESM::Variant(0) },
                { Globals::sPCHasCrimeGold, ESM::Variant(0) },
                { Globals::sPCHasGoldDiscount, ESM::Variant(0) },
                { Globals::sCrimeGoldDiscount, ESM::Variant(0) },
                { Globals::sCrimeGoldTurnIn, ESM::Variant(0) },
                { Globals::sPCHasTurnIn, ESM::Variant(0) },
            };
        }

        // Estimate an actor's velocity from its last physics step
        osg::Vec3f getActorVelocity(const MWPhysics::PhysicsSystem& physics, const ConstPtr& actor)
        {
            const MWPhysics::Actor* physicsActor = physics.getActor(actor);
            if (physicsActor == nullptr)
                return osg::Vec3f();

            const osg::Vec3f displacement = physicsActor->getPosition() - physicsActor->getPreviousPosition();
            return displacement / physics.getPhysicsDt();
        }
    }

    struct GameContentLoader : public ContentLoader
    {
        void addLoader(std::string&& extension, ContentLoader& loader)
        {
            mLoaders.emplace(std::move(extension), &loader);
        }

        void load(const std::filesystem::path& filepath, int& index, Loading::Listener* listener) override
        {
            const auto it
                = mLoaders.find(Misc::StringUtils::lowerCase(Files::pathToUnicodeString(filepath.extension())));
            if (it != mLoaders.end())
            {
                const auto filename = filepath.filename();
                Log(Debug::Info) << "Loading content file " << filename;
                if (listener != nullptr)
                    listener->setLabel(MyGUI::TextIterator::toTagsString(Files::pathToUnicodeString(filename)));
                it->second->load(filepath, index, listener);
            }
            else
            {
                std::string msg("Cannot load file: ");
                msg += Files::pathToUnicodeString(filepath);
                throw std::runtime_error(msg.c_str());
            }
        }

    private:
        std::map<std::string, ContentLoader*> mLoaders;
    };

    struct OMWScriptsLoader : public ContentLoader
    {
        ESMStore& mStore;
        OMWScriptsLoader(ESMStore& store)
            : mStore(store)
        {
        }
        void load(const std::filesystem::path& filepath, int& /*index*/, Loading::Listener* /*listener*/) override
        {
            mStore.addOMWScripts(filepath);
        }
    };

    void World::adjustSky()
    {
        if (mSky && (isCellExterior() || isCellQuasiExterior()))
        {
            mRendering->setSkyEnabled(true);
        }
        else
            mRendering->setSkyEnabled(false);
    }

    World::World(Resource::ResourceSystem* resourceSystem, int activationDistanceOverride, const std::string& startCell,
        const std::filesystem::path& userDataPath)
        : mResourceSystem(resourceSystem)
        , mLocalScripts(mStore)
        , mWorldModel(mStore, mReaders)
        , mWeatherStore(std::make_unique<MWWorld::WeatherStore>())
        , mTimeManager(std::make_unique<DateTimeManager>())
        , mSky(true)
        , mGodMode(false)
        , mScriptsEnabled(true)
        , mDiscardMovements(true)
        , mUserDataPath(userDataPath)
        , mActivationDistanceOverride(activationDistanceOverride)
        , mStartCell(startCell)
        , mSwimHeightScale(0.f)
        , mDistanceToFocusObject(-1.f)
        , mTeleportEnabled(true)
        , mLevitationEnabled(true)
        , mGoToJail(false)
        , mDaysInPrison(0)
        , mPlayerTraveling(false)
        , mPlayerInJail(false)
        , mSpellPreloadTimer(0.f)
    {
    }

    void World::loadData(const Files::Collections& fileCollections, const std::vector<std::string>& contentFiles,
        const std::vector<std::string>& groundcoverFiles, ToUTF8::Utf8Encoder* encoder, Loading::Listener* listener)
    {
        mContentFiles = contentFiles;
        mESMVersions.resize(mContentFiles.size(), -1);

        loadContentFiles(fileCollections, contentFiles, encoder, listener);
        loadGroundcoverFiles(fileCollections, groundcoverFiles, encoder, listener);
        MWBase::Environment::get().getLuaManager()->contentFilesLoaded();

        fillGlobalVariables();

        mStore.setUp();
        mStore.validateRecords(mReaders);
        mStore.movePlayerRecord();

        mSwimHeightScale = mStore.get<ESM::GameSetting>().find("fSwimHeightScale")->mValue.getFloat();
    }

    void World::init(Debug::Level maxRecastLogLevel, osgViewer::Viewer* viewer, osg::ref_ptr<osg::Group> rootNode,
        const std::shared_ptr<SceneUtil::WorkQueue>& workQueue, SceneUtil::UnrefQueue& unrefQueue)
    {
        mPhysics = std::make_unique<MWPhysics::PhysicsSystem>(
            mResourceSystem, rootNode);

        if (Settings::navigator().mEnable)
        {
            auto navigatorSettings = DetourNavigator::makeSettingsFromSettingsManager(maxRecastLogLevel);
            navigatorSettings.mRecast.mSwimHeightScale = mSwimHeightScale;
            mNavigator = DetourNavigator::makeNavigator(navigatorSettings, mUserDataPath);
        }
        else
        {
            mNavigator = DetourNavigator::makeNavigatorStub();
        }

        mRendering = std::make_unique<MWRender::RenderingManager>(
            viewer, rootNode, mResourceSystem, workQueue, *mNavigator, mGroundcoverStore, unrefQueue);
        mProjectileManager = std::make_unique<ProjectileManager>(
            mRendering->getLightRoot()->asGroup(), mResourceSystem, mRendering.get(), mPhysics.get());

        mWeatherManager = std::make_unique<MWWorld::WeatherManager>(*mRendering, mStore, *mWeatherStore);
        mRendering->preloadCommonAssets(*mWeatherStore.get());

        mWorldScene = std::make_unique<Scene>(*this, *mRendering.get(), mPhysics.get(), *mNavigator);
    }

    void World::fillGlobalVariables()
    {
        mGlobalVariables.fill(mStore);
        mTimeManager->setup(mGlobalVariables);
    }

    void World::startNewGame(bool bypass)
    {
        mGoToJail = false;
        mLevitationEnabled = true;
        mTeleportEnabled = true;

        mGodMode = false;
        mScriptsEnabled = true;
        mSky = true;

        // Rebuild player
        setupPlayer();

        renderPlayer();
        mRendering->getCamera()->reset();

        // we don't want old weather to persist on a new game
        // Note that if reset later, the initial ChangeWeather that the chargen script calls will be lost.
        mWeatherManager->clear();

        if (!bypass)
        {
            // set new game mark
            mGlobalVariables[Globals::sCharGenState].setInteger(1);
        }
        else
            mGlobalVariables[Globals::sCharGenState].setInteger(-1);

        MWBase::Environment::get().getLuaManager()->newGameStarted();

        if (bypass && !mStartCell.empty())
        {
            ESM::Position pos;
            ESM::RefId cellId = findExteriorPosition(mStartCell, pos);
            if (!cellId.empty())
            {
                changeToCell(cellId, pos, true);
                adjustPosition(getPlayerPtr(), false);
            }
            else
            {
                findInteriorPosition(mStartCell, pos);
                changeToInteriorCell(mStartCell, pos, true);
            }
        }
        else
        {
            for (int i = 0; i < 5; ++i)
                MWBase::Environment::get().getScriptManager()->getGlobalScripts().run();
            if (!getPlayerPtr().isInCell())
            {
                ESM::Position pos;
                const int cellSize = Constants::CellSizeInUnits;
                pos.pos[0] = cellSize / 2;
                pos.pos[1] = cellSize / 2;
                pos.pos[2] = 0;
                pos.rot[0] = 0;
                pos.rot[1] = 0;
                pos.rot[2] = 0;

                ESM::ExteriorCellLocation exteriorCellPos = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1]);
                ESM::RefId cellId = ESM::RefId::esm3ExteriorCell(exteriorCellPos.mX, exteriorCellPos.mY);
                mWorldScene->changeToExteriorCell(cellId, pos, true);
            }
        }

        if (!bypass)
        {
            std::string_view video = Fallback::Map::getString("Movies_New_Game");
            if (!video.empty())
            {
                // Make sure that we do not continue to play a Title music after a new game video.
                MWBase::Environment::get().getSoundManager()->stopMusic();
                MWBase::Environment::get().getWindowManager()->playVideo(video, true);
            }
        }

        // enable collision
        if (!mPhysics->toggleCollisionMode())
            mPhysics->toggleCollisionMode();

        MWBase::Environment::get().getWindowManager()->updatePlayer();
        mTimeManager->setup(mGlobalVariables);

        // Initial seed.
        mPrng.seed(mRandomSeed);
    }

    void World::clear()
    {
        // End the old player's transient view while its dynamic NPC record still
        // exists. Loading replaces that record before renderPlayer creates the new rig.
        if (mPlayer)
        {
            const auto player = getPlayerPtr();
            mPhysics->stopNpcRagdoll(player);
            if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player));
                animation && animation->hasPlayerDeathView())
                animation->restorePlayerDeathView();
        }
        clearHeldVisual();
        mHeldThrow.reset();
        mLastHeldObject = {};
        mHadHeldObject = false;
        if (mPhysics)
            mPhysics->clearHeldObject();
        mWallPins.clear();
        mAttachedShieldProjectileRefs.clear();
        mAttachedShieldProjectilesDirty = false;
        mPropPromotionMergedBoxes.clear();
        mPropPromotionCandidateCells.clear();
        mRagdollDroppedItems.clear();
        for (auto& [id, record] : mSeparatedCorpses)
            removeFragmentDisplay(mWorldModel.getPtr(id), record);
        mSeparatedCorpses.clear();
        mFragmentCellsChanged = false;
        mWeatherManager->clear();
        mRendering->clear();
        mProjectileManager->clear();
        mLocalScripts.clear();

        mWorldScene->clear();
        mWorldModel.clear();
        MWMechanics::AiPackage::clearPathgridGraphCache();

        mStore.clearDynamic();

        if (mPlayer)
        {
            mPlayer->clear();
            mPlayer->set(mStore.get<ESM::NPC>().find(ESM::RefId::stringRefId("Player")));
        }

        mDoorStates.clear();
        mFocusRay = MWPhysics::RayCastingResult();

        mGoToJail = false;
        mTeleportEnabled = true;
        mLevitationEnabled = true;
        mPlayerTraveling = false;
        mPlayerInJail = false;
        mIdsRebuilt = false;

        fillGlobalVariables();
    }

    size_t World::countSavedGameRecords() const
    {
        return mWorldModel.countSavedGameRecords() + mStore.countSavedGameRecords() + mSeparatedCorpses.size()
            + mGlobalVariables.countSavedGameRecords() + mProjectileManager->countSavedGameRecords()
            + 1 // player record
            + 1 // weather record
            + 1 // levitation/teleport enabled state
            + 1 // camera
            + 1; // random state.
    }

    size_t World::countSavedGameCells() const
    {
        return mWorldModel.countSavedGameRecords();
    }

    void World::write(ESM::ESMWriter& writer, Loading::Listener& progress) const
    {
        writer.startRecord(ESM::REC_RAND);
        writer.writeHNOString("RAND", Misc::Rng::serialize(mPrng));
        writer.endRecord(ESM::REC_RAND);

        // Active cells could have a dirty fog of war, sync it to the CellStore first
        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            MWBase::Environment::get().getWindowManager()->writeFog(cellstore);
        }

        mStore.write(writer, progress); // dynamic Store must be written (and read) before Cells, so that
                                        // references to custom made records will be recognized
        mWorldModel.write(writer, progress); // the player's cell needs to be loaded before the player
        writeSeparatedCorpses(writer);
        mPlayer->write(writer, progress);
        mGlobalVariables.write(writer, progress);
        mWeatherManager->write(writer, progress);
        mProjectileManager->write(writer, progress);

        writer.startRecord(ESM::REC_ENAB);
        writer.writeHNT("TELE", mTeleportEnabled);
        writer.writeHNT("LEVT", mLevitationEnabled);
        writer.endRecord(ESM::REC_ENAB);

        writer.startRecord(ESM::REC_CAM_);
        writer.writeHNT("FIRS", mRendering->getCamera()->getFirstPersonPreference());
        writer.endRecord(ESM::REC_CAM_);
    }

    void World::readRecord(ESM::ESMReader& reader, uint32_t type)
    {
        switch (type)
        {
            case ESM::REC_ACTC:
                reader.skipRecord();
                return;
            case SeparatedCorpse::sRecord:
                readSeparatedCorpse(reader);
                return;
            case ESM::REC_ENAB:
                reader.getHNT(mTeleportEnabled, "TELE");
                reader.getHNT(mLevitationEnabled, "LEVT");
                return;
            case ESM::REC_RAND:
            {
                auto data = reader.getHNOString("RAND");
                Misc::Rng::deserialize(data, mPrng);
            }
            break;
            case ESM::REC_PLAY:
                if (reader.getFormatVersion() <= ESM::MaxPlayerBeforeCellDataFormatVersion && !mIdsRebuilt)
                {
                    mStore.rebuildIdsIndex();
                    mIdsRebuilt = true;
                }

                mStore.checkPlayer();
                mPlayer->readRecord(reader, type);
                break;
            case ESM::REC_CSTA:
                // We need to rebuild the ESMStore index in order to be able to lookup dynamic records while loading the
                // WorldModel and, afterwards, the player.
                if (!mIdsRebuilt)
                {
                    mStore.rebuildIdsIndex();
                    mIdsRebuilt = true;
                }
                mWorldModel.readRecord(reader, type);
                break;
            default:
                if (!mStore.readRecord(reader, type) && !mGlobalVariables.readRecord(reader, type)
                    && !mWeatherManager->readRecord(reader, type) && !mProjectileManager->readRecord(reader, type))
                {
                    throw std::runtime_error("unknown record in saved game");
                }
                break;
        }
    }

    void World::ensureNeededRecords()
    {
        for (const auto& [name, value] : generateDefaultGlobals())
        {
            if (mStore.get<ESM::Global>().search(ESM::RefId::stringRefId(name.getValue())) == nullptr)
            {
                ESM::Global record;
                record.mId = ESM::RefId::stringRefId(name.getValue());
                record.mValue = value;
                record.mRecordFlags = 0;
                mStore.insertStatic(record);
            }
        }
    }

    World::~World()
    {
        // Must be cleared before mRendering is destroyed
        if (mProjectileManager)
            mProjectileManager->clear();

        if (Settings::navigator().mWaitForAllJobsOnExit && mNavigator != nullptr)
        {
            Log(Debug::Verbose) << "Waiting for all navmesh jobs to be done...";
            mNavigator->wait(DetourNavigator::WaitConditionType::allJobsDone, nullptr);
        }
    }

    void World::setRandomSeed(uint32_t seed)
    {
        mRandomSeed = seed;
    }

    MWWorld::Player& World::getPlayer()
    {
        return *mPlayer;
    }

    const std::vector<int>& World::getESMVersions() const
    {
        return mESMVersions;
    }

    LocalScripts& World::getLocalScripts()
    {
        return mLocalScripts;
    }

    void World::setGlobalInt(GlobalVariableName name, int value)
    {
        mTimeManager->updateGlobalInt(name, value);
        mGlobalVariables[name].setInteger(value);
    }

    void World::setGlobalFloat(GlobalVariableName name, float value)
    {
        mTimeManager->updateGlobalFloat(name, value);
        mGlobalVariables[name].setFloat(value);
    }

    int World::getGlobalInt(GlobalVariableName name) const
    {
        return mGlobalVariables[name].getInteger();
    }

    float World::getGlobalFloat(GlobalVariableName name) const
    {
        return mGlobalVariables[name].getFloat();
    }

    char World::getGlobalVariableType(GlobalVariableName name) const
    {
        return mGlobalVariables.getType(name);
    }

    std::string_view World::getCellName(const MWWorld::CellStore* cell) const
    {
        if (!cell)
            cell = mWorldScene->getCurrentCell();
        return getCellName(*cell->getCell());
    }

    std::string_view World::getCellName(const MWWorld::Cell& cell) const
    {
        if (!cell.isExterior() || !cell.getDisplayName().empty())
            return cell.getDisplayName();

        if (!cell.getRegion().empty())
        {
            std::string_view regionName
                = ESM::visit(ESM::VisitOverload{
                                 [&](const ESM::Cell& cellIn) -> std::string_view {
                                     if (const ESM::Region* region = mStore.get<ESM::Region>().search(cell.getRegion()))
                                         return !region->mName.empty() ? region->mName : region->mId.getRefIdString();
                                     return {};
                                 },
                                 [&](const ESM4::Cell& cellIn) -> std::string_view { return {}; },
                             },
                    cell);
            if (!regionName.empty())
                return regionName;
        }

        if (!cell.getWorldSpace().empty() && ESM::isEsm4Ext(cell.getWorldSpace()))
        {
            if (const ESM4::World* worldspace = mStore.get<ESM4::World>().search(cell.getWorldSpace()))
                if (!worldspace->mFullName.empty())
                    return worldspace->mFullName;
        }

        return mStore.get<ESM::GameSetting>().find("sDefaultCellname")->mValue.getString();
    }

    void World::removeRefScript(const MWWorld::CellRef* ref)
    {
        mLocalScripts.remove(ref);
    }

    Ptr World::searchPtr(const ESM::RefId& name, bool activeOnly, bool searchInContainers)
    {
        Ptr ret;
        // the player is always in an active cell.
        if (name == "Player")
        {
            return mPlayer->getPlayer();
        }

        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            // TODO: caching still doesn't work efficiently here (only works for the one CellStore that the reference is
            // in)
            Ptr ptr = cellstore->getPtr(name);

            if (!ptr.isEmpty())
                return ptr;
        }

        if (!activeOnly)
        {
            ret = mWorldModel.getPtrByRefId(name);
            if (!ret.isEmpty())
                return ret;
        }

        if (searchInContainers)
        {
            for (CellStore* cellstore : mWorldScene->getActiveCells())
            {
                Ptr ptr = cellstore->searchInContainer(name);
                if (!ptr.isEmpty())
                    return ptr;
            }
        }

        Ptr ptr = mPlayer->getPlayer().getClass().getContainerStore(mPlayer->getPlayer()).search(name);

        return ptr;
    }

    Ptr World::getPtr(const ESM::RefId& name, bool activeOnly)
    {
        Ptr ret = searchPtr(name, activeOnly);
        if (!ret.isEmpty())
            return ret;
        std::string error = "Failed to find an instance of object " + name.toDebugString();
        if (activeOnly)
            error += " in active cells";
        throw std::runtime_error(error);
    }

    struct FindContainerVisitor
    {
        ConstPtr mContainedPtr;
        Ptr mResult;

        FindContainerVisitor(const ConstPtr& containedPtr)
            : mContainedPtr(containedPtr)
        {
        }

        bool operator()(const Ptr& ptr)
        {
            if (mContainedPtr.getContainerStore() == &ptr.getClass().getContainerStore(ptr))
            {
                mResult = ptr;
                return false;
            }

            return true;
        }
    };

    Ptr World::findContainer(const ConstPtr& ptr)
    {
        if (ptr.isInCell())
            return Ptr();

        Ptr player = getPlayerPtr();
        if (ptr.getContainerStore() == &player.getClass().getContainerStore(player))
            return player;

        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            FindContainerVisitor visitor(ptr);
            cellstore->forEachType<ESM::Container>(visitor);
            if (visitor.mResult.isEmpty())
                cellstore->forEachType<ESM::Creature>(visitor);
            if (visitor.mResult.isEmpty())
                cellstore->forEachType<ESM::NPC>(visitor);

            if (!visitor.mResult.isEmpty())
                return visitor.mResult;
        }

        return Ptr();
    }

    void World::addContainerScripts(const Ptr& reference, CellStore* cell)
    {
        if (reference.getType() == ESM::Container::sRecordId || reference.getType() == ESM::NPC::sRecordId
            || reference.getType() == ESM::Creature::sRecordId)
        {
            MWWorld::ContainerStore& container = reference.getClass().getContainerStore(reference);
            for (MWWorld::ContainerStoreIterator it = container.begin(); it != container.end(); ++it)
            {
                const auto& script = it->getClass().getScript(*it);
                if (!script.empty())
                {
                    MWWorld::Ptr item = *it;
                    item.mCell = cell;
                    mLocalScripts.add(script, item);
                }
            }
        }
    }

    void World::enable(const Ptr& reference)
    {
        if (!reference.isInCell())
            return;

        if (!reference.getRefData().isEnabled())
        {
            reference.getRefData().enable();
            if (mSeparatedCorpses.contains(reference.getCellRef().getRefNum()))
                mFragmentCellsChanged = true;

            const bool activeCell = mWorldScene->getActiveCells().contains(reference.getCell());
            if (activeCell && reference.getCellRef().getCount())
                mWorldScene->addObjectToScene(reference);

            if (reference.getCellRef().getRefNum().hasContentFile())
            {
                int type = mStore.find(reference.getCellRef().getRefId());
                if (mRendering->pagingEnableObject(type, reference, true))
                    mWorldScene->reloadTerrain();
            }
            if (reference.getCellRef().getCount())
            {
                if (activeCell && reference.getType() == ESM::Armor::sRecordId)
                {
                    for (const auto& link : reference.getRefData().getAnimationState().mShieldProjectiles)
                        mAttachedShieldProjectileRefs.insert(link.mReference);
                }
                releaseShieldProjectiles(reference);
            }
        }
    }

    void World::removeContainerScripts(const Ptr& reference)
    {
        if (reference.getType() == ESM::Container::sRecordId || reference.getType() == ESM::NPC::sRecordId
            || reference.getType() == ESM::Creature::sRecordId)
        {
            MWWorld::ContainerStore& container = reference.getClass().getContainerStore(reference);
            for (MWWorld::ContainerStoreIterator it = container.begin(); it != container.end(); ++it)
            {
                const ESM::RefId& script = it->getClass().getScript(*it);
                if (!script.empty())
                {
                    MWWorld::Ptr item = *it;
                    mLocalScripts.remove(item);
                }
            }
        }
    }

    void World::disable(const Ptr& reference)
    {
        if (!reference.getRefData().isEnabled())
            return;

        // disable is a no-op for items in containers
        if (!reference.isInCell())
            return;

        if (reference == getPlayerPtr())
            throw std::runtime_error("can not disable player object");

        osg::BoundingBoxf supportBounds;
        const bool activeWithCount = mWorldScene->getActiveCells().find(reference.getCell()) != mWorldScene->getActiveCells().end()
            && reference.getCellRef().getCount() > 0;
        if (activeWithCount && mPhysics && mPhysics->canHoldObject(reference))
            supportBounds = mRendering->getCullSafeBoundingBox(reference);

        if (auto it = mSeparatedCorpses.find(reference.getCellRef().getRefNum()); it != mSeparatedCorpses.end())
        {
            captureSeparatedCorpse(reference, it->second);
            removeFragmentDisplay(reference, it->second);
            mFragmentCellsChanged = true;
        }
        reference.getRefData().disable();
        if (reference.getType() == ESM::Armor::sRecordId
            && !reference.getRefData().getAnimationState().mShieldProjectiles.empty())
            mAttachedShieldProjectilesDirty = true;

        if (reference.getCellRef().getRefNum().hasContentFile())
        {
            int type = mStore.find(reference.getCellRef().getRefId());
            if (mRendering->pagingEnableObject(type, reference, false))
                mWorldScene->reloadTerrain();
        }

        if (activeWithCount)
        {
            if (supportBounds.valid())
                wakeSupportedProps(reference, supportBounds);
            mWorldScene->removeObjectFromScene(reference);
            mWorldScene->addPostponedPhysicsObjects();
        }
    }

    void World::advanceTime(double hours, bool incremental)
    {
        if (!incremental)
        {
            // When we fast-forward time, we should recharge magic items
            // in all loaded cells, using game world time
            float duration = static_cast<float>(hours * 3600);
            const float timeScaleFactor = mTimeManager->getGameTimeScale();
            if (timeScaleFactor != 0.0f)
                duration /= timeScaleFactor;

            rechargeItems(duration, false);
        }

        mWeatherManager->advanceTime(hours, incremental);
        mTimeManager->advanceTime(hours, mGlobalVariables);

        if (!incremental)
        {
            mRendering->notifyWorldSpaceChanged();
            mProjectileManager->clear();
            mDiscardMovements = true;
        }
    }

    TimeStamp World::getTimeStamp() const
    {
        return mTimeManager->getTimeStamp();
    }

    bool World::toggleSky()
    {
        mSky = !mSky;
        mRendering->setSkyEnabled(mSky);
        return mSky;
    }

    int World::getMasserPhase() const
    {
        return mRendering->skyGetMasserPhase();
    }

    int World::getSecundaPhase() const
    {
        return mRendering->skyGetSecundaPhase();
    }

    std::vector<MWWorld::Moon> World::getCurrentMoons() const
    {
        return mWeatherManager->getCurrentMoons(getTimeStamp());
    }

    void World::setMoonColour(bool red)
    {
        mRendering->skySetMoonColour(red);
    }

    void World::changeToInteriorCell(
        const std::string_view cellName, const ESM::Position& position, bool adjustPlayerPos, bool changeEvent)
    {
        mPhysics->clearQueuedMovement();
        mDiscardMovements = true;

        if (changeEvent && mCurrentWorldSpace != cellName)
        {
            // changed worldspace
            mProjectileManager->clear();
            mRendering->notifyWorldSpaceChanged();

            mCurrentWorldSpace = cellName;
        }

        removeContainerScripts(getPlayerPtr());
        changeCellWithHeldObject(
            [&] { mWorldScene->changeToInteriorCell(cellName, position, adjustPlayerPos, changeEvent); },
            adjustPlayerPos ? nullptr : &position);
        addContainerScripts(getPlayerPtr(), getPlayerPtr().getCell());
    }

    void World::changeToCell(
        const ESM::RefId& cellId, const ESM::Position& position, bool adjustPlayerPos, bool changeEvent)
    {
        const MWWorld::Cell* destinationCell = getWorldModel().getCell(cellId).getCell();
        bool exteriorCell = destinationCell->isExterior();

        mPhysics->clearQueuedMovement();
        mDiscardMovements = true;

        if (changeEvent && mCurrentWorldSpace != destinationCell->getNameId())
        {
            // changed worldspace
            mProjectileManager->clear();
            mRendering->notifyWorldSpaceChanged();
            mCurrentWorldSpace = destinationCell->getNameId();
        }
        removeContainerScripts(getPlayerPtr());
        changeCellWithHeldObject(
            [&] {
                if (exteriorCell)
                    mWorldScene->changeToExteriorCell(cellId, position, adjustPlayerPos, changeEvent);
                else
                    mWorldScene->changeToInteriorCell(destinationCell->getNameId(), position, adjustPlayerPos, changeEvent);
            },
            adjustPlayerPos ? nullptr : &position);
        addContainerScripts(getPlayerPtr(), getPlayerPtr().getCell());
    }

    float World::getMaxActivationDistance() const
    {
        if (mActivationDistanceOverride >= 0)
            return static_cast<float>(mActivationDistanceOverride);

        static const int iMaxActivateDist
            = mStore.get<ESM::GameSetting>().find("iMaxActivateDist")->mValue.getInteger();
        return static_cast<float>(iMaxActivateDist);
    }

    MWWorld::Ptr World::getFocusObject()
    {
        if (MWBase::Environment::get().getStateManager()->getState() == MWBase::StateManager::State_NoGame)
            return {};

        float maxDistance;
        const bool inGui = MWBase::Environment::get().getWindowManager()->isGuiMode();
        if (inGui)
        {
            if (MWBase::Environment::get().getWindowManager()->isConsoleMode())
                return getFocusObject(getMaxActivationDistance() * 50, false);
            static const int iMaxInfoDist = mStore.get<ESM::GameSetting>().find("iMaxInfoDist")->mValue.getInteger();
            maxDistance = static_cast<float>(iMaxInfoDist);
        }
        else
            maxDistance = getMaxActivationDistance();

        const MWWorld::Ptr player = mPlayer->getPlayer();
        const float telekinesisMagnitude = player.getClass()
                                               .getCreatureStats(player)
                                               .getMagicEffects()
                                               .getOrDefault(ESM::MagicEffect::Telekinesis)
                                               .getMagnitude();
        MWWorld::Ptr focusObject = getFocusObject(maxDistance + feetToGameUnits(telekinesisMagnitude), true);

        if (!focusObject.isEmpty() && mDistanceToFocusObject > maxDistance
            && !focusObject.getClass().allowTelekinesis(focusObject) && !inGui)
        {
            mFocusRay.mHitObject = MWWorld::Ptr();
            return {};
        }
        return focusObject;
    }

    float World::getDistanceToFocusObject()
    {
        return mDistanceToFocusObject;
    }

    osg::Matrixf World::getActorHeadTransform(const MWWorld::ConstPtr& actor) const
    {
        if (const MWRender::Animation* anim = mRendering->getAnimation(actor))
            if (std::optional<osg::Matrixf> transform = anim->getHeadWorldTransform())
                return *transform;
        return osg::Matrixf::translate(actor.getRefData().getPosition().asVec3());
    }

    void World::deleteObject(const Ptr& ptr)
    {
        if (!ptr.mRef->isDeleted() && ptr.getContainerStore() == nullptr)
        {
            if (ptr == getPlayerPtr())
                throw std::runtime_error("can not delete player object");

            osg::BoundingBoxf supportBounds;
            const bool activeEnabled = ptr.isInCell()
                && mWorldScene->getActiveCells().find(ptr.getCell()) != mWorldScene->getActiveCells().end()
                && ptr.getRefData().isEnabled();
            if (activeEnabled && mPhysics && mPhysics->canHoldObject(ptr))
                supportBounds = mRendering->getCullSafeBoundingBox(ptr);

            if (auto it = mSeparatedCorpses.find(ptr.getCellRef().getRefNum()); it != mSeparatedCorpses.end())
            {
                removeFragmentDisplay(ptr, it->second);
                mSeparatedCorpses.erase(it);
            }
            ptr.getCellRef().setCount(0);

            if (activeEnabled)
            {
                if (supportBounds.valid())
                    wakeSupportedProps(ptr, supportBounds);
                mWorldScene->removeObjectFromScene(ptr);
                mLocalScripts.remove(ptr);
                removeContainerScripts(ptr);
            }
            // Undelete restores the ordinary model at its saved position.
            if (ptr.getRefData().getReleasedMotion())
                ptr.getRefData().setReleasedEquipment(nullptr);
            if (ptr.getType() == ESM::Armor::sRecordId)
            {
                auto& links = ptr.getRefData().getAnimationState().mShieldProjectiles;
                for (const auto& link : links)
                    mAttachedShieldProjectileRefs.erase(link.mReference);
                links.clear();
            }
            else if (ptr.getType() == ESM::Weapon::sRecordId)
                mAttachedShieldProjectileRefs.erase(ptr.getCellRef().getRefNum());
        }
    }

    void World::undeleteObject(const Ptr& ptr)
    {
        if (!ptr.getCellRef().hasContentFile())
            return;
        if (ptr.mRef->isDeleted())
        {
            ptr.getCellRef().setCount(1);
            if (mWorldScene->getActiveCells().find(ptr.getCell()) != mWorldScene->getActiveCells().end()
                && ptr.getRefData().isEnabled())
            {
                mWorldScene->addObjectToScene(ptr);
                const auto& script = ptr.getClass().getScript(ptr);
                if (!script.empty())
                    mLocalScripts.add(script, ptr);
                addContainerScripts(ptr, ptr.getCell());
            }
        }
    }

    MWWorld::Ptr World::moveObject(
        const Ptr& ptr, CellStore* newCell, const osg::Vec3f& position, bool movePhysics, bool keepActive)
    {
        ESM::Position pos = ptr.getRefData().getPosition();
        std::memcpy(pos.pos, &position, sizeof(osg::Vec3f));
        ptr.getRefData().setPosition(pos);

        CellStore* currCell = ptr.isInCell()
            ? ptr.getCell()
            : nullptr; // currCell == nullptr should only happen for player, during initial startup
        bool isPlayer = ptr == mPlayer->getPlayer();
        bool haveToMove = isPlayer || (currCell && mWorldScene->isCellActive(*currCell));
        MWWorld::Ptr newPtr = ptr;

        if (!isPlayer && !currCell)
            throw std::runtime_error("Can not move actor " + ptr.getCellRef().getRefId().toDebugString()
                + " to another cell: current cell is nullptr");

        if (!newCell)
            throw std::runtime_error("Can not move actor " + ptr.getCellRef().getRefId().toDebugString()
                + " to another cell: new cell is nullptr");

        if (currCell != newCell)
        {
            removeContainerScripts(ptr);

            bool restoredDisplayOnly = false;
            if (isPlayer)
            {
                if (!newCell->isExterior())
                {
                    changeToInteriorCell(newCell->getCell()->getNameId(), pos, false);
                    removeContainerScripts(getPlayerPtr());
                }
                else
                {
                    if (mWorldScene->isCellActive(*newCell))
                    {
                        if (const unsigned bit = mPhysics->getHeldFragment())
                            setFragmentCell(mPhysics->getHeldObject(), bit, newCell->getCell()->getId());
                        mWorldScene->changePlayerCell(*newCell, pos, false);
                    }
                    else
                        changeCellWithHeldObject(
                            [&] { mWorldScene->changeToExteriorCell(newCell->getCell()->getId(), pos, false); }, &pos);
                }
                addContainerScripts(getPlayerPtr(), newCell);
                newPtr = getPlayerPtr();
            }
            else
            {
                bool currCellActive = mWorldScene->isCellActive(*currCell);
                bool newCellActive = mWorldScene->isCellActive(*newCell);
                if (!currCellActive && newCellActive)
                {
                    // Tear down the remote fragments before the normal actor node is installed.
                    if (auto it = mSeparatedCorpses.find(ptr.getCellRef().getRefNum());
                        it != mSeparatedCorpses.end() && it->second.displayOnly)
                    {
                        captureSeparatedCorpse(ptr, it->second);
                        if (mPhysics->getHeldObject() == ptr)
                        {
                            it->second.resumeGrip = mPhysics->getHeldFragment();
                            clearHeldVisual();
                            mPhysics->clearHeldObject();
                        }
                        removeFragmentDisplay(ptr, it->second);
                        restoredDisplayOnly = true;
                    }
                    newPtr = currCell->moveTo(ptr, newCell);
                    if (newPtr.getRefData().isEnabled())
                        mWorldScene->addObjectToScene(newPtr);

                    const auto& script = newPtr.getClass().getScript(newPtr);
                    if (!script.empty())
                    {
                        mLocalScripts.add(script, newPtr);
                    }
                    addContainerScripts(newPtr, newCell);
                }
                else if (!newCellActive && currCellActive)
                {
                    if (auto it = mSeparatedCorpses.find(ptr.getCellRef().getRefNum()); it != mSeparatedCorpses.end())
                    {
                        captureSeparatedCorpse(ptr, it->second);
                        if (mPhysics->getHeldObject() == ptr)
                        {
                            it->second.resumeGrip = mPhysics->getHeldFragment();
                            clearHeldVisual();
                            mPhysics->clearHeldObject();
                        }
                    }
                    mWorldScene->removeObjectFromScene(ptr, keepActive);
                    mLocalScripts.remove(ptr);
                    removeContainerScripts(ptr);
                    haveToMove = false;

                    newPtr = currCell->moveTo(ptr, newCell);
                    newPtr.getRefData().setBaseNode(nullptr);
                }
                else if (!currCellActive && !newCellActive)
                {
                    newPtr = currCell->moveTo(ptr, newCell);
                    if (auto it = mSeparatedCorpses.find(newPtr.getCellRef().getRefNum());
                        it != mSeparatedCorpses.end() && it->second.displayOnly)
                    {
                        mRendering->updatePtr(ptr, newPtr);
                        mPhysics->updatePtr(ptr, newPtr);
                        haveToMove = false;
                    }
                }
                else // both cells active
                {
                    newPtr = currCell->moveTo(ptr, newCell);

                    mRendering->updatePtr(ptr, newPtr);
                    MWBase::Environment::get().getSoundManager()->updatePtr(ptr, newPtr);
                    mPhysics->updatePtr(ptr, newPtr);

                    MWBase::MechanicsManager* mechMgr = MWBase::Environment::get().getMechanicsManager();
                    mechMgr->updateCell(ptr, newPtr);

                    const auto& script = ptr.getClass().getScript(ptr);
                    if (!script.empty())
                    {
                        mLocalScripts.remove(ptr);
                        removeContainerScripts(ptr);
                        mLocalScripts.add(script, newPtr);
                        addContainerScripts(newPtr, newCell);
                    }
                }
            }

            MWBase::Environment::get().getWindowManager()->updateConsoleObjectPtr(ptr, newPtr);
            MWBase::Environment::get().getScriptManager()->getGlobalScripts().updatePtrs(ptr, newPtr);

            if (!isPlayer && !newPtr.isEmpty() && newPtr.getType() == ESM::Armor::sRecordId
                && !newPtr.getRefData().getAnimationState().mShieldProjectiles.empty())
                mAttachedShieldProjectilesDirty = true;

            if (!isPlayer && !newPtr.isEmpty() && newPtr.isInCell())
            {
                const auto id = newPtr.getCellRef().getRefNum();
                if (auto it = mSeparatedCorpses.find(id); it != mSeparatedCorpses.end())
                {
                    it->second.ownerCell = newCell->getCell()->getId();
                    std::erase_if(it->second.destinations,
                        [&](const auto& entry) { return entry.second == it->second.ownerCell; });
                    mFragmentCellsChanged = true;
                    if (it->second.destinations.empty())
                    {
                        if (restoredDisplayOnly && mWorldScene->isCellActive(*newCell) && !mPhysics->hasRagdoll(newPtr))
                            it->second.eraseOnRestore = true;
                        else
                        {
                            if (it->second.displayOnly)
                                removeFragmentDisplay(newPtr, it->second);
                            mSeparatedCorpses.erase(it);
                        }
                    }
                }
            }
        }
        if (haveToMove && newPtr.getRefData().getBaseNode())
        {
            mRendering->moveObject(newPtr, position);
            if (movePhysics)
            {
                mPhysics->updatePosition(newPtr);
                if (const MWPhysics::Object* object = mPhysics->getObject(newPtr))
                    updateNavigatorObject(*object);
            }
        }

        if (isPlayer)
            mWorldScene->playerMoved(position);
        else
        {
            mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
            mWorldScene->removeFromPagedRefs(newPtr);
        }

        return newPtr;
    }

    MWWorld::Ptr World::moveObject(const Ptr& ptr, const osg::Vec3f& position, bool movePhysics, bool moveToActive)
    {
        CellStore* cell = ptr.getCell();
        ESM::RefId worldspaceId
            = cell->isExterior() ? cell->getCell()->getWorldSpace() : ESM::Cell::sDefaultWorldspaceId;
        const ESM::ExteriorCellLocation index
            = ESM::positionToExteriorCellLocation(position.x(), position.y(), worldspaceId);

        CellStore* newCell = cell->isExterior() ? &mWorldModel.getExterior(index) : nullptr;
        bool isCellActive = getPlayerPtr().isInCell() && getPlayerPtr().getCell()->isExterior()
            && (newCell && mWorldScene->isCellActive(*newCell));

        if (cell->isExterior() || (moveToActive && isCellActive && ptr.getClass().isActor()))
            cell = newCell;

        return moveObject(ptr, cell, position, movePhysics);
    }

    MWWorld::Ptr World::moveObjectBy(const Ptr& ptr, const osg::Vec3f& vec, bool moveToActive)
    {
        const osg::Vec3f newpos = ptr.getRefData().getPosition().asVec3() + vec;
        if (ptr.getClass().isActor())
        {
            mPhysics->adjustActorPosition(ptr, vec);
            return moveObject(ptr, newpos, false, moveToActive && ptr != getPlayerPtr());
        }
        return moveObject(ptr, newpos);
    }

    bool World::isSeparatedDisplayOnly(const Ptr& ptr) const
    {
        if (ptr.isEmpty())
            return false;
        const auto it = mSeparatedCorpses.find(ptr.getCellRef().getRefNum());
        return it != mSeparatedCorpses.end() && it->second.displayOnly;
    }

    void World::scaleObject(const Ptr& ptr, float scale, bool force)
    {
        if (!force && scale == ptr.getCellRef().getScale())
            return;
        if (mPhysics->getActor(ptr))
            mNavigator->removeAgent(getPathfindingAgentBounds(ptr));

        ptr.getCellRef().setScale(scale);
        mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
        mWorldScene->removeFromPagedRefs(ptr);

        if (ptr.getRefData().getBaseNode() != nullptr && !isSeparatedDisplayOnly(ptr))
            mWorldScene->updateObjectScale(ptr);

        if (mPhysics->getActor(ptr))
        {
            const DetourNavigator::AgentBounds agentBounds = getPathfindingAgentBounds(ptr);
            if (!mNavigator->addAgent(agentBounds))
                Log(Debug::Warning) << "Scaled agent bounds are not supported by navigator: " << agentBounds;
        }
        else if (const auto object = mPhysics->getObject(ptr))
            updateNavigatorObject(*object);
    }

    void World::rotateObject(const Ptr& ptr, const osg::Vec3f& rot, MWBase::RotationFlags flags)
    {
        ESM::Position pos = ptr.getRefData().getPosition();
        float* objRot = pos.rot;
        if (flags & MWBase::RotationFlag_adjust)
        {
            objRot[0] += rot.x();
            objRot[1] += rot.y();
            objRot[2] += rot.z();
        }
        else
        {
            objRot[0] = rot.x();
            objRot[1] = rot.y();
            objRot[2] = rot.z();
        }

        if (ptr.getClass().isActor())
        {
            /* HACK? Actors shouldn't really be rotating around X (or Y), but
             * currently it's done so for rotating the camera, which needs
             * clamping.
             */
            objRot[0] = std::clamp(objRot[0], -osg::PI_2f, osg::PI_2f);
            objRot[1] = static_cast<float>(Misc::normalizeAngle(objRot[1]));
            objRot[2] = static_cast<float>(Misc::normalizeAngle(objRot[2]));
        }

        ptr.getRefData().setPosition(pos);

        mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
        mWorldScene->removeFromPagedRefs(ptr);

        if (ptr.getRefData().getBaseNode() != nullptr && !isSeparatedDisplayOnly(ptr))
        {
            const auto order
                = flags & MWBase::RotationFlag_inverseOrder ? RotationOrder::inverse : RotationOrder::direct;
            mWorldScene->updateObjectRotation(ptr, order);

            if (const auto object = mPhysics->getObject(ptr))
                updateNavigatorObject(*object);
        }
    }

    void World::adjustPosition(const Ptr& ptr, bool force)
    {
        if (ptr.isEmpty())
        {
            Log(Debug::Warning) << "Unable to adjust position for empty object";
            return;
        }

        osg::Vec3f pos(ptr.getRefData().getPosition().asVec3());

        if (!ptr.getRefData().getBaseNode() || isSeparatedDisplayOnly(ptr))
        {
            // will be adjusted when Ptr's cell becomes active
            return;
        }

        if (!ptr.isInCell())
        {
            Log(Debug::Warning) << "Unable to adjust position for object '" << ptr.getCellRef().getRefId()
                                << "' - it has no cell";
            return;
        }

        // A separated corpse may already have its actual bodies restored
        // before its first Actors::update. Moving a standing cylinder here
        // would discard that pose, including any held limb.
        if (!force && mPhysics->hasRagdoll(ptr))
            return;

        // The reference of a physical corpse is already at the bottom of
        // its linked shapes. A subsequent cell load must not snap that point
        // to the floor of a standing cylinder before the pose is restored.
        // Authored positions, explicit placement and repaired references
        // still need the normal terrain and water checks.
        if (!force && Settings::game().mBrutalRagdoll && ptr.getClass().isActor()
            && !ptr.getRefData().mBrutalCorpsePositionRepaired
            && pos != ptr.getCellRef().getPosition().asVec3()
            && ptr.getClass().getCreatureStats(ptr).isDead()
            && (ptr.getClass().isNpc() || MWPhysics::findCreatureRig(ptr)))
            return;

        const float terrainHeight = ptr.getCell()->isExterior()
            ? getTerrainHeightAt(pos, ptr.getCell()->getCell()->getWorldSpace())
            : -std::numeric_limits<float>::max();
        pos.z() = std::max(pos.z(), terrainHeight)
            + 20; // place slightly above terrain. will snap down to ground with code below

        // We still should trace down dead persistent actors - they do not use the "swimdeath" animation.
        bool swims = ptr.getClass().isActor() && isSwimming(ptr)
            && !(ptr.getClass().isPersistent(ptr) && ptr.getClass().getCreatureStats(ptr).isDeathAnimationFinished());
        if (force || !ptr.getClass().isActor() || (!isFlying(ptr) && !swims && isActorCollisionEnabled(ptr)))
        {
            float height = static_cast<float>(ESM::getCellSize(ptr.getCell()->getCell()->getWorldSpace()));
            osg::Vec3f traced = mPhysics->traceDown(ptr, pos, height);
            pos.z() = std::min(pos.z(), traced.z());
        }

        moveObject(ptr, ptr.getCell(), pos);
    }

    void World::fixPosition()
    {
        const MWWorld::Ptr actor = getPlayerPtr();
        const float distance = 128.f;
        ESM::Position esmPos = actor.getRefData().getPosition();
        osg::Quat orientation(esmPos.rot[2], osg::Vec3f(0, 0, -1));
        osg::Vec3f pos(esmPos.asVec3());

        int direction = 0;
        int fallbackDirections[4] = { direction, (direction + 3) % 4, (direction + 2) % 4, (direction + 1) % 4 };

        osg::Vec3f targetPos = pos;
        for (int i = 0; i < 4; ++i)
        {
            direction = fallbackDirections[i];
            if (direction == 0)
                targetPos = pos + (orientation * osg::Vec3f(0, 1, 0)) * distance;
            else if (direction == 1)
                targetPos = pos - (orientation * osg::Vec3f(0, 1, 0)) * distance;
            else if (direction == 2)
                targetPos = pos - (orientation * osg::Vec3f(1, 0, 0)) * distance;
            else if (direction == 3)
                targetPos = pos + (orientation * osg::Vec3f(1, 0, 0)) * distance;

            // destination is free
            if (!mPhysics->castRay(pos, targetPos, MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR).mHit)
                break;
        }
        targetPos.z() += distance / 2.f; // move up a bit to get out from geometry, will snap down later
        float height = static_cast<float>(ESM::getCellSize(actor.getCell()->getCell()->getWorldSpace()));
        osg::Vec3f traced = mPhysics->traceDown(actor, targetPos, height);
        if (traced != pos)
        {
            esmPos.pos[0] = traced.x();
            esmPos.pos[1] = traced.y();
            esmPos.pos[2] = traced.z();
            ESM::RefId cell = actor.getCell()->getCell()->getId();
            MWWorld::ActionTeleport(cell, esmPos, false).execute(actor);
        }
    }

    void World::rotateWorldObject(const Ptr& ptr, const osg::Quat& rotate)
    {
        if (ptr.getRefData().getBaseNode() != nullptr)
        {
            mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
            mWorldScene->removeFromPagedRefs(ptr);

            mRendering->rotateObject(ptr, rotate);
            mPhysics->updateRotation(ptr, rotate);

            if (const auto object = mPhysics->getObject(ptr))
                updateNavigatorObject(*object);
        }
    }

    MWWorld::Ptr World::placeObject(const MWWorld::ConstPtr& ptr, MWWorld::CellStore* cell, const ESM::Position& pos)
    {
        return copyObjectToCell(ptr, cell, pos, ptr.getCellRef().getCount(), false);
    }

    MWWorld::Ptr World::safePlaceObject(const ConstPtr& ptr, const ConstPtr& referenceObject,
        MWWorld::CellStore* referenceCell, int direction, float distance)
    {
        ESM::Position ipos = referenceObject.getRefData().getPosition();
        osg::Vec3f pos(ipos.asVec3());
        osg::Quat orientation(ipos.rot[2], osg::Vec3f(0, 0, -1));

        int fallbackDirections[4] = { direction, (direction + 3) % 4, (direction + 2) % 4, (direction + 1) % 4 };

        osg::Vec3f spawnPoint = pos;

        for (int i = 0; i < 4; ++i)
        {
            direction = fallbackDirections[i];
            if (direction == 0)
                spawnPoint = pos + (orientation * osg::Vec3f(0, 1, 0)) * distance;
            else if (direction == 1)
                spawnPoint = pos - (orientation * osg::Vec3f(0, 1, 0)) * distance;
            else if (direction == 2)
                spawnPoint = pos - (orientation * osg::Vec3f(1, 0, 0)) * distance;
            else if (direction == 3)
                spawnPoint = pos + (orientation * osg::Vec3f(1, 0, 0)) * distance;

            if (!ptr.getClass().isActor())
                break;

            // check if spawn point is safe, fall back to another direction if not
            spawnPoint.z() += 30; // move up a little to account for slopes, will snap down later

            if (!mPhysics
                     ->castRay(spawnPoint, osg::Vec3f(pos.x(), pos.y(), pos.z() + 20),
                         MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR)
                     .mHit)
            {
                // safe
                break;
            }
        }
        ipos.pos[0] = spawnPoint.x();
        ipos.pos[1] = spawnPoint.y();
        ipos.pos[2] = spawnPoint.z();

        if (referenceObject.getClass().isActor())
        {
            ipos.rot[0] = 0;
            ipos.rot[1] = 0;
        }

        MWWorld::Ptr placed = copyObjectToCell(ptr, referenceCell, ipos, ptr.getCellRef().getCount(), false);
        adjustPosition(placed, true); // snap to ground
        return placed;
    }

    void World::addActorExternalVelocity(const Ptr& ptr, const osg::Vec3f& delta)
    {
        if (ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isHeldByNpc()
                || (!stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchApplyingLossDamage))
                return;
        }
        if (auto* actor = mPhysics->getActor(ptr); actor && actor->isActive() && actor->getCollisionMode())
            actor->addExternalVelocity(delta);
    }

    void World::rejectActorOpposingLocomotion(const Ptr& ptr, const osg::Vec3f& pushDir)
    {
        if (ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isHeldByNpc()
                || (!stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchApplyingLossDamage))
                return;
        }
        if (auto* actor = mPhysics->getActor(ptr); actor && actor->isActive() && actor->getCollisionMode())
            actor->rejectOpposingLocomotion(pushDir);
    }

    void World::clearActorExternalVelocity(const Ptr& ptr)
    {
        if (auto* actor = mPhysics->getActor(ptr))
            actor->clearExternalVelocity();
    }

    bool World::canStartNpcRagdoll(const Ptr& ptr)
    {
        if (!Settings::game().mBrutalRagdoll) return false;
        const auto* rig = MWPhysics::findCreatureRig(ptr);
        if ((ptr.getType() != ESM::REC_NPC_ && !rig) || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode())
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        // Capture the current lethal-hit pose; do not wait for a canned death animation.
        if (!stats.isDead())
            return false;
        auto* animation = getAnimation(ptr);
        if (!animation || animation->isRagdollPose())
            return false;
        if (ptr == getPlayerPtr())
        {
            const auto* playerAnimation = dynamic_cast<const MWRender::NpcAnimation*>(animation);
            if (!playerAnimation || !playerAnimation->hasPlayerDeathView())
                return false;
        }
        if (rig)
        {
            for (const auto& part : rig->mParts)
                if (!animation->getBoneWorldMatrix(part.mBone))
                    return false;
            return true;
        }
        for (const auto& name : MWPhysics::Ragdoll::getRequiredBones())
        {
            const auto bone = animation->getBoneWorldMatrix(name);
            if (!bone)
                return false;
        }
        return true;
    }

    bool World::startNpcRagdoll(const Ptr& ptr, const osg::Vec3f& kick,
        const std::optional<osg::Vec3f>& contact, const std::string& savedPose, bool fromSave, bool fitSavedPose)
    {
        return startNpcRagdollImpl(ptr, kick, contact, savedPose, fromSave, fitSavedPose, 0);
    }

    int World::placeRagdollAtCamera(const ESM::RefId& id, int count, float distance)
    {
        if (count <= 0)
            return 0;
        if (!Settings::game().mBrutalRagdoll)
            throw std::runtime_error("Brutal ragdoll is disabled");
        const MWWorld::Ptr player = getPlayerPtr();
        if (!player.isInCell())
            throw std::runtime_error("player not in a cell");

        MWWorld::ManualRef ref(mStore, id, 1);
        if (!ref.getPtr().getClass().isActor())
            throw std::runtime_error("object is not an actor");

        const auto* camera = mRendering->getCamera();
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        osg::Vec3f eye(camera->getViewPosition());
        osg::Vec3f forward = osg::Matrixf::transform3x3(camera->getViewMatrix(), osg::Vec3f(0.f, 0.f, -1.f));
        if ((eye - playerPos).length2() > 500.f * 500.f || forward.normalize() < 1e-4f)
        {
            const auto& rot = player.getRefData().getPosition().rot;
            eye = playerPos + osg::Vec3f(0.f, 0.f, 115.f);
            const float cp = std::cos(rot[0]);
            forward.set(std::sin(rot[2]) * cp, std::cos(rot[2]) * cp, -std::sin(rot[0]));
            forward.normalize();
        }

        const float requestedDist = std::max(0.f, distance);
        osg::Vec3f targetPos = eye + forward * requestedDist;
        if (requestedDist > 1.f)
        {
            constexpr int scenery = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
            const auto ray = mPhysics->castRay(eye, targetPos, scenery);
            if (ray.mHit)
            {
                const float hitDist = (ray.mHitPos - eye).length();
                const float pullback = std::min(40.f, hitDist * 0.5f);
                targetPos = eye + forward * std::max(0.f, hitDist - pullback);
            }
        }

        osg::Vec3f right = forward ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
            right.set(1.f, 0.f, 0.f);
        const osg::Vec3f up = right ^ forward;
        const float yaw = std::atan2(-forward.x(), -forward.y());

        const int cols = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
        const int rows = (count + cols - 1) / cols;
        constexpr float spacing = 48.f;
        const bool exterior = player.getCell()->isExterior();
        const ESM::RefId worldspace = player.getCell()->getCell()->getWorldSpace();
        int ragdolled = 0;

        for (int i = 0; i < count; ++i)
        {
            osg::Vec3f spawnPos = targetPos;
            if (count > 1)
            {
                const int col = i % cols;
                const int row = i / cols;
                const float dx = (col - 0.5f * (cols - 1)) * spacing;
                const float dy = (row - 0.5f * (rows - 1)) * spacing;
                spawnPos += right * dx + up * dy;
            }

            ESM::Position pos{};
            pos.pos[0] = spawnPos.x();
            pos.pos[1] = spawnPos.y();
            pos.pos[2] = spawnPos.z();
            pos.rot[2] = yaw;

            CellStore* store = player.getCell();
            if (exterior)
            {
                const ESM::ExteriorCellLocation cellIndex
                    = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1], worldspace);
                store = &mWorldModel.getExterior(cellIndex);
            }

            MWWorld::ManualRef instance(mStore, id, 1);
            instance.getPtr().getCellRef().setPosition(pos);
            MWWorld::Ptr placed = placeObject(instance.getPtr(), store, pos);

            auto& stats = placed.getClass().getCreatureStats(placed);
            auto health = stats.getHealth();
            health.setCurrent(0.f);
            stats.setHealth(health);
            stats.setDeathAnimationFinished(true);

            if (auto* animation = getAnimation(placed))
                animation->runAnimation(0.f);

            if (startNpcRagdoll(placed, osg::Vec3f(0.f, 0.f, -1.f), std::nullopt, {}, false, false))
                ++ragdolled;
        }
        return ragdolled;
    }

    int World::placePropAtCamera(const ESM::RefId& id, int count, float distance)
    {
        if (count <= 0)
            return 0;
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            throw std::runtime_error("Brutal dynamic props are disabled");
        const MWWorld::Ptr player = getPlayerPtr();
        if (!player.isInCell())
            throw std::runtime_error("player not in a cell");

        MWWorld::ManualRef ref(mStore, id, 1);
        const MWWorld::ConstPtr sample = ref.getPtr();
        if (sample.getClass().isActor())
            throw std::runtime_error("object is an actor; use PlaceRagdoll");

        const unsigned int type = sample.getType();
        bool validType = (type == ESM::REC_MISC || type == ESM::REC_ALCH || type == ESM::REC_INGR
            || type == ESM::REC_BOOK || type == ESM::REC_APPA || type == ESM::REC_CLOT
            || type == ESM::REC_ARMO || type == ESM::REC_WEAP || type == ESM::REC_LOCK
            || type == ESM::REC_PROB || type == ESM::REC_REPA);
        if (type == ESM::REC_LIGH)
            validType = (sample.get<ESM::Light>()->mBase->mData.mFlags & ESM::Light::Carry) != 0;
        if (!validType)
            throw std::runtime_error("object is not a movable item");

        const auto* camera = mRendering->getCamera();
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        osg::Vec3f eye(camera->getViewPosition());
        osg::Vec3f forward = osg::Matrixf::transform3x3(camera->getViewMatrix(), osg::Vec3f(0.f, 0.f, -1.f));
        if ((eye - playerPos).length2() > 500.f * 500.f || forward.normalize() < 1e-4f)
        {
            const auto& rot = player.getRefData().getPosition().rot;
            eye = playerPos + osg::Vec3f(0.f, 0.f, 115.f);
            const float cp = std::cos(rot[0]);
            forward.set(std::sin(rot[2]) * cp, std::cos(rot[2]) * cp, -std::sin(rot[0]));
            forward.normalize();
        }

        const float requestedDist = std::max(0.f, distance);
        osg::Vec3f targetPos = eye + forward * requestedDist;
        if (requestedDist > 1.f)
        {
            constexpr int scenery = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
            const auto ray = mPhysics->castRay(eye, targetPos, scenery);
            if (ray.mHit)
            {
                const float hitDist = (ray.mHitPos - eye).length();
                const float pullback = std::min(24.f, hitDist * 0.5f);
                targetPos = eye + forward * std::max(0.f, hitDist - pullback);
            }
        }

        osg::Vec3f right = forward ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
            right.set(1.f, 0.f, 0.f);
        const osg::Vec3f up = right ^ forward;
        const float yaw = std::atan2(-forward.x(), -forward.y());

        const int nx = count > 9
            ? std::max(1, static_cast<int>(std::ceil(std::cbrt(static_cast<double>(count)))))
            : std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
        const int ny = count > 9 ? nx : (count + nx - 1) / nx;
        const int nz = count > 9 ? (count + nx * ny - 1) / (nx * ny) : 1;

        const bool exterior = player.getCell()->isExterior();
        const ESM::RefId worldspace = player.getCell()->getCell()->getWorldSpace();
        float spacing = 24.f;
        int activated = 0;

        for (int i = 0; i < count; ++i)
        {
            osg::Vec3f spawnPos = targetPos;
            if (count > 1)
            {
                const int ix = i % nx;
                const int iy = (i / nx) % ny;
                const int iz = i / (nx * ny);
                const float dx = (ix - 0.5f * (nx - 1)) * spacing;
                const float dy = (iy - 0.5f * (ny - 1)) * spacing;
                const float dz = (iz - 0.5f * (nz - 1)) * spacing;
                spawnPos += right * dx + up * dy + forward * dz;
            }

            ESM::Position pos{};
            pos.pos[0] = spawnPos.x();
            pos.pos[1] = spawnPos.y();
            pos.pos[2] = spawnPos.z();
            if (count > 1)
            {
                pos.rot[0] = 0.25f * std::sin(static_cast<float>(i) * 1.7f);
                pos.rot[1] = 0.25f * std::cos(static_cast<float>(i) * 2.3f);
                pos.rot[2] = yaw + static_cast<float>(i) * 0.6180339f * 2.f * static_cast<float>(osg::PI);
            }
            else
            {
                pos.rot[2] = yaw;
            }

            CellStore* store = player.getCell();
            if (exterior)
            {
                const ESM::ExteriorCellLocation cellIndex
                    = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1], worldspace);
                store = &mWorldModel.getExterior(cellIndex);
            }

            MWWorld::ManualRef instance(mStore, id, 1);
            instance.getPtr().getCellRef().setPosition(pos);
            MWWorld::Ptr placed = placeObject(instance.getPtr(), store, pos);

            if (i == 0 && count > 1 && mPhysics)
            {
                const osg::BoundingBox bb = mPhysics->getBoundingBox(placed);
                if (bb.valid())
                    spacing = std::clamp(bb.radius() * 2.1f, 16.f, 48.f);
            }

            if (mPhysics && mPhysics->wakeDynamicProp(placed))
                ++activated;
        }
        return activated;
    }

    bool World::startNpcRagdollImpl(const Ptr& ptr, const osg::Vec3f& kick,
        const std::optional<osg::Vec3f>& contact, std::string_view savedPose, bool fromSave, bool fitSavedPose,
        unsigned reconnectLimbs, bool requirePose)
    {
        // A lethal kick can finish an already fallen, living actor. Keep that
        // body's pose/momentum and deliver this contact once instead of rebuilding it.
        if (!fromSave && contact && Settings::game().mBrutalRagdoll && ptr != getPlayerPtr() && ptr.isInCell()
            && ptr.getRefData().isEnabled() && ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).isDead()
            && mPhysics->applyNpcRagdollKick(ptr, kick, *contact))
            return true;
        if (!canStartNpcRagdoll(ptr))
            return false;
        auto* animation = getAnimation(ptr);
        std::vector<std::string> boneNames;
        std::map<std::string, osg::Matrixf, std::less<>> bones;
        const auto* rig = MWPhysics::findCreatureRig(ptr);
        if (rig)
        {
            boneNames.reserve(rig->mParts.size());
            for (const auto& part : rig->mParts)
            {
                boneNames.push_back(part.mBone);
                bones.emplace(part.mBone, *animation->getBoneWorldMatrix(part.mBone));
            }
        }
        else
        {
            boneNames = MWPhysics::Ragdoll::getRequiredBones();
            for (const auto& name : boneNames)
                bones.emplace(name, *animation->getBoneWorldMatrix(name));
        }
        const auto connected = reconnectLimbs ? bones : MWPhysics::Ragdoll::BoneMatrices{};
        const auto liveRoot = bones.at(boneNames.front()).getTrans();
        using Pose = MWPhysics::Ragdoll::BonePose;
        MWPhysics::Ragdoll::BoneMatrices welded;
        const auto pose = !ptr.getRefData().mBrutalCorpsePositionRepaired && fromSave && !savedPose.empty()
            ? MWPhysics::Ragdoll::decodeBonePose(ptr, boneNames, savedPose, bones, fitSavedPose, &welded) : Pose::Rejected;
        const bool poseRestored = pose != Pose::Rejected;
        if (requirePose && !poseRestored)
            return false;
        if (poseRestored && reconnectLimbs && rig)
            MWPhysics::Ragdoll::reconnectCreatureLimbs(*rig, reconnectLimbs, connected, bones);
        using Spawn = MWPhysics::PhysicsSystem::RagdollSpawn;
        auto spawn = Spawn::Death;
        if (fromSave)
            spawn = pose == Pose::LegacyCreature ? Spawn::LegacyPose : poseRestored ? Spawn::SavedPose
                : savedPose.empty() ? Spawn::MissingPose : Spawn::RejectedPose;
        if (fromSave && mSeparatedCorpses.contains(ptr.getCellRef().getRefNum()))
        {
            // A display in another cell has no character collision body.
            // Never fall back to fitting it from an unrelated death pose
            // if the saved skeleton no longer matches the installed model.
            if (!poseRestored)
                return false;
            spawn = Spawn::Separated;
        }
        animation->beginRagdollPose();
        try
        {
            // Fit the collision hulls to the saved skin. The previous cell's
            // hands or boots may be the only parts touching the ground. Using
            // a death animation here would reshape them on every visit.
            if (poseRestored)
            {
                // Apply the local transforms before the world poses of
                // physical descendants. A death animation can scatter the
                // individual meshes of an otherwise connected skeleton.
                if (rig && fitSavedPose && welded.empty() && !rig->mWeldedBones.empty())
                {
                    // A legacy save contains only physical bones. A new
                    // death animation may have scattered their attached
                    // meshes even though the saved root is lying elsewhere.
                    const auto& root = rig->mParts.front();
                    const auto offset = liveRoot - bones.at(root.mBone).getTrans();
                    if (offset.length() > root.mRadius + root.mHalfLength && rig->hasScatteredMeshes(*animation))
                        for (const auto& bone : rig->mWeldedBones)
                            animation->setBoneLocalMatrix(bone.mBone, bone.mBindLocal);
                }
                for (const auto& [name, local] : welded)
                    animation->setBoneLocalMatrix(name, local);
                // Drive the skin root in the same frame as the pelvis before
                // fitting shapes. Rigid siblings of the pelvis otherwise
                // contribute vertices from the death animation on load.
                if (rig && rig->mSkinRoot)
                {
                    const auto& root = *rig->mSkinRoot;
                    animation->setBoneWorldMatrix(root.mBone, root.mInRoot * bones.at(rig->mParts.front().mBone));
                }
                if (rig && rig->mRootPoseIndex > 0 && rig->mRootPoseIndex < boneNames.size())
                    std::rotate(boneNames.begin(), boneNames.begin() + 1, boneNames.begin() + rig->mRootPoseIndex + 1);
                for (const auto& name : boneNames)
                    animation->setBoneWorldMatrix(name, bones.at(name));
            }
            mPhysics->createNpcRagdoll(ptr, bones, kick, contact, spawn, fitSavedPose && poseRestored && spawn != Spawn::Separated);
        }
        catch (...)
        {
            animation->endRagdollPose();
            throw;
        }
        ptr.getRefData().mBrutalCorpsePositionRepaired = false;
        return true;
    }

    bool World::startNpcDecapitation(const Ptr& ptr, const osg::Vec3f& kick, const osg::Vec3f& cutDirection,
        CutSource source)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        if (!ptr.getClass().isActor() || ptr == getPlayerPtr() || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead())
            return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation)
            return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        if (!caps.allowed || !caps.canDecapitate)
            return false;
        const bool freshCut = source != CutSource::Restore && cutDirection.length2() > 1e-6f;
        // Prepare and publish per-instance geometry within the same update action.
        // The next cull sees either a complete intact NPC or both closed cut surfaces.
        if (!animation->setHeadSevered(true))
        {
            // Unsupported cut geometry must not postpone the normal death handoff.
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, kick, std::nullopt, {}, !freshCut);
            return false;
        }
        osg::Vec3f cutVelocity;
        try
        {
            const auto existing = mPhysics->getNpcRagdollDynamics(ptr);
            if (existing.size() > 11 && existing[11].x() != 0.f)
                return true; // No second launch, spin, or random draw on scene retries.
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdoll(ptr, kick, std::nullopt, {}, !freshCut))
            {
                animation->setHeadSevered(false);
                return false;
            }
            osg::Vec3f headAngularImpulse;
            if (freshCut)
            {
                // DM Cut sets every remaining/fragment body's velocity to
                // 250 Source units/s along damage force, replacing old linear motion.
                // Use the guard-to-native NPC root-height scale from our importer.
                // On an already-lying corpse, apply a lighter local launch to the head only.
                constexpr float lengthScale = 1.84265547703229f;
                constexpr float torqueScale = (lengthScale / .0254f) * (lengthScale / .0254f)
                    * .017453292519943295f;
                cutVelocity = cutDirection;
                cutVelocity.normalize();
                cutVelocity *= corpseCut ? 110.f : (250.f * lengthScale);
                const float spinScale = corpseCut ? 0.40f : 1.f;
                for (int axis = 0; axis < 3; ++axis)
                    headAngularImpulse[axis] = Misc::Rng::deviate(0.f, 100000.f, mPrng) * torqueScale * spinScale;
            }
            // A zero direction restores a saved cut without launching the corpse again.
            if (!mPhysics->detachNpcRagdollHead(ptr, cutVelocity, headAngularImpulse, corpseCut,
                    source == CutSource::Restore))
            {
                animation->setHeadSevered(false);
                return false;
            }
        }
        catch (...)
        {
            animation->setHeadSevered(false);
            throw;
        }
        if (freshCut)
        {
            // Emit only after a fresh successful geometry/physics transaction.
            // Zero-direction save restores and already-detached retries bypass
            // this path; neither can produce another wound burst.
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalDeathVoiceInterrupt)
                {
                    ptr.getClass().getCreatureStats(ptr).mBrutalDeferredDeathVoiceTicks = 0;
                    MWBase::Environment::get().getSoundManager()->stopSay(ptr);
                }
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startCutBloodFlow(bloodScale);
                const auto surfaces = animation->getDecapitationSurfacesForAudit();
                if (surfaces.count("lowerCenter") && surfaces.count("lowerNormal")
                    && surfaces.count("upperCenter") && surfaces.count("upperNormal"))
                    mRendering->spawnBrutalDecapitation(surfaces.at("lowerCenter"), surfaces.at("lowerNormal"),
                        surfaces.at("upperCenter"), surfaces.at("upperNormal"), cutVelocity, bloodScale);
            }
            catch (const std::exception& error)
            {
                // A cosmetic resource failure must never roll back an already
                // detached physical head or restore the intact render model.
                Log(Debug::Warning) << "Could not emit decapitation blood: " << error.what();
            }
        }
        return true;
    }

    std::string World::getNpcBisectionPoseData(const Ptr& ptr) const
    { return mPhysics->getNpcBisectionPoseData(ptr); }

    bool World::startNpcBisection(const Ptr& ptr, const osg::Vec3f& kick, const osg::Vec3f& cutDirection,
        const std::string& savedPose, CutSource source)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        const bool freshCut = source != CutSource::Restore && savedPose.empty() && cutDirection.length2() > 1e-6f;
        const osg::Vec3f initialKick = savedPose.empty() ? kick : osg::Vec3f();
        if (!ptr.getClass().isActor() || ptr == getPlayerPtr() || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation) return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        if (!caps.allowed || !caps.canBisect) return false;
        if (!animation->setTorsoSevered(true))
        {
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !freshCut);
            return false;
        }
        osg::Vec3f velocity;
        std::map<std::string, osg::Vec3f> surfaces;
        try
        {
            surfaces = animation->getBisectionSurfacesForAudit();
            if (mPhysics->getNpcRagdollStatus(ptr).mTorsoDetached)
                return true;
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !freshCut))
            { animation->setTorsoSevered(false); return false; }
            osg::Vec3f separation;
            if (freshCut)
            {
                velocity = cutDirection;
                velocity.normalize();
                velocity *= corpseCut ? 90.f : (250.f * 1.84265547703229f);
                if (surfaces.count("lowerNormal"))
                    separation = surfaces.at("lowerNormal") * (corpseCut ? 55.f : 90.f);
            }
            if (!mPhysics->detachNpcRagdollTorso(ptr, velocity, separation, savedPose, corpseCut))
            { animation->setTorsoSevered(false); return false; }
        }
        catch (...)
        {
            if (!mPhysics->getNpcRagdollStatus(ptr).mTorsoDetached)
                animation->setTorsoSevered(false);
            throw;
        }
        if (freshCut)
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startBisectionBloodFlow(bloodScale);
                if (surfaces.count("lowerCenter") && surfaces.count("lowerNormal")
                    && surfaces.count("upperCenter") && surfaces.count("upperNormal"))
                    mRendering->spawnBrutalDecapitation(surfaces.at("lowerCenter"), surfaces.at("lowerNormal"),
                        surfaces.at("upperCenter"), surfaces.at("upperNormal"), velocity, bloodScale);
            }
            catch (const std::exception& error)
            { Log(Debug::Warning) << "Could not emit bisection blood: " << error.what(); }
        return true;
    }

    std::pair<std::string, std::string> World::getNpcLimbSeveringPoseData(const Ptr& ptr) const
    { return mPhysics->getNpcLimbSeveringPoseData(ptr); }

    std::string World::getNpcRagdollPoseData(const Ptr& ptr) const
    {
        return mPhysics ? mPhysics->getNpcRagdollPoseData(ptr) : std::string{};
    }

    RagdollStatus World::getNpcRagdollStatus(const Ptr& ptr) const
    {
        return mPhysics->getNpcRagdollStatus(ptr);
    }

    bool World::startNpcLimbSevering(const Ptr& ptr, unsigned mask, const osg::Vec3f& kick,
        const osg::Vec3f& cutDirection, const std::string& savedPose, CutSource source, std::string_view bonePose)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        if (!mask || (mask & ~15u) || !ptr.getClass().isActor() || ptr == getPlayerPtr()
            || !ptr.isInCell() || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation) return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        const unsigned physicalMask = mPhysics->getNpcRagdollStatus(ptr).mLimbsMask;
        const unsigned newMask = mask & ~physicalMask;
        if (!caps.allowed || (newMask & ~caps.mask()))
            return false;
        mask |= physicalMask;
        if (!newMask)
            return animation->setLimbsSevered(mask);
        const unsigned previousMask = animation->getSeveredLimbsMask();
        const bool fresh = source != CutSource::Restore && savedPose.empty() && cutDirection.length2() > 1e-6f;
        const osg::Vec3f initialKick = savedPose.empty() ? kick : osg::Vec3f();
        if (!animation->setLimbsSevered(mask))
        {
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !fresh);
            return false;
        }
        osg::Vec3f velocity;
        try
        {
            // LSP1/2 predate the separate connected assembly pose. Recover
            // the creature's spine and hip pivots from its companion RGB1.
            const bool legacy = ptr.getType() == ESM::REC_CREA && !savedPose.empty() && !bonePose.empty();
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdollImpl(ptr, initialKick, std::nullopt, legacy ? bonePose : std::string_view(),
                    !fresh, false, legacy ? mask : 0))
            { animation->setLimbsSevered(previousMask); return false; }
            if (fresh)
            {
                velocity = cutDirection;
                velocity.normalize();
                velocity *= 40.f;
            }
            if (!mPhysics->detachNpcRagdollLimbs(ptr, mask, velocity, savedPose, bonePose))
            { animation->setLimbsSevered(previousMask); return false; }
        }
        catch (...)
        {
            if (mPhysics->getNpcRagdollStatus(ptr).mLimbsMask != mask) animation->setLimbsSevered(previousMask);
            throw;
        }
        if (fresh)
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startLimbSeveringBloodFlow(bloodScale);
                const auto surfaces = animation->getLimbSeveringSurfacesForAudit();
                for (const auto& [bit, prefix] : std::array<std::pair<unsigned, std::string>, 4>{{
                    {1u,"leftLeg"}, {2u,"rightLeg"}, {4u,"leftArm"}, {8u,"rightArm"}}})
                {
                    if (!(newMask & bit)) continue;
                    if (surfaces.count(prefix+"StumpCenter") && surfaces.count(prefix+"StumpNormal")
                        && surfaces.count(prefix+"FragmentCenter") && surfaces.count(prefix+"FragmentNormal"))
                        mRendering->spawnBrutalDecapitation(surfaces.at(prefix+"StumpCenter"),
                            surfaces.at(prefix+"StumpNormal"), surfaces.at(prefix+"FragmentCenter"),
                            surfaces.at(prefix+"FragmentNormal"), velocity, bloodScale);
                }
            }
            catch (const std::exception& error)
            { Log(Debug::Warning) << "Could not emit severed-limb blood: " << error.what(); }
        return true;
    }

    bool World::throwPlayer(const Ptr& attacker, const osg::Vec3f& velocity)
    {
        return mPhysics->throwPlayer(attacker, velocity);
    }

    bool World::applyNpcKick(const Ptr& ptr, const osg::Vec3f& kick, const Ptr& attacker, bool knockDown,
        bool slideTrip, const std::optional<osg::Vec3f>& impactPoint)
    {
        if (MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcKick(ptr, kick, attacker, false, knockDown, slideTrip, impactPoint);
    }
    bool World::applyNpcMeleeLedgePush(const Ptr& ptr, const osg::Vec3f& velocity, const Ptr& attacker)
    {
        if (ptr.isEmpty() || !ptr.getClass().isActor() || MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcMeleeLedgePush(ptr, velocity, attacker);
    }
    int World::getNpcKickHazardBehind(const Ptr& ptr, const osg::Vec3f& direction) const
    {
        if (ptr.isEmpty() || !ptr.getClass().isActor() || MWMechanics::isPairedHitProtected(ptr))
            return 0;
        return mPhysics->getNpcKickHazardBehind(ptr, direction);
    }

    bool World::applyNpcSuperKick(const Ptr& ptr, const osg::Vec3f& kick, const Ptr& attacker, std::uint64_t kickId,
        const std::optional<osg::Vec3f>& impactPoint)
    {
        if (MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcSuperKick(ptr, kick, attacker, kickId, impactPoint);
    }

    struct World::StrikeContact
    {
        enum class Kind { None, Actor, Ragdoll, Loose, Furniture, Wall };

        Kind mKind = Kind::None;
        float mFraction = 2.f;
        Ptr mTarget;
        osg::Vec3f mPoint;
        std::size_t mPart = 0;
        bool mHead = false;
    };

    struct World::StrikePath
    {
        osg::Vec3f mFrom, mTo;
        osg::Vec3f mVelocity; // World-space motion of the boot or shield, without sweep padding.
        float mSoleDrop = 0.f; // Extra downward sole reach for prone bodies/low actors on slopes (never hits floor).
    };

    // Share coarse bounds across all paths and contacts of this frame.
    struct World::StrikeItems
    {
        std::span<const StrikePath> mPaths;
        std::vector<ConstPtr> mIgnore;
        std::vector<std::pair<Ptr, osg::BoundingBox>> mNearby;
        bool mReady = false;
        bool mCheckActors = true;
        float mSoleDrop = 0.f;
    };

    World::StrikeContact World::sweepPlayerStrike(const Ptr& player, const osg::Vec3f& origin,
        const osg::Vec3f& from, const osg::Vec3f& to, float radius, bool ragdolls, bool props,
        StrikeItems& items) const
    {
        if (auto* sweepDebug = mRendering ? mRendering->getWeaponSweepDebug() : nullptr;
            sweepDebug && sweepDebug->isEnabled())
            sweepDebug->recordKickBootCollider(from, to, radius, items.mSoleDrop);
        const osg::Vec3f rawDelta = to - from;
        const auto fractionAlong = [&](const MWPhysics::RayCastingResult& hit) {
            // Jolt reports the point on the target. Reconstruct the centre of
            // the sphere at impact to compare it with the other sweeps.
            const osg::Vec3f center = hit.mHitPos + hit.mHitNormal * radius;
            return std::clamp(((center - from) * rawDelta) / std::max(rawDelta.length2(), 1e-8f), 0.f, 1.f);
        };

        const auto hasStaticLos = [&](const osg::Vec3f& targetPt, const Ptr& targetObj) {
            const osg::Vec3f delta = targetPt - origin;
            const float dist = delta.length();
            if (dist <= 3.f)
                return true;
            const osg::Vec3f dest = origin + delta * ((dist - std::min(dist * 0.12f, 2.5f)) / dist);
            items.mIgnore.push_back(targetObj);
            const auto hit = mPhysics->castRay(origin, dest, items.mIgnore, {}, MWPhysics::Layers::SCENERY);
            items.mIgnore.pop_back();
            if (!hit.mHit || hit.mHitObject == targetObj)
                return true;
            if (!hit.mHitObject.isEmpty() && mPhysics->canHoldObject(hit.mHitObject)
                && !hit.mHitObject.getClass().isActor() && getSceneryMass(hit.mHitObject) == 0.f)
                return true;
            return false;
        };

        const Ptr held = mPhysics->getHeldObject();
        const std::array<MWWorld::ConstPtr, 1> ignorePlayer{ player };

        // 1. Living actors along the strike path.
        bool hasActor = false;
        float fracActor = 2.f;
        Ptr actorTarget;
        osg::Vec3f actorContact;
        if (items.mCheckActors)
        {
            auto hit = mPhysics->castSphere(from, to, radius,
                MWPhysics::Layers::ACTOR, 0xff, ignorePlayer);
            if (!hit.mHit && items.mSoleDrop > 0.f)
            {
                const osg::Vec3f drop(0.f, 0.f, -items.mSoleDrop);
                hit = mPhysics->castSphere(from + drop, to + drop, radius,
                    MWPhysics::Layers::ACTOR, 0xff, ignorePlayer);
            }
            if (hit.mHit && !hit.mHitObject.isEmpty() && hit.mHitObject != player
                && hit.mHitObject.getClass().isActor()
                && !hit.mHitObject.getClass().getCreatureStats(hit.mHitObject).isDead()
                && !MWMechanics::isPairedHitProtected(hit.mHitObject)
                && hasStaticLos(hit.mHitPos, hit.mHitObject))
            {
                hasActor = true;
                actorTarget = hit.mHitObject;
                actorContact = hit.mHitPos;
                fracActor = fractionAlong(hit);
            }
        }

        // 2. Ragdolls (corpses, severed heads, living ragdolls) via true 3D Jolt sphere sweep.
        bool hasRagdoll = false;
        float fracRagdoll = 2.f;
        Ptr ragdollTarget;
        std::size_t ragdollPart = 0;
        osg::Vec3f ragdollContact;
        bool ragdollHead = false;
        if (ragdolls && items.mCheckActors)
        {
            float frac = mPhysics->sweepKickRagdoll(origin, from, to, radius,
                ragdollTarget, ragdollPart, ragdollContact, ragdollHead);
            if (frac < 0.f && items.mSoleDrop > 0.f)
            {
                const osg::Vec3f drop(0.f, 0.f, -items.mSoleDrop);
                frac = mPhysics->sweepKickRagdoll(origin, from + drop, to + drop, radius,
                    ragdollTarget, ragdollPart, ragdollContact, ragdollHead);
            }
            if (frac >= 0.f && !ragdollTarget.isEmpty())
            {
                hasRagdoll = true;
                fracRagdoll = frac;
            }
        }

        // 3. Jolt world, movable scenery, already-dynamic props, doors, walls, and floor.
        bool hasSceneryProp = false;
        float fracSceneryProp = 2.f;
        Ptr sceneryPropTarget;
        osg::Vec3f sceneryPropContact;
        bool sceneryPropIsFurniture = false;

        bool hasWall = false;
        float fracWall = 2.f;
        osg::Vec3f wallContact;

        {
            const auto hit = mPhysics->castSphere(from, to, radius,
                MWPhysics::Layers::SCENERY | MWPhysics::Layers::DYNAMIC_WORLD, 0xff, items.mIgnore);
            if (hit.mHit)
            {
                const float frac = fractionAlong(hit);
                const Ptr obj = hit.mHitObject;
                const bool isDynamicItem = !obj.isEmpty() && obj != held && props
                    && obj.getClass().isItem(obj) && mPhysics->canHoldObject(obj);
                const bool isMovableScenery = !obj.isEmpty() && obj != held && props
                    && !isDynamicItem && getSceneryMass(obj) > 0.f;
                if (isDynamicItem || isMovableScenery)
                {
                    hasSceneryProp = true;
                    fracSceneryProp = frac;
                    sceneryPropTarget = obj;
                    sceneryPropContact = hit.mHitPos;
                    sceneryPropIsFurniture = isMovableScenery;
                }
                else
                {
                    const bool isDoorOrCont = !obj.isEmpty()
                        && (obj.getType() == ESM::REC_DOOR || obj.getType() == ESM::REC_CONT);
                    const bool isWalkableTerrain = (hit.mCollisionGroup & MWPhysics::Layers::HEIGHTMAP) != 0
                        && hit.mHitNormal.z() >= 0.45f;
                    if (isDoorOrCont || (!isWalkableTerrain && hit.mHitNormal.z() < 0.75f))
                    {
                        hasWall = true;
                        fracWall = frac;
                        wallContact = hit.mHitPos;
                    }
                }
            }
        }

        // 4. Untouched active-cell loose inventory items (no Jolt body until first impulse).
        bool hasLoose = hasSceneryProp && !sceneryPropIsFurniture;
        float fracLoose = hasLoose ? fracSceneryProp : 2.f;
        Ptr looseTarget = hasLoose ? sceneryPropTarget : Ptr();
        osg::Vec3f looseContact = hasLoose ? sceneryPropContact : osg::Vec3f();
        if (props)
        {
            const osg::Vec3f seg = to - from;
            const osg::Vec3f pad(radius, radius, radius);
            constexpr float range = 115.f;
            constexpr float range2 = range * range;
            osg::Vec3f pathsMin(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max());
            osg::Vec3f pathsMax(std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest());
            for (const auto& path : items.mPaths)
            {
                for (int axis = 0; axis < 3; ++axis)
                {
                    pathsMin[axis] = std::min(pathsMin[axis], path.mTo[axis]);
                    pathsMax[axis] = std::max(pathsMax[axis], path.mTo[axis]);
                }
            }
            const osg::Vec3f queryMin = pathsMin - osg::Vec3f(range, range, range);
            const osg::Vec3f queryMax = pathsMax + osg::Vec3f(range, range, range);
            const auto testItem = [&](const Ptr& item, const osg::BoundingBox& bounds) {
                const osg::Vec3f bmin = bounds._min - pad;
                const osg::Vec3f bmax = bounds._max + pad;
                float tMin = 0.f, tMax = 1.f;
                for (int axis = 0; axis < 3; ++axis)
                {
                    const float d = seg[axis];
                    if (std::abs(d) < 1e-6f)
                    {
                        if (from[axis] < bmin[axis] || from[axis] > bmax[axis])
                            return;
                    }
                    else
                    {
                        float t1 = (bmin[axis] - from[axis]) / d;
                        float t2 = (bmax[axis] - from[axis]) / d;
                        if (t1 > t2)
                            std::swap(t1, t2);
                        tMin = std::max(tMin, t1);
                        tMax = std::min(tMax, t2);
                        if (tMin > tMax)
                            return;
                    }
                }
                // Empty corners of the broad-phase box (e.g. at the neck of
                // a bottle) cannot receive an impulse. Active bodies have
                // already been swept in the world query.
                if (tMin >= fracLoose || mPhysics->getDynamicMass(item) > 0.f
                    || std::ranges::find(items.mIgnore, item) != items.mIgnore.end())
                    return;
                osg::Vec3f contact;
                const float fraction = mPhysics->sweepKickItem(item, from, to, radius, contact);
                if (fraction < 0.f || fraction >= fracLoose || !hasStaticLos(contact, item))
                    return;
                hasLoose = true;
                looseTarget = item;
                looseContact = contact;
                fracLoose = fraction;
            };
            const auto visitItem = [&](const Ptr& item) {
                if (item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                    || !item.getRefData().getBaseNode())
                    return true;
                const osg::Vec3f approx = item.getRefData().getPosition().asVec3();
                if (approx.x() < queryMin.x() || approx.x() > queryMax.x()
                    || approx.y() < queryMin.y() || approx.y() > queryMax.y()
                    || approx.z() < queryMin.z() || approx.z() > queryMax.z())
                    return true;
                if (std::ranges::none_of(items.mPaths,
                        [&](const auto& path) { return (approx - path.mTo).length2() <= range2; }))
                    return true;
                if (item.getType() == ESM::REC_LIGH)
                {
                    const auto* light = item.get<ESM::Light>()->mBase;
                    if (!light || !(light->mData.mFlags & ESM::Light::Carry))
                        return true;
                }
                if (!mPhysics->canHoldObject(item))
                    return true;
                const auto bounds = mRendering->getCullSafeBoundingBox(item);
                if (!bounds.valid())
                    return true;
                items.mNearby.emplace_back(item, bounds);
                return true;
            };
            if (!items.mReady)
            {
                constexpr float cellMargin = 256.f;
                const float cellSize = static_cast<float>(Constants::CellSizeInUnits);
                for (CellStore* cell : mWorldScene->getActiveCells())
                {
                    if (cell->isExterior())
                    {
                        const float cellMinX = static_cast<float>(cell->getCell()->getGridX()) * cellSize;
                        const float cellMinY = static_cast<float>(cell->getCell()->getGridY()) * cellSize;
                        if (pathsMax.x() + cellMargin < cellMinX || pathsMin.x() - cellMargin > cellMinX + cellSize
                            || pathsMax.y() + cellMargin < cellMinY || pathsMin.y() - cellMargin > cellMinY + cellSize)
                            continue;
                    }
                    cell->forEachType<ESM::Book>(visitItem);
                    cell->forEachType<ESM::Miscellaneous>(visitItem);
                    cell->forEachType<ESM::Potion>(visitItem);
                    cell->forEachType<ESM::Ingredient>(visitItem);
                    cell->forEachType<ESM::Apparatus>(visitItem);
                    cell->forEachType<ESM::Clothing>(visitItem);
                    cell->forEachType<ESM::Armor>(visitItem);
                    cell->forEachType<ESM::Weapon>(visitItem);
                    cell->forEachType<ESM::Lockpick>(visitItem);
                    cell->forEachType<ESM::Probe>(visitItem);
                    cell->forEachType<ESM::Repair>(visitItem);
                    cell->forEachType<ESM::Light>(visitItem);
                }
                items.mReady = true;
            }
            for (const auto& [item, bounds] : items.mNearby)
                if ((item.getRefData().getPosition().asVec3() - to).length2() <= range2)
                    testItem(item, bounds);
        }

        const bool hasFurniture = hasSceneryProp && sceneryPropIsFurniture;
        const float fracFurniture = hasFurniture ? fracSceneryProp : 2.f;

        // Pick earliest dynamic target (tie-break within 0.05 fraction: Actor > Ragdoll > LooseItem > Furniture).
        using Winner = StrikeContact::Kind;
        Winner winner = Winner::None;
        float bestScore = 2.f;
        float bestRawFrac = 2.f;
        auto consider = [&](Winner kind, bool valid, float frac, float bias) {
            if (!valid)
                return;
            const float score = frac + bias;
            if (winner == Winner::None || score < bestScore)
            {
                winner = kind;
                bestScore = score;
                bestRawFrac = frac;
            }
        };
        consider(Winner::Actor, hasActor, fracActor, -0.05f);
        consider(Winner::Ragdoll, hasRagdoll, fracRagdoll, -0.03f);
        consider(Winner::Loose, hasLoose, fracLoose, -0.01f);
        consider(Winner::Furniture, hasFurniture, fracFurniture, 0.f);

        if (hasWall && (winner == Winner::None || fracWall + 0.02f < bestRawFrac))
            return { Winner::Wall, fracWall, {}, wallContact };
        if (winner == Winner::Actor)
            return { winner, bestRawFrac, actorTarget, actorContact };
        if (winner == Winner::Ragdoll)
            return { winner, bestRawFrac, ragdollTarget, ragdollContact, ragdollPart, ragdollHead };
        if (winner == Winner::Furniture)
            return { winner, bestRawFrac, sceneryPropTarget, sceneryPropContact };
        if (winner == Winner::Loose)
            return { winner, bestRawFrac, looseTarget, looseContact };
        return {};
    }

    bool World::executePlayerKickBootSweep(const PlayerKickSweepInput& input)
    {
        const Ptr player = getPlayerPtr();
        if (player.isEmpty() || !player.isInCell() || !mPhysics)
            return false;

        const osg::Vec3f rawDelta = input.mCurrBoot - input.mPrevBoot;
        const float yaw = player.getRefData().getPosition().rot[2];
        const osg::Vec3f aimHoriz(std::sin(yaw), std::cos(yaw), 0.f);
        const float along = rawDelta * aimHoriz;
        const float vert = rawDelta.z();
        const float dt = std::max(input.mDt, 1e-4f);
        const float speedAlong = along / dt;
        const float speedVert = vert / dt;

        if (speedAlong < 35.f)
            return false;

        // Near the floor, lowering the heel is still part of the windup.
        // Test the forward stroke, including downward/rising transitions as the
        // leg extends over flat or gently sloped ground.
        const bool drivingForward = input.mKickTime >= 0.21f
            && speedVert <= 0.85f * speedAlong && speedVert >= -1.2f * speedAlong;
        if (input.mKickElevRad <= osg::DegreesToRadians(-57.f) && !drivingForward)
            return false;

        // Shallower swings can strike elevated objects on the way out.
        // Avoid hitting actors on the initial knee lift.
        const bool checkActors = input.mKickElevRad >= osg::DegreesToRadians(-40.f)
            || speedVert <= 0.f || drivingForward;
        if (!input.mDynamicProps && !checkActors)
            return false;

        const auto* baseNode = player.getRefData().getBaseNode();
        const float heightScale = baseNode ? std::clamp(baseNode->getScale().z(), 0.7f, 1.4f) : 1.f;

        // The boot sample is halfway between ankle and toe. Allow generous
        // forward/vertical collider forgiveness on low floor kicks so prone
        // bodies and floor props connect reliably without distorting leg/pelvis
        // anatomy, while keeping lateral width tight enough to miss beside-boot props.
        const float extension = std::clamp((input.mKickTime - 0.18f) / 0.09f, 0.f, 1.f);
        const float downward = std::clamp(
            (-input.mKickElevRad - osg::DegreesToRadians(35.f)) / osg::DegreesToRadians(20.f), 0.f, 1.f);
        const float groundExtra = std::clamp(
            (-input.mKickElevRad - osg::DegreesToRadians(40.f)) / osg::DegreesToRadians(12.f), 0.f, 1.f);
        const float bootRadius = 8.5f * heightScale;
        const float toeReach = (8.f + 4.f * downward + 11.f * groundExtra) * heightScale * extension;
        const float soleDrop = 10.f * groundExtra * heightScale;
        const StrikePath path{ input.mPrevBoot, input.mCurrBoot + aimHoriz * toeReach, rawDelta / dt, soleDrop };
        return processPlayerStrike(player, input.mHipWorld, std::span(&path, 1), bootRadius, input,
            false, checkActors);
    }

    bool World::processPlayerStrike(const Ptr& player, const osg::Vec3f& origin, std::span<const StrikePath> paths,
        float radius, const PlayerKickSweepInput& input, bool bash, bool checkActors)
    {
        using Kind = StrikeContact::Kind;
        auto& contacts = bash ? mPlayer->mShieldBash->mContacts : mPlayer->mKickContacts;
        StrikeItems items{ paths, { player }, {} };
        for (const auto& id : contacts.mProps)
            if (const auto item = mWorldModel.getPtr(id); !item.isEmpty())
                items.mIgnore.push_back(item);

        // A prop absorbs one impulse. Continue this segment and subsequent
        // frames, without repeating combat damage or the Lua action result.
        bool struck = false;
        while (true)
        {
            items.mCheckActors = checkActors && !contacts.mHitActor;
            StrikeContact first;
            osg::Vec3f velocity;
            for (const auto& path : paths)
            {
                items.mSoleDrop = path.mSoleDrop;
                const auto hit = sweepPlayerStrike(player, origin, path.mFrom, path.mTo, radius,
                    input.mRagdollEnabled, input.mDynamicProps, items);
                if (contacts.mResolved && hit.mKind == Kind::Wall)
                    continue;
                if (hit.mFraction < first.mFraction)
                {
                    first = hit;
                    velocity = path.mVelocity;
                }
            }
            if (first.mKind == Kind::None)
                break;

            const bool prop = first.mKind == Kind::Furniture || first.mKind == Kind::Loose;
            if (prop)
            {
                if (std::ranges::find(items.mIgnore, first.mTarget) != items.mIgnore.end())
                    break;
                items.mIgnore.push_back(first.mTarget);
            }
            else if (first.mKind == Kind::Actor || first.mKind == Kind::Ragdoll)
                contacts.mHitActor = true;

            const float speed = velocity.normalize();
            if (!resolvePlayerStrike(player, first, velocity, speed, input, bash, contacts.mResolved))
                continue;
            contacts.mResolved = true;
            struck = true;
            if (prop)
            {
                mWorldModel.registerPtr(first.mTarget);
                contacts.mProps.push_back(first.mTarget.getCellRef().getRefNum());
            }
            if (!input.mDynamicProps)
                break;
        }
        return struck;
    }

    void World::updatePlayerShieldBash(MWRender::NpcAnimation& animation)
    {
        auto& pending = mPlayer->mShieldBash;
        if (!pending || mTimeManager->isPaused())
            return;

        const Ptr player = getPlayerPtr();
        const auto& stats = player.getClass().getCreatureStats(player);
        const auto& inventory = player.getClass().getInventoryStore(player);
        const auto shield = inventory.getSlot(InventoryStore::Slot_CarriedLeft);
        const float time = animation.getCurrentTime("brutal_shieldbash");
        if (time < 0.f || time < pending->mPreviousTime || stats.isDead() || stats.isParalyzed()
            || stats.getKnockedDown() || stats.mBrutalClinchActive || stats.mBrutalCarryingObject
            || isSwimming(player) || shield == inventory.end() || shield->getType() != ESM::REC_ARMO
            || shield->getCellRef().getRefId() != pending->mShield)
        {
            pending.reset();
            return;
        }

        // The authored thrust follows the chamber at 0.15 s and ends at the 0.30 s impact.
        // Use animation time so the same window applies during slow motion.
        if (time < 0.1f || time == pending->mPreviousTime)
            return;
        if (time > 0.38f)
        {
            if (!pending->mContacts.mResolved)
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    player, "bash-miss", {}, {}, {}, 0, false, false);
            pending.reset();
            return;
        }

        const auto& pose = player.getRefData().getPosition();
        const osg::Vec3f position = pose.asVec3();
        const osg::Vec3f horizontal(std::sin(pose.rot[2]), std::cos(pose.rot[2]), 0.f);
        const float pitch = pose.rot[0];
        const osg::Vec3f forward = horizontal * std::cos(pitch) - osg::Vec3f(0, 0, std::sin(pitch));
        const osg::Vec3f up = horizontal * std::sin(pitch) + osg::Vec3f(0, 0, std::cos(pitch));

        // Use the same projected mesh as projectile blocking. Track the leading surface
        // across the face and both edges of each shield.
        auto triangles = animation.getProjectileShieldTriangles();
        if (triangles.empty())
            return;
        const osg::Vec3f right(horizontal.y(), -horizontal.x(), 0.f);
        float low = std::numeric_limits<float>::max(), high = std::numeric_limits<float>::lowest();
        float left = low, rightmost = high;
        for (const auto& triangle : triangles)
            for (const auto& vertex : triangle)
            {
                const float x = (vertex - position) * right;
                left = std::min(left, x);
                rightmost = std::max(rightmost, x);
                const float h = (vertex - position) * up;
                low = std::min(low, h);
                high = std::max(high, h);
            }
        if (!(high > low))
            return;

        const float radius = std::clamp((high - low) / 5.f, 4.f, 12.f);
        const float dt = time - pending->mPreviousTime;
        const auto movement = position - pending->mPreviousPosition;
        if (time >= 0.15f && dt > 0.f && movement.length2() < 96.f * 96.f
            && pending->mPreviousTriangles.size() == triangles.size())
        {
            std::array<StrikePath, 9> paths;
            std::size_t count = 0;
            for (std::size_t i = 0; i < paths.size(); ++i)
            {
                const float height = low + (high - low) * (i % 3 + 0.5f) / 3.f;
                const float x = left + (rightmost - left) * (i / 3 + 0.5f) / 3.f;
                float best = std::numeric_limits<float>::lowest();
                osg::Vec3f from, to;
                for (std::size_t t = 0; t < triangles.size(); ++t)
                {
                    for (std::size_t v = 0; v < triangles[t].size(); ++v)
                    {
                        const auto& vertex = triangles[t][v];
                        const osg::Vec3f rel = vertex - position;
                        const float distance = rel * up - height;
                        const float across = rel * right - x;
                        const float score = rel * forward - (distance * distance + across * across) / radius;
                        if (score > best)
                        {
                            best = score;
                            // Follow the same vertex across both poses. Switching
                            // the leading vertex must never create velocity.
                            from = pending->mPreviousTriangles[t][v];
                            to = vertex;
                        }
                    }
                }
                const auto delta = to - from;
                if ((delta - movement) * forward <= 10.f * dt || delta.length2() < 1e-8f)
                    continue;
                const auto inset = forward * (radius * 0.4f);
                const auto end = to - inset;
                const auto active = std::span(paths).first(count);
                if (std::ranges::none_of(active, [&](const StrikePath& path) { return path.mTo == end; }))
                    paths[count++] = { from - inset, end, delta / dt };
            }
            if (count > 0)
            {
                PlayerKickSweepInput input;
                input.mPushSpeed = pending->mPushSpeed;
                input.mRagdollKickSpeed = pending->mPushSpeed;
                input.mCombatSounds = false; // The player script selects wood or metal.
                input.mRagdollEnabled = pending->mRagdolls;
                input.mDynamicProps = pending->mDynamicProps;
                const osg::Vec3f origin = position + osg::Vec3f(0, 0, 88.f);
                processPlayerStrike(player, origin, std::span(paths).first(count), radius, input, true, true);
            }
        }
        pending->mPreviousPosition = position;
        pending->mPreviousTriangles = std::move(triangles);
        pending->mPreviousTime = time;
    }

    bool World::resolvePlayerStrike(const Ptr& player, const StrikeContact& hit, const osg::Vec3f& direction,
        float speed, const PlayerKickSweepInput& input, bool bash, bool secondary)
    {
        using Winner = StrikeContact::Kind;
        const auto winner = hit.mKind;
        const auto& target = hit.mTarget;
        const auto& contact = hit.mPoint;
        MWBase::LuaManager* lua = MWBase::Environment::get().getLuaManager();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();

        // Preserve the measured direction. Limit velocity spikes from long
        // frames and soften the effect of shield rotation on actor launches.
        const float impactSpeed = std::min(speed, 600.f);
        const float strength = bash ? 1.8f * impactSpeed / (impactSpeed + 100.f) : impactSpeed / 400.f;

        if (winner == Winner::Wall)
        {
            if (!secondary && input.mCombatSounds && sndMgr)
                sndMgr->playSound3D(contact, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            if (lua)
                lua->playerKickResolved(player, bash ? "bash-wall" : "wall", Ptr(), contact, direction, 0, false, false);
            return true;
        }

        if (winner == Winner::Actor)
        {
            bool superAccepted = false;
            if (!bash && input.mSuperKickId != 0)
            {
                const float superSpeed = std::min(input.mSuperKickSpeed * strength, 999.5f);
                const osg::Vec3f superVel = direction * superSpeed;
                superAccepted = applyNpcSuperKick(target, superVel, player, input.mSuperKickId, contact);
                if (superAccepted)
                {
                    if (lua)
                    {
                        lua->playerKickActorHit(player, target, contact, superVel,
                            input.mSuperKickHealthDamage, input.mFatigueDamage, true, true);
                        lua->playerKickResolved(player, "hit", target, contact, direction,
                            input.mSuperKickId, true, false, secondary);
                    }
                    return true;
                }
            }

            if (!bash && !input.mKickAlwaysRagdoll
                && MWMechanics::tryBlockPlayerKickWithShield(player, target, direction, contact))
            {
                if (lua && (!secondary || input.mSuperKickId != 0))
                    lua->playerKickResolved(player, "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
                return true;
            }
            if (!bash && !input.mKickAlwaysRagdoll
                && MWMechanics::tryBraceCounterAgainstPlayerKick(player, target, direction, contact))
            {
                if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(target)))
                    anim->addHitImpulse(contact, direction, -1, 1.0f, player.getRefData().getPosition().asVec3());
                if (lua && (!secondary || input.mSuperKickId != 0))
                    lua->playerKickResolved(player, "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
                return true;
            }

            const auto& stats = target.getClass().getCreatureStats(target);
            bool fall = input.mKickAlwaysRagdoll
                || (stats.mBrutalNpcLeapDrop && !isOnGround(target));
            if (!fall && MWMechanics::isBrutalWoundedNpc(target))
                fall = Misc::Rng::rollClosedProbability(getPrng()) < 0.3f;

            const osg::Vec3f kickVel = direction * (input.mPushSpeed * strength);
            const bool ragdolled = applyNpcKick(target, kickVel, player, fall, false, contact);
            if (!ragdolled)
            {
                if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(target)))
                    anim->addHitImpulse(contact, direction, -1, 1.35f, player.getRefData().getPosition().asVec3());
            }
            if (lua)
            {
                if (!bash)
                    lua->playerKickActorHit(player, target, contact, kickVel,
                        input.mHealthDamage, input.mFatigueDamage, false, ragdolled);
                if (!secondary || bash || input.mSuperKickId != 0)
                    lua->playerKickResolved(player, bash ? "bash-hit" : "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
            }
            return true;
        }

        if (winner == Winner::Ragdoll)
        {
            const osg::Vec3f vel = direction * (input.mRagdollKickSpeed * strength);
            if (!mPhysics->applyNpcRagdollKickPart(target, hit.mPart, vel, contact))
                return false;
            if (lua)
            {
                lua->playerKickRagdollHit(target, hit.mHead, contact, direction, hit.mPart);
                if (!secondary)
                    lua->playerKickResolved(player, bash ? "bash-ragdoll" : (hit.mHead ? "ragdoll-head" : "ragdoll"),
                        target, contact, direction, 0, false, hit.mHead);
            }
            return true;
        }

        if (winner == Winner::Furniture || winner == Winner::Loose)
        {
            const bool furniture = winner == Winner::Furniture;
            const float weight = furniture ? 0.f : std::max(0.f, target.getClass().getWeight(target));
            float mass = furniture ? getSceneryMass(target) : mPhysics->getDynamicMass(target);
            if (!furniture && mass <= 0.f)
                mass = std::clamp(weight * 0.5f, 0.25f, 50.f);
            if (mass <= 0.f)
                return false;

            // J = (1 + restitution) * reduced mass * speed. The striking
            // mass includes the limb behind the boot or shield.
            const float strikingMass = bash ? 9.f : 12.f;
            const float reducedMass = strikingMass * mass / (strikingMass + mass);
            constexpr float restitution = 0.25f;
            const float impulse = (1.f + restitution) * reducedMass * impactSpeed;
            try
            {
                applyObjectImpulse(target, direction * impulse, mass, contact);
            }
            catch (const std::exception&)
            {
                return false;
            }
            if (!secondary && input.mCombatSounds && sndMgr)
                sndMgr->playSound3D(contact, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            if (!secondary && lua)
                lua->playerKickResolved(player, bash ? "bash-prop" : "prop", target, contact, direction, 0, false, false);
            return true;
        }

        return false;
    }
    std::map<std::string, double> World::getNpcSuperKickState(const Ptr& ptr) const
    { return mPhysics->getNpcSuperKickState(ptr); }
    std::vector<osg::Vec3f> World::getNpcRagdollDynamics(const Ptr& ptr) const
    { return mPhysics->getNpcRagdollDynamics(ptr); }

    bool World::isNpcGroundedRagdoll(const Ptr& ptr) const
    { return mPhysics->isNpcGroundedRagdoll(ptr); }

    MWWorld::RagdollState World::getNpcRagdollState(const Ptr& ptr) const
    {
        return mPhysics->getNpcRagdollState(ptr);
    }

    std::map<std::string, double> World::getNpcRagdollEnhancementState(const Ptr& ptr) const
    { return mPhysics->getNpcRagdollEnhancementState(ptr); }

    osg::Vec3f World::getLooseEquipmentPosition(const Ptr& item) const
    {
        // A dropped weapon's mesh origin can be below the floor or
        // above knee height even while the shaft lies flat. Use the
        // same point for pursuit, the reach ray and the pickup clip.
        if (const auto* object = mPhysics->getObject(item); object && object->isDynamic())
            return Misc::Convert::toOsg(object->getCollisionObject()->GetCenterOfMassPosition());
        return item.getRefData().getPosition().asVec3();
    }

    void World::getLooseEquipmentInRange(const osg::Vec3f& center, float radius, std::vector<Ptr>& out)
    {
        const float radius2 = radius * radius;
        const auto visit = [&](const Ptr& item) {
            if (item.getCellRef().getCount() > 0 && item.getRefData().isEnabled()
                && item.getRefData().getBaseNode()
                && (getLooseEquipmentPosition(item) - center).length2() <= radius2)
                out.push_back(item);
            return true;
        };
        for (CellStore* cell : mWorldScene->getActiveCells())
        {
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Armor>(visit);
        }
    }

    void World::releaseNpcRagdollEquipment(const Ptr& ptr, bool afterKnockdown)
    {
        releaseNpcEquipment(ptr, afterKnockdown, nullptr);
    }

    bool World::disarmNpcWeapon(const Ptr& ptr, const osg::Vec3f& velocity)
    {
        return releaseNpcEquipment(ptr, false, &velocity, InventoryStore::Slot_CarriedRight);
    }

    bool World::disarmNpcShield(const Ptr& ptr, const osg::Vec3f& velocity)
    {
        return releaseNpcEquipment(ptr, false, &velocity, InventoryStore::Slot_CarriedLeft);
    }

    bool World::releaseNpcEquipment(
        const Ptr& ptr, bool afterKnockdown, const osg::Vec3f* disarmVelocity, int disarmSlot)
    {
        const bool wristDrop = disarmVelocity && ptr.getClass().isNpc()
            && ptr.getClass().getCreatureStats(ptr).mWristWound.active();
        if ((!Settings::game().mBrutalEquipmentPhysics && !wristDrop) || !ptr.getClass().hasInventoryStore(ptr))
            return false;
        const bool player = ptr == getPlayerPtr();
        const bool dead = ptr.getClass().getCreatureStats(ptr).isDead();
        const bool isCreature = !ptr.getClass().isNpc();
        // Creatures (e.g. Golden Saint, Dremora) only drop held gear on death, never on living
        // knockdown/disarm; summoned creatures never drop permanent world gear at all.
        if (isCreature
            && (!dead || MWBase::Environment::get().getMechanicsManager()->isSummonedCreature(ptr)))
            return false;
        if (disarmVelocity ? (player || dead) : (player && !dead))
            return false;
        if (!dead && !player && !isCreature && !wristDrop && !Settings::game().mBrutalCompanionWeaponDrop)
        {
            const auto playerPtr = getPlayerPtr();
            if (!playerPtr.isEmpty() && !ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat(playerPtr))
            {
                std::set<Ptr> playerAllies;
                MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(playerPtr, playerAllies);
                if (playerAllies.contains(ptr))
                    return false;
            }
        }
        const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation || animation->isRagdollPose() == (disarmVelocity != nullptr))
            return false;
        auto& inventory = ptr.getClass().getInventoryStore(ptr);
        const float dropChance = Settings::game().mBrutalRagdollWeaponDrop.get();
        struct Candidate
        {
            Ptr item;
            int slot;
            int releaseCount;
            ESM::Position position;
            osg::Vec3f linear, angular;
            float error = 0.f;
            bool bound = false;
            bool allowGroundFallback = false;
            ESM::RefNum sourceObjectId;
            std::shared_ptr<const ESM::ReleasedEquipmentState> snapshot;
            std::shared_ptr<MWPhysics::PendingEquipmentHull> hull;
            osg::Matrixf shieldProjectilesToDropped;
        };
        std::vector<Candidate> candidates;
        // Snapshot both attachments before either inventory notification rebuilds
        // the actor's equipment nodes. One actual staff never becomes two items.
        for (const int slot : { InventoryStore::Slot_CarriedRight, InventoryStore::Slot_CarriedLeft,
                 InventoryStore::Slot_Ammunition })
        {
            if (disarmVelocity && slot != disarmSlot)
                continue;
            const auto equipped = inventory.getSlot(slot);
            if (equipped == inventory.end())
                continue;
            const Ptr item = *equipped;
            if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedRight
                && item.getType() != ESM::Weapon::sRecordId)
                continue;
            if (std::any_of(candidates.begin(), candidates.end(), [&](const auto& candidate) { return candidate.item == item; }))
                continue;
            const bool inLeftHand = slot == InventoryStore::Slot_CarriedLeft && animation->getCarriedLeftShown();
            const bool shield = item.getType() == ESM::Armor::sRecordId
                && item.get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
            if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedLeft && !shield)
                continue;
            const bool carriedLight = dead && inLeftHand && item.getType() == ESM::Light::sRecordId;
            bool heldWeapon = false;
            if (item.getType() == ESM::Weapon::sRecordId)
            {
                const auto* type = MWMechanics::getWeaponType(item.get<ESM::Weapon>()->mBase->mData.mType);
                if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedRight
                    && type->mWeaponClass != ESM::WeaponType::Melee)
                    continue;
                heldWeapon = type->mWeaponClass != ESM::WeaponType::Ammo;
                if (!heldWeapon && slot != InventoryStore::Slot_Ammunition)
                    continue; // An ammo reference in a hand is ineligible.
            }
            else if (!shield && !carriedLight)
                continue;
            const bool guaranteed = dead && (heldWeapon || (inLeftHand && shield) || carriedLight);
            // Loaded NPC ammunition rolls once when the body first falls.
            if (!disarmVelocity && !guaranteed
                && (player || afterKnockdown || Misc::Rng::rollProbability(getPrng()) >= dropChance))
                continue;
            Candidate candidate;
            candidate.item = item;
            candidate.slot = slot;
            // The equipped throwing-weapon stack is one real held item
            // reference. Loaded ammunition releases only its visible unit.
            candidate.releaseCount = slot == InventoryStore::Slot_Ammunition
                ? 1 : item.getCellRef().getCount();
            candidate.sourceObjectId = item.getCellRef().getRefNum();
            candidate.bound = MWBase::Environment::get().getMechanicsManager()->isBoundItem(item);
            candidate.allowGroundFallback = (guaranteed || wristDrop) && !player;
            try
            {
                osg::Matrixf frame;
                const bool leftHand = animation->getReleasedEquipmentOwnerIsLeft(slot);
                bool hasFrame = false;
                if (disarmVelocity)
                {
                    auto hand = (shield && inLeftHand) ? animation->getBoneWorldMatrix("Shield Bone") : std::nullopt;
                    if (!hand)
                        hand = animation->getBoneWorldMatrix(leftHand ? "Bip01 L Hand" : "Bip01 R Hand");
                    if (hand)
                    {
                        frame = *hand;
                        candidate.linear = *disarmVelocity;
                        candidate.angular.set(3.f, 5.f, 2.f);
                        hasFrame = true;
                    }
                }
                else
                {
                    hasFrame = mPhysics->getRagdollEquipmentFrame(ptr, leftHand, frame, candidate.linear, candidate.angular);
                    // A shield/weapon dropped from a stationary creature arm would otherwise drop straight down
                    // onto its rim and balance vertically; add a small natural release tumble spin (creatures only).
                    if (hasFrame && !ptr.getClass().isNpc() && candidate.angular.length2() < 4.f)
                        candidate.angular += osg::Vec3f(2.5f, 1.5f, 1.0f);
                }
                if (hasFrame)
                {
                    const auto angles = Misc::toEulerAnglesZYX(frame);
                    const auto origin = frame.getTrans();
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        candidate.position.pos[axis] = origin[axis];
                        candidate.position.rot[axis] = angles[axis];
                    }
                    // Use the exact representable engine root from the outset. Race
                    // scale, attachment offsets, mirror and skinning stay in arrays.
                    const float scale = item.getCellRef().getScale();
                    const auto itemRoot = shieldTransform(scale, Misc::Convert::makeOsgQuat(candidate.position), origin);
                    // Inventory weight is a gameplay encumbrance value, not the
                    // anatomical body's native mass. Use a local modest proxy mass.
                    const float mass = std::clamp(item.getClass().getWeight(item) * .1f, .05f, 20.f);
                    if (shield && inLeftHand
                        && !item.getRefData().getAnimationState().mEquippedShieldProjectiles.empty())
                        candidate.shieldProjectilesToDropped = animation->getShieldReleaseTransform(itemRoot);
                    candidate.snapshot = animation->captureReleasedEquipment(slot, itemRoot, mass, candidate.error);
                }
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Equipment release rejected for " << item.getCellRef().getRefId()
                    << ": " << error.what();
                if (!candidate.allowGroundFallback)
                    continue;
            }
            if (!candidate.snapshot)
            {
                if (!guaranteed || !ptr.getClass().isNpc())
                    continue;
                // A missing or unsupported hand attachment still leaves a real item to drop.
                candidate.position = getGroundDropPosition(ptr);
                candidate.error = 0.f;
            }
            else if (dead && !player && !isCreature && !candidate.bound && !candidates.empty()
                && candidates.front().snapshot && !candidates.front().bound)
            {
                // Build the first item inline. Later hulls can run while that
                // item is inserted, without dispatching lone weapons.
                candidate.hull = mPhysics->prepareReleasedEquipment(candidate.snapshot, item.getCellRef().getScale());
            }
            candidates.push_back(std::move(candidate));
        }
        const auto release = [&](const Candidate& candidate, bool& retryOnGround) {
            Ptr dropped;
            bool committed = false;
            bool published = false;
            std::optional<RefData> sourceBackup;
            const bool moveIdentity = !candidate.bound
                && candidate.releaseCount == candidate.item.getCellRef().getCount();
            const auto publish = [&] {
                if (dropped.isEmpty() || published)
                    return;
                // No active/inactive event or script auto-start is emitted
                // while the original inventory/equipment still owns this ID.
                published = true;
                if (moveIdentity)
                    mLocalScripts.remove(candidate.item);
                MWBase::Environment::get().getLuaManager()->objectAddedToScene(dropped);
                const auto& script = dropped.getClass().getScript(dropped);
                if (!script.empty())
                    mLocalScripts.add(script, dropped);
                addContainerScripts(dropped, dropped.getCell());
            };
            try
            {
                if (!candidate.bound)
                {
                    CellStore* cell = ptr.getCell();
                    if (cell->isExterior())
                        cell = &mWorldModel.getExterior(ESM::positionToExteriorCellLocation(candidate.position.pos[0],
                            candidate.position.pos[1], cell->getCell()->getWorldSpace()));
                    // Match native full-stack GUI drops: a complete held stack
                    // keeps its RefNum and LocalScripts. Loaded ammunition may
                    // copy one unit. Defer script scene publication until commit.
                    if (moveIdentity)
                    {
                        // RefData's copy constructor clears activation flags;
                        // assignment preserves the complete rollback state.
                        sourceBackup.emplace();
                        *sourceBackup = candidate.item.getRefData();
                        dropped = candidate.item.getClass().moveToCell(candidate.item, *cell, candidate.position);
                    }
                    else
                        dropped = candidate.item.getClass().copyToCell(
                            candidate.item, *cell, candidate.position, candidate.releaseCount);
                    if (dropped.getCellRef().getCharge() != candidate.item.getCellRef().getCharge()
                        || dropped.getCellRef().getEnchantmentCharge() != candidate.item.getCellRef().getEnchantmentCharge()
                        || dropped.getCellRef().getOwner() != candidate.item.getCellRef().getOwner()
                        || dropped.getCellRef().getSoul() != candidate.item.getCellRef().getSoul())
                        throw std::runtime_error("Released equipment instance data changed during copy");
                    // Initial NPC inventory items carry the NPC's ref as ownership. Equipment dropped
                    // via disarm, in combat, or on death must be lootable without being marked
                    // stolen (matching MechanicsManager::isAllowedToUse for dead/combat NPCs).
                    if (disarmVelocity || dead || ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat())
                    {
                        dropped.getCellRef().setOwner(ESM::RefId());
                        dropped.getCellRef().setFaction(ESM::RefId());
                        dropped.getCellRef().setFactionRank(-2);
                        dropped.getCellRef().resetGlobalVariable();
                    }
                    dropped.getRefData().setReleasedEquipment(candidate.snapshot);
                    retryOnGround = candidate.allowGroundFallback && candidate.snapshot;
                    initObjectInCell(dropped, *cell, !candidate.snapshot, false);
                    if (!dropped.getRefData().getBaseNode())
                        throw std::runtime_error("Released equipment scene preparation failed");
                    if (candidate.snapshot)
                    {
                        if (!getAnimation(dropped))
                            throw std::runtime_error("Released equipment physics preparation failed");
                        mPhysics->initializeReleasedEquipment(dropped, ptr, candidate.linear, candidate.angular);
                        retryOnGround = false;
                        // Test hook: exercise rollback only
                        // after rendering, body creation and grip motion all exist.
                        if (const char* failure = std::getenv("OPENMW_RAGDOLL_RELEASE_TEST_FAIL");
                            failure && std::string_view(failure) == "prepared")
                            throw std::runtime_error("Injected released equipment preparation failure");
                    }
                }
                // Bound objects dissipate instead of becoming permanent loot:
                // native bound expiry only searches the original inventory.
                const int before = candidate.item.getCellRef().getCount();
                try
                {
                    inventory.remove(candidate.item, candidate.releaseCount, false);
                }
                catch (...)
                {
                    // Listener failures can occur after ContainerStore changed
                    // the count. Keep the successfully transferred real item.
                    committed = candidate.item.getCellRef().getCount() < before;
                    throw;
                }
                committed = true;
                publish();
                if (!dropped.isEmpty())
                {
                    if (!dead && !player && !isCreature
                        && (candidate.slot == InventoryStore::Slot_CarriedRight
                            || candidate.slot == InventoryStore::Slot_CarriedLeft))
                    {
                        mWorldModel.registerPtr(dropped);
                        if (dropped.getCellRef().getRefNum().isSet())
                            ptr.getClass().getCreatureStats(ptr).recordBrutalDroppedGear(
                                dropped.getCellRef().getRefNum(), candidate.slot, mTimeManager->getSimulationTime());
                    }
                    const auto [linear, angular] = candidate.snapshot ? mPhysics->getReleasedEquipmentVelocity(dropped)
                                                                     : std::pair<osg::Vec3f, osg::Vec3f>{};
                    auto& entries = mRagdollDroppedItems[ptr.getCellRef().getRefNum()];
                    entries.push_back({ SafePtr(dropped), candidate.item.getCellRef().getRefId(), candidate.slot,
                        linear, angular, candidate.error,
                        float(candidate.item.getCellRef().getCharge()), float(dropped.getCellRef().getCharge()),
                        candidate.item.getCellRef().getEnchantmentCharge(), dropped.getCellRef().getEnchantmentCharge(), true,
                        candidate.sourceObjectId });
                    if (entries.size() > 12)
                        entries.erase(entries.begin(), entries.begin() + (entries.size() - 12));
                    // Diagnostics do not retain an unbounded history of actors.
                    if (mRagdollDroppedItems.size() > 1024)
                        mRagdollDroppedItems.erase(mRagdollDroppedItems.begin());
                }
            }
            catch (const std::exception& error)
            {
                if (committed)
                {
                    // A post-removal listener failure must still publish the
                    // transferred real item with its original script identity.
                    try { publish(); }
                    catch (const std::exception& publicationError)
                    {
                        Log(Debug::Warning) << "Released equipment script publication failed: " << publicationError.what();
                    }
                }
                else
                {
                    if (!dropped.isEmpty())
                    {
                        const osg::ref_ptr<SceneUtil::PositionAttitudeTransform> preparedRoot = dropped.getRefData().getBaseNode();
                        // Never call ordinary deleteObject here: this object
                        // was not published to Lua and must emit no OnInactive.
                        if (preparedRoot || mPhysics->getObject(dropped))
                            mWorldScene->removeObjectFromScene(dropped, false, false);
                        // A renderer constructor may fail before registering
                        // its animation, leaving only the temporary root node.
                        if (preparedRoot)
                            while (preparedRoot->getNumParents())
                                preparedRoot->getParent(0)->removeChild(preparedRoot);
                        dropped.getCellRef().setCount(0);
                        dropped.getRefData().setLuaScripts(nullptr);
                        // Replace the existing same-ID registry entry before
                        // removing the failed reference; rollback need not
                        // allocate a new registry node after scene failure.
                        if (sourceBackup)
                        {
                            candidate.item.getRefData() = std::move(*sourceBackup);
                            mWorldModel.registerPtr(candidate.item);
                            sourceBackup.reset();
                        }
                        mWorldModel.deregisterLiveCellRef(*dropped.mRef);
                        dropped.getCellRef().unsetRefNum();
                    }
                    if (sourceBackup)
                    {
                        candidate.item.getRefData() = std::move(*sourceBackup);
                        mWorldModel.registerPtr(candidate.item);
                    }
                }
                Log(Debug::Warning) << "Equipment release failed for " << candidate.item.getCellRef().getRefId()
                    << ": " << error.what();
            }
            if (committed && !dropped.isEmpty())
                releaseShieldProjectiles(dropped, candidate.snapshot ? candidate.shieldProjectilesToDropped : osg::Matrixf());
            return committed;
        };
        bool released = false;
        for (auto& candidate : candidates)
        {
            bool retryOnGround = false;
            bool committed = release(candidate, retryOnGround);
            if (retryOnGround)
            {
                // The failed physical instance was rolled back. Use the ordinary
                // world model when the captured geometry cannot be restored.
                candidate.snapshot.reset();
                candidate.position = getGroundDropPosition(ptr);
                candidate.error = 0.f;
                committed = release(candidate, retryOnGround);
            }
            released = released || committed;
        }
        return released;
    }

    std::vector<RagdollDroppedItem> World::getNpcRagdollDroppedItems(const Ptr& ptr) const
    {
        const auto found = mRagdollDroppedItems.find(ptr.getCellRef().getRefNum());
        return found == mRagdollDroppedItems.end() ? std::vector<RagdollDroppedItem>() : found->second;
    }

    std::vector<osg::Vec3f> World::getReleasedEquipmentState(const Ptr& ptr) const
    {
        return mPhysics->getReleasedEquipmentState(ptr);
    }

    MWPhysics::PhysicsTelemetry World::getPhysicsTelemetry() const
    {
        auto t = mPhysics->getPhysicsTelemetry();
        if (mRendering)
            mRendering->fillRenderTelemetry(t);
        return t;
    }

    std::vector<MWPhysics::ActiveBodyDiagnostic> World::getActivePhysicsBodies(std::size_t maxCount) const
    {
        return mPhysics->getActivePhysicsBodies(maxCount);
    }

    bool World::applyNpcRagdollImpact(const Ptr& ptr, std::size_t part, const osg::Vec3f& point,
        const osg::Vec3f& impulse, std::uint64_t id)
    { return mPhysics->applyNpcRagdollImpact(ptr, part, point, impulse, id); }

    bool World::applyNpcRagdollGroundFinisherImpulse(const Ptr& ptr, const osg::Vec3f& point,
        float strength, bool pullOut)
    {
        return mPhysics && mPhysics->applyNpcRagdollGroundFinisherImpulse(ptr, point, strength, pullOut);
    }

    bool World::applyMeleeRagdollHit(const Ptr& attacker, const Ptr& weapon, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach)
    {
        return mPhysics && mPhysics->applyMeleeRagdollHit(attacker, weapon, attackType, attackStrength,
            charged, weak, slashRight, origin, forward, reach);
    }

    bool World::applySingleMeleeRagdollHit(const Ptr& attacker, const Ptr& weapon, const Ptr& target,
        const osg::Vec3f& contactPoint, const osg::Vec3f& contactNormal, const osg::Vec3f& forward,
        int attackType, float attackStrength, bool charged, bool weak, bool slashRight)
    {
        return mPhysics && mPhysics->applySingleMeleeRagdollHit(attacker, weapon, target, contactPoint, contactNormal,
            forward, attackType, attackStrength, charged, weak, slashRight);
    }

    bool World::applySingleMeleePropHit(const Ptr& attacker, const Ptr& weapon, const Ptr& target,
        const osg::Vec3f& contactPoint, const osg::Vec3f& forward, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight)
    {
        if (!mPhysics || !Settings::game().mBrutalDynamicProps || attacker.isEmpty() || !attacker.isInCell()
            || target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getRefData().getBaseNode() || target == mPhysics->getHeldObject()
            || !contactPoint.valid() || !forward.valid())
            return false;
        const float sceneryMass = getSceneryMass(target);
        if (sceneryMass <= 0.f && !mPhysics->canHoldObject(target))
            return false;

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        osg::Vec3f horizForward(dir.x(), dir.y(), 0.f);
        if (horizForward.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            horizForward.set(std::sin(yaw), std::cos(yaw), 0.f);
        }

        const bool isSlash = attackType == ESM::Weapon::AT_Slash;
        const bool isChop = attackType == ESM::Weapon::AT_Chop;
        const float sideSign = slashRight ? -1.f : 1.f;
        osg::Vec3f pushDir;
        if (isSlash)
            pushDir = right * (sideSign * 0.76f) + horizForward * 0.62f;
        else if (isChop)
            pushDir = horizForward * 0.90f + right * 0.12f;
        else
            pushDir = dir;
        if (pushDir.normalize() < 1e-3f)
            pushDir = horizForward;
        if (!isSlash && !isChop && pushDir.z() < 0.08f)
        {
            pushDir.z() = 0.08f;
            pushDir.normalize();
        }

        float weapWeight = 2.f;
        if (!weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP)
            weapWeight = std::clamp(weapon.get<ESM::Weapon>()->mBase->mData.mWeight, 1.f, 45.f);
        const float weightScale = std::clamp(0.75f + std::sqrt(weapWeight) * 0.16f, 0.85f, 1.85f);
        const float chargeScale = weak ? 0.45f
            : (charged ? 1.45f : (0.70f + 0.45f * std::clamp(attackStrength, 0.f, 1.f)));

        const float itemWeight
            = sceneryMass > 0.f ? sceneryMass * 2.f : std::max(0.f, target.getClass().getWeight(target));
        const float existingMass = mPhysics->getDynamicMass(target);
        const float mass = existingMass > 0.f ? existingMass : std::clamp(itemWeight * 0.5f, 0.25f, 50.f);
        const float speed = std::clamp(
            310.f * weightScale * chargeScale / std::sqrt(1.f + itemWeight / 10.f), 130.f, 660.f);
        const float lift = std::clamp(speed * (isChop ? 0.34f : 0.28f), 50.f, 165.f);
        const osg::Vec3f impulse = sceneryMass > 0.f
            ? (pushDir + osg::Vec3f(0.f, 0.f, .12f)) * std::min(sceneryMass * 380.f, 1900.f * weightScale * chargeScale)
            : (pushDir * speed + osg::Vec3f(0.f, 0.f, lift)) * mass;
        const osg::Vec3f contactOrigin = contactPoint - dir * 4.f;
        try
        {
            applyObjectImpulse(target, impulse, mass, contactOrigin);
        }
        catch (const std::exception&)
        {
            return false;
        }

        if (Settings::game().mBrutalCombatSounds)
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            const float pitch = charged ? 0.92f : 1.04f;
            if (!sndMgr->playSound3D(contactPoint, ESM::RefId::stringRefId("Brutal Arrow Wood"), 0.72f, pitch))
                sndMgr->playSound3D(contactPoint, ESM::RefId::stringRefId("Light Armor Hit"), 0.70f, pitch);
        }
        return true;
    }

    bool World::applyMeleePropHit(const Ptr& attacker, const Ptr& weapon, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach)
    {
        if (!mPhysics || !Settings::game().mBrutalDynamicProps || attacker.isEmpty() || !attacker.isInCell()
            || !origin.valid() || !forward.valid() || reach <= 1.f)
            return false;

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        const osg::Vec3f up = right ^ dir;

        const Ptr held = mPhysics->getHeldObject();
        const float maxReach = reach + 12.f;

        // Check exact visual aim ray first so small/slender props right under the crosshair always register.
        const MWRender::RenderingManager::SurfaceResult centerSurface
            = mRendering->castRayForSurface(origin, origin + dir * maxReach);
        Ptr visualTarget;
        osg::Vec3f visualPoint;
        if (centerSurface.mHit && !centerSurface.mObject.isEmpty() && centerSurface.mObject != held
            && (mPhysics->canHoldObject(centerSurface.mObject) || getSceneryMass(centerSurface.mObject) > 0.f))
        {
            visualTarget = centerSurface.mObject;
            visualPoint = centerSurface.mPosition;
        }

        // Static-world LOS test: never strike props through walls, closed doors, or solid furniture.
        constexpr int staticMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::HEIGHTMAP;
        const auto hasStaticLos = [&](const Ptr& item, const osg::Vec3f& point) {
            if (item == visualTarget)
                return true;
            const osg::Vec3f delta = point - origin;
            const float dist = delta.length();
            if (dist <= 3.f)
                return true;
            const float trim = std::min(dist * 0.15f, 3.5f);
            const osg::Vec3f dest = origin + delta * ((dist - trim) / dist);
            const auto hit = mPhysics->castRay(origin, dest, { attacker, item }, {}, staticMask);
            if (!hit.mHit || hit.mHitObject == item)
                return true;
            // Allow striking through another loose dynamic prop (e.g. sweeping a row of cups/books).
            if (!hit.mHitObject.isEmpty() && mPhysics->canHoldObject(hit.mHitObject)
                && !hit.mHitObject.getClass().isActor() && getSceneryMass(hit.mHitObject) == 0.f)
                return true;
            return false;
        };

        struct PropCandidate
        {
            Ptr item;
            osg::Vec3f contactPoint;
            float along;
            float sortKey;
        };
        std::vector<PropCandidate> candidates;

        const osg::Vec3f searchCenter = origin + dir * (maxReach * 0.5f);
        const float searchRadius = maxReach * 0.75f + 48.f;
        const float searchRadius2 = searchRadius * searchRadius;
        const bool isSlash = attackType == ESM::Weapon::AT_Slash;
        const bool isChop = attackType == ESM::Weapon::AT_Chop;
        const float sideSign = slashRight ? -1.f : 1.f;

        const auto visit = [&](const Ptr& item) {
            if (item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                || !item.getRefData().getBaseNode())
                return true;
            const osg::Vec3f approxPos = item.getRefData().getPosition().asVec3();
            if ((approxPos - searchCenter).length2() > searchRadius2 + 120.f * 120.f)
                return true;
            if (item != visualTarget && !mPhysics->canHoldObject(item))
                return true;
            const auto bounds = mRendering->getCullSafeBoundingBox(item);
            if (!bounds.valid())
                return true;
            const osg::Vec3f center = bounds.center();
            const osg::Vec3f half = (bounds._max - bounds._min) * 0.5f;
            const float radius = half.length();
            if ((center - searchCenter).length2() > (searchRadius + radius) * (searchRadius + radius))
                return true;

            // Find the point on the item's AABB nearest the aim ray (or exact visual hit).
            osg::Vec3f probe = center;
            if (item == visualTarget)
            {
                probe = visualPoint;
            }
            else
            {
                const float proj = std::clamp((center - origin) * dir, 0.f, maxReach);
                const osg::Vec3f rayPt = origin + dir * proj;
                for (int axis = 0; axis < 3; ++axis)
                    probe[axis] = std::clamp(rayPt[axis], bounds._min[axis], bounds._max[axis]);
            }

            const osg::Vec3f rel = probe - origin;
            const float along = rel * dir;
            if (along < 4.f || along > maxReach)
                return true;
            const float lat = rel * right;
            const float vert = rel * up;
            const float maxLat = isSlash ? std::max(24.f, along * 0.36f)
                : (isChop ? std::max(16.f, along * 0.22f) : std::max(14.f, along * 0.18f));
            const float maxVert = isSlash ? std::max(16.f, along * 0.24f)
                : (isChop ? std::max(24.f, along * 0.34f) : std::max(14.f, along * 0.18f));
            if (item != visualTarget && (std::abs(lat) > maxLat || std::abs(vert) > maxVert))
                return true;

            if (!hasStaticLos(item, probe) && !hasStaticLos(item, center))
                return true;

            // Prioritize direct aim target first, then closeness / sweep order.
            float key = along + (std::abs(lat) + std::abs(vert)) * 0.6f;
            if (item == visualTarget)
                key -= 1000.f;
            else if (isSlash)
                key += lat * (-sideSign) * 0.25f;
            candidates.push_back({ item, probe, along, key });
            return true;
        };

        for (CellStore* cell : mWorldScene->getActiveCells())
        {
            cell->forEachType<ESM::Book>(visit);
            cell->forEachType<ESM::Miscellaneous>(visit);
            cell->forEachType<ESM::Potion>(visit);
            cell->forEachType<ESM::Ingredient>(visit);
            cell->forEachType<ESM::Apparatus>(visit);
            cell->forEachType<ESM::Clothing>(visit);
            cell->forEachType<ESM::Armor>(visit);
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Lockpick>(visit);
            cell->forEachType<ESM::Probe>(visit);
            cell->forEachType<ESM::Repair>(visit);
            cell->forEachType<ESM::Light>(visit);
        }

        // Furniture is struck only by a direct, unobstructed hit. A sweep
        // through a cup should not automatically launch the supporting table.
        if (!visualTarget.isEmpty() && getSceneryMass(visualTarget) > 0.f)
            visit(visualTarget);
        if (candidates.empty())
            return false;

        std::sort(candidates.begin(), candidates.end(),
            [](const PropCandidate& a, const PropCandidate& b) { return a.sortKey < b.sortKey; });

        const std::size_t maxHits = isSlash ? 4u : 2u;
        if (candidates.size() > maxHits)
            candidates.resize(maxHits);

        osg::Vec3f horizForward(dir.x(), dir.y(), 0.f);
        if (horizForward.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            horizForward.set(std::sin(yaw), std::cos(yaw), 0.f);
        }
        osg::Vec3f pushDir;
        if (isSlash)
            pushDir = right * (sideSign * 0.76f) + horizForward * 0.62f;
        else if (isChop)
            pushDir = horizForward * 0.90f + right * 0.12f;
        else
            pushDir = dir;
        if (pushDir.normalize() < 1e-3f)
            pushDir = horizForward;
        if (!isSlash && !isChop && pushDir.z() < 0.08f)
        {
            pushDir.z() = 0.08f;
            pushDir.normalize();
        }

        float weapWeight = 2.f;
        if (!weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP)
            weapWeight = std::clamp(weapon.get<ESM::Weapon>()->mBase->mData.mWeight, 1.f, 45.f);
        const float weightScale = std::clamp(0.75f + std::sqrt(weapWeight) * 0.16f, 0.85f, 1.85f);
        const float chargeScale = weak ? 0.45f
            : (charged ? 1.45f : (0.70f + 0.45f * std::clamp(attackStrength, 0.f, 1.f)));

        bool anyHit = false;
        osg::Vec3f soundPos;
        for (std::size_t idx = 0; idx < candidates.size(); ++idx)
        {
            const auto& c = candidates[idx];
            const float sceneryMass = getSceneryMass(c.item);
            const float itemWeight = sceneryMass > 0.f ? sceneryMass * 2.f : std::max(0.f, c.item.getClass().getWeight(c.item));
            const float existingMass = mPhysics->getDynamicMass(c.item);
            const float mass = existingMass > 0.f ? existingMass : std::clamp(itemWeight * 0.5f, 0.25f, 50.f);
            const float multiDecay = idx == 0 ? 1.f : std::max(0.65f, 1.f - 0.12f * float(idx));
            const float speed = std::clamp(
                310.f * weightScale * chargeScale * multiDecay / std::sqrt(1.f + itemWeight / 10.f),
                130.f, 660.f);
            const float lift = std::clamp(speed * (isChop ? 0.34f : 0.28f), 50.f, 165.f);
            const osg::Vec3f impulse = sceneryMass > 0.f
                ? (pushDir + osg::Vec3f(0.f, 0.f, .12f)) * std::min(sceneryMass * 380.f, 1900.f * weightScale * chargeScale)
                : (pushDir * speed + osg::Vec3f(0.f, 0.f, lift)) * mass;
            // Slightly pull contact origin toward attacker so ObjectKick::apply computes a clean lever arm.
            const osg::Vec3f contactOrigin = c.contactPoint - dir * 4.f;
            try
            {
                applyObjectImpulse(c.item, impulse, mass, contactOrigin);
                if (!anyHit)
                    soundPos = c.contactPoint;
                anyHit = true;
            }
            catch (const std::exception&)
            {
            }
        }

        if (anyHit && Settings::game().mBrutalCombatSounds)
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            const float pitch = charged ? 0.92f : 1.04f;
            if (!sndMgr->playSound3D(soundPos, ESM::RefId::stringRefId("Brutal Arrow Wood"), 0.72f, pitch))
                sndMgr->playSound3D(soundPos, ESM::RefId::stringRefId("Light Armor Hit"), 0.70f, pitch);
        }
        return anyHit;
    }

    Ptr World::kickNpcRagdoll(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach, float minimumDot,
        const osg::Vec3f& velocity, bool& headHit, osg::Vec3f& hitPoint, std::size_t& hitPart)
    {
        return mPhysics->kickNpcRagdoll(origin, forward, reach, minimumDot, velocity, headHit, hitPoint, hitPart);
    }

    float World::getSceneryMass(const ConstPtr& ptr) const
    {
        return mPhysics ? mPhysics->getSceneryMass(ptr) : 0.f;
    }

    bool World::prepareScenery(const Ptr& ptr, bool lifting)
    {
        std::vector<MWPhysics::PhysicsSystem::SceneryActivation> supports;
        if (!mPhysics->collectSceneryStack(ptr, supports, lifting))
            return false;
        std::vector<Ptr> cargo;
        std::vector<std::pair<Ptr, osg::Vec3f>> liftedCargo;
        for (const auto& entry : supports)
        {
            const auto& support = entry.ptr;
            const auto* object = mPhysics->getObject(support);
            if (!object || (!object->isDynamic() && !safeSceneryPlacement(support, *mPhysics, *mRendering)))
                return false;
            const std::size_t before = cargo.size();
            if (!collectSupportedProps(support, mRendering->getCullSafeBoundingBox(support), cargo,
                    object->isDynamic() ? nullptr : object))
                return false;
            if (entry.shift.length2() > .05f * .05f)
                for (std::size_t i = before; i < cargo.size(); ++i)
                    liftedCargo.emplace_back(cargo[i], entry.shift);
        }
        mPhysics->activateSceneryStack(supports);
        for (const auto& entry : supports)
            if (entry.ptr != ptr)
                mPhysics->wakeDynamicProp(entry.ptr);
        for (const auto& [item, delta] : liftedCargo)
        {
            const auto* body = mPhysics->getObject(item);
            if (!body || !body->isDynamic())
            {
                osg::Vec3f pos = item.getRefData().getPosition().asVec3() + delta;
                moveObject(item, pos, false);
            }
        }
        wakeCargo(cargo, true);
        return true;
    }

    void World::applyObjectImpulse(const Ptr& ptr, const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin)
    {
        if (!ptr.isInCell() || !ptr.getRefData().getBaseNode() || !ptr.getRefData().isEnabled())
            throw std::runtime_error("Dynamic prop must be enabled in an active scene");
        if (ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT)
        {
            if (prepareScenery(ptr))
            {
                const float actual = mPhysics->getDynamicMass(ptr);
                const float speed = impulse.length() / actual;
                const auto bounded = speed > 340.f ? impulse * (340.f / speed) : impulse;
                mPhysics->applyObjectImpulse(ptr, bounded, actual, contactOrigin);
            }
            return;
        }
        const auto bounds = mRendering->getCullSafeBoundingBox(ptr);
        mPhysics->applyObjectImpulse(ptr, impulse, mass, contactOrigin);
        if (bounds.valid())
            wakeSupportedProps(ptr, bounds);
    }

    bool World::canHoldObject(const ConstPtr& ptr) const
    {
        if (!mPhysics || !mPhysics->canHoldObject(ptr))
            return false;
        // A crate carrying a live attachment still participates in physics,
        // but the hand pose and cell transfer can only carry the crate itself.
        if (ptr.getType() == ESM::REC_CONT || ptr.getType() == ESM::REC_STAT)
        {
            for (const auto& pin : mWallPins)
                if (pin.surface.id().isSet() && pin.surface.id() == ptr.getCellRef().getRefNum())
                    return false;
            const auto* object = mPhysics->getObject(ptr);
            if (!object->isDynamic() && hasSceneryTether(object->getPtr(), *mRendering))
                return false;
        }
        return true;
    }

    // Allow one unit for motion between the Lua targeting frame and the queued native pickup.
    static constexpr float sGrabReach = 156.f;

    std::pair<Ptr, unsigned> World::findDetachedGrabFragment(const Ptr& player,
        const osg::Vec3f& from, const osg::Vec3f& to) const
    {
        if (!mPhysics || player != mPlayer->getPlayer() || (to - from).length2() > sGrabReach * sGrabReach)
            return {};
        return mPhysics->findDetachedGrabFragment(player, from, to);
    }

    static bool grabControlsEnabled()
    {
        const auto input = MWBase::Environment::get().getInputManager();
        return input->getControlSwitch("playercontrols") && input->getControlSwitch("playerfighting");
    }

    bool World::holdObject(const Ptr& ptr, const Ptr& holder, MWPhysics::HeldObjectInfo* info, unsigned fragment,
        const GrabRay* aim, bool pocketTake)
    {
        if (!mPhysics || holder != getPlayerPtr() || mPhysics->hasHeldObject() || !grabControlsEnabled()
            || !ptr.isInCell() || !holder.isInCell()
            || (!fragment && ptr.getCell()->getCell()->getWorldSpace() != holder.getCell()->getCell()->getWorldSpace())
            || !ptr.getRefData().getBaseNode() || !ptr.getRefData().isEnabled())
            return false;
        const auto* camera = mRendering->getCamera();
        const osg::Vec3f eye(camera->getViewPosition());
        osg::BoundingBoxf supportBounds;
        if (fragment)
        {
            const auto* corpse = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(ptr));
            if (!corpse || corpse->getDetachedFragmentNodes(fragment).empty())
                return false;
            const auto forward = osg::Matrixf::transform3x3(camera->getViewMatrix(), osg::Vec3f(0, 0, -1));
            const auto target = std::make_pair(ptr, fragment);
            if (mPhysics->findDetachedGrabFragment(holder, eye, eye + forward * sGrabReach) != target)
            {
                // A local input event reaches this queued action a frame later.
                // A small camera sway can now point at the other severed arm.
                // Repeat the original pick against the current scene, allowing
                // only nearby, unobstructed eye positions and the usual reach.
                if (!aim || (eye - aim->from).length2() > 8.f * 8.f)
                    return false;
                osg::Vec3f direction = aim->to - aim->from;
                constexpr int scenery = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
                if (direction.normalize() < 1.f || direction * forward < .99f
                    || ((eye - aim->from).length2() > .001f && mPhysics->castRay(eye, aim->from, scenery).mHit)
                    || findDetachedGrabFragment(holder, aim->from, aim->to) != target)
                    return false;
            }
        }
        else
        {
            supportBounds = mRendering->getCullSafeBoundingBox(ptr);
            if (!supportBounds.valid())
                return false;
            osg::Vec3f closest;
            for (unsigned axis = 0; axis < 3; ++axis)
                closest[axis] = std::clamp(eye[axis], supportBounds._min[axis], supportBounds._max[axis]);
            const float reach = pocketTake ? std::max(sGrabReach, 205.f) : sGrabReach;
            if ((closest - eye).length2() > reach * reach)
                return false;
        }
        const bool scenery = !fragment && (ptr.getType() == ESM::REC_CONT || ptr.getType() == ESM::REC_STAT);
        if (scenery && (pocketTake || !canHoldObject(ptr) || !prepareScenery(ptr, true)))
            return false;
        resolveHeldThrow(false);
        const bool held = mPhysics->holdObject(ptr, holder, info, fragment, pocketTake);
        if (held)
        {
            mLastHeldObject = SafePtr(ptr);
            mHadHeldObject = true;
        }
        if (held && !fragment)
        {
            if (!scenery && supportBounds.valid())
                wakeSupportedProps(ptr, supportBounds);
            if (!pocketTake)
            {
                MWWorld::Ptr victim;
                auto mechanics = MWBase::Environment::get().getMechanicsManager();
                // Moving a secured container leaves the lock, trap and
                // inventory intact. Use the same ownership and witnesses as
                // a pick/probe attempt, without also charging for theft.
                if (ptr.getType() == ESM::REC_CONT
                    && (ptr.getCellRef().isLocked() || !ptr.getCellRef().getTrap().empty()))
                    mechanics->unlockAttempted(holder, ptr);
                else if (!mechanics->isAllowedToUse(holder, ptr, victim))
                {
                    const int count = std::max(1, ptr.getCellRef().getCount());
                    const int value = scenery ? 1 : count * std::max(0, ptr.getClass().getValue(ptr));
                    mechanics->commitCrime(holder, victim, MWBase::MechanicsManager::OT_Theft,
                        ptr.getCellRef().getFaction(), value);
                }
            }
        }
        return held;
    }

    bool World::releaseHeldObject(const Ptr& holder, const osg::Vec3f& eyePos, const osg::Vec3f& throwDir,
        float throwSpeed, bool adrenaline, std::uint64_t throwId, bool leaveInPlace)
    {
        const auto rejectThrow = [&] {
            if (throwId != 0)
                MWBase::Environment::get().getLuaManager()->objectThrowResolved(holder, throwId, false);
        };
        if (!mPhysics || holder != getPlayerPtr() || !mPhysics->hasHeldObject())
        {
            rejectThrow();
            return false;
        }
        resolveHeldThrow(false);
        if (!leaveInPlace && throwSpeed > 0.f && grabControlsEnabled() && Settings::game().mBrutalObjectGrab
            && !holder.getClass().getCreatureStats(holder).isDead())
        {
            mHeldThrow = HeldThrow{ SafePtr(mPhysics->getHeldObject()), throwSpeed, adrenaline, throwId };
            return true;
        }
        rejectThrow();
        const Ptr heldItem = mPhysics->getHeldObject();
        const osg::Matrixf pickupTransform = mPhysics->getHeldPickupTransform();
        clearHeldVisual();
        mLastHeldObject = {};
        mHadHeldObject = false;
        const bool released = mPhysics->releaseHeldObject(holder, eyePos, throwDir, 0.f, false, leaveInPlace);
        if (leaveInPlace && released && !heldItem.isEmpty() && heldItem.isInCell())
        {
            const osg::Vec3f pos = pickupTransform.getTrans();
            const osg::Quat rot = pickupTransform.getRotate();
            syncDynamicObject(heldItem, pos, rot, pos, rot, true);
        }
        return released;
    }

    bool World::deferBookPocketTake(const Ptr& book)
    {
        if (book.isEmpty() || !mPhysics || !mPhysics->hasHeldObject())
            return false;
        if (mPhysics->getHeldObject() != book || !mPhysics->getHeldGrip().pocketTake)
            return false;
        const Ptr player = getPlayerPtr();
        if (player.isEmpty())
            return false;
        MWBase::Environment::get().getLuaManager()->bookTakeApproved(player, book);
        return true;
    }

    bool World::takeBookObject(const Ptr& book, const Ptr& actor)
    {
        if (book.isEmpty() || actor.isEmpty() || !book.isInCell() || !book.getRefData().isEnabled()
            || book.getContainerStore() != nullptr || book.getCellRef().getCount() <= 0)
            return false;
        MWBase::Environment::get().getWindowManager()->playSound(ESM::RefId::stringRefId("Item Book Up"));
        MWWorld::ActionTake take(book);
        take.execute(actor);
        return true;
    }

    void World::forceDropHeldObject()
    {
        if (!mPhysics || !mPhysics->hasHeldObject() || !mPlayer)
            return;
        const Ptr player = getPlayerPtr();
        const Ptr item = mPhysics->getHeldObject();
        clearHeldVisual();
        resolveHeldThrow(false);
        if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player)))
            animation->setHeldGripHidden(false);
        const auto* camera = mRendering->getCamera();
        const osg::Vec3f eye = camera ? osg::Vec3f(camera->getPosition()) : osg::Vec3f();
        const osg::Vec3f forward
            = camera ? (camera->getOrient() * osg::Vec3f(0.f, 1.f, 0.f)) : osg::Vec3f(0.f, 1.f, 0.f);
        mPhysics->releaseHeldObject(player, eye, forward, 0.f, false);
        mLastHeldObject = {};
        mHadHeldObject = false;
        if (!player.isEmpty())
            MWBase::Environment::get().getLuaManager()->objectGripLost(player, item);
    }

    void World::changeCellWithHeldObject(const std::function<void()>& change, const ESM::Position* pendingPose)
    {
        if (!mPhysics->hasHeldObject())
        {
            change();
            updateSeparatedCorpses();
            return;
        }

        // A cell unload destroys both the scene node and its Jolt body. Retain
        // the actual reference and the hand pose in camera space across the
        // synchronous load. No new pickup, theft check or grip-lost event.
        const Ptr original = mPhysics->getHeldObject();
        const SafePtr held(original);
        const auto fragment = mPhysics->getHeldFragment();
        const auto id = original.getCellRef().getRefNum();

        const auto dropGripAndNotify = [&](const Ptr& lostItem) {
            clearHeldVisual();
            resolveHeldThrow(false);
            mLastHeldObject = {};
            mHadHeldObject = false;
            mPhysics->clearHeldObject();
            const Ptr player = getPlayerPtr();
            if (!player.isEmpty())
                MWBase::Environment::get().getLuaManager()->objectGripLost(player, lostItem);
        };

        const auto* node = original.getRefData().getBaseNode();
        if (!node)
        {
            dropGripAndNotify(original);
            change();
            updateSeparatedCorpses();
            return;
        }

        const auto* camera = mRendering->getCamera();
        const auto inverseView = camera->getOrient().inverse();
        const auto [origin, attitude] = fragment ? mPhysics->getHeldBodyPose()
            : std::make_pair(osg::Vec3f(node->getPosition()), node->getAttitude());
        const osg::Vec3f local = inverseView * (origin - osg::Vec3f(camera->getViewPosition()));
        const auto localRotation = attitude * inverseView;

        bool insertedSeparated = false;
        if (fragment)
        {
            // Capture separated corpse before clearing held visual so the rig/pose snapshot stays intact.
            auto [it, inserted] = mSeparatedCorpses.try_emplace(id);
            insertedSeparated = inserted;
            if (!captureSeparatedCorpse(original, it->second))
            {
                if (inserted)
                    mSeparatedCorpses.erase(it);
                Log(Debug::Warning) << "Missing rig for held fragment of " << id;
                dropGripAndNotify(original);
                change();
                updateSeparatedCorpses();
                return;
            }
            clearHeldVisual();
            // End the old body's kinematic binding while all its joints
            // still exist. The gameplay grip remains active through loading.
            mPhysics->clearHeldObject();
        }
        else
        {
            clearHeldVisual();
        }
        try
        {
            change();
        }
        catch (...)
        {
            if (fragment)
            {
                if (auto it = mSeparatedCorpses.find(id);
                    it != mSeparatedCorpses.end() && (insertedSeparated || it->second.destinations.empty()))
                    mSeparatedCorpses.erase(it);
            }
            dropGripAndNotify(held.ptrOrEmpty());
            throw;
        }

        const Ptr player = getPlayerPtr();
        Ptr item = held.ptrOrEmpty();
        if (item.isEmpty() || !item.isInCell() || !item.getRefData().isEnabled() || item.mRef->isDeleted())
        {
            // A script may have removed the reference during activation.
            // Avoid serializing a transfer that never had a destination.
            if (fragment)
            {
                const auto it = mSeparatedCorpses.find(id);
                if (it != mSeparatedCorpses.end() && it->second.destinations.empty())
                    mSeparatedCorpses.erase(it);
            }
            dropGripAndNotify(item);
            updateSeparatedCorpses();
            return;
        }
        // Scripted teleports can load the cell first and move the player
        // afterwards. Using the source coordinates here would immediately
        // stream the carried reference into the wrong exterior cell.
        const auto& pose = pendingPose ? *pendingPose : player.getRefData().getPosition();
        const auto view = osg::Quat(-pose.rot[0], osg::Vec3f(1, 0, 0)) * osg::Quat(-pose.rot[2], osg::Vec3f(0, 0, 1));
        const auto eye = pose.asVec3() + osg::Vec3f(0, 0, 1.85f * mPhysics->getHalfExtents(player).z());
        const auto position = eye + view * local;
        const auto rotation = localRotation * view;
        if (fragment)
        {
            const auto it = mSeparatedCorpses.find(id);
            if (it == mSeparatedCorpses.end())
            {
                dropGripAndNotify(item);
                return;
            }
            auto& record = it->second;
            const auto destination = player.getCell()->getCell()->getId();
            if (destination == record.ownerCell)
                record.destinations.erase(fragment);
            else
                record.destinations[fragment] = destination;
            mFragmentCellsChanged = true;
            // The final returning fragment still needs its resident bodies restored.
            // Updating may also remove the record if a script resurrected its owner.
            updateSeparatedCorpses();
            const auto updated = mSeparatedCorpses.find(id);
            if (updated == mSeparatedCorpses.end())
            {
                dropGripAndNotify(item);
                return;
            }
            if (updated->second.destinations.empty())
                mSeparatedCorpses.erase(updated);
            if (!mPhysics->holdObject(item, player, nullptr, fragment))
            {
                Log(Debug::Warning) << "Unable to rebind held fragment " << fragment << " of " << id;
                dropGripAndNotify(item);
                return;
            }
            mLastHeldObject = SafePtr(item);
            mHadHeldObject = true;
            mPhysics->teleportHeldObject(position, rotation);
            if (auto* animation = getAnimation(item))
                mPhysics->poseHeldFragment(*animation);
        }
        else
        {
            item = moveObject(item, player.getCell(), position, false);
            updateSeparatedCorpses();
            if (!mPhysics->hasHeldObject())
            {
                if (item.isEmpty() || !item.isInCell() || !item.getRefData().isEnabled() || item.mRef->isDeleted())
                {
                    dropGripAndNotify(item);
                    return;
                }
                if (item.getType() == ESM::REC_STAT || item.getType() == ESM::REC_CONT)
                {
                    // Already-held scenery entering a new cell must not run safeSceneryPlacement()
                    // at eye height in the doorway; validate liftability and activate directly.
                    const auto* object = mPhysics->getObject(item);
                    if (!Settings::game().mBrutalDynamicProps || !Settings::game().mBrutalEnabled
                        || !object || !object->getScenery() || !object->sceneryLoad().liftable)
                    {
                        dropGripAndNotify(item);
                        return;
                    }
                    if (!object->isDynamic())
                        mPhysics->activateSceneryStack({ MWPhysics::PhysicsSystem::SceneryActivation{ item, {} } });
                }
                if (!mPhysics->holdObject(item, player))
                {
                    dropGripAndNotify(item);
                    return;
                }
            }
            mLastHeldObject = SafePtr(item);
            mHadHeldObject = true;
            mPhysics->teleportHeldObject(position, rotation);
            syncDynamicObject(item, position, rotation, position, rotation, true);
        }
    }

    Ptr World::getHeldObject() const
    {
        return mPhysics ? mPhysics->getHeldObject() : Ptr();
    }

    bool World::wakeDynamicProp(const Ptr& ptr)
    {
        if (mRendering)
            mRendering->unbakeObject(ptr);
        if (!mPhysics)
            return false;
        if ((ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT) && !prepareScenery(ptr))
            return false;
        return mPhysics->wakeDynamicProp(ptr);
    }

    namespace
    {
        class ScopedNodeMask
        {
        public:
            ScopedNodeMask(osg::Node* node, osg::Node::NodeMask mask)
                : mNode(node)
                , mSavedMask(node ? node->getNodeMask() : 0)
            {
                if (mNode)
                    mNode->setNodeMask(mask);
            }

            ~ScopedNodeMask()
            {
                if (mNode)
                    mNode->setNodeMask(mSavedMask);
            }

            ScopedNodeMask(const ScopedNodeMask&) = delete;
            ScopedNodeMask& operator=(const ScopedNodeMask&) = delete;

        private:
            osg::Node* mNode;
            osg::Node::NodeMask mSavedMask;
        };
    }

    void World::processThrownObjects()
    {
        if (!mPhysics)
            return;
        auto lua = MWBase::Environment::get().getLuaManager();
        auto sounds = MWBase::Environment::get().getSoundManager();
        const auto playSound = [&](const osg::Vec3f& pos, std::string_view id) {
            if (sounds && !id.empty())
                sounds->playSound3D(pos, ESM::RefId::stringRefId(id), 1.f, 1.f);
        };
        const auto rayHitTriangle = [](const osg::Vec3f& orig, const osg::Vec3f& dir, float maxLen,
            const std::array<osg::Vec3f, 3>& tri, float& outT) -> bool {
            constexpr float eps = 1e-5f;
            const osg::Vec3f e1 = tri[1] - tri[0];
            const osg::Vec3f e2 = tri[2] - tri[0];
            const osg::Vec3f p = dir ^ e2;
            const float det = e1 * p;
            if (std::abs(det) < eps)
                return false;
            const float invDet = 1.f / det;
            const osg::Vec3f tvec = orig - tri[0];
            const float u = (tvec * p) * invDet;
            if (u < -0.02f || u > 1.02f)
                return false;
            const osg::Vec3f qvec = tvec ^ e1;
            const float v = (dir * qvec) * invDet;
            if (v < -0.02f || u + v > 1.02f)
                return false;
            const float t = (e2 * qvec) * invDet;
            if (t >= 0.f && t <= maxLen)
            {
                outT = t;
                return true;
            }
            return false;
        };

        for (const auto& hit : mPhysics->takeThrownObjectHits())
        {
            osg::Vec3f flight = hit.velocity;
            const float speed = flight.normalize();
            if (speed < 1e-3f)
                flight = osg::Vec3f(0.f, 1.f, 0.f);

            // Thrown melee weapon striking world geometry / doors / terrain.
            if (hit.spearWeapon && hit.worldHit)
            {
                if (hit.item.isEmpty() || !hit.item.isInCell() || hit.item.mRef->isDeleted())
                    continue;
                auto* itemNode = hit.item.getRefData().getBaseNode();
                const auto surface = [&] {
                    ScopedNodeMask hideItem(itemNode, 0);
                    return mRendering->castRayForSurface(hit.hitPos - flight * 28.f, hit.hitPos + flight * 64.f);
                }();

                const MWWorld::Ptr struck = surface.mObject;
                const bool door = !struck.isEmpty() && struck.getClass().isDoor();
                const bool terrain = surface.mTerrain;
                const std::string structure = !struck.isEmpty()
                    ? std::string(struck.getClass().getCorrectedModel(struck).value()) : std::string();
                const MWWorld::SurfaceMaterial material = MWWorld::classifySurface(surface.mTexture, structure,
                    door ? MWWorld::SurfaceMaterial::Wood
                         : (terrain ? MWWorld::SurfaceMaterial::Earth : MWWorld::SurfaceMaterial::Stone));
                const osg::Vec3f point = surface.mHit ? surface.mPosition : hit.hitPos;
                osg::Vec3f normal = surface.mHit ? surface.mNormal : hit.hitNormal;
                if (normal.normalize() < 1e-4f)
                    normal = -flight;
                const bool grazing = std::abs(flight * normal) < 0.22f;

                if (hit.sharpWeapon && MWWorld::takesMissiles(material) && !door && !grazing && speed >= 320.f)
                {
                    const osg::Quat curRot = itemNode ? itemNode->getAttitude() : osg::Quat();
                    osg::Vec3f edgeHint = curRot * hit.weaponEdge;
                    edgeHint -= flight * (flight * edgeHint);
                    if (edgeHint.normalize() < 1e-3f)
                    {
                        edgeHint = flight ^ osg::Vec3f(0.f, 0.f, 1.f);
                        if (edgeHint.normalize() < 1e-3f)
                            edgeHint = osg::Vec3f(1.f, 0.f, 0.f);
                    }
                    const osg::Vec3f axisZ = edgeHint ^ flight;
                    const osg::Matrixf worldFrame(
                        edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                        flight.x(), flight.y(), flight.z(), 0.f,
                        axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                        0.f, 0.f, 0.f, 1.f);
                    const osg::Matrixf localFrameT(
                        hit.weaponEdge.x(), hit.weaponAxis.x(), hit.weaponFlat.x(), 0.f,
                        hit.weaponEdge.y(), hit.weaponAxis.y(), hit.weaponFlat.y(), 0.f,
                        hit.weaponEdge.z(), hit.weaponAxis.z(), hit.weaponFlat.z(), 0.f,
                        0.f, 0.f, 0.f, 1.f);
                    const osg::Quat stuckRot = (localFrameT * worldFrame).getRotate();
                    const float depth = material == MWWorld::SurfaceMaterial::Earth
                        ? std::clamp(hit.weaponLength * .18f, 6.f, 14.f)
                        : std::clamp(hit.weaponLength * .14f, 5.f, 11.f);
                    const SafePtr safeItem(hit.item);
                    const osg::Vec3f origin = point + flight * depth - flight * hit.weaponTipY;
                    syncDynamicObject(hit.item, origin, stuckRot, origin, stuckRot, true);
                    const Ptr movedItem = safeItem.ptrOrEmpty();
                    if (!movedItem.isEmpty() && movedItem.isInCell() && !movedItem.mRef->isDeleted())
                        mPhysics->stickDynamicObject(movedItem, origin, stuckRot);
                    playSound(point, material == MWWorld::SurfaceMaterial::Wood ? "Brutal Arrow Wood" : "Brutal Arrow Flesh");
                }
                else
                {
                    // Ricochet off metal/stone/doors or blunt weapon bounce.
                    const float bounce = material == MWWorld::SurfaceMaterial::Metal ? .30f
                        : (material == MWWorld::SurfaceMaterial::Stone ? .24f : .16f);
                    osg::Vec3f reflected = hit.velocity - normal * (2.f * (hit.velocity * normal));
                    reflected = reflected * bounce + normal * std::clamp(speed * .08f, 18.f, 70.f)
                        + osg::Vec3f(0.f, 0.f, 22.f);
                    osg::Vec3f spinAxis = normal ^ flight;
                    if (spinAxis.normalize() < 1e-3f)
                        spinAxis = osg::Vec3f(1.f, 0.f, 0.f);
                    const osg::Vec3f ang = spinAxis * std::clamp(speed * .006f, 3.f, 9.f)
                        + osg::Vec3f(1.5f, -1.2f, 1.f);
                    mPhysics->setDynamicObjectVelocity(hit.item, reflected, ang);
                    const std::string_view soundId = material == MWWorld::SurfaceMaterial::Metal
                        ? "Brutal Arrow Metal"
                        : (material == MWWorld::SurfaceMaterial::Stone ? "Brutal Arrow Stone" : "Brutal Arrow Wood");
                    playSound(point, soundId);
                    if ((material == MWWorld::SurfaceMaterial::Metal || material == MWWorld::SurfaceMaterial::Stone)
                        && speed >= 360.f)
                    {
                        spawnBrutalImpact("wall_sparks", point + normal * .6f, normal, 1.3f, false);
                    }
                }
                continue;
            }

            // Thrown melee weapon vs NPC shield check before body damage.
            if (hit.spearWeapon && !hit.victim.isEmpty() && MWMechanics::usesNpcMelee(hit.victim)
                && !hit.victim.getClass().getCreatureStats(hit.victim).isDead()
                && MWMechanics::canInterceptProjectileWithShield(hit.victim))
            {
                if (auto* npcAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(getAnimation(hit.victim)))
                {
                    const auto triangles = npcAnim->getProjectileShieldTriangles();
                    const osg::Vec3f segStart = hit.hitPos - flight * 28.f;
                    constexpr float segLen = 64.f;
                    float bestT = segLen + 1.f;
                    for (const auto& tri : triangles)
                    {
                        float t = 0.f;
                        if (rayHitTriangle(segStart, flight, segLen, tri, t) && t < bestT)
                            bestT = t;
                    }
                    if (bestT <= segLen)
                    {
                        const osg::Vec3f shieldPos = segStart + flight * bestT;
                        const auto& inv = hit.victim.getClass().getInventoryStore(hit.victim);
                        const auto shieldSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        bool woodenShield = false;
                        if (shieldSlot != inv.end())
                        {
                            const std::string shieldModel(shieldSlot->getClass().getCorrectedModel(*shieldSlot).value());
                            const auto skill = shieldSlot->getClass().getEquipmentSkill(*shieldSlot);
                            const auto fallback = skill == ESM::Skill::HeavyArmor
                                ? MWWorld::SurfaceMaterial::Metal : MWWorld::SurfaceMaterial::Wood;
                            woodenShield = MWWorld::takesMissiles(MWWorld::classifySurface({}, shieldModel, fallback));
                        }
                        if (hit.sharpWeapon && woodenShield && speed >= 320.f && !hit.item.isEmpty()
                            && hit.item.isInCell() && !hit.item.mRef->isDeleted())
                        {
                            const auto& itemClass = hit.item.getClass();
                            const auto& cellRef = hit.item.getCellRef();
                            const auto model = itemClass.getCorrectedModel(hit.item);
                            const ESM::RefId itemId = cellRef.getRefId();
                            const bool enchanted = !itemClass.getEnchantment(hit.item).empty();
                            const int charge = cellRef.getCharge();
                            const bool damagedCondition
                                = (charge != -1
                                      && (!itemClass.hasItemHealth(hit.item)
                                          || charge != itemClass.getItemMaxHealth(hit.item)))
                                || cellRef.getChargeIntRemainder() != 0.f
                                || cellRef.getEnchantmentCharge() != -1.f;
                            const bool hasOwnership = !cellRef.getOwner().empty() || !cellRef.getFaction().empty()
                                || !cellRef.getGlobalVariable().empty();
                            const bool hasLocalScript = !itemClass.getScript(hit.item).empty()
                                || hit.item.getRefData().getLuaScripts() != nullptr;
                            const bool storeInInventory
                                = enchanted || damagedCondition || hasOwnership || hasLocalScript;
                            if (npcAnim->attachStuckProjectileToShield(
                                    model, shieldPos, flight, storeInInventory ? ESM::RefId() : itemId)
                                == MWRender::ProjectileAttachment::Attached)
                            {
                                // Default-state non-enchanted items are recorded in mEquippedShieldProjectiles
                                // and respawned by releaseShieldProjectiles() on shield drop; items with custom
                                // instance state (enchantment, damaged condition, ownership, or script) go to
                                // the victim's inventory with a visual-only shield mesh so state is preserved
                                // without duplicating the item.
                                if (storeInInventory)
                                    hit.victim.getClass().getContainerStore(hit.victim).add(hit.item, 1, false);
                                const int count = cellRef.getCount();
                                if (count > 1)
                                {
                                    hit.item.getCellRef().setCount(count - 1);
                                    const osg::Vec3f deflect = (-flight) * std::clamp(speed * .22f, 90.f, 260.f)
                                        + osg::Vec3f(0.f, 0.f, 35.f);
                                    mPhysics->setDynamicObjectVelocity(hit.item, deflect, osg::Vec3f(5.f, -3.f, 2.f));
                                }
                                else
                                    deleteObject(hit.item);
                                playSound(shieldPos, "Brutal Arrow Wood");
                                continue;
                            }
                        }
                        playSound(shieldPos, woodenShield ? "Brutal Arrow Wood" : "Brutal Arrow Metal");
                        if (!woodenShield && speed >= 360.f)
                            spawnBrutalImpact("sparks", shieldPos - flight * .6f, -flight, 1.3f, false, 0, "shield_block");
                        const osg::Vec3f deflect = (-flight) * std::clamp(speed * .22f, 90.f, 260.f)
                            + osg::Vec3f(0.f, 0.f, 35.f);
                        mPhysics->setDynamicObjectVelocity(hit.item, deflect, osg::Vec3f(5.f, -3.f, 2.f));
                        continue;
                    }
                }
            }

            const SafePtr safeItem(hit.item);
            const SafePtr safeVictim(hit.victim);
            const bool wasDead = !hit.victim.isEmpty() && hit.victim.getClass().isActor()
                && hit.victim.getClass().getCreatureStats(hit.victim).isDead();
            const auto res = mPhysics->applyNpcThrownHit(hit);
            if (res.applied)
            {
                Ptr item = safeItem.ptrOrEmpty();
                Ptr victim = safeVictim.ptrOrEmpty();
                bool wallPinStarted = false;
                if (hit.spearWeapon && hit.sharpWeapon && hit.pinWeapon && speed >= 320.f
                    && !item.isEmpty() && item.isInCell() && !item.mRef->isDeleted() && item.getRefData().isEnabled()
                    && !victim.isEmpty() && victim.isInCell() && !victim.mRef->isDeleted()
                    && victim.getRefData().isEnabled() && mPhysics->canPinVictim(victim))
                {
                    const auto& stats = victim.getClass().getCreatureStats(victim);
                    const bool killedByThrow = !wasDead && stats.isDead();
                    if (hit.adrenaline || killedByThrow)
                    {
                        const float maxRange = hit.adrenaline ? 340.f : 220.f;
                        std::vector<ConstPtr> ignore{ victim, item };
                        if (!hit.attacker.isEmpty())
                            ignore.push_back(hit.attacker);
                        const auto probe = mPhysics->probeWallPinSurface(hit.hitPos, flight, maxRange, ignore);
                        if (probe.found)
                            wallPinStarted = tryStartWeaponWallPin(hit, item, victim, res, flight, speed, probe);
                    }
                }

                item = safeItem.ptrOrEmpty();
                victim = safeVictim.ptrOrEmpty();
                lua->thrownObjectHit(hit.attacker, item, victim, hit.hitPos, hit.hitNormal, hit.velocity,
                    hit.mass, hit.adrenaline, res.headHit, res.knockedDown || wallPinStarted, res.reaction, res.damage);

                item = safeItem.ptrOrEmpty();
                victim = safeVictim.ptrOrEmpty();
                if (!wallPinStarted && hit.spearWeapon
                    && !item.isEmpty() && item.isInCell() && !item.mRef->isDeleted()
                    && !victim.isEmpty() && victim.isInCell() && !victim.mRef->isDeleted()
                    && victim.getRefData().isEnabled() && victim != getPlayerPtr())
                {
                    if (hit.sharpWeapon && speed >= 320.f)
                    {
                        if (auto* animation = getAnimation(victim))
                        {
                            auto contact = animation->findProjectileContact(hit.hitPos, flight);
                            if (!contact)
                                contact = animation->findProjectileContact(hit.hitPos + flight * 12.f, flight);
                            if (contact)
                            {
                                const auto model = item.getClass().getCorrectedModel(item);
                                const ESM::RefId itemId = item.getCellRef().getRefId();
                                const float embed = std::clamp(
                                    hit.weaponLength * .42f * std::clamp(speed / 1200.f, .55f, 1.25f), 7.f, 28.f);
                                if (animation->attachStuckProjectile(model, *contact, flight, itemId, nullptr, embed)
                                    == MWRender::ProjectileAttachment::Attached)
                                {
                                    victim.getClass().getContainerStore(victim).add(item, 1, false);
                                    const int count = item.getCellRef().getCount();
                                    if (count > 1)
                                    {
                                        item.getCellRef().setCount(count - 1);
                                        const osg::Vec3f deflect = (-flight) * std::clamp(speed * .22f, 90.f, 260.f)
                                            + osg::Vec3f(0.f, 0.f, 35.f);
                                        mPhysics->setDynamicObjectVelocity(item, deflect, osg::Vec3f(5.f, -3.f, 2.f));
                                    }
                                    else
                                        deleteObject(item);
                                    playSound(contact->mPosition, "Brutal Arrow Flesh");
                                    const bool redBlood = victim.getClass().isNpc()
                                        ? victim.get<ESM::NPC>()->mBase->mBloodType == 0
                                        : (victim.getType() == ESM::REC_CREA
                                            && victim.get<ESM::Creature>()->mBase->mBloodType == 0);
                                    if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
                                    {
                                        if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(animation))
                                            actorAnim->addBloodDecal(contact->mPosition, contact->mNormal, "projectile",
                                                false, contact->mPart);
                                    }
                                }
                            }
                        }
                    }
                    else if (!hit.sharpWeapon)
                    {
                        playSound(hit.hitPos, "Heavy Armor Hit");
                    }
                }
            }
        }
        const Ptr player = getPlayerPtr();
        for (const auto& impact : mPhysics->takeDynamicImpacts())
            if (!player.isEmpty())
                lua->dynamicObjectImpact(player, impact.item, impact.position, impact.normal, impact.speed);
    }

    namespace
    {
        void playPinSound(const osg::Vec3f& pos, std::string_view id)
        {
            if (auto sounds = MWBase::Environment::get().getSoundManager(); sounds && !id.empty())
                sounds->playSound3D(pos, ESM::RefId::stringRefId(id), 1.f, 1.f);
        }

        bool actorHasRedBlood(const MWWorld::Ptr& ptr)
        {
            if (ptr.isEmpty())
                return false;
            if (ptr.getClass().isNpc())
                return ptr.get<ESM::NPC>()->mBase->mBloodType == 0;
            return ptr.getType() == ESM::REC_CREA && ptr.get<ESM::Creature>()->mBase->mBloodType == 0;
        }

        osg::Quat alignWeaponToDirection(const osg::Quat& currentRot, const osg::Vec3f& dir,
            const osg::Vec3f& weaponEdge, const osg::Vec3f& weaponAxis, const osg::Vec3f& weaponFlat)
        {
            osg::Vec3f flight = dir;
            if (flight.normalize() < 1e-4f)
                flight = osg::Vec3f(0.f, 1.f, 0.f);
            osg::Vec3f edgeHint = currentRot * weaponEdge;
            edgeHint -= flight * (flight * edgeHint);
            if (edgeHint.normalize() < 1e-3f)
            {
                edgeHint = flight ^ osg::Vec3f(0.f, 0.f, 1.f);
                if (edgeHint.normalize() < 1e-3f)
                    edgeHint = osg::Vec3f(1.f, 0.f, 0.f);
            }
            const osg::Vec3f axisZ = edgeHint ^ flight;
            const osg::Matrixf worldFrame(
                edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                flight.x(), flight.y(), flight.z(), 0.f,
                axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            const osg::Matrixf localFrameT(
                weaponEdge.x(), weaponAxis.x(), weaponFlat.x(), 0.f,
                weaponEdge.y(), weaponAxis.y(), weaponFlat.y(), 0.f,
                weaponEdge.z(), weaponAxis.z(), weaponFlat.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            return (localFrameT * worldFrame).getRotate();
        }

        osg::Vec3f computeCarryWeaponOrigin(const osg::Vec3f& partCenter, const osg::Vec3f& pinDir,
            float partClearance, float weaponTipY, float weaponBladeLength)
        {
            // Keep the blade driven deeply through the impaled body during flight so the tip
            // clearly protrudes out the back while the hilt sits close to the front surface.
            const float partRadius = std::max(4.f, partClearance - 1.5f);
            const float excess = std::max(8.f, weaponBladeLength - partRadius * 2.f);
            const float tipAhead = partRadius + std::clamp(excess * 0.65f, 6.f, 26.f);
            return partCenter + pinDir * (tipAhead - weaponTipY);
        }
    }

    bool World::tryStartWeaponWallPin(const MWPhysics::ThrownObjectHit& hit, Ptr item, Ptr victim,
        const MWPhysics::ThrownObjectHitResult& res, const osg::Vec3f& flight, float speed,
        const MWPhysics::WallPinProbeResult& probe)
    {
        if (!mPhysics || !probe.found || !hit.pinWeapon
            || victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !victim.getRefData().isEnabled()
            || item.isEmpty() || !item.isInCell() || item.mRef->isDeleted() || !item.getRefData().isEnabled())
            return false;

        // Pre-check blade length vs body thickness at the struck region BEFORE dealing
        // adrenaline pin-kill damage, so a short dagger cannot pin through a torso or skull.
        constexpr float minWallPenetration = 9.f;
        const float preIncidence = std::max(0.50f, -(probe.pinDir * probe.wallNormal));
        float estBodyThickness = res.headHit ? 16.f : 23.f;
        if (victim.getType() == ESM::REC_CREA)
        {
            const osg::Vec3f he = getHalfExtents(victim);
            estBodyThickness = std::clamp(std::min(he.x(), he.y()) * 1.4f, 14.f, 70.f);
        }
        else
        {
            estBodyThickness *= std::max(0.5f, victim.getCellRef().getScale());
        }
        if (hit.weaponBladeLength < (estBodyThickness / preIncidence) + minWallPenetration)
            return false;

        const SafePtr safeVictim(victim);
        const SafePtr safeItem(item);
        {
            auto& preStats = victim.getClass().getCreatureStats(victim);
            if (hit.adrenaline && !preStats.isDead())
            {
                const float lethalDmg = std::max(0.f, preStats.getHealth().getCurrent()) + 5.f;
                const ESM::RefId objId = item.getCellRef().getRefId();
                const bool prevPowered = std::exchange(preStats.mBrutalKillFromPowered, true);
                struct RestorePowered
                {
                    const SafePtr& victimRef;
                    bool previous;
                    ~RestorePowered()
                    {
                        if (const Ptr current = victimRef.ptrOrEmpty(); !current.isEmpty() && current.isInCell()
                            && !current.mRef->isDeleted() && current.getClass().isActor())
                            current.getClass().getCreatureStats(current).mBrutalKillFromPowered = previous;
                    }
                } restore{ safeVictim, prevPowered };
                victim.getClass().onHit(victim, { { "health", lethalDmg } }, objId, hit.attacker, true,
                    MWMechanics::DamageSourceType::Ranged);
            }
        }
        victim = safeVictim.ptrOrEmpty();
        item = safeItem.ptrOrEmpty();
        if (victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !victim.getRefData().isEnabled()
            || item.isEmpty() || !item.isInCell() || item.mRef->isDeleted() || !item.getRefData().isEnabled())
            return false;

        const auto& stats = victim.getClass().getCreatureStats(victim);
        if (!stats.isDead())
            return false;

        if (!mPhysics->hasRagdoll(victim))
        {
            if (!startNpcRagdoll(victim, {}, hit.hitPos))
                return false;
        }
        else if (mPhysics->promoteRagdollToCorpse(victim))
        {
            releaseNpcRagdollEquipment(victim, true);
        }

        std::size_t part = 0;
        float partClearance = 11.5f;
        if (!mPhysics->chooseRagdollWallPinPart(victim, hit.hitPos, res.headHit, part, partClearance))
            return false;

        // Re-check against the exact chosen ragdoll capsule thickness.
        const float actualThickness = std::max(6.f, (partClearance - 1.5f) * 2.0f);
        if (hit.weaponBladeLength < (actualThickness / preIncidence) + minWallPenetration)
            return false;

        auto* itemNode = item.getRefData().getBaseNode();
        const osg::Quat curRot = itemNode ? itemNode->getAttitude() : osg::Quat();
        const osg::Quat weaponRot = alignWeaponToDirection(
            curRot, probe.pinDir, hit.weaponEdge, hit.weaponAxis, hit.weaponFlat);
        const float carrySpeed = hit.adrenaline
            ? std::clamp(speed * 0.85f, 880.f, 1280.f)
            : std::clamp(speed * 0.72f, 680.f, 1020.f);
        const float maxTime = std::clamp(probe.distance / carrySpeed + 0.25f, 0.22f, 0.68f);

        if (!mPhysics->startRagdollWallPinCarry(
                victim, part, probe.wallPos, probe.wallNormal, probe.pinDir, carrySpeed, maxTime, partClearance))
            return false;

        mPhysics->setDynamicObjectKinematicForPin(item);
        const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, part);
        const osg::Vec3f carryOrigin = computeCarryWeaponOrigin(
            partCenter, probe.pinDir, partClearance, hit.weaponTipY, hit.weaponBladeLength);
        syncDynamicObject(item, carryOrigin, weaponRot, carryOrigin, weaponRot, true);
        const Ptr movedWeapon = safeItem.ptrOrEmpty();
        victim = safeVictim.ptrOrEmpty();
        if (movedWeapon.isEmpty() || !movedWeapon.isInCell() || movedWeapon.mRef->isDeleted()
            || !movedWeapon.getRefData().isEnabled() || victim.isEmpty() || !victim.isInCell()
            || victim.mRef->isDeleted() || !victim.getRefData().isEnabled())
        {
            if (!victim.isEmpty())
                mPhysics->releaseRagdollWallPin(victim, false);
            return false;
        }
        mPhysics->setPinnedWeaponPose(movedWeapon, carryOrigin, weaponRot);

        playPinSound(hit.hitPos, "Brutal Arrow Flesh");
        const bool redBlood = actorHasRedBlood(victim);
        if (Settings::game().mBrutalEnabled && redBlood)
        {
            if (Settings::game().mBrutalBloodEffects)
                spawnBrutalImpact("blood", hit.hitPos, probe.pinDir, hit.adrenaline ? 1.8f : 1.3f, hit.adrenaline);
            if (Settings::game().mNpcBloodDecals)
            {
                if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(victim)))
                {
                    if (const auto contact = actorAnim->findProjectileContact(hit.hitPos, flight))
                        actorAnim->addBloodDecal(contact->mPosition, contact->mNormal, "projectile",
                            hit.adrenaline, contact->mPart);
                }
            }
        }

        // Replace any existing wall-pin record referencing the same victim or weapon.
        std::erase_if(mWallPins, [&](const WallPinRecord& existing) {
            return existing.victim.ptrOrEmpty() == victim || existing.weapon.ptrOrEmpty() == movedWeapon;
        });

        WallPinRecord rec;
        rec.victim = safeVictim;
        rec.weapon = safeItem;
        if (!probe.surface.isEmpty())
        {
            rec.surface = SafePtr(probe.surface);
            if (const auto tm = mPhysics->getObjectTransform(probe.surface))
            {
                rec.surfaceLastTransform = *tm;
                rec.hasSurfaceTransform = true;
            }
        }
        rec.part = part;
        rec.wallPos = probe.wallPos;
        rec.wallNormal = probe.wallNormal;
        rec.pinDir = probe.pinDir;
        rec.pinWorldPos = probe.wallPos + probe.wallNormal * partClearance;
        rec.weaponOrigin = carryOrigin;
        rec.weaponRot = weaponRot;
        rec.weaponTipY = hit.weaponTipY;
        rec.weaponLength = std::max(8.f, hit.weaponLength);
        rec.weaponBladeLength = hit.weaponBladeLength;
        rec.partClearance = partClearance;
        rec.carrying = true;
        rec.adrenaline = hit.adrenaline;
        mWallPins.push_back(std::move(rec));
        return true;
    }

    void World::updateWallPins()
    {
        if (!mPhysics || mWallPins.empty())
            return;

        for (auto it = mWallPins.begin(); it != mWallPins.end();)
        {
            auto& rec = *it;
            const Ptr victim = rec.victim.ptrOrEmpty();
            if (victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !mPhysics->hasRagdoll(victim))
            {
                if (rec.carrying)
                {
                    if (const Ptr weapon = rec.weapon.ptrOrEmpty();
                        !weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted())
                    {
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                    }
                }
                it = mWallPins.erase(it);
                continue;
            }

            if (rec.carrying)
            {
                Ptr weapon = rec.weapon.ptrOrEmpty();
                if (weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
                    || weapon == mPhysics->getHeldObject())
                {
                    mPhysics->cancelRagdollWallPinCarry(victim);
                    it = mWallPins.erase(it);
                    continue;
                }

                osg::Vec3f arrivedWallPos;
                osg::Vec3f arrivedWallNormal;
                JPH::BodyID arrivedSurfaceId;
                const auto status = mPhysics->pollRagdollWallPinCarry(
                    victim, arrivedWallPos, arrivedWallNormal, arrivedSurfaceId);

                if (status == MWPhysics::WallPinCarryStatus::Carrying)
                {
                    const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, rec.part);
                    const osg::Vec3f carryOrigin = computeCarryWeaponOrigin(
                        partCenter, rec.pinDir, rec.partClearance, rec.weaponTipY, rec.weaponBladeLength);
                    rec.weaponOrigin = carryOrigin;
                    syncDynamicObject(weapon, carryOrigin, rec.weaponRot, carryOrigin, rec.weaponRot, true);
                    weapon = rec.weapon.ptrOrEmpty();
                    if (!weapon.isEmpty())
                        mPhysics->setPinnedWeaponPose(weapon, carryOrigin, rec.weaponRot);
                    ++it;
                    continue;
                }

                if (status == MWPhysics::WallPinCarryStatus::Arrived)
                {
                    osg::Vec3f normal = arrivedWallNormal;
                    if (normal.normalize() < 1e-4f)
                        normal = rec.wallNormal;
                    if (normal * rec.pinDir > 0.f)
                        normal = -normal;
                    const float incidence = std::max(0.28f, -(rec.pinDir * normal));
                    const osg::Vec3f desiredPinPos = arrivedWallPos + normal * rec.partClearance;

                    if (!mPhysics->lockRagdollWallPin(victim, rec.part, desiredPinPos, rec.pinDir, normal, true))
                    {
                        mPhysics->cancelRagdollWallPinCarry(victim);
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                        it = mWallPins.erase(it);
                        continue;
                    }

                    // Align weapon directly through the collision-safe locked body anchor so
                    // the blade visibly pierces straight through the body and deeply into the surface.
                    const osg::Vec3f pinBodyPos = mPhysics->getRagdollPartCenter(victim, rec.part);
                    const float distFromWall = std::max(rec.partClearance, (pinBodyPos - arrivedWallPos) * normal);
                    const float partRadius = std::max(4.f, rec.partClearance - 1.5f);
                    const float frontToWall = (distFromWall + partRadius) / std::max(0.50f, incidence);
                    const float excess = rec.weaponBladeLength - frontToWall;
                    if (excess < 6.f)
                    {
                        // Sloped obstacle kept the torso too far from the surface for this blade
                        // to physically pin into the wall: release cleanly and drop/stick in body.
                        mPhysics->releaseRagdollWallPin(victim, true);
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                        it = mWallPins.erase(it);
                        continue;
                    }

                    const osg::Vec3f wallEntry = pinBodyPos + rec.pinDir * (distFromWall / incidence);
                    const float maxEmbedKeepGuard = std::max(6.f, excess - 3.5f);
                    const float wallEmbed = std::clamp(
                        excess * 0.78f, std::min(10.f, maxEmbedKeepGuard), std::min(46.f, maxEmbedKeepGuard));
                    const osg::Vec3f weaponOrigin = wallEntry + rec.pinDir * (wallEmbed - rec.weaponTipY);

                    syncDynamicObject(weapon, weaponOrigin, rec.weaponRot, weaponOrigin, rec.weaponRot, true);
                    weapon = rec.weapon.ptrOrEmpty();
                    if (!weapon.isEmpty())
                    {
                        mPhysics->stickDynamicObject(weapon, weaponOrigin, rec.weaponRot);
                        mPhysics->excludeWeaponFromRagdoll(weapon, victim);
                    }

                    if (!arrivedSurfaceId.IsInvalid())
                    {
                        if (const Ptr hitSurface = mPhysics->findObjectByBodyId(arrivedSurfaceId); !hitSurface.isEmpty())
                        {
                            rec.surface = SafePtr(hitSurface);
                            if (const auto tm = mPhysics->getObjectTransform(hitSurface))
                            {
                                rec.surfaceLastTransform = *tm;
                                rec.hasSurfaceTransform = true;
                            }
                            else
                                rec.hasSurfaceTransform = false;
                        }
                    }

                    // Surface impact sound & VFX.
                    auto* itemNode = !weapon.isEmpty() ? weapon.getRefData().getBaseNode() : nullptr;
                    const auto surf = [&] {
                        ScopedNodeMask hideItem(itemNode, 0);
                        return mRendering->castRayForSurface(arrivedWallPos - rec.pinDir * 18.f,
                            arrivedWallPos + rec.pinDir * 24.f);
                    }();
                    const Ptr struck = surf.mObject;
                    const bool door = !struck.isEmpty() && struck.getClass().isDoor();
                    const std::string structure = !struck.isEmpty()
                        ? std::string(struck.getClass().getCorrectedModel(struck).value()) : std::string();
                    const MWWorld::SurfaceMaterial material = MWWorld::classifySurface(surf.mTexture, structure,
                        door ? MWWorld::SurfaceMaterial::Wood
                             : (surf.mTerrain ? MWWorld::SurfaceMaterial::Earth : MWWorld::SurfaceMaterial::Stone));
                    const std::string_view hitSound = material == MWWorld::SurfaceMaterial::Metal
                        ? "Brutal Arrow Metal"
                        : (material == MWWorld::SurfaceMaterial::Stone
                            ? "Brutal Arrow Stone"
                            : (material == MWWorld::SurfaceMaterial::Wood ? "Brutal Arrow Wood" : "Brutal Arrow Flesh"));
                    playPinSound(arrivedWallPos, hitSound);
                    if (material == MWWorld::SurfaceMaterial::Stone || material == MWWorld::SurfaceMaterial::Metal)
                        spawnBrutalImpact("wall_sparks", arrivedWallPos + normal * 0.6f, normal, 1.3f, false);
                    if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects
                        && actorHasRedBlood(victim))
                    {
                        spawnBrutalImpact("blood", arrivedWallPos + normal * 2.5f, rec.pinDir,
                            rec.adrenaline ? 2.0f : 1.5f, rec.adrenaline);
                        spawnBrutalImpact("blood", arrivedWallPos + normal * 2.5f, normal, 1.2f, false);
                    }

                    rec.wallPos = arrivedWallPos;
                    rec.wallNormal = normal;
                    rec.pinWorldPos = pinBodyPos;
                    rec.weaponOrigin = weaponOrigin;
                    rec.carrying = false;
                    ++it;
                    continue;
                }

                // Carry failed (timed out / blocked mid-flight): fall back cleanly to sticking in body or dropping.
                mPhysics->cancelRagdollWallPinCarry(victim);
                bool stuckInBody = false;
                if (auto* animation = getAnimation(victim))
                {
                    const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, rec.part);
                    auto contact = animation->findProjectileContact(partCenter, rec.pinDir);
                    if (contact)
                    {
                        const auto model = weapon.getClass().getCorrectedModel(weapon);
                        const ESM::RefId itemId = weapon.getCellRef().getRefId();
                        const float embed = std::clamp(rec.weaponLength * .42f, 7.f, 28.f);
                        if (animation->attachStuckProjectile(model, *contact, rec.pinDir, itemId, nullptr, embed)
                            == MWRender::ProjectileAttachment::Attached)
                        {
                            victim.getClass().getContainerStore(victim).add(
                                weapon, std::max(1, weapon.getCellRef().getCount()), false);
                            deleteObject(weapon);
                            stuckInBody = true;
                        }
                    }
                }
                if (!stuckInBody)
                {
                    mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                    mPhysics->wakeDynamicProp(weapon);
                }
                it = mWallPins.erase(it);
                continue;
            }

            // Locked pin: track movable surfaces (e.g. swinging doors) and release if the weapon is pulled out.
            if (!mPhysics->isRagdollWallPinned(victim))
            {
                it = mWallPins.erase(it);
                continue;
            }
            if (rec.surface.id().isSet())
            {
                const Ptr surfPtr = rec.surface.ptrOrEmpty();
                if (surfPtr.isEmpty() || !surfPtr.isInCell() || surfPtr.mRef->isDeleted()
                    || !surfPtr.getRefData().isEnabled())
                {
                    mPhysics->releaseRagdollWallPin(victim, true);
                    if (auto* anim = getAnimation(victim))
                        anim->setRagdollSleeping(false);
                    if (const Ptr weapon = rec.weapon.ptrOrEmpty();
                        !weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted()
                        && weapon != mPhysics->getHeldObject())
                        mPhysics->wakeDynamicProp(weapon);
                    it = mWallPins.erase(it);
                    continue;
                }
                if (const auto curTm = mPhysics->getObjectTransform(surfPtr))
                {
                    if (rec.hasSurfaceTransform)
                    {
                        const osg::Vec3d oldTrans = rec.surfaceLastTransform.getTrans();
                        const osg::Vec3d curTrans = curTm->getTrans();
                        const osg::Quat oldQ = rec.surfaceLastTransform.getRotate();
                        const osg::Quat curQ = curTm->getRotate();
                        const double rotDot = std::abs(
                            oldQ.x() * curQ.x() + oldQ.y() * curQ.y() + oldQ.z() * curQ.z() + oldQ.w() * curQ.w());
                        if ((curTrans - oldTrans).length2() > 1e-3 || rotDot < 0.999999)
                        {
                            const osg::Matrixd delta = osg::Matrixd::inverse(rec.surfaceLastTransform) * (*curTm);
                            rec.wallPos = osg::Vec3f(osg::Vec3d(rec.wallPos) * delta);
                            rec.pinWorldPos = osg::Vec3f(osg::Vec3d(rec.pinWorldPos) * delta);
                            rec.weaponOrigin = osg::Vec3f(osg::Vec3d(rec.weaponOrigin) * delta);
                            rec.wallNormal = osg::Vec3f(osg::Matrixd::transform3x3(osg::Vec3d(rec.wallNormal), delta));
                            rec.wallNormal.normalize();
                            rec.pinDir = osg::Vec3f(osg::Matrixd::transform3x3(osg::Vec3d(rec.pinDir), delta));
                            rec.pinDir.normalize();
                            rec.weaponRot = (osg::Matrixd::rotate(rec.weaponRot) * delta).getRotate();
                            rec.surfaceLastTransform = *curTm;

                            Ptr weapon = rec.weapon.ptrOrEmpty();
                            if (!weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted()
                                && weapon != mPhysics->getHeldObject())
                            {
                                syncDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot, rec.weaponOrigin,
                                    rec.weaponRot, true);
                                weapon = rec.weapon.ptrOrEmpty();
                                if (!weapon.isEmpty())
                                {
                                    mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                                    mPhysics->excludeWeaponFromRagdoll(weapon, victim);
                                }
                            }
                            mPhysics->updateRagdollWallPinAnchor(victim, rec.pinWorldPos, rec.pinDir, rec.wallNormal);
                            if (auto* anim = getAnimation(victim))
                                anim->setRagdollSleeping(false);
                        }
                    }
                    else
                    {
                        rec.surfaceLastTransform = *curTm;
                        rec.hasSurfaceTransform = true;
                    }
                }
            }

            const Ptr weapon = rec.weapon.ptrOrEmpty();
            const bool weaponPulled = weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
                || !weapon.getRefData().isEnabled() || weapon == mPhysics->getHeldObject()
                || mPhysics->isDynamicObject(weapon)
                || (weapon.getRefData().getPosition().asVec3() - rec.weaponOrigin).length2() > 4.f * 4.f;
            if (weaponPulled)
            {
                mPhysics->releaseRagdollWallPin(victim, true);
                if (auto* anim = getAnimation(victim))
                    anim->setRagdollSleeping(false);
                playPinSound(rec.pinWorldPos, "Brutal Arrow Flesh");
                it = mWallPins.erase(it);
                continue;
            }
            ++it;
        }
    }

    std::string World::getNpcWallPinData(const Ptr& ptr, Ptr& outWeapon, Ptr& outSurface) const
    {
        outWeapon = Ptr();
        outSurface = Ptr();
        if (ptr.isEmpty())
            return {};
        for (const auto& rec : mWallPins)
        {
            if (rec.carrying || rec.victim.ptrOrEmpty() != ptr)
                continue;
            const Ptr weapon = rec.weapon.ptrOrEmpty();
            if (weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted())
                return {};
            outWeapon = weapon;
            outSurface = rec.surface.ptrOrEmpty();
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            oss << std::setprecision(9)
                << "WPN1 " << rec.part
                << ' ' << rec.wallPos.x() << ' ' << rec.wallPos.y() << ' ' << rec.wallPos.z()
                << ' ' << rec.wallNormal.x() << ' ' << rec.wallNormal.y() << ' ' << rec.wallNormal.z()
                << ' ' << rec.pinDir.x() << ' ' << rec.pinDir.y() << ' ' << rec.pinDir.z()
                << ' ' << rec.pinWorldPos.x() << ' ' << rec.pinWorldPos.y() << ' ' << rec.pinWorldPos.z()
                << ' ' << rec.weaponOrigin.x() << ' ' << rec.weaponOrigin.y() << ' ' << rec.weaponOrigin.z()
                << ' ' << rec.weaponRot.x() << ' ' << rec.weaponRot.y() << ' ' << rec.weaponRot.z() << ' ' << rec.weaponRot.w()
                << ' ' << rec.weaponTipY << ' ' << rec.weaponLength << ' ' << rec.partClearance;
            return oss.str();
        }
        return {};
    }

    bool World::restoreNpcWallPin(const Ptr& ptr, std::string_view data, const Ptr& weapon, const Ptr& surface)
    {
        if (!mPhysics || ptr.isEmpty() || !ptr.isInCell() || !mPhysics->hasRagdoll(ptr)
            || weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
            || !weapon.getRefData().isEnabled() || weapon == mPhysics->getHeldObject()
            || data.size() > 512)
            return false;
        std::istringstream iss{ std::string(data) };
        iss.imbue(std::locale::classic());
        std::string magic;
        WallPinRecord rec;
        if (!(iss >> magic) || magic != "WPN1")
            return false;
        if (!(iss >> rec.part
                >> rec.wallPos.x() >> rec.wallPos.y() >> rec.wallPos.z()
                >> rec.wallNormal.x() >> rec.wallNormal.y() >> rec.wallNormal.z()
                >> rec.pinDir.x() >> rec.pinDir.y() >> rec.pinDir.z()
                >> rec.pinWorldPos.x() >> rec.pinWorldPos.y() >> rec.pinWorldPos.z()
                >> rec.weaponOrigin.x() >> rec.weaponOrigin.y() >> rec.weaponOrigin.z()
                >> rec.weaponRot.x() >> rec.weaponRot.y() >> rec.weaponRot.z() >> rec.weaponRot.w()
                >> rec.weaponTipY >> rec.weaponLength >> rec.partClearance))
            return false;
        auto finite3 = [](const osg::Vec3f& v) {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        if (!finite3(rec.wallPos) || !finite3(rec.wallNormal) || !finite3(rec.pinDir)
            || !finite3(rec.pinWorldPos) || !finite3(rec.weaponOrigin)
            || !std::isfinite(rec.weaponRot.x()) || !std::isfinite(rec.weaponRot.y())
            || !std::isfinite(rec.weaponRot.z()) || !std::isfinite(rec.weaponRot.w())
            || !std::isfinite(rec.weaponTipY) || !std::isfinite(rec.weaponLength) || !std::isfinite(rec.partClearance))
            return false;
        const double rotLen2 = rec.weaponRot.length2();
        if (!std::isfinite(rotLen2) || std::abs(rotLen2 - 1.0) >= 0.01)
            return false;
        rec.weaponRot /= std::sqrt(rotLen2);
        if (rec.weaponTipY <= 0.f || rec.weaponTipY > 1024.f
            || rec.weaponLength <= 0.f || rec.weaponLength > 1024.f
            || rec.partClearance <= 0.f || rec.partClearance > 256.f)
            return false;
        if (rec.wallNormal.normalize() < 1e-4f || rec.pinDir.normalize() < 1e-4f)
            return false;
        if ((weapon.getRefData().getPosition().asVec3() - rec.weaponOrigin).length2() > 24.f * 24.f)
            return false;

        if (!mPhysics->lockRagdollWallPin(ptr, rec.part, rec.pinWorldPos, rec.pinDir, rec.wallNormal, false))
            return false;
        // Crossing an exterior boundary preserves the reference but changes its cell.
        // Capture the registry revision before the move, as in updateWallPins.
        rec.weapon = SafePtr(weapon);
        syncDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot, rec.weaponOrigin, rec.weaponRot, true);
        const Ptr movedWeapon = rec.weapon.ptrOrEmpty();
        if (movedWeapon.isEmpty() || !movedWeapon.isInCell() || movedWeapon.mRef->isDeleted())
        {
            mPhysics->releaseRagdollWallPin(ptr, false);
            return false;
        }
        mPhysics->stickDynamicObject(movedWeapon, rec.weaponOrigin, rec.weaponRot);
        mPhysics->excludeWeaponFromRagdoll(movedWeapon, ptr);

        std::erase_if(mWallPins, [&](const WallPinRecord& existing) {
            return existing.victim.ptrOrEmpty() == ptr || existing.weapon.ptrOrEmpty() == movedWeapon;
        });
        rec.victim = SafePtr(ptr);
        if (!surface.isEmpty() && surface.isInCell() && !surface.mRef->isDeleted())
        {
            rec.surface = SafePtr(surface);
            if (const auto tm = mPhysics->getObjectTransform(surface))
            {
                rec.surfaceLastTransform = *tm;
                rec.hasSurfaceTransform = true;
            }
        }
        rec.carrying = false;
        mWallPins.push_back(std::move(rec));
        return true;
    }

    void World::syncDynamicObject(const Ptr& ptr, const osg::Vec3f& position, const osg::Quat& rotation,
        const osg::Vec3f& renderedPosition, const osg::Quat& renderedRotation, bool authoritativeChanged)
    {
        Ptr updated = ptr;
        const auto* object = mPhysics->getObject(ptr);
        if (authoritativeChanged)
        {
            // Fast path when a non-player prop stays inside its current cell: update
            // RefData once, blacklist paging once per object, and avoid the redundant
            // mRendering->moveObject() that moveAndRotateObject() immediately overwrites.
            CellStore* currCell = ptr.isInCell() ? ptr.getCell() : nullptr;
            bool sameCell = false;
            if (currCell && ptr != mPlayer->getPlayer())
            {
                if (!currCell->isExterior())
                {
                    sameCell = true;
                }
                else
                {
                    const auto* cellRecord = currCell->getCell();
                    const ESM::RefId worldspaceId = cellRecord->getWorldSpace();
                    const ESM::ExteriorCellLocation loc
                        = ESM::positionToExteriorCellLocation(position.x(), position.y(), worldspaceId);
                    sameCell = (loc.mX == cellRecord->getGridX() && loc.mY == cellRecord->getGridY());
                }
            }

            if (sameCell)
            {
                ESM::Position pose = updated.getRefData().getPosition();
                pose.pos[0] = position.x();
                pose.pos[1] = position.y();
                pose.pos[2] = position.z();
                const osg::Vec3f angles = Misc::toEulerAnglesZYX(rotation);
                for (int axis = 0; axis < 3; ++axis)
                    pose.rot[axis] = angles[axis];
                updated.getRefData().setPosition(pose);
                if (!object || !object->isPagingBlacklisted())
                {
                    mRendering->pagingBlacklistObject(mStore.find(updated.getCellRef().getRefId()), updated);
                    mWorldScene->removeFromPagedRefs(updated);
                    if (object)
                        object->setPagingBlacklisted(true);
                }
            }
            else
            {
                // World/cell/save state always follows the actual completed body.
                updated = moveObject(ptr, position, false, false);
                ESM::Position pose = updated.getRefData().getPosition();
                const osg::Vec3f angles = Misc::toEulerAnglesZYX(rotation);
                for (int axis = 0; axis < 3; ++axis)
                    pose.rot[axis] = angles[axis];
                updated.getRefData().setPosition(pose);
                object = mPhysics->getObject(updated);
                if (object)
                    object->setPagingBlacklisted(true);
            }
        }
        if (!updated.getRefData().getBaseNode())
            return;
        // Interpolate only the visible root, including frames with no new
        // physics step. Never feed this transform into RefData or Jolt.
        mRendering->moveAndRotateObject(updated, renderedPosition, renderedRotation);
        auto& links = updated.getRefData().getAnimationState().mShieldProjectiles;
        if (!links.empty())
        {
            const float scale = updated.getCellRef().getScale();
            const auto frame = shieldTransform(scale, rotation, position);
            const auto renderedFrame = shieldTransform(scale, renderedRotation, renderedPosition);
            std::erase_if(links, [&](const ESM::AnimationState::ShieldProjectile& link) {
                Ptr missile = mWorldModel.getPtr(link.mReference);
                if (missile.isEmpty())
                    return false;
                if (!missile.isInCell() || missile.mRef->isDeleted() || mPhysics->getObject(missile))
                {
                    mAttachedShieldProjectileRefs.erase(link.mReference);
                    return true;
                }
                const osg::Matrixf local(link.mTransform.data());
                if (authoritativeChanged)
                {
                    const auto pose = embeddedProjectilePose(local * frame);
                    if (missile.getCell() != updated.getCell())
                        missile = moveObject(missile, updated.getCell(), pose.asVec3(), false);
                    missile.getRefData().setPosition(pose);
                }
                if (missile.getRefData().getBaseNode())
                {
                    const auto visible = local * renderedFrame;
                    mRendering->moveObject(missile, visible.getTrans());
                    mRendering->rotateObject(missile, visible.getRotate());
                }
                return false;
            });
        }
        if (object)
        {
            if (const auto* profile = object->getScenery(); profile && profile->sections)
                MWRender::bendSack(*updated.getRefData().getBaseNode(), *profile->sections, object->sackPose());
            if (object->updateNavigationRequired(authoritativeChanged))
                updateNavigatorObject(*object);
        }
    }

    void World::setDynamicObjectSleeping(const Ptr& ptr, bool sleeping)
    {
        if (mRendering)
            mRendering->setDynamicObjectSleeping(ptr, sleeping);
    }

    void World::updateDynamicRigidBatch(unsigned int frameNumber)
    {
        if (mRendering)
            mRendering->updateDynamicRigidBatch(frameNumber);
    }

    void World::queueMovement(const Ptr& ptr, const osg::Vec3f& velocity)
    {
        mPhysics->queueObjectMovement(ptr, velocity);
        if (ptr == MWMechanics::getPlayer())
            MWBase::Environment::get().getSoundManager()->setListenerVel(velocity);
    }

    void World::updateAnimatedCollisionShape(const Ptr& ptr)
    {
        mPhysics->updateAnimatedCollisionShape(ptr);
    }

    bool World::isPinAttachment(const Ptr& item) const
    {
        if (item.getType() != ESM::REC_WEAP)
            return false;
        for (const auto& pin : mWallPins)
            if (pin.weapon.id() == item.getCellRef().getRefNum())
                return true;
        return false;
    }

    void World::promoteUntouchedPropsInBoxes(const std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& boxes)
    {
        if (boxes.empty() || !mPhysics || !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return;

        // Coalesce overlapping promotion boxes to avoid O(N_items * N_boxes) inner
        // checks when dozens of dynamic props move together in a pile.
        auto& merged = mPropPromotionMergedBoxes;
        merged.clear();
        if (merged.capacity() < boxes.size())
            merged.reserve(boxes.size());
        for (const auto& box : boxes)
        {
            bool combined = false;
            for (auto& m : merged)
            {
                if (box.first.x() <= m.second.x() && box.second.x() >= m.first.x()
                    && box.first.y() <= m.second.y() && box.second.y() >= m.first.y()
                    && box.first.z() <= m.second.z() && box.second.z() >= m.first.z())
                {
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        m.first[axis] = std::min(m.first[axis], box.first[axis]);
                        m.second[axis] = std::max(m.second[axis], box.second[axis]);
                    }
                    combined = true;
                    break;
                }
            }
            if (!combined)
                merged.push_back(box);
        }

        osg::Vec3f allMin = merged.front().first;
        osg::Vec3f allMax = merged.front().second;
        for (std::size_t i = 1; i < merged.size(); ++i)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                allMin[axis] = std::min(allMin[axis], merged[i].first[axis]);
                allMax[axis] = std::max(allMax[axis], merged[i].second[axis]);
            }
        }
        constexpr float coarseMargin = 120.f;
        const auto intersectsAnyBox = [&](const osg::Vec3f& center, float radius) {
            const float r2 = radius * radius;
            for (const auto& [bMin, bMax] : merged)
            {
                const float dx = std::clamp(center.x(), bMin.x(), bMax.x()) - center.x();
                const float dy = std::clamp(center.y(), bMin.y(), bMax.y()) - center.y();
                const float dz = std::clamp(center.z(), bMin.z(), bMax.z()) - center.z();
                if (dx * dx + dy * dy + dz * dz <= r2)
                    return true;
            }
            return false;
        };

        const auto& activeCells = mWorldScene->getActiveCells();
        if (mAttachedShieldProjectilesDirty)
        {
            mAttachedShieldProjectileRefs.clear();
            const auto collectShieldProjectiles = [&](const Ptr& item) {
                if (item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled())
                    return true;
                for (const auto& link : item.getRefData().getAnimationState().mShieldProjectiles)
                    mAttachedShieldProjectileRefs.insert(link.mReference);
                return true;
            };
            for (CellStore* cell : activeCells)
                cell->forEachType<ESM::Armor>(collectShieldProjectiles);
            mAttachedShieldProjectilesDirty = false;
        }

        const auto isAttachedShieldProjectile = [&](const Ptr& item) {
            return item.getType() == ESM::REC_WEAP && !mAttachedShieldProjectileRefs.empty()
                && mAttachedShieldProjectileRefs.contains(item.getCellRef().getRefNum());
        };

        const auto visit = [&](const Ptr& item) {
            if (item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled())
                return true;
            const osg::Vec3f pos = item.getRefData().getPosition().asVec3();
            if (pos.x() < allMin.x() - coarseMargin || pos.x() > allMax.x() + coarseMargin
                || pos.y() < allMin.y() - coarseMargin || pos.y() > allMax.y() + coarseMargin
                || pos.z() < allMin.z() - coarseMargin || pos.z() > allMax.z() + coarseMargin)
                return true;
            const auto* baseNode = item.getRefData().getBaseNode();
            if (!baseNode)
                return true;
            const auto* object = mPhysics->getObject(item);
            if (object && object->isDynamic())
                return true;
            const osg::BoundingSphere bs = baseNode->getBound();
            const osg::Vec3f center = bs.valid() ? bs.center() : pos;
            const float radius = bs.valid() ? std::min(bs.radius(), 110.f) : 16.f;
            // Moving furniture must not turn its own attachment back into
            // loose cargo. Deliberate pickup still releases it normally.
            if (!intersectsAnyBox(center, radius) || isPinAttachment(item) || isAttachedShieldProjectile(item))
                return true;
            if (mPhysics->promoteSleepingProp(item))
                ++mPhysics->frameTelemetry().promotedPropsCount;
            return true;
        };

        auto& candidateCells = mPropPromotionCandidateCells;
        candidateCells.clear();
        if (candidateCells.capacity() < activeCells.size())
            candidateCells.reserve(activeCells.size());
        for (CellStore* cell : activeCells)
        {
            const auto* cellRecord = cell->getCell();
            if (cellRecord && cellRecord->isExterior())
            {
                const float cellSize = static_cast<float>(ESM::Cell::sSize);
                const float cellMinX = static_cast<float>(cellRecord->getGridX()) * cellSize;
                const float cellMinY = static_cast<float>(cellRecord->getGridY()) * cellSize;
                if (cellMinX + cellSize < allMin.x() - coarseMargin || cellMinX > allMax.x() + coarseMargin
                    || cellMinY + cellSize < allMin.y() - coarseMargin || cellMinY > allMax.y() + coarseMargin)
                    continue;
            }
            candidateCells.push_back(cell);
        }
        for (CellStore* cell : candidateCells)
        {
            cell->forEachType<ESM::Book>(visit);
            cell->forEachType<ESM::Miscellaneous>(visit);
            cell->forEachType<ESM::Potion>(visit);
            cell->forEachType<ESM::Ingredient>(visit);
            cell->forEachType<ESM::Apparatus>(visit);
            cell->forEachType<ESM::Clothing>(visit);
            cell->forEachType<ESM::Armor>(visit);
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Lockpick>(visit);
            cell->forEachType<ESM::Probe>(visit);
            cell->forEachType<ESM::Repair>(visit);
            cell->forEachType<ESM::Light>(visit);
        }
    }

    void World::promoteNearbyUntouchedProps(float duration)
    {
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalDynamicProps && duration > 0.f)
            for (const auto& item : mPhysics->getSceneryImpacts(duration))
                prepareScenery(item);
        auto boxes = mPhysics->getDynamicPropPromotionBoxes(duration);
        if (mProjectileManager && Settings::game().mBrutalDynamicProps)
            mProjectileManager->getActiveProjectileBoxes(duration, boxes);
        if (mPhysics->hasHeldObject())
        {
            const auto* camera = mRendering->getCamera();
            const osg::Vec3f p0(camera->getViewPosition());
            const osg::Vec3f p1 = p0 + camera->getOrient() * osg::Vec3f(0, 95.f, 0);
            const float pad = std::max(28.f, mPhysics->getHeldGrip().half.length() + 24.f);
            const osg::Vec3f lo(std::min(p0.x(), p1.x()) - pad, std::min(p0.y(), p1.y()) - pad,
                std::min(p0.z(), p1.z()) - pad);
            const osg::Vec3f hi(std::max(p0.x(), p1.x()) + pad, std::max(p0.y(), p1.y()) + pad,
                std::max(p0.z(), p1.z()) + pad);
            boxes.emplace_back(lo, hi);
        }
        promoteUntouchedPropsInBoxes(boxes);
    }

    void World::wakeSupportedProps(const Ptr& support, const osg::BoundingBoxf& supportBounds)
    {
        std::vector<Ptr> cargo;
        collectSupportedProps(support, supportBounds, cargo, nullptr);
        wakeCargo(cargo, support.getType() == ESM::REC_CONT || support.getType() == ESM::REC_STAT);
    }

    void World::wakeCargo(std::span<const Ptr> cargo, bool persistent)
    {
        for (const auto& item : cargo)
            if (mPhysics->wakeDynamicProp(item) && persistent && !item.getRefData().getReleasedMotion())
                item.getRefData().setReleasedMotion({ ESM::ReleasedEquipmentMotion::State::Moving });
    }

    bool World::collectSupportedProps(const Ptr& support, const osg::BoundingBoxf& supportBounds,
        std::vector<Ptr>& cargo, const MWPhysics::Object* proposed) const
    {
        if (!mPhysics || !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab)
            || !supportBounds.valid())
            return true;
        const Ptr held = mPhysics->getHeldObject();
        constexpr float xyMargin = 90.f;
        constexpr float zBelow = 8.f;
        constexpr float zAbove = 140.f;
        const osg::Vec3f searchMin(supportBounds._min.x() - xyMargin, supportBounds._min.y() - xyMargin,
            supportBounds._min.z() - zBelow);
        const osg::Vec3f searchMax(supportBounds._max.x() + xyMargin, supportBounds._max.y() + xyMargin,
            supportBounds._max.z() + zAbove);

        struct Candidate
        {
            Ptr item;
            osg::BoundingBoxf bounds;
            bool woken = false;
        };
        std::vector<Candidate> candidates;
        const auto visit = [&](const Ptr& item) {
            if (item == support || item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                || !item.getRefData().getBaseNode())
                return true;
            const osg::Vec3f pos = item.getRefData().getPosition().asVec3();
            if (pos.x() < searchMin.x() - 120.f || pos.x() > searchMax.x() + 120.f
                || pos.y() < searchMin.y() - 120.f || pos.y() > searchMax.y() + 120.f
                || pos.z() < searchMin.z() - 120.f || pos.z() > searchMax.z() + 120.f)
                return true;
            if (!mPhysics->canHoldObject(item) || isPinAttachment(item))
                return true;
            const auto bounds = mRendering->getCullSafeBoundingBox(item);
            if (!bounds.valid()
                || bounds._max.x() < searchMin.x() || bounds._min.x() > searchMax.x()
                || bounds._max.y() < searchMin.y() || bounds._min.y() > searchMax.y()
                || bounds._max.z() < searchMin.z() || bounds._min.z() > searchMax.z())
                return true;
            candidates.push_back({ item, bounds, false });
            return true;
        };

        for (CellStore* cell : mWorldScene->getActiveCells())
        {
            cell->forEachType<ESM::Book>(visit);
            cell->forEachType<ESM::Miscellaneous>(visit);
            cell->forEachType<ESM::Potion>(visit);
            cell->forEachType<ESM::Ingredient>(visit);
            cell->forEachType<ESM::Apparatus>(visit);
            cell->forEachType<ESM::Clothing>(visit);
            cell->forEachType<ESM::Armor>(visit);
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Lockpick>(visit);
            cell->forEachType<ESM::Probe>(visit);
            cell->forEachType<ESM::Repair>(visit);
            cell->forEachType<ESM::Light>(visit);
        }
        if (candidates.empty())
            return true;

        std::vector<osg::BoundingBoxf> queue{ supportBounds };
        for (std::size_t idx = 0; idx < queue.size(); ++idx)
        {
            const osg::BoundingBoxf a = queue[idx];
            const float aWidthX = std::max(0.f, a._max.x() - a._min.x());
            const float aWidthY = std::max(0.f, a._max.y() - a._min.y());
            const float aHeight = std::max(0.f, a._max.z() - a._min.z());
            const float minStep = std::min(0.25f, aHeight * 0.15f);
            for (auto& c : candidates)
            {
                if (c.woken)
                    continue;
                const osg::BoundingBoxf& b = c.bounds;
                const float bWidthX = std::max(0.f, b._max.x() - b._min.x());
                const float bWidthY = std::max(0.f, b._max.y() - b._min.y());
                const float insetX = std::min(0.25f, 0.2f * std::min(aWidthX, bWidthX));
                const float insetY = std::min(0.25f, 0.2f * std::min(aWidthY, bWidthY));
                if (b._max.x() <= a._min.x() + insetX || b._min.x() >= a._max.x() - insetX
                    || b._max.y() <= a._min.y() + insetY || b._min.y() >= a._max.y() - insetY)
                    continue;
                if (idx == 0 && proposed && b.zMin() < a.zMax() - .85f && b.zMax() > a.zMin() + .85f
                    && mPhysics->overlapsScenery(*proposed, c.item))
                    return false;
                const bool restingAbove = b._min.z() >= a._min.z() + minStep && b._min.z() <= a._max.z() + 3.5f;
                const float bCenterX = 0.5f * (b._min.x() + b._max.x());
                const float bCenterY = 0.5f * (b._min.y() + b._max.y());
                const float bCenterZ = 0.5f * (b._min.z() + b._max.z());
                const bool nestedInside = bCenterX >= a._min.x() && bCenterX <= a._max.x()
                    && bCenterY >= a._min.y() && bCenterY <= a._max.y()
                    && bWidthX * bWidthY < aWidthX * aWidthY * 0.85f
                    && b._min.z() >= a._min.z() - 3.f && b._min.z() <= a._max.z() + 3.5f
                    && bCenterZ > a._min.z() + 0.25f && b._max.z() > a._min.z() + 0.5f;
                if (!restingAbove && !nestedInside)
                    continue;
                c.woken = true;
                if (std::find(cargo.begin(), cargo.end(), c.item) == cargo.end())
                    cargo.push_back(c.item);
                queue.push_back(b);
            }
        }
        return true;
    }

    void World::doPhysics(
        float duration, Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber, Misc::FrameStats& stats)
    {
        const auto tStart = Misc::FrameClock::now();
        auto& tel = mPhysics->frameTelemetry();
        tel.frameDtMs = static_cast<double>(duration) * 1000.0;
        tel.promotedPropsCount = 0;

        processDoors(duration);
        mProjectileManager->update(duration);
        const auto tPromote0 = Misc::FrameClock::now();
        if (mPhysics->willStepSimulation(duration) || mPhysics->hasHeldObject())
            promoteNearbyUntouchedProps(duration);
        const auto tStep0 = Misc::FrameClock::now();
        mPhysics->stepSimulation(duration, mDiscardMovements, statsEpoch, frameNumber, stats);
        mProjectileManager->processHits();
        mDiscardMovements = false;
        const auto tActors0 = Misc::FrameClock::now();
        mPhysics->moveActors();
        const auto tDyn0 = Misc::FrameClock::now();
        mPhysics->moveDynamicObjects();
        const auto tDyn1 = Misc::FrameClock::now();
        processThrownObjects();
        const auto tRag0 = Misc::FrameClock::now();
        mPhysics->moveNpcRagdolls(duration);
        const auto tRag1 = Misc::FrameClock::now();
        updateWallPins();
        updateExteriorFragments();
        const auto tEnd = Misc::FrameClock::now();

        tel.promotePropsMs = Misc::secondsBetween(tPromote0, tStep0) * 1000.0;
        tel.moveActorsMs = Misc::secondsBetween(tActors0, tDyn0) * 1000.0;
        tel.moveDynamicObjectsMs = Misc::secondsBetween(tDyn0, tDyn1) * 1000.0;
        tel.moveNpcRagdollsMs = Misc::secondsBetween(tRag0, tRag1) * 1000.0;
        tel.worldDoPhysicsMs = Misc::secondsBetween(tStart, tEnd) * 1000.0;
        tel.worldMiscMs = std::max(0.0,
            tel.worldDoPhysicsMs - tel.promotePropsMs - tel.stepSimulationMs
                - tel.moveActorsMs - tel.moveDynamicObjectsMs - tel.moveNpcRagdollsMs);
    }

    void World::updateNavigator()
    {
        auto navigatorUpdateGuard = mNavigator->makeUpdateGuard();

        mPhysics->forEachAnimatedObject([&](const auto& pair) {
            const auto [object, changed] = pair;
            if (changed)
                updateNavigatorObject(*object, navigatorUpdateGuard.get());
        });

        for (const auto& door : mDoorStates)
            if (const auto object = mPhysics->getObject(door.first))
                updateNavigatorObject(*object, navigatorUpdateGuard.get());

        mNavigator->update(getPlayerPtr().getRefData().getPosition().asVec3(), navigatorUpdateGuard.get());
    }

    void World::updateNavigatorObject(
        const MWPhysics::Object& object, const DetourNavigator::UpdateGuard* navigatorUpdateGuard)
    {
        if (object.getShapeInstance()->mVisualCollisionType != Resource::VisualCollisionType::None)
            return;
        const MWWorld::Ptr ptr = object.getPtr();
        const DetourNavigator::ObjectShapes shapes(object.getShapeInstance(),
            DetourNavigator::ObjectTransform{ ptr.getRefData().getPosition(), ptr.getCellRef().getScale() });
        mNavigator->updateObject(
            DetourNavigator::ObjectId(&object), shapes, object.getTransform(), navigatorUpdateGuard);
    }

    const MWPhysics::RayCastingInterface* World::getRayCasting() const
    {
        return mPhysics.get();
    }

    bool World::rotateDoor(const Ptr door, MWWorld::DoorState state, float duration)
    {
        const ESM::Position& objPos = door.getRefData().getPosition();
        auto oldRot = objPos.asRotationVec3();
        auto newRot = oldRot;

        float minRot = door.getCellRef().getPosition().rot[2];
        float maxRot = minRot + osg::DegreesToRadians(90.f);

        float diff = duration * osg::DegreesToRadians(90.f) * (state == MWWorld::DoorState::Opening ? 1 : -1);
        float targetRot = std::clamp(oldRot.z() + diff, minRot, maxRot);
        newRot.z() = targetRot;
        rotateObject(door, newRot, MWBase::RotationFlag_none);

        bool reached = (targetRot == maxRot && state != MWWorld::DoorState::Idle) || targetRot == minRot;

        /// \todo should use convexSweepTest here
        bool collisionWithActor = false;
        for (auto& [ptr, point, normal] :
            mPhysics->getCollisionsPoints(door, MWPhysics::Layers::DOOR, MWPhysics::Layers::ACTOR))
        {

            if (ptr.getClass().isActor())
            {
                auto localPoint = objPos.asVec3() - point;
                osg::Vec3f direction = osg::Quat(diff, osg::Vec3f(0, 0, 1)) * localPoint - localPoint;
                direction.normalize();
                mPhysics->reportCollision(point, normal);
                if (direction * normal < 0) // door is turning away from actor
                    continue;

                collisionWithActor = true;

                // Collided with actor, ask actor to try to avoid door
                if (ptr != getPlayerPtr())
                {
                    MWMechanics::AiSequence& seq = ptr.getClass().getCreatureStats(ptr).getAiSequence();
                    if (seq.getTypeId() != MWMechanics::AiPackageTypeId::AvoidDoor) // Only add it once
                        seq.stack(MWMechanics::AiAvoidDoor(door), ptr);
                }

                // we need to undo the rotation
                reached = false;
            }
        }

        // Cancel door closing sound if collision with actor is detected
        if (collisionWithActor)
        {
            const ESM::Door* ref = door.get<ESM::Door>()->mBase;

            if (state == MWWorld::DoorState::Opening)
            {
                const ESM::RefId& openSound = ref->mOpenSound;
                if (!openSound.empty()
                    && MWBase::Environment::get().getSoundManager()->getSoundPlaying(door, openSound))
                    MWBase::Environment::get().getSoundManager()->stopSound3D(door, openSound);
            }
            else if (state == MWWorld::DoorState::Closing)
            {
                const ESM::RefId& closeSound = ref->mCloseSound;
                if (!closeSound.empty()
                    && MWBase::Environment::get().getSoundManager()->getSoundPlaying(door, closeSound))
                    MWBase::Environment::get().getSoundManager()->stopSound3D(door, closeSound);
            }

            rotateObject(door, oldRot, MWBase::RotationFlag_none);
        }

        return reached;
    }

    void World::processDoors(float duration)
    {
        auto it = mDoorStates.begin();
        while (it != mDoorStates.end())
        {
            if (!mWorldScene->isCellActive(*it->first.getCell()) || !it->first.getRefData().getBaseNode())
            {
                // The door is no longer in an active cell, or it was disabled.
                // Erase from mDoorStates, since we no longer need to move it.
                // Once we load the door's cell again (or re-enable the door), Door::insertObject will reinsert to
                // mDoorStates.
                mDoorStates.erase(it++);
            }
            else
            {
                bool reached = rotateDoor(it->first, it->second, duration);

                if (reached)
                {
                    // Mark as non-moving
                    it->first.getClass().setDoorState(it->first, MWWorld::DoorState::Idle);
                    mDoorStates.erase(it++);
                }
                else
                    ++it;
            }
        }
    }

    void World::setActorCollisionMode(const MWWorld::Ptr& ptr, bool internal, bool external)
    {
        MWPhysics::Actor* physicActor = mPhysics->getActor(ptr);
        if (physicActor && physicActor->getCollisionMode() != internal)
        {
            physicActor->enableCollisionMode(internal);
            physicActor->enableCollisionBody(external);
        }
    }

    bool World::isActorCollisionEnabled(const MWWorld::Ptr& ptr)
    {
        MWPhysics::Actor* physicActor = mPhysics->getActor(ptr);
        return physicActor && physicActor->getCollisionMode();
    }

    bool World::toggleCollisionMode()
    {
        if (mPhysics->toggleCollisionMode())
        {
            adjustPosition(getPlayerPtr(), true);
            return true;
        }

        return false;
    }

    bool World::toggleRenderMode(MWRender::RenderMode mode)
    {
        switch (mode)
        {
            case MWRender::Render_CollisionDebug:
                return mPhysics->toggleDebugRendering();
            default:
                return mRendering->toggleRenderMode(mode);
        }
    }

    void World::update(float duration, bool paused)
    {
        if (mGoToJail && !paused)
            goToJail();

        // Reset "traveling" flag - there was a frame to detect traveling.
        mPlayerTraveling = false;

        // The same thing for "in jail" flag: reset it if:
        // 1. Player was in jail
        // 2. Jailing window was closed
        if (mPlayerInJail && !mGoToJail && !MWBase::Environment::get().getWindowManager()->containsMode(MWGui::GM_Jail))
            mPlayerInJail = false;

        updateWeather(duration, paused);

        updateNavigator();

        mPlayer->update();

        mPhysics->debugDraw();

        mWorldScene->update(duration);
        updateSeparatedCorpses();

        mRendering->update(duration, paused);

        updateSoundListener();

        mSpellPreloadTimer -= duration;
        if (mSpellPreloadTimer <= 0.f)
        {
            mSpellPreloadTimer = 0.1f;
            preloadSpells();
        }

        if (mWorldScene->hasCellLoaded())
        {
            mNavigator->wait(DetourNavigator::WaitConditionType::requiredTilesPresent,
                MWBase::Environment::get().getWindowManager()->getLoadingScreen());
            mWorldScene->resetCellLoaded();
        }
    }

    void World::sampleNpcRagdollAnimation(float duration)
    {
        mPhysics->sampleNpcRagdollAnimation(mTimeManager->isPaused() ? 0.f : duration);
    }

    void World::clearHeldVisual()
    {
        for (const auto& entry : mHeldVisuals)
            if (entry.node.valid())
            {
                entry.node->setNodeMask(entry.mask);
                if (entry.cull)
                    entry.node->removeCullCallback(entry.cull);
            }
        mHeldVisuals.clear();
    }

    void World::resolveHeldThrow(bool released)
    {
        if (!mHeldThrow)
            return;
        const auto throwId = mHeldThrow->id;
        mHeldThrow.reset();
        if (throwId != 0)
            MWBase::Environment::get().getLuaManager()->objectThrowResolved(getPlayerPtr(), throwId, released);
    }

    void World::samplePlayerObjectGrip(float duration, float realFrameDuration, const osg::FrameStamp& frameStamp)
    {
        const bool paused = mTimeManager->isPaused();
        const float realDuration = paused ? 0.f : realFrameDuration;
        const Ptr player = getPlayerPtr();
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player));
        if (animation)
        {
            animation->advanceHeldGripFade(realDuration);
            animation->setHeldGripHidden(false);
        }
        const Ptr item = mPhysics->getHeldObject();
        if (item.isEmpty())
        {
            if (animation)
                animation->clearHeldGripPocketStow();
            clearHeldVisual();
            resolveHeldThrow(false);
            if (mHadHeldObject)
            {
                const Ptr lost = mLastHeldObject.ptrOrEmpty();
                mLastHeldObject = {};
                mHadHeldObject = false;
                if (!player.isEmpty())
                    MWBase::Environment::get().getLuaManager()->objectGripLost(player, lost);
            }
            return;
        }
        const auto* camera = mRendering->getCamera();
        auto* node = item.getRefData().getBaseNode();
        const unsigned fragment = mPhysics->getHeldFragment();
        auto* corpse = fragment ? dynamic_cast<MWRender::ActorAnimation*>(getAnimation(item)) : nullptr;
        const auto nodes = fragment
            ? (corpse ? corpse->getDetachedFragmentNodes(fragment) : std::vector<osg::Node*>())
            : std::vector<osg::Node*>{ node };
        if (!node || !item.getRefData().isEnabled() || !item.isInCell() || !player.isInCell()
            || (fragment ? !mPhysics->hasResidentFragment(item, fragment)
                         : item.getCell()->getCell()->getWorldSpace() != player.getCell()->getCell()->getWorldSpace())
            || !isFirstPerson() || nodes.empty() || !grabControlsEnabled() || !Settings::game().mBrutalObjectGrab
            || (mPhysics->getHeldGrip().scenery && !mPhysics->canHoldObject(item))
            || player.getClass().getCreatureStats(player).isDead())
        {
            clearHeldVisual();
            resolveHeldThrow(false);
            mPhysics->releaseHeldObject(player, camera->getPosition(), camera->getOrient() * osg::Vec3f(0, 1, 0), 0.f, false);
            mLastHeldObject = {};
            mHadHeldObject = false;
            if (!player.isEmpty())
                MWBase::Environment::get().getLuaManager()->objectGripLost(player, item);
            return;
        }
        mLastHeldObject = SafePtr(item);
        mHadHeldObject = true;
        if (animation)
        {
            const bool coasted = !paused && duration > 0.f && mPhysics->advanceHeldPickupCoast(duration);
            osg::Vec3f position;
            osg::Quat rotation;
            bool lifted = false;
            const osg::Vec3f eye(camera->getViewPosition());
            const auto sweep = [&](const osg::Vec3f& from, const osg::Vec3f& to, const osg::Quat& orientation) {
                return mPhysics->sweepHeldObject(from, to, orientation);
            };
            const auto clear = [&](const osg::Vec3f& origin, const osg::Quat& orientation) {
                return mPhysics->heldObjectPoseClear(origin, orientation, eye);
            };
            const auto result = animation->fitHeldObjectGrip(mPhysics->getHeldGrip(), mPhysics->getHeldPickupTransform(),
                eye, camera->getOrient(), sweep, clear, frameStamp, position, rotation, lifted, realDuration);
            // Failed visual fitting changes visibility, never ownership of the item.
            if (result == MWRender::NpcAnimation::HeldGripResult::Occluded)
                animation->setHeldGripHidden(true);
            if (result != MWRender::NpcAnimation::HeldGripResult::Waiting)
            {
                if (lifted)
                    mPhysics->markHeldPickupContacted();
                mPhysics->placeHeldObject(position, rotation, realDuration);
                if (corpse)
                    mPhysics->poseHeldFragment(*corpse);
                else
                {
                    mRendering->moveObject(item, position);
                    mRendering->rotateObject(item, rotation);
                }
            }
            else if (coasted)
            {
                const auto& pickup = mPhysics->getHeldPickupTransform();
                mPhysics->placeHeldObject(pickup.getTrans(), pickup.getRotate(), 0.f);
                if (corpse)
                    mPhysics->poseHeldFragment(*corpse);
                else
                {
                    mRendering->moveObject(item, pickup.getTrans());
                    mRendering->rotateObject(item, pickup.getRotate());
                }
            }
            if (lifted && result != MWRender::NpcAnimation::HeldGripResult::Waiting
                && (mHeldVisuals.size() != nodes.size()
                || !std::equal(nodes.begin(), nodes.end(), mHeldVisuals.begin(),
                    [](auto* current, const auto& tracked) { return current == tracked.node.get(); })))
            {
                clearHeldVisual();
                for (auto* visual : nodes)
                {
                    osg::ref_ptr<osg::Callback> cull = animation->makeHeldObjectCullCallback();
                    mHeldVisuals.push_back({ visual, visual->getNodeMask(), cull });
                    visual->setNodeMask(MWRender::Mask_Player);
                    visual->addCullCallback(cull);
                }
            }
        }
        if (!mHeldThrow || mHeldThrow->item.ptrOrEmpty() != item)
        {
            resolveHeldThrow(false);
            return;
        }
        const auto& heldGrip = mPhysics->getHeldGrip();
        const std::string group = heldGrip.meleeWeapon ? "brutal_throw_weapon"
            : (heldGrip.dual ? "brutal_throw_dual" : "brutal_throw_solo");
        const float release = animation ? animation->getTextKeyTime(group + ": release") : -1.f;
        const float time = animation ? animation->getCurrentTime(group) : -1.f;
        const bool atRelease = release >= 0.f && time + .0001f >= release;
        if (paused)
            return;
        mHeldThrow->wait += realDuration;
        if (release >= 0.f && !atRelease && mHeldThrow->wait < .45f)
            return;
        clearHeldVisual();
        if (animation)
            animation->setHeldGripHidden(false);
        // Follow live player aim at release, without the throw animation's camera
        // pitch/yaw/roll. Its downward follow-through must not steer the object
        // into the floor. Use the same aim when the release-key fallback fires.
        const auto aimOrientation = osg::Quat(camera->getPitch(), osg::Vec3f(1, 0, 0))
            * osg::Quat(camera->getYaw(), osg::Vec3f(0, 0, 1));
        const osg::Vec3f aim = aimOrientation * osg::Vec3f(0, 1, 0);
        const osg::Vec3f eye(camera->getViewPosition());
        const bool released
            = mPhysics->releaseHeldObject(player, eye, aim, mHeldThrow->speed, mHeldThrow->adrenaline);
        mLastHeldObject = {};
        mHadHeldObject = false;
        resolveHeldThrow(released);
    }

    void World::samplePlayerSwordWallContact(float duration, const osg::FrameStamp& frameStamp)
    {
        // Never run combat sweeps, mutate pose history, or fire hit callbacks while paused (C3).
        if (mTimeManager->isPaused())
            return;

        // The camera callback runs after the scene's UPDATE callbacks: both the evaluated
        // weapon and the final camera/FOV must be ready before testing visible contact.
        const float dt = duration;
        const auto player = mPlayer->getPlayer();
        auto* playerAnim = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player));
        if (playerAnim)
        {
            if (mPlayer->mShieldBash)
                updatePlayerShieldBash(*playerAnim);
            const bool blocked = playerAnim->sampleSwordWallContact(dt, frameStamp);
            playerAnim->finishSwordWallSweep(blocked);
            if (blocked)
            {
                const auto& contact = playerAnim->getSwordWallContactForAudit();
                spawnBrutalImpact("wall_sparks", contact.position + contact.normal * .6f, contact.normal, 1.5f, false);
                const bool soundPlayed = MWBase::Environment::get().getSoundManager()->playSound3D(
                    contact.position, ESM::RefId::stringRefId("Brutal Sword Stone"), 1.f, 1.f) != nullptr;
                playerAnim->recordSwordWallSound(soundPlayed);
            }
        }

        // Unified swept weapon collision for actively swinging NPCs & armed creatures at ANY distance
        // via the active sweep registry (eliminates the 2048u split-brain cutoff and zero idle per-frame scans!).
        auto* sweepDebug = mRendering ? mRendering->getWeaponSweepDebug() : nullptr;
        const bool debugOn = sweepDebug && sweepDebug->isEnabled();
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeGeometry)
        {
            const auto activeAnims = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
            for (MWRender::WeaponActorAnimation* weaponAnim : activeAnims)
            {
                if (!weaponAnim || weaponAnim == playerAnim)
                    continue;
                if (!MWRender::WeaponActorAnimation::isActiveSweepAnimation(weaponAnim))
                    continue;
                weaponAnim->sampleActorWeaponSweep(dt, frameStamp);
            }

            // Only query nearby actors/props when 3D debug overlay is explicitly enabled (zero idle overhead when OFF!).
            if (debugOn && !player.isEmpty() && player.isInCell())
            {
                const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
                // Slide foot/trip collider visualization when player is sliding
                const auto& pStats = player.getClass().getCreatureStats(player);
                if (pStats.mBrutalSlidePhase != 0)
                {
                    const float yaw = player.getRefData().getPosition().rot[2];
                    const osg::Vec3f fwd(std::sin(yaw), std::cos(yaw), 0.f);
                    sweepDebug->recordSlideFootCollider(playerPos, fwd, getHalfExtents(player, true),
                        pStats.mBrutalSlidePhase);
                }

                // Nearby actor colliders (hull + active guard shield), anatomical dismemberment zones, & idle weapons
                std::vector<MWWorld::Ptr> nearby;
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(playerPos, 450.f, nearby);
                for (const auto& actor : nearby)
                {
                    if (actor == player)
                        continue;
                    auto* anim = getAnimation(actor);
                    if (!anim)
                        continue;
                    const bool dead = actor.getClass().getCreatureStats(actor).isDead();
                    sweepDebug->recordActorCollider(
                        actor, anim, actor.getRefData().getPosition().asVec3(), getHalfExtents(actor, true), dead);
                    sweepDebug->recordActorAnatomicalZones(actor, anim);
                    if (dead)
                        continue;
                    auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(anim);
                    if (weaponAnim && !weaponAnim->hasActiveWeaponSweep())
                        weaponAnim->sampleActorWeaponSweep(dt, frameStamp);
                }

                // Nearby physical props & movable furniture colliders (cups, bottles, crates, barrels, cabinets)
                constexpr float propDebugRadius = 320.f;
                constexpr float propDebugRadius2 = propDebugRadius * propDebugRadius;
                std::size_t propBoxesDrawn = 0;
                constexpr std::size_t maxPropBoxes = 64;
                const auto visitDebugProp = [&](const Ptr& obj) {
                    if (propBoxesDrawn >= maxPropBoxes)
                        return false;
                    if (!obj.getRefData().isEnabled() || !obj.getRefData().getBaseNode())
                        return true;
                    if ((obj.getRefData().getPosition().asVec3() - playerPos).length2() > propDebugRadius2)
                        return true;
                    const float sceneryMass = getSceneryMass(obj);
                    const bool isFurniture = sceneryMass > 0.f;
                    if (!isFurniture && !canHoldObject(obj))
                        return true;
                    const auto bounds = mRendering->getCullSafeBoundingBox(obj);
                    if (bounds.valid())
                    {
                        sweepDebug->recordPropCollider(bounds, isFurniture);
                        ++propBoxesDrawn;
                    }
                    return true;
                };
                for (CellStore* cell : mWorldScene->getActiveCells())
                {
                    if (propBoxesDrawn >= maxPropBoxes)
                        break;
                    cell->forEachType<ESM::Book>(visitDebugProp);
                    cell->forEachType<ESM::Miscellaneous>(visitDebugProp);
                    cell->forEachType<ESM::Potion>(visitDebugProp);
                    cell->forEachType<ESM::Ingredient>(visitDebugProp);
                    cell->forEachType<ESM::Apparatus>(visitDebugProp);
                    cell->forEachType<ESM::Clothing>(visitDebugProp);
                    cell->forEachType<ESM::Armor>(visitDebugProp);
                    cell->forEachType<ESM::Weapon>(visitDebugProp);
                    cell->forEachType<ESM::Light>(visitDebugProp);
                    cell->forEachType<ESM::Container>(visitDebugProp);
                    cell->forEachType<ESM::Static>(visitDebugProp);
                }
            }
        }

        // Flush debug geometry right after this frame's sweeps/zones are recorded (zero 1-frame lag!).
        if (mRendering)
            mRendering->flushWeaponSweepDebug(dt);
    }

    void World::updatePhysics(float duration, bool paused, Misc::FrameClock::time_point statsEpoch,
        unsigned int frameNumber, Misc::FrameStats& stats)
    {
        if (!paused)
        {
            doPhysics(duration, statsEpoch, frameNumber, stats);
        }
        else
        {
            // zero the async stats if we are paused
            stats.setAttribute(frameNumber, "physicsworker_time_begin", 0);
            stats.setAttribute(frameNumber, "physicsworker_time_taken", 0);
            stats.setAttribute(frameNumber, "physicsworker_time_end", 0);
        }
    }

    void World::preloadSpells()
    {
        const ESM::RefId& selectedSpell = MWBase::Environment::get().getWindowManager()->getSelectedSpell();
        if (!selectedSpell.empty())
        {
            const ESM::Spell* spell = mStore.get<ESM::Spell>().search(selectedSpell);
            if (spell)
                preloadEffects(&spell->mEffects);
        }
        const MWWorld::Ptr& selectedEnchantItem
            = MWBase::Environment::get().getWindowManager()->getSelectedEnchantItem();
        if (!selectedEnchantItem.isEmpty())
        {
            const ESM::RefId& enchantId = selectedEnchantItem.getClass().getEnchantment(selectedEnchantItem);
            if (!enchantId.empty())
            {
                const ESM::Enchantment* ench = mStore.get<ESM::Enchantment>().search(enchantId);
                if (ench)
                    preloadEffects(&ench->mEffects);
            }
        }
        const MWWorld::Ptr& selectedWeapon = MWBase::Environment::get().getWindowManager()->getSelectedWeapon();
        if (!selectedWeapon.isEmpty())
        {
            const ESM::RefId& enchantId = selectedWeapon.getClass().getEnchantment(selectedWeapon);
            if (!enchantId.empty())
            {
                const ESM::Enchantment* ench = mStore.get<ESM::Enchantment>().search(enchantId);
                if (ench && ench->mData.mType == ESM::Enchantment::WhenStrikes)
                    preloadEffects(&ench->mEffects);
            }
        }
    }

    void World::updateSoundListener()
    {
        const MWRender::Camera* camera = mRendering->getCamera();
        const auto& player = getPlayerPtr();
        const ESM::Position& refpos = player.getRefData().getPosition();
        osg::Vec3f listenerPos, up, forward;
        osg::Quat listenerOrient;

        if (isFirstPerson() || Settings::sound().mCameraListener)
            listenerPos = camera->getPosition();
        else
            listenerPos = refpos.asVec3() + osg::Vec3f(0, 0, 1.85f * mPhysics->getHalfExtents(player).z());

        if (isFirstPerson() || Settings::sound().mCameraListener)
            listenerOrient = camera->getOrient();
        else
            listenerOrient = osg::Quat(refpos.rot[1], osg::Vec3f(0, -1, 0))
                * osg::Quat(refpos.rot[0], osg::Vec3f(-1, 0, 0)) * osg::Quat(refpos.rot[2], osg::Vec3f(0, 0, -1));

        forward = listenerOrient * osg::Vec3f(0, 1, 0);
        up = listenerOrient * osg::Vec3f(0, 0, 1);

        bool underwater = isUnderwater(player.getCell(), camera->getPosition());

        MWBase::Environment::get().getSoundManager()->setListenerPosDir(listenerPos, forward, up, underwater);
    }

    void World::updateFocusObject()
    {
        try
        {
            // inform the GUI about focused object
            MWWorld::Ptr object = getFocusObject();

            // retrieve the object's top point's screen position so we know where to place the floating label
            if (!object.isEmpty())
            {
                osg::BoundingBox bb = mPhysics->getBoundingBox(object);
                if (!bb.valid())
                    bb = mRendering->getObjectBounds(object, MWRender::Mask_ParticleSystem | MWRender::Mask_Effect);
                const osg::Vec2f pos = mRendering->getScreenCoords(bb);
                MWBase::Environment::get().getWindowManager()->setFocusObjectScreenCoords(pos.x(), pos.y());
            }

            MWBase::Environment::get().getWindowManager()->setFocusObject(object);
        }
        catch (std::exception& e)
        {
            Log(Debug::Error) << "Error updating focus object: " << e.what();
        }
    }

    MWWorld::Ptr World::getFocusObject(float maxDistance, bool ignorePlayer)
    {
        const float camDist = mRendering->getCamera()->getCameraDistance();
        maxDistance += camDist;
        MWWorld::Ptr focusObject;
        MWRender::RenderingManager::RayResult rayToObject;

        const bool ignoreTerrain = !Settings::game().mTerrainObstructsFocus;
        osg::Vec3f rayFrom, rayTo;

        if (MWBase::Environment::get().getWindowManager()->isGuiMode())
        {
            float x, y;
            MWBase::Environment::get().getWindowManager()->getMousePosition(x, y);
            rayToObject = mRendering->castCameraToViewportRay(
                x, y, maxDistance, ignorePlayer, false, ignoreTerrain, true, &rayFrom, &rayTo);
        }
        else
            rayToObject = mRendering->castCameraToViewportRay(
                0.5f, 0.5f, maxDistance, ignorePlayer, false, ignoreTerrain, true, &rayFrom, &rayTo);

        // Ragdolls already have exact per-limb convex hulls in Jolt's BVH.
        // Testing them via Jolt avoids brute-force CPU triangle intersection
        // over dozens of skinned meshes when looking at a pile of corpses.
        auto isVisibleRagdollTarget = [](const MWWorld::Ptr& ptr) -> bool {
            if (ptr.isEmpty() || !ptr.isInCell() || ptr.mRef->isDeleted() || !ptr.getRefData().isEnabled())
                return false;
            const auto* base = ptr.getRefData().getBaseNode();
            if (!base)
                return false;
            return (base->getNodeMask() & (MWRender::Mask_Actor | MWRender::Mask_ActorPickOnly | MWRender::Mask_Player))
                != 0;
        };
        const auto ragHit = mPhysics->castRagdollRay(rayFrom, rayTo, ignorePlayer, {},
            MWRender::Mask_Actor | MWRender::Mask_ActorPickOnly | MWRender::Mask_Player, false);
        if (ragHit.mHit && isVisibleRagdollTarget(ragHit.mHitObject))
        {
            const float ragDist2 = (ragHit.mHitPos - rayFrom).length2();
            const float osgDist2 = rayToObject.mHit ? (rayToObject.mHitPointWorld - rayFrom).length2()
                                                    : std::numeric_limits<float>::max();
            if (!rayToObject.mHit || ragDist2 < osgDist2)
            {
                const float span = std::max(1e-3f, (rayTo - rayFrom).length());
                rayToObject.mHit = true;
                rayToObject.mHitObject = ragHit.mHitObject;
                rayToObject.mHitRefnum = ESM::RefNum();
                rayToObject.mHitPointWorld = ragHit.mHitPos;
                rayToObject.mHitNormalWorld = ragHit.mHitNormal;
                rayToObject.mRatio = std::clamp(std::sqrt(ragDist2) / span, 0.f, 1.f);
            }
        }

        focusObject = rayToObject.mHitObject;
        if (focusObject.isEmpty() && rayToObject.mHitRefnum.isSet())
            focusObject = MWBase::Environment::get().getWorldModel()->getPtr(rayToObject.mHitRefnum);
        if (rayToObject.mHit)
            mDistanceToFocusObject = (rayToObject.mRatio * maxDistance) - camDist;
        else
            mDistanceToFocusObject = -1;
        mFocusRay = { rayToObject.mHit, rayToObject.mHitPointWorld, rayToObject.mHitNormalWorld, focusObject };
        return focusObject;
    }

    bool World::castRenderingRay(MWPhysics::RayCastingResult& res, const osg::Vec3f& from, const osg::Vec3f& to,
        bool ignorePlayer, bool ignoreActors, bool ignoreTerrain, std::span<const MWWorld::Ptr> ignoreList,
        bool melee, bool skipRagdolls, bool includeAdaptiveGuards)
    {
        MWRender::RenderingManager::RayResult rayRes = mRendering->castRay(
            from, to, ignorePlayer, ignoreActors, ignoreTerrain, ignoreList, melee, skipRagdolls, includeAdaptiveGuards);
        if (!ignoreActors && !skipRagdolls)
        {
            const auto ragHit = mPhysics->castRagdollRay(
                from, to, ignorePlayer, ignoreList, MWRender::Mask_ActorPickOnly, true);
            if (ragHit.mHit && !ragHit.mHitObject.isEmpty() && ragHit.mHitObject.isInCell()
                && !ragHit.mHitObject.mRef->isDeleted() && ragHit.mHitObject.getRefData().isEnabled()
                && std::ranges::find(ignoreList, ragHit.mHitObject) == ignoreList.end())
            {
                const auto* base = ragHit.mHitObject.getRefData().getBaseNode();
                if (base && MWRender::isActorPickOnlyHidden(base->getNodeMask()))
                {
                    const osg::Vec3f seg = to - from;
                    const float segLen2 = seg.length2();
                    if (segLen2 > 1e-6f)
                    {
                        const float ragRatio = ((ragHit.mHitPos - from) * seg) / segLen2;
                        if (ragRatio >= 0.f && ragRatio <= 1.f && (!rayRes.mHit || ragRatio < rayRes.mRatio))
                        {
                            rayRes.mHit = true;
                            rayRes.mHitPointWorld = ragHit.mHitPos;
                            rayRes.mHitNormalWorld = ragHit.mHitNormal;
                            rayRes.mHitObject = ragHit.mHitObject;
                            rayRes.mHitPart = -1;
                            rayRes.mRatio = ragRatio;
                        }
                    }
                }
            }
        }
        res.mHit = rayRes.mHit;
        res.mHitPos = rayRes.mHitPointWorld;
        res.mHitNormal = rayRes.mHitNormalWorld;
        res.mHitObject = rayRes.mHitObject;
        res.mHitPart = rayRes.mHitPart;
        if (res.mHitObject.isEmpty() && rayRes.mHitRefnum.isSet())
            res.mHitObject = MWBase::Environment::get().getWorldModel()->getPtr(rayRes.mHitRefnum);
        // Keep the triangle witness for effects, but also report whether the
        // NIF supplies solid collision. Decorative statics can carry NCO/NCC.
        res.mCollisionGroup = 0;
        if (!res.mHitObject.isEmpty())
            if (const auto* object = mPhysics->getObject(res.mHitObject))
                if (const auto* body = object->getCollisionObject())
                    res.mCollisionGroup = MWPhysics::Layers::group(body->GetObjectLayer());
        return res.mHit;
    }

    int World::getObjectCollisionGroup(const Ptr& ptr) const
    {
        if (ptr.isEmpty() || !mPhysics)
            return 0;
        if (const auto* object = mPhysics->getObject(ptr))
            if (const auto* body = object->getCollisionObject())
                return MWPhysics::Layers::group(body->GetObjectLayer());
        return 0;
    }

    bool World::isCellExterior() const
    {
        const CellStore* currentCell = mWorldScene->getCurrentCell();
        if (currentCell)
        {
            return currentCell->getCell()->isExterior();
        }
        return false;
    }

    bool World::isCellQuasiExterior() const
    {
        const CellStore* currentCell = mWorldScene->getCurrentCell();
        if (currentCell)
        {
            return currentCell->getCell()->isQuasiExterior();
        }
        return false;
    }

    const std::set<CellStore*, std::less<>>& World::getActiveCells() const
    {
        return mWorldScene->getActiveCells();
    }

    ESM::RefId World::getCurrentWorldspace() const
    {
        const CellStore* cellStore = mWorldScene->getCurrentCell();
        if (cellStore)
            return cellStore->getCell()->getWorldSpace();
        return ESM::Cell::sDefaultWorldspaceId;
    }

    MWWorld::WeatherStore& World::getAllWeather() const
    {
        return *mWeatherStore;
    }

    int World::getCurrentWeatherScriptId() const
    {
        const MWWorld::Weather* weather = getCurrentWeather();
        if (weather != nullptr)
            return weather->mScriptId;
        return -1;
    }

    const MWWorld::Weather* World::getCurrentWeather() const
    {
        return mWeatherManager->getWeather();
    }

    int World::getNextWeatherScriptId() const
    {
        auto next = mWeatherManager->getNextWeather();
        if (next == nullptr)
            return -1;

        return next->mScriptId;
    }

    const MWWorld::Weather* World::getNextWeather() const
    {
        return mWeatherManager->getNextWeather();
    }

    float World::getWeatherTransition() const
    {
        return mWeatherManager->getTransitionFactor();
    }

    unsigned int World::getNightDayMode() const
    {
        return mWeatherManager->getNightDayMode();
    }

    void World::changeWeather(ESM::RefId region, ESM::RefId id)
    {
        mWeatherManager->changeWeather(region, id);
    }

    void World::modRegion(ESM::RefId regionid, const std::map<ESM::RefId, uint8_t>& chances)
    {
        mWeatherManager->modRegion(regionid, chances);
    }

    const std::map<ESM::RefId, uint8_t>& World::getRegionWeatherChances(ESM::RefId regionid) const
    {
        return mWeatherManager->getRegionChances(regionid);
    }

    struct GetDoorMarkerVisitor
    {
        std::vector<World::DoorMarker>& mOut;

        bool operator()(const MWWorld::Ptr& ptr)
        {
            MWWorld::LiveCellRef<ESM::Door>& ref = *static_cast<MWWorld::LiveCellRef<ESM::Door>*>(ptr.getBase());

            if (!ref.mData.isEnabled() || ref.isDeleted())
                return true;

            if (ref.mRef.getTeleport())
            {
                World::DoorMarker newMarker;
                newMarker.name = MWClass::Door::getDestination(ref);
                if (newMarker.name.empty())
                    return true;
                newMarker.dest = ref.mRef.getDestCell();

                ESM::Position pos = ref.mData.getPosition();

                newMarker.x = pos.pos[0];
                newMarker.y = pos.pos[1];
                mOut.push_back(std::move(newMarker));
            }
            return true;
        }
    };

    void World::getDoorMarkers(CellStore& cell, std::vector<World::DoorMarker>& out)
    {
        GetDoorMarkerVisitor visitor{ out };
        cell.forEachType<ESM::Door>(visitor);
    }

    void World::setWaterHeight(const float height)
    {
        mPhysics->setWaterHeight(height);
        mRendering->setWaterHeight(height);
    }

    bool World::toggleWater()
    {
        return mRendering->toggleRenderMode(MWRender::Render_Water);
    }

    bool World::toggleWorld()
    {
        return mRendering->toggleRenderMode(MWRender::Render_Scene);
    }

    bool World::toggleBorders()
    {
        return mRendering->toggleBorders();
    }

    void World::PCDropped(const Ptr& item)
    {
        const auto& script = item.getClass().getScript(item);

        // Set OnPCDrop Variable on item's script, if it has a script with that variable declared
        if (!script.empty())
            item.getRefData().getLocals().setVarByInt(script, "onpcdrop", 1);
    }

    MWWorld::Ptr World::placeObject(const MWWorld::Ptr& object, float cursorX, float cursorY, int amount, bool copy)
    {
        const float maxDist = 200.f;

        MWRender::RenderingManager::RayResult result
            = mRendering->castCameraToViewportRay(cursorX, cursorY, maxDist, true, true, false);

        CellStore* cell = getPlayerPtr().getCell();

        ESM::Position pos = getPlayerPtr().getRefData().getPosition();
        if (result.mHit)
        {
            pos.pos[0] = result.mHitPointWorld.x();
            pos.pos[1] = result.mHitPointWorld.y();
            pos.pos[2] = result.mHitPointWorld.z();
        }
        // We want only the Z part of the player's rotation
        pos.rot[0] = 0;
        pos.rot[1] = 0;

        // copy the object and set its count
        Ptr dropped
            = copy ? copyObjectToCell(object, cell, pos, amount, true) : moveObjectToCell(object, cell, pos, true);

        // only the player place items in the world, so no need to check actor
        PCDropped(dropped);

        MWBase::Environment::get().getLuaManager()->objectPlaced(
            dropped, getPlayerPtr(), pos.asVec3(), Misc::Convert::makeOsgQuat(pos.rot));

        return dropped;
    }

    bool World::canPlaceObject(float cursorX, float cursorY)
    {
        const float maxDist = 200.f;
        MWRender::RenderingManager::RayResult result
            = mRendering->castCameraToViewportRay(cursorX, cursorY, maxDist, true, true, false);

        if (result.mHit)
        {
            // check if the wanted position is on a flat surface, and not e.g. against a vertical wall
            if (std::acos((result.mHitNormalWorld / result.mHitNormalWorld.length()) * osg::Vec3f(0, 0, 1))
                >= osg::DegreesToRadians(30.f))
                return false;

            return true;
        }
        else
            return false;
    }

    Ptr World::copyObjectToCell(const ConstPtr& object, CellStore* cell, ESM::Position pos, int count, bool adjustPos)
    {
        if (!cell)
            throw std::runtime_error("copyObjectToCell(): cannot copy object to null cell");
        if (cell->isExterior())
        {
            const ESM::ExteriorCellLocation index
                = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1], cell->getCell()->getWorldSpace());
            cell = &mWorldModel.getExterior(index);
        }

        MWWorld::Ptr dropped = object.getClass().copyToCell(object, *cell, pos, count);

        initObjectInCell(dropped, *cell, adjustPos);

        return dropped;
    }

    Ptr World::moveObjectToCell(const Ptr& object, CellStore* cell, ESM::Position pos, bool adjustPos)
    {
        if (!cell)
            throw std::runtime_error("moveObjectToCell(): cannot move object to null cell");
        if (cell->isExterior())
        {
            const ESM::ExteriorCellLocation index
                = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1], cell->getCell()->getWorldSpace());
            cell = &mWorldModel.getExterior(index);
        }

        MWWorld::Ptr dropped = object.getClass().moveToCell(object, *cell, pos);

        initObjectInCell(dropped, *cell, adjustPos);
        releaseShieldProjectiles(dropped);
        return dropped;
    }

    void World::releaseShieldProjectiles(const Ptr& shield, const osg::Matrixf& toDropped)
    {
        auto& animation = shield.getRefData().getAnimationState();
        auto& carried = animation.mEquippedShieldProjectiles;
        if (carried.empty())
            return;
        auto& released = animation.mShieldProjectiles;
        released.reserve(std::min(ESM::AnimationState::MaxStuckProjectiles, released.size() + carried.size()));
        const auto& pose = shield.getRefData().getPosition();
        const auto frame = shieldTransform(shield.getCellRef().getScale(), Misc::Convert::makeOsgQuat(pose), pose.asVec3());
        std::erase_if(carried, [&](const auto& entry) {
            if (released.size() >= ESM::AnimationState::MaxStuckProjectiles)
                return false;
            try
            {
                ManualRef projectile(mStore, entry.mItem, 1);
                const osg::Matrixf local = osg::Matrixf(entry.mTransform.data()) * toDropped;
                const Ptr missile = placeObject(
                    projectile.getPtr(), shield.getCell(), embeddedProjectilePose(local * frame));
                auto& link = released.emplace_back();
                link.mReference = missile.getCellRef().getRefNum();
                std::copy_n(local.ptr(), link.mTransform.size(), link.mTransform.begin());
                if (mWorldScene->getActiveCells().contains(shield.getCell()))
                    mAttachedShieldProjectileRefs.insert(link.mReference);
                return true;
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Could not release embedded projectile " << entry.mItem << ": " << error.what();
                return false;
            }
        });
    }

    void World::initObjectInCell(const Ptr& object, CellStore& cell, bool adjustPos, bool notifyScripts)
    {
        if (mWorldScene->isCellActive(cell))
        {
            if (object.getRefData().isEnabled())
            {
                mWorldScene->addObjectToScene(object, notifyScripts);
            }
            if (notifyScripts)
            {
                const auto& script = object.getClass().getScript(object);
                if (!script.empty())
                    mLocalScripts.add(script, object);
                addContainerScripts(object, &cell);
            }
        }

        if (!object.getClass().isActor() && adjustPos && object.getRefData().getBaseNode())
        {
            // Adjust position so the location we wanted ends up in the middle of the object bounding box
            osg::BoundingBox bounds = mRendering->getObjectBounds(object, MWRender::Mask_ParticleSystem);
            if (bounds.valid())
            {
                ESM::Position pos = object.getRefData().getPosition();
                bounds.set(bounds._min - pos.asVec3(), bounds._max - pos.asVec3());

                // A staged drop stays in its planned cell until the inventory
                // transfer commits. Repositioning it across a cell edge here
                // could publish the new reference to scripts too early.
                if (notifyScripts)
                {
                    pos.pos[0] -= (bounds.xMin() + bounds.xMax()) / 2;
                    pos.pos[1] -= (bounds.yMin() + bounds.yMax()) / 2;
                }
                pos.pos[2] -= bounds.zMin();
                moveObject(object, pos.asVec3());
            }
        }
    }

    ESM::Position World::getGroundDropPosition(const Ptr& actor) const
    {
        ESM::Position pos = actor.getRefData().getPosition();
        // We want only the Z part of the actor's rotation
        pos.rot[0] = 0;
        pos.rot[1] = 0;

        osg::Vec3f orig = pos.asVec3();
        orig.z() += 20;
        osg::Vec3f dir(0, 0, -1);

        float len = 1000000.0;

        MWRender::RenderingManager::RayResult result = mRendering->castRay(orig, orig + dir * len, true, true, false);
        if (result.mHit)
            pos.pos[2] = result.mHitPointWorld.z();
        return pos;
    }

    MWWorld::Ptr World::dropObjectOnGround(const Ptr& actor, const Ptr& object, int amount, bool copy)
    {
        MWWorld::CellStore* cell = actor.getCell();
        const ESM::Position pos = getGroundDropPosition(actor);

        // copy the object and set its count
        Ptr dropped
            = copy ? copyObjectToCell(object, cell, pos, amount, true) : moveObjectToCell(object, cell, pos, true);
        // MWScript Drop copies a stack after removing it from the inventory, even when it transferred every item.
        if (copy && object.getContainerStore() && object.getCellRef().getCount() == 0)
        {
            auto& source = object.getRefData().getAnimationState().mEquippedShieldProjectiles;
            if (!source.empty())
            {
                dropped.getRefData().getAnimationState().mEquippedShieldProjectiles = std::exchange(source, {});
                releaseShieldProjectiles(dropped);
            }
        }

        if (actor == mPlayer->getPlayer()) // Only call if dropped by player
            PCDropped(dropped);

        MWBase::Environment::get().getLuaManager()->objectDropped(
            dropped, actor, pos.asVec3(), Misc::Convert::makeOsgQuat(pos.rot));

        return dropped;
    }

    void World::processChangedSettings(const Settings::CategorySettingVector& settings)
    {
        mRendering->processChangedSettings(settings);
    }

    bool World::isFlying(const MWWorld::Ptr& ptr) const
    {
        if (!ptr.getClass().isActor())
            return false;

        const MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);

        if (stats.isDead())
            return false;

        const bool isPlayer = ptr == getPlayerConstPtr();
        if (!(isPlayer && mGodMode)
            && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Paralyze).getModifier() > 0)
            return false;

        if (ptr.getClass().canFly(ptr))
            return true;

        if (stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Levitate).getMagnitude() > 0
            && isLevitationEnabled())
            return true;

        const MWPhysics::Actor* actor = mPhysics->getActor(ptr);
        if (!actor)
            return true;

        return false;
    }

    bool World::isSlowFalling(const MWWorld::Ptr& ptr) const
    {
        if (!ptr.getClass().isActor())
            return false;

        const MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
        if (stats.getMagicEffects().getOrDefault(ESM::MagicEffect::SlowFall).getMagnitude() > 0)
            return true;

        return false;
    }

    bool World::isSubmerged(const MWWorld::ConstPtr& object) const
    {
        return isUnderwater(object, 1.0f / mSwimHeightScale);
    }

    bool World::isSwimming(const MWWorld::ConstPtr& object) const
    {
        return isUnderwater(object, mSwimHeightScale);
    }

    bool World::isWading(const MWWorld::ConstPtr& object) const
    {
        const float kneeDeep = 0.25f;
        return isUnderwater(object, kneeDeep);
    }

    bool World::isUnderwater(const MWWorld::ConstPtr& object, const float heightRatio) const
    {
        osg::Vec3f pos(object.getRefData().getPosition().asVec3());

        pos.z() += heightRatio * 2 * mPhysics->getRenderingHalfExtents(object).z();

        const CellStore* currCell = object.isInCell()
            ? object.getCell()
            : nullptr; // currCell == nullptr should only happen for player, during initial startup

        return isUnderwater(currCell, pos);
    }

    bool World::isUnderwater(const MWWorld::CellStore* cell, const osg::Vec3f& pos) const
    {
        if (!cell)
            return false;

        if (!(cell->getCell()->hasWater()))
        {
            return false;
        }
        return pos.z() < cell->getWaterLevel();
    }

    bool World::isWaterWalkingCastableOnTarget(const MWWorld::ConstPtr& target) const
    {
        const MWWorld::CellStore* cell = target.getCell();
        if (!cell->getCell()->hasWater())
            return true;

        float waterlevel = cell->getWaterLevel();

        // SwimHeightScale affects the upper z position an actor can swim to
        // while in water. Based on observation from the original engine,
        // the upper z position you get with a +1 SwimHeightScale is the depth
        // limit for being able to cast water walking on an underwater target.
        if (isUnderwater(target, mSwimHeightScale + 1)
            || (isUnderwater(cell, target.getRefData().getPosition().asVec3())
                && !mPhysics->canMoveToWaterSurface(target, waterlevel)))
            return false; // not castable if too deep or if not enough room to move actor to surface
        else
            return true;
    }

    bool World::isOnGround(const MWWorld::Ptr& ptr) const
    {
        return mPhysics->isOnGround(ptr);
    }

    void World::togglePOV(bool force)
    {
        mRendering->getCamera()->toggleViewMode(force);
    }

    bool World::isFirstPerson() const
    {
        return mRendering->getCamera()->getMode() == MWRender::Camera::Mode::FirstPerson;
    }

    bool World::isPreviewModeEnabled() const
    {
        return mRendering->getCamera()->getMode() == MWRender::Camera::Mode::Preview;
    }

    bool World::toggleVanityMode(bool enable)
    {
        return mRendering->getCamera()->toggleVanityMode(enable);
    }

    void World::disableDeferredPreviewRotation()
    {
        mRendering->getCamera()->disableDeferredPreviewRotation();
    }

    void World::applyDeferredPreviewRotationToPlayer(float dt)
    {
        mRendering->getCamera()->applyDeferredPreviewRotationToPlayer(dt);
    }

    MWRender::Camera* World::getCamera()
    {
        return mRendering->getCamera();
    }

    bool World::vanityRotateCamera(const float* rot)
    {
        auto* camera = mRendering->getCamera();
        if (!camera->isVanityOrPreviewModeEnabled())
            return false;

        camera->setPitch(camera->getPitch() + rot[0]);
        camera->setYaw(camera->getYaw() + rot[2]);
        return true;
    }

    void World::saveLoaded(const ESM::ESMReader& reader)
    {
        mStore.rebuildIdsIndex();
        mStore.validateDynamic();
        mTimeManager->setup(mGlobalVariables);
        mProjectileManager->saveLoaded(reader);
        mAttachedShieldProjectilesDirty = true;
    }

    void World::setupPlayer()
    {
        const ESM::NPC* player = mStore.get<ESM::NPC>().find(ESM::RefId::stringRefId("Player"));
        if (!mPlayer)
            mPlayer = std::make_unique<MWWorld::Player>(player);
        else
        {
            // Remove the old CharacterController
            MWBase::Environment::get().getMechanicsManager()->remove(getPlayerPtr(), true);
            mNavigator->removeAgent(getPathfindingAgentBounds(getPlayerConstPtr()));
            mPhysics->remove(getPlayerPtr());
            mRendering->removePlayer(getPlayerPtr());
            MWBase::Environment::get().getLuaManager()->objectRemovedFromScene(getPlayerPtr());

            mPlayer->set(player);
        }

        Ptr ptr = mPlayer->getPlayer();
        mRendering->setupPlayer(ptr);
        MWBase::Environment::get().getLuaManager()->setupPlayer(ptr);
    }

    void World::renderPlayer()
    {
        MWBase::Environment::get().getMechanicsManager()->remove(getPlayerPtr(), true);

        MWWorld::Ptr player = getPlayerPtr();

        mRendering->renderPlayer(player);
        MWRender::NpcAnimation* anim = static_cast<MWRender::NpcAnimation*>(mRendering->getAnimation(player));
        player.getClass().getInventoryStore(player).setInvListener(anim);
        player.getClass().getInventoryStore(player).setContListener(anim);

        scaleObject(player, player.getCellRef().getScale(), true); // apply race height
        rotateObject(player, osg::Vec3f(), MWBase::RotationFlag_inverseOrder | MWBase::RotationFlag_adjust);

        MWBase::Environment::get().getMechanicsManager()->add(getPlayerPtr());
        MWBase::Environment::get().getWindowManager()->watchActor(getPlayerPtr());

        mPhysics->remove(getPlayerPtr());
        mPhysics->addActor(getPlayerPtr(), getPlayerPtr().getClass().getCorrectedModel(getPlayerPtr()));

        applyLoopingParticles(player);

        const DetourNavigator::AgentBounds agentBounds = getPathfindingAgentBounds(getPlayerConstPtr());
        if (!mNavigator->addAgent(agentBounds))
            Log(Debug::Warning) << "Player agent bounds are not supported by navigator: " << agentBounds;
    }

    int World::canRest() const
    {
        int result = 0;

        CellStore* currentCell = mWorldScene->getCurrentCell();

        Ptr player = mPlayer->getPlayer();

        const MWPhysics::Actor* actor = mPhysics->getActor(player);
        if (!actor)
            throw std::runtime_error("can't find player");

        const osg::Vec3f playerPos(player.getRefData().getPosition().asVec3());
        if (isUnderwater(currentCell, playerPos) || isWalkingOnWater(player))
            result |= Rest_PlayerIsUnderwater;

        float fallHeight = player.getClass().getCreatureStats(player).getFallHeight();
        float epsilon = 1e-4f;
        if ((actor->getCollisionMode() && (!mPhysics->isOnSolidGround(player) || fallHeight >= epsilon))
            || isFlying(player))
            result |= Rest_PlayerIsInAir;

        if (mPlayer->enemiesNearby())
            result |= Rest_EnemiesAreNearby;

        if (!currentCell->getCell()->noSleep() && !player.getClass().getNpcStats(player).isWerewolf())
            result |= Rest_CanSleep;

        return result;
    }

    MWRender::Animation* World::getAnimation(const MWWorld::Ptr& ptr)
    {
        auto* animation = mRendering->getAnimation(ptr);
        if (!animation)
        {
            mWorldScene->removeFromPagedRefs(ptr);
            animation = mRendering->getAnimation(ptr);
            if (animation)
                mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
        }
        return animation;
    }

    const MWRender::Animation* World::getAnimation(const MWWorld::ConstPtr& ptr) const
    {
        return mRendering->getAnimation(ptr);
    }

    std::vector<char> World::screenshot(int w, int h)
    {
        return mRendering->screenshot(w, h);
    }

    void World::activateDoor(const MWWorld::Ptr& door)
    {
        auto state = door.getClass().getDoorState(door);
        switch (state)
        {
            case MWWorld::DoorState::Idle:
                if (door.getRefData().getPosition().rot[2] == door.getCellRef().getPosition().rot[2])
                    state = MWWorld::DoorState::Opening; // if closed, then open
                else
                    state = MWWorld::DoorState::Closing; // if open, then close
                break;
            case MWWorld::DoorState::Closing:
                state = MWWorld::DoorState::Opening; // if closing, then open
                break;
            case MWWorld::DoorState::Opening:
            default:
                state = MWWorld::DoorState::Closing; // if opening, then close
                break;
        }
        door.getClass().setDoorState(door, state);
        mDoorStates[door] = state;
    }

    void World::activateDoor(const Ptr& door, MWWorld::DoorState state)
    {
        door.getClass().setDoorState(door, state);
        mDoorStates[door] = state;
        if (state == MWWorld::DoorState::Idle)
        {
            mDoorStates.erase(door);
            rotateDoor(door, state, 1);
        }
    }

    bool World::getPlayerStandingOn(const MWWorld::ConstPtr& object)
    {
        MWWorld::Ptr player = getPlayerPtr();
        return mPhysics->isActorStandingOn(player, object);
    }

    bool World::getActorStandingOn(const MWWorld::ConstPtr& object)
    {
        std::vector<MWWorld::Ptr> actors;
        mPhysics->getActorsStandingOn(object, actors);
        return !actors.empty();
    }

    void World::getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& actors)
    {
        mPhysics->getActorsStandingOn(object, actors);
    }

    bool World::getPlayerCollidingWith(const MWWorld::ConstPtr& object)
    {
        return mPhysics->isObjectCollidingWith(object, MWPhysics::ScriptedCollisionType_Player);
    }

    bool World::getActorCollidingWith(const MWWorld::ConstPtr& object)
    {
        return mPhysics->isObjectCollidingWith(object, MWPhysics::ScriptedCollisionType_Actor);
    }

    void World::hurtStandingActors(const ConstPtr& object, float healthPerSecond)
    {
        if (MWBase::Environment::get().getWindowManager()->isGuiMode())
            return;

        std::vector<MWWorld::Ptr> actors;
        mPhysics->getActorsStandingOn(object, actors);
        for (const Ptr& actor : actors)
        {
            MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);
            if (stats.isDead())
                continue;

            mPhysics->markAsNonSolid(object);

            if (actor == getPlayerPtr() && mGodMode)
                continue;

            MWMechanics::DynamicStat<float> health = stats.getHealth();
            const float damage = healthPerSecond * MWBase::Environment::get().getFrameDuration();
            health.setCurrent(health.getCurrent() - damage);
            stats.setHealth(health);

            if (healthPerSecond > 0.0f)
            {
                if (actor == getPlayerPtr())
                    MWBase::Environment::get().getWindowManager()->activateHitOverlay(damage, false);

                auto healthDamage = ESM::RefId::stringRefId("Health Damage");
                if (!MWBase::Environment::get().getSoundManager()->getSoundPlaying(actor, healthDamage))
                    MWBase::Environment::get().getSoundManager()->playSound3D(actor, healthDamage, 1.0f, 1.0f);
            }
        }
    }

    void World::hurtCollidingActors(const ConstPtr& object, float healthPerSecond)
    {
        if (MWBase::Environment::get().getWindowManager()->isGuiMode())
            return;

        std::vector<Ptr> actors;
        mPhysics->getActorsCollidingWith(object, actors);
        for (const Ptr& actor : actors)
        {
            MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);
            if (stats.isDead())
                continue;

            mPhysics->markAsNonSolid(object);

            if (actor == getPlayerPtr() && mGodMode)
                continue;

            MWMechanics::DynamicStat<float> health = stats.getHealth();
            const float damage = healthPerSecond * MWBase::Environment::get().getFrameDuration();
            health.setCurrent(health.getCurrent() - damage);
            stats.setHealth(health);

            if (healthPerSecond > 0.0f)
            {
                if (actor == getPlayerPtr())
                    MWBase::Environment::get().getWindowManager()->activateHitOverlay(damage, false);

                auto healthDamage = ESM::RefId::stringRefId("Health Damage");
                if (!MWBase::Environment::get().getSoundManager()->getSoundPlaying(actor, healthDamage))
                    MWBase::Environment::get().getSoundManager()->playSound3D(actor, healthDamage, 1.0f, 1.0f);
            }
        }
    }

    float World::getWindSpeed() const
    {
        if (isCellExterior() || isCellQuasiExterior())
            return mWeatherManager->getWindSpeed();
        else
            return 0.f;
    }

    bool World::isInStorm() const
    {
        if (isCellExterior() || isCellQuasiExterior())
            return mWeatherManager->isInStorm();
        else
            return false;
    }

    osg::Vec3f World::getStormDirection() const
    {
        if (isCellExterior() || isCellQuasiExterior())
            return mRendering->getSkyManager()->getStormParticleDirection();
        return Weather::defaultDirection();
    }

    struct GetContainersOwnedByVisitor
    {
        GetContainersOwnedByVisitor(const MWWorld::ConstPtr& owner, std::vector<MWWorld::Ptr>& out)
            : mOwner(owner)
            , mOut(out)
        {
        }

        MWWorld::ConstPtr mOwner;
        std::vector<MWWorld::Ptr>& mOut;

        bool operator()(const MWWorld::Ptr& ptr)
        {
            if (ptr.mRef->isDeleted())
                return true;

            // vanilla Morrowind does not allow to sell items from containers with zero capacity
            if (ptr.getClass().getCapacity(ptr) <= 0.f)
                return true;

            if (ptr.getCellRef().getOwner() == mOwner.getCellRef().getRefId())
                mOut.push_back(ptr);

            return true;
        }
    };

    void World::getContainersOwnedBy(const MWWorld::ConstPtr& owner, std::vector<MWWorld::Ptr>& out)
    {
        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            GetContainersOwnedByVisitor visitor(owner, out);
            cellstore->forEachType<ESM::Container>(visitor);
        }
    }

    void World::getItemsOwnedBy(const MWWorld::ConstPtr& npc, std::vector<MWWorld::Ptr>& out)
    {
        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            cellstore->forEach([&](const auto& ptr) {
                if (ptr.getRefData().getBaseNode() && ptr.getCellRef().getOwner() == npc.getCellRef().getRefId())
                    out.push_back(ptr);
                return true;
            });
        }
    }

    bool World::getLOS(const MWWorld::ConstPtr& actor, const MWWorld::ConstPtr& targetActor)
    {
        if (!targetActor.getRefData().isEnabled() || !actor.getRefData().isEnabled())
            return false; // cannot get LOS unless both NPC's are enabled
        if (!targetActor.getRefData().getBaseNode() || !actor.getRefData().getBaseNode())
            return false; // not in active cell

        return mPhysics->getLineOfSight(actor, targetActor);
    }

    float World::getDistToNearestRayHit(const osg::Vec3f& from, const osg::Vec3f& dir, float maxDist, bool includeWater)
    {
        osg::Vec3f to(dir);
        to.normalize();
        to = from + (to * maxDist);

        int collisionTypes
            = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        if (includeWater)
        {
            collisionTypes |= MWPhysics::Layers::WATER;
        }
        MWPhysics::RayCastingResult result
            = mPhysics->castRay(from, to, { MWWorld::Ptr() }, std::vector<MWWorld::Ptr>(), collisionTypes);

        if (!result.mHit)
            return maxDist;
        else
            return (result.mHitPos - from).length();
    }

    void World::enableActorCollision(const MWWorld::Ptr& actor, bool enable)
    {
        if (enable)
        {
            if (auto it = mSeparatedCorpses.find(actor.getCellRef().getRefNum());
                it != mSeparatedCorpses.end() && !actor.getClass().getCreatureStats(actor).isDead())
            {
                removeFragmentDisplay(actor, it->second);
                mSeparatedCorpses.erase(it);
            }
            mPhysics->stopNpcRagdoll(actor);
        }
        MWPhysics::Actor* physicActor = mPhysics->getActor(actor);
        if (physicActor)
            physicActor->enableCollisionBody(enable);
    }

    static std::optional<ESM::Position> searchMarkerPosition(const CellStore& cellStore, std::string_view editorId)
    {
        for (const MWWorld::LiveCellRef<ESM4::Static>& stat4 : cellStore.getReadOnlyEsm4Statics().mList)
        {
            if (Misc::StringUtils::lowerCase(stat4.mBase->mEditorId) == editorId)
                return stat4.mRef.getPosition();
        }
        return std::nullopt;
    }

    static std::optional<ESM::Position> searchDoorDestInCell(const CellStore& cellStore)
    {
        ESM::RefId cellId = cellStore.getCell()->getId();
        std::vector<const MWWorld::CellRef*> sortedDoors;
        for (const MWWorld::LiveCellRef<ESM::Door>& door : cellStore.getReadOnlyDoors().mList)
        {
            if (!door.mRef.getTeleport())
                continue;
            sortedDoors.push_back(&door.mRef);
        }
        for (const MWWorld::LiveCellRef<ESM4::Door>& door : cellStore.getReadOnlyEsm4Doors().mList)
        {
            if (!door.mRef.getTeleport())
                continue;
            sortedDoors.push_back(&door.mRef);
        }

        // Sort teleporting doors alphabetically, first by ID, then by destination cell to make search consistent
        std::sort(sortedDoors.begin(), sortedDoors.end(), [](const MWWorld::CellRef* lhs, const MWWorld::CellRef* rhs) {
            if (lhs->getRefId() != rhs->getRefId())
                return lhs->getRefId() < rhs->getRefId();

            return lhs->getDestCell() < rhs->getDestCell();
        });

        WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
        for (const MWWorld::CellRef* door : sortedDoors)
        {
            const MWWorld::CellStore* source = worldModel->findCell(door->getDestCell());
            if (source == nullptr)
                continue;

            // Find door leading to our current teleport door
            // and use its destination to position inside cell.
            // \note Using _any_ door pointed to the cell,
            // not the one pointed to current door.
            for (const MWWorld::LiveCellRef<ESM::Door>& destDoor : source->getReadOnlyDoors().mList)
            {
                if (cellId == destDoor.mRef.getDestCell())
                {
                    ESM::Position doorDest = destDoor.mRef.getDoorDest();
                    doorDest.rot[0] = doorDest.rot[1] = doorDest.rot[2] = 0;
                    return doorDest;
                }
            }
            for (const MWWorld::LiveCellRef<ESM4::Door>& destDoor : source->getReadOnlyEsm4Doors().mList)
            {
                if (cellId == destDoor.mRef.getDestCell())
                    return destDoor.mRef.getDoorDest();
            }
        }

        return std::nullopt;
    }

    ESM::RefId World::findInteriorPosition(std::string_view name, ESM::Position& pos)
    {
        pos.rot[0] = pos.rot[1] = pos.rot[2] = 0;
        pos.pos[0] = pos.pos[1] = pos.pos[2] = 0;

        const MWWorld::CellStore* cellStore = mWorldModel.findInterior(name);
        if (!cellStore)
            return ESM::RefId();
        ESM::RefId cellId = cellStore->getCell()->getId();

        if (std::optional<ESM::Position> destPos = searchMarkerPosition(*cellStore, "cocmarkerheading"))
        {
            pos = *destPos;
            return cellId;
        }
        if (std::optional<ESM::Position> destPos = searchDoorDestInCell(*cellStore))
        {
            pos = *destPos;
            return cellId;
        }
        if (std::optional<ESM::Position> destPos = searchMarkerPosition(*cellStore, "xmarkerheading"))
        {
            pos = *destPos;
            return cellId;
        }

        // Fall back to the first static location.
        const MWWorld::CellRefList<ESM4::Static>::List& statics4 = cellStore->getReadOnlyEsm4Statics().mList;
        if (!statics4.empty())
        {
            pos = statics4.begin()->mRef.getPosition();
            pos.rot[0] = pos.rot[1] = pos.rot[2] = 0;
            return cellId;
        }
        const MWWorld::CellRefList<ESM::Static>::List& statics = cellStore->getReadOnlyStatics().mList;
        if (!statics.empty())
        {
            pos = statics.begin()->mRef.getPosition();
            pos.rot[0] = pos.rot[1] = pos.rot[2] = 0;
            return cellId;
        }

        return ESM::RefId();
    }

    ESM::RefId World::findExteriorPosition(std::string_view nameId, ESM::Position& pos)
    {
        pos.rot[0] = pos.rot[1] = pos.rot[2] = 0;

        const MWWorld::CellStore* cellStore = mWorldModel.findCell(nameId);

        if (cellStore != nullptr && !cellStore->isExterior())
            return ESM::RefId();

        if (!cellStore)
        {
            size_t comma = nameId.find(',');
            if (comma != std::string::npos)
            {
                int x, y;
                std::from_chars_result xResult = std::from_chars(nameId.data(), nameId.data() + comma, x);
                std::from_chars_result yResult
                    = std::from_chars(nameId.data() + comma + 1, nameId.data() + nameId.size(), y);
                if (xResult.ec == std::errc::result_out_of_range || yResult.ec == std::errc::result_out_of_range)
                    throw std::runtime_error("Cell coordinates out of range.");
                else if (xResult.ec == std::errc{} && yResult.ec == std::errc{})
                    cellStore
                        = &mWorldModel.getExterior(ESM::ExteriorCellLocation(x, y, ESM::Cell::sDefaultWorldspaceId));
                // ignore std::errc::invalid_argument, as this means that name probably refers to a interior cell
                // instead of comma separated coordinates
            }
        }

        if (!cellStore)
            return ESM::RefId();
        const MWWorld::Cell* ext = cellStore->getCell();

        if (std::optional<ESM::Position> destPos = searchMarkerPosition(*cellStore, "cocmarkerheading"))
        {
            pos = *destPos;
            return ext->getId();
        }
        if (std::optional<ESM::Position> destPos = searchMarkerPosition(*cellStore, "xmarkerheading"))
        {
            pos = *destPos;
            return ext->getId();
        }

        int x = ext->getGridX();
        int y = ext->getGridY();
        const osg::Vec2f posFromIndex = indexToPosition(ESM::ExteriorCellLocation(x, y, ext->getWorldSpace()), true);
        pos.pos[0] = posFromIndex.x();
        pos.pos[1] = posFromIndex.y();

        // Note: Z pos will be adjusted by adjustPosition later
        pos.pos[2] = 0;

        return ext->getId();
    }

    void World::enableTeleporting(bool enable)
    {
        mTeleportEnabled = enable;
    }

    bool World::isTeleportingEnabled() const
    {
        return mTeleportEnabled;
    }

    void World::enableLevitation(bool enable)
    {
        mLevitationEnabled = enable;
    }

    bool World::isLevitationEnabled() const
    {
        return mLevitationEnabled;
    }

    void World::reattachPlayerCamera()
    {
        mRendering->rebuildPtr(getPlayerPtr());
    }

    bool World::getGodModeState() const
    {
        return mGodMode;
    }

    bool World::toggleGodMode()
    {
        mGodMode = !mGodMode;

        return mGodMode;
    }

    bool World::toggleScripts()
    {
        mScriptsEnabled = !mScriptsEnabled;
        return mScriptsEnabled;
    }

    bool World::getScriptsEnabled() const
    {
        return mScriptsEnabled;
    }

    void World::loadContentFiles(const Files::Collections& fileCollections, const std::vector<std::string>& content,
        ToUTF8::Utf8Encoder* encoder, Loading::Listener* listener)
    {
        GameContentLoader gameContentLoader;
        EsmLoader esmLoader(mStore, mReaders, encoder, mESMVersions);

        gameContentLoader.addLoader(".esm", esmLoader);
        gameContentLoader.addLoader(".esp", esmLoader);
        gameContentLoader.addLoader(".omwgame", esmLoader);
        gameContentLoader.addLoader(".omwaddon", esmLoader);
        gameContentLoader.addLoader(".project", esmLoader);

        OMWScriptsLoader omwScriptsLoader(mStore);
        gameContentLoader.addLoader(".omwscripts", omwScriptsLoader);

        int idx = 0;
        for (const std::string& file : content)
        {
            const Files::MultiDirCollection& col = fileCollections.getCollection(Misc::getFileExtension(file));
            if (col.doesExist(file))
            {
                gameContentLoader.load(col.getPath(file), idx, listener);
            }
            else
            {
                std::string message = "Failed loading " + file + ": the content file does not exist";
                throw std::runtime_error(message);
            }
            idx++;
        }

        if (const auto v = esmLoader.getMasterFileFormat(); v.has_value() && *v == 0)
            ensureNeededRecords(); // Insert records that may not be present in all versions of master files.
    }

    void World::loadGroundcoverFiles(const Files::Collections& fileCollections,
        const std::vector<std::string>& groundcoverFiles, ToUTF8::Utf8Encoder* encoder, Loading::Listener* listener)
    {
        if (!Settings::groundcover().mEnabled)
            return;

        Log(Debug::Info) << "Loading groundcover:";

        mGroundcoverStore.init(mStore.get<ESM::Static>(), fileCollections, groundcoverFiles, encoder, listener);
    }

    MWWorld::SpellCastState World::startSpellCast(const Ptr& actor)
    {
        MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);

        std::string_view message;
        MWWorld::SpellCastState result = MWWorld::SpellCastState::Success;
        bool isPlayer = (actor == getPlayerPtr());

        const ESM::RefId& selectedSpell = stats.getSpells().getSelectedSpell();

        if (!selectedSpell.empty())
        {
            const ESM::Spell* spell = mStore.get<ESM::Spell>().find(selectedSpell);
            int spellCost = MWMechanics::calcSpellCost(*spell);

            // Check mana
            bool godmode = (isPlayer && mGodMode);
            MWMechanics::DynamicStat<float> magicka = stats.getMagicka();
            if (spellCost > 0 && magicka.getCurrent() < spellCost && !godmode)
            {
                message = "#{sMagicInsufficientSP}";
                result = MWWorld::SpellCastState::InsufficientMagicka;
            }

            // If this is a power, check if it was already used in the last 24h
            if (result == MWWorld::SpellCastState::Success && spell->mData.mType == ESM::Spell::ST_Power
                && !stats.getSpells().canUsePower(spell))
            {
                message = "#{sPowerAlreadyUsed}";
                result = MWWorld::SpellCastState::PowerAlreadyUsed;
            }

            if (result == MWWorld::SpellCastState::Success && !godmode)
            {
                // Reduce mana
                magicka.setCurrent(magicka.getCurrent() - spellCost);
                stats.setMagicka(magicka);

                // Reduce fatigue (note that in the vanilla game, both GMSTs are 0, and there's no fatigue loss)
                static const float fFatigueSpellBase
                    = mStore.get<ESM::GameSetting>().find("fFatigueSpellBase")->mValue.getFloat();
                static const float fFatigueSpellMult
                    = mStore.get<ESM::GameSetting>().find("fFatigueSpellMult")->mValue.getFloat();
                MWMechanics::DynamicStat<float> fatigue = stats.getFatigue();
                const float normalizedEncumbrance = actor.getClass().getNormalizedEncumbrance(actor);

                float fatigueLoss = spellCost * (fFatigueSpellBase + normalizedEncumbrance * fFatigueSpellMult);
                fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss);
                stats.setFatigue(fatigue);
            }
        }

        if (isPlayer && result != MWWorld::SpellCastState::Success)
            MWBase::Environment::get().getWindowManager()->messageBox(message);

        return result;
    }

    void World::castSpell(const Ptr& actor, bool scriptedSpell)
    {
        MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);

        const bool casterIsPlayer = actor == MWMechanics::getPlayer();
        MWWorld::Ptr target;
        // For scripted spells we should not use hit contact
        if (scriptedSpell)
        {
            if (!casterIsPlayer)
            {
                for (const auto& package : stats.getAiSequence())
                {
                    if (package->getTypeId() == MWMechanics::AiPackageTypeId::Cast)
                    {
                        target = package->getTarget();
                        break;
                    }
                }
            }
        }
        else
        {
            if (casterIsPlayer)
                target = getFocusObject();

            if (target.isEmpty() || !target.getClass().hasToolTip(target))
            {
                // For actor targets, we want to use melee hit contact.
                // This is to give a slight tolerance for errors, especially with creatures like the Skeleton that would
                // be very hard to aim at otherwise.
                // For object targets, we want the detailed shapes (rendering raycast).
                // If we used the bounding boxes for static objects, then we would not be able to target e.g.
                // objects lying on a shelf.
                const float fCombatDistance = mStore.get<ESM::GameSetting>().find("fCombatDistance")->mValue.getFloat();
                target = MWMechanics::getHitContact(actor, fCombatDistance).first;

                if (target.isEmpty())
                {
                    // Get the target using the facing direction from Head node
                    const osg::Vec3f origin = getActorHeadTransform(actor).getTrans();
                    const osg::Quat orient = osg::Quat(actor.getRefData().getPosition().rot[0], osg::Vec3f(-1, 0, 0))
                        * osg::Quat(actor.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1));
                    const osg::Vec3f direction = orient * osg::Vec3f(0, 1, 0);
                    const osg::Vec3f dest = origin + direction * getMaxActivationDistance();
                    const MWRender::RenderingManager::RayResult result
                        = mRendering->castRay(origin, dest, true, true, false);
                    if (result.mHit)
                        target = result.mHitObject;
                }
            }
        }

        osg::Vec3f hitPosition = actor.getRefData().getPosition().asVec3();
        if (!target.isEmpty())
        {
            // Touch explosion placement doesn't depend on where the target was "touched".
            // In Morrowind, it's at 0.7 of the actor's AABB height for actors
            // or at 0.7 of the player's height for non-actors if the player is the caster
            // This is probably meant to prevent the explosion from being too far above on large objects
            // but it often puts the explosions way above small objects, so we'll deviate here
            // and use the object's bounds when reasonable (it's $CURRENT_YEAR, we can afford that)
            // Note collision object origin is intentionally not used
            hitPosition = target.getRefData().getPosition().asVec3();
            constexpr float explosionHeight = 0.7f;
            float targetHeight = getHalfExtents(target).z() * 2.f;
            if (!target.getClass().isActor() && casterIsPlayer)
            {
                const float playerHeight = getHalfExtents(actor).z() * 2.f;
                targetHeight = std::min(targetHeight, playerHeight);
            }
            hitPosition.z() += targetHeight * explosionHeight;
        }

        const ESM::RefId& selectedSpell = stats.getSpells().getSelectedSpell();

        MWMechanics::CastSpell cast(actor, target, false, scriptedSpell);
        cast.mHitPosition = hitPosition;

        // AI casters aim their magic bolts at their combat target, leading if it's moving
        if (!casterIsPlayer)
        {
            MWWorld::Ptr boltTarget;
            if (scriptedSpell)
                boltTarget = target;
            else
                stats.getAiSequence().getCombatTarget(boltTarget);

            // We need to check that we have a target, that it is an actor with physics to prevent aiming at (0, 0, 0)
            if (!Settings::game().mBrutalEnabled && !boltTarget.isEmpty() && boltTarget.getClass().isActor() && mPhysics->getActor(boltTarget) != nullptr)
                cast.mMovingTarget = MWMechanics::MovingTarget{ mPhysics->getCollisionObjectPosition(boltTarget),
                    getActorVelocity(*mPhysics, boltTarget) };
        }

        if (!selectedSpell.empty())
        {
            const ESM::Spell* spell = mStore.get<ESM::Spell>().find(selectedSpell);
            cast.cast(spell);
        }
        else
        {
            MWWorld::ContainerStore& inv = actor.getClass().getContainerStore(actor);
            if (inv.getSelectedEnchantItem() != inv.end())
            {
                const auto& itemPtr = *inv.getSelectedEnchantItem();
                cast.cast(itemPtr);
            }
        }
    }

    void World::launchProjectile(MWWorld::Ptr& actor, MWWorld::Ptr& projectile, const osg::Vec3f& worldPos,
        const osg::Quat& orient, MWWorld::Ptr& bow, float speed, float attackStrength, float attackWindUp)
    {
        // An initial position of projectile can be outside shooter's collision box, so any object between shooter and
        // launch position will be ignored. To avoid this issue, we should check for impact immediately before launch
        // the projectile. So we cast a 1-yard-length ray from shooter to launch position and check if there are
        // collisions in this area.
        // TODO: as a better solutuon we should handle projectiles during physics update, not during world update.
        const osg::Vec3f forward = orient * osg::Vec3f(0, 1, 0);
        const osg::Vec3f sourcePos = worldPos - forward * 64.f;

        // For AI actors, get combat targets to use in the ray cast. Only those targets will return a positive hit
        // result.
        std::vector<MWWorld::Ptr> targetActors;
        if (!actor.isEmpty() && actor.getClass().isActor() && actor != MWMechanics::getPlayer())
            actor.getClass().getCreatureStats(actor).getAiSequence().getCombatTargets(targetActors);

        // Promote untouched loose items along the launch segment so point-blank shots hit them.
        if (Settings::game().mBrutalDynamicProps)
        {
            const osg::Vec3f pad(14.f, 14.f, 14.f);
            const osg::Vec3f lo(std::min(sourcePos.x(), worldPos.x()), std::min(sourcePos.y(), worldPos.y()),
                std::min(sourcePos.z(), worldPos.z()));
            const osg::Vec3f hi(std::max(sourcePos.x(), worldPos.x()), std::max(sourcePos.y(), worldPos.y()),
                std::max(sourcePos.z(), worldPos.z()));
            promoteUntouchedPropsInBoxes({ { lo - pad, hi + pad } });
        }

        const bool physical = MWMechanics::physicalProjectiles();
        const auto waterHeight = mPhysics->getWaterHeight();
        const bool startUnderwater = physical && waterHeight && worldPos.z() < *waterHeight;
        const bool thrown = projectile.getType() == ESM::Weapon::sRecordId
            && MWMechanics::getWeaponType(projectile.get<ESM::Weapon>()->mBase->mData.mType)->mWeaponClass
                == ESM::WeaponType::Thrown;
        const float airLaunchSpeed = speed;
        if (startUnderwater)
            speed *= MWPhysics::getProjectileWaterProfile(thrown).mLaunchSpeedScale;

        // Check for impact, if yes, handle hit
        const int launchMask = physical
            ? ((0xff & ~MWPhysics::Layers::WATER) | MWPhysics::Layers::DYNAMIC_WORLD)
            : 0xff;
        MWPhysics::RayCastingResult result = mPhysics->castRay(
            sourcePos, worldPos, { actor }, targetActors, launchMask, MWPhysics::Layers::PROJECTILE);
        const bool shieldHit = mProjectileManager->checkLaunchShield(actor, sourcePos, worldPos, targetActors, result);

        bool crossedWater = false;
        if (physical && waterHeight)
        {
            const osg::Vec3f segmentEnd = result.mHit ? result.mHitPos : worldPos;
            if (const auto cross = MWPhysics::intersectWaterSurface(sourcePos, segmentEnd, *waterHeight))
            {
                mRendering->emitWaterRipple(*cross);
                crossedWater = true;
            }
        }
        const bool touchedWater = startUnderwater || crossedWater;

        if (result.mHit)
        {
            // A close enemy can extend past the muzzle. Start a locked shot just before the contact
            // on the clear part of the launch segment so its flight and slow motion still precede the hit.
            if (!shieldHit && actor == MWMechanics::getPlayer() && !result.mHitObject.isEmpty()
                && result.mHitObject.getClass().isActor())
            {
                const float lead = std::min(24.f, (result.mHitPos - sourcePos).length());
                const osg::Vec3f clearPos = result.mHitPos - forward * lead;
                if ((physical || !isUnderwater(actor.getCell(), clearPos))
                    && mProjectileManager->launchProjectile(actor, projectile, clearPos, orient, bow, speed,
                        attackStrength, attackWindUp, result.mHitObject, airLaunchSpeed, touchedWater))
                    return;
            }
            const auto hitType = shieldHit ? MWPhysics::ProjectileHitType::Shield
                                           : MWPhysics::getProjectileHitType(result.mCollisionGroup);
            if (hitType == MWPhysics::ProjectileHitType::Water)
                mRendering->emitWaterRipple(result.mHitPos);
            const float kineticEnergyScale
                = MWPhysics::projectileKineticEnergyScale(speed, airLaunchSpeed, touchedWater);
            mProjectileManager->landProjectile(actor, result.mHitObject, bow, projectile, result.mHitPos,
                result.mHitNormal, forward * speed, attackStrength, attackWindUp, hitType, 0, false, kineticEnergyScale);
            return;
        }

        // Bail out if the launch position is underwater (vanilla mode only)
        if (!physical && isUnderwater(MWMechanics::getPlayer().getCell(), worldPos))
        {
            MWMechanics::projectileHit(actor, Ptr(), bow, projectile, worldPos, attackStrength, attackWindUp);
            mRendering->emitWaterRipple(worldPos);
            return;
        }

        mProjectileManager->launchProjectile(
            actor, projectile, worldPos, orient, bow, speed, attackStrength, attackWindUp, {}, airLaunchSpeed, touchedWater);
    }

    void World::launchMagicBolt(const ESM::RefId& spellId, const MWWorld::Ptr& caster,
        const osg::Vec3f& fallbackDirection, ESM::RefNum item,
        const std::optional<MWMechanics::MovingTarget>& movingTarget)
    {
        mProjectileManager->launchMagicBolt(spellId, caster, fallbackDirection, item, movingTarget);
    }

    void World::updateProjectilesCasters()
    {
        mProjectileManager->updateCasters();
    }

    void World::applyLoopingParticles(const MWWorld::Ptr& ptr) const
    {
        const MWWorld::Class& cls = ptr.getClass();
        if (cls.isActor())
        {
            std::set<ESM::RefId> playing;
            for (const auto& params : cls.getCreatureStats(ptr).getActiveSpells())
            {
                for (const auto& effect : params.getEffects())
                {
                    if (playing.insert(effect.mEffectId).second)
                    {
                        const auto magicEffect = mStore.get<ESM::MagicEffect>().find(effect.mEffectId);
                        if (magicEffect->mData.mFlags & ESM::MagicEffect::ContinuousVfx)
                            MWMechanics::playEffects(ptr, *magicEffect, false);
                    }
                }
            }
        }
    }

    const std::vector<std::string>& World::getContentFiles() const
    {
        return mContentFiles;
    }

    void World::breakInvisibility(const Ptr& actor)
    {
        actor.getClass().getCreatureStats(actor).getActiveSpells().purgeEffect(actor, ESM::MagicEffect::Invisibility);

        // Normally updated once per frame, but here it is kinda important to do it right away.
        MWBase::Environment::get().getMechanicsManager()->updateMagicEffects(actor);
    }

    bool World::useTorches() const
    {
        // If we are in exterior, check the weather manager.
        // In interiors there are no precipitations and sun, so check the ambient
        // Looks like pseudo-exteriors considered as interiors in this case
        MWWorld::CellStore* cell = mPlayer->getPlayer().getCell();
        if (cell->isExterior())
        {
            float hour = getTimeStamp().getHour();
            return mWeatherManager->useTorches(hour);
        }
        else
        {
            const MWWorld::Cell& cellVariant = *cell->getCell();
            uint32_t ambient = cellVariant.getMood().mAmbiantColor;
            int ambientTotal = (ambient & 0xff) + ((ambient >> 8) & 0xff) + ((ambient >> 16) & 0xff);
            return !cell->getCell()->noSleep() && ambientTotal <= 201;
        }
    }

    const osg::Vec4f& World::getSunLightPosition() const
    {
        return mRendering->getSunLightPosition();
    }

    float World::getSunVisibility() const
    {
        return mWeatherManager->getSunVisibility();
    }

    float World::getSunPercentage() const
    {
        return mWeatherManager->getSunPercentage(getTimeStamp().getHour());
    }

    float World::getPhysicsFrameRateDt() const
    {
        return mPhysics->getPhysicsDt();
    }

    bool World::findInteriorPositionInWorldSpace(const MWWorld::CellStore* cell, osg::Vec3f& result)
    {
        if (cell->isExterior())
            return false;

        // Search for a 'nearest' exterior, counting each cell between the starting
        // cell and the exterior as a distance of 1.  Will fail for isolated interiors.
        std::set<ESM::RefId> checkedCells;
        std::set<ESM::RefId> currentCells;
        std::set<ESM::RefId> nextCells;
        nextCells.insert(cell->getCell()->getId());

        while (!nextCells.empty())
        {
            currentCells = nextCells;
            nextCells.clear();
            for (const auto& currentCell : currentCells)
            {
                MWWorld::CellStore* next = mWorldModel.findCell(currentCell);
                if (next == nullptr)
                    continue;

                // Check if any door in the cell leads to an exterior directly
                for (const MWWorld::LiveCellRef<ESM::Door>& ref : next->getReadOnlyDoors().mList)
                {
                    if (!ref.mRef.getTeleport())
                        continue;

                    if (ref.mRef.getDestCell().is<ESM::ESM3ExteriorCellRefId>())
                    {
                        ESM::Position pos = ref.mRef.getDoorDest();
                        result = pos.asVec3();
                        return true;
                    }
                    else
                    {
                        ESM::RefId dest = ref.mRef.getDestCell();
                        if (!checkedCells.count(dest) && !currentCells.count(dest))
                            nextCells.insert(dest);
                    }
                }

                checkedCells.insert(currentCell);
            }
        }

        // No luck :(
        return false;
    }

    MWWorld::ConstPtr World::getClosestMarker(const MWWorld::ConstPtr& ptr, const ESM::RefId& id)
    {
        if (ptr.getCell()->isExterior())
        {
            return getClosestMarkerFromExteriorPosition(mPlayer->getLastKnownExteriorPosition(), id);
        }

        // Search for a 'nearest' marker, counting each cell between the starting
        // cell and the exterior as a distance of 1.  If an exterior is found, jump
        // to the nearest exterior marker, without further interior searching.
        std::set<ESM::RefId> checkedCells;
        std::set<ESM::RefId> currentCells;
        std::set<ESM::RefId> nextCells;
        MWWorld::ConstPtr closestMarker;

        nextCells.insert(ptr.getCell()->getCell()->getId());
        while (!nextCells.empty())
        {
            currentCells.clear();
            std::swap(currentCells, nextCells);
            for (const auto& cell : currentCells)
            {
                MWWorld::CellStore* next = mWorldModel.findCell(cell);
                if (next == nullptr)
                    continue;
                checkedCells.insert(cell);

                closestMarker = next->searchConst(id);
                if (!closestMarker.isEmpty())
                {
                    return closestMarker;
                }

                // Check if any door in the cell leads to an exterior directly
                for (const MWWorld::LiveCellRef<ESM::Door>& ref : next->getReadOnlyDoors().mList)
                {
                    if (!ref.mRef.getTeleport())
                        continue;

                    if (ref.mRef.getDestCell().is<ESM::ESM3ExteriorCellRefId>())
                    {
                        osg::Vec3f worldPos = ref.mRef.getDoorDest().asVec3();
                        return getClosestMarkerFromExteriorPosition(worldPos, id);
                    }
                    else
                    {
                        const auto& dest = ref.mRef.getDestCell();
                        if (!checkedCells.contains(dest) && !currentCells.contains(dest))
                            nextCells.insert(dest);
                    }
                }
            }
        }
        return MWWorld::Ptr();
    }

    MWWorld::ConstPtr World::getClosestMarkerFromExteriorPosition(const osg::Vec3f& worldPos, const ESM::RefId& id)
    {
        const ESM::ExteriorCellLocation posIndex = ESM::positionToExteriorCellLocation(worldPos.x(), worldPos.y());

        // Potential optimization: don't scan the entire world for markers and actually do the Todd spiral
        std::vector<Ptr> markers;
        mWorldModel.getExteriorPtrs(id, markers);

        struct MarkerInfo
        {
            Ptr mPtr;
            int mColumn, mRow; // Local coordinates in the valid marker grid
        };
        std::vector<MarkerInfo> validMarkers;
        validMarkers.reserve(markers.size());

        // The idea is to collect all markers that belong to the smallest possible square grid around worldPos
        // They are grouped with their position on that grid's edge where the origin is the SW corner
        int minGridSize = std::numeric_limits<int>::max();
        for (const Ptr& marker : markers)
        {
            const osg::Vec3f markerPos = marker.getRefData().getPosition().asVec3();
            const ESM::ExteriorCellLocation index = ESM::positionToExteriorCellLocation(markerPos.x(), markerPos.y());

            const int deltaX = index.mX - posIndex.mX;
            const int deltaY = index.mY - posIndex.mY;
            const int gridSize = std::max(std::abs(deltaX), std::abs(deltaY)) * 2;
            if (gridSize == 0)
                return marker;

            if (gridSize <= minGridSize)
            {
                if (gridSize < minGridSize)
                {
                    validMarkers.clear();
                    minGridSize = gridSize;
                }
                validMarkers.push_back({ marker, gridSize / 2 + deltaX, gridSize / 2 + deltaY });
            }
        }

        ConstPtr closestMarker;
        if (validMarkers.empty())
            return closestMarker;
        if (validMarkers.size() == 1)
            return validMarkers[0].mPtr;

        // All the markers are on the edge of the grid
        // Break ties by picking the earliest marker on SW -> SE -> NE -> NW -> SW path
        int earliestDistance = std::numeric_limits<int>::max();
        for (const MarkerInfo& marker : validMarkers)
        {
            int distance = 0;
            if (marker.mRow == 0) // South edge (plus SW and SE corners)
                distance = marker.mColumn;
            else if (marker.mColumn == minGridSize) // East edge and NE corner
                distance = minGridSize + marker.mRow;
            else if (marker.mRow == minGridSize) // North edge and NW corner
                distance = minGridSize * 3 - marker.mColumn;
            else // West edge
                distance = minGridSize * 4 - marker.mRow;
            if (distance < earliestDistance)
            {
                closestMarker = marker.mPtr;
                earliestDistance = distance;
            }
        }
        return closestMarker;
    }

    void World::rest(double hours)
    {
        mWorldModel.forEachLoadedCellStore([hours](CellStore& store) { store.rest(hours); });
    }

    void World::rechargeItems(float duration, bool activeOnly)
    {
        MWWorld::Ptr player = getPlayerPtr();
        player.getClass().getInventoryStore(player).rechargeItems(duration);

        if (activeOnly)
        {
            for (auto& cell : mWorldScene->getActiveCells())
            {
                cell->recharge(duration);
            }
        }
        else
            mWorldModel.forEachLoadedCellStore([duration](CellStore& store) { store.recharge(duration); });
    }

    void World::teleportToClosestMarker(const MWWorld::Ptr& ptr, const ESM::RefId& id)
    {
        MWWorld::ConstPtr closestMarker = getClosestMarker(ptr, id);

        if (closestMarker.isEmpty())
        {
            Log(Debug::Warning) << "Failed to teleport: no closest marker found";
            return;
        }

        ESM::RefId cellId = closestMarker.mCell->getCell()->getId();

        MWWorld::ActionTeleport action(cellId, closestMarker.getRefData().getPosition(), false);
        action.execute(ptr);
    }

    void World::updateWeather(float duration, bool paused)
    {
        bool isExterior = isCellExterior() || isCellQuasiExterior();
        if (mPlayer->wasTeleported())
        {
            mPlayer->setTeleported(false);

            const ESM::RefId& playerRegion = getPlayerPtr().getCell()->getCell()->getRegion();
            mWeatherManager->playerTeleported(playerRegion, isExterior);
        }

        const TimeStamp time = getTimeStamp();
        mWeatherManager->update(duration, paused, time, isExterior);
    }

    struct AddDetectedReferenceVisitor
    {
        std::vector<Ptr>& mOut;
        Ptr mDetector;
        float mSquaredDist;
        World::DetectionType mType;
        const MWWorld::ESMStore& mStore;

        bool operator()(const MWWorld::Ptr& ptr)
        {
            if ((ptr.getRefData().getPosition().asVec3() - mDetector.getRefData().getPosition().asVec3()).length2()
                >= mSquaredDist)
                return true;

            if (!ptr.getRefData().isEnabled() || ptr.mRef->isDeleted())
                return true;

            // Consider references inside containers as well (except if we are looking for a Creature, they cannot be in
            // containers)
            bool isContainer = ptr.getClass().getType() == ESM::Container::sRecordId;
            if (mType != World::Detect_Creature && (ptr.getClass().isActor() || isContainer))
            {
                // but ignore containers without resolved content
                if (isContainer && ptr.getRefData().getCustomData() == nullptr)
                {
                    for (const auto& containerItem : ptr.get<ESM::Container>()->mBase->mInventory.mList)
                    {
                        if (containerItem.mCount)
                        {
                            try
                            {
                                ManualRef ref(mStore, containerItem.mItem, containerItem.mCount);
                                if (needToAdd(ref.getPtr(), mDetector))
                                {
                                    mOut.push_back(ptr);
                                    return true;
                                }
                            }
                            catch (const std::exception& e)
                            {
                                Log(Debug::Warning)
                                    << "Failed to process container item " << containerItem.mItem << ": " << e.what();
                            }
                        }
                    }
                    return true;
                }

                MWWorld::ContainerStore& store = ptr.getClass().getContainerStore(ptr);
                {
                    for (MWWorld::ContainerStoreIterator it = store.begin(); it != store.end(); ++it)
                    {
                        if (needToAdd(*it, mDetector))
                        {
                            mOut.push_back(ptr);
                            return true;
                        }
                    }
                }
            }

            if (needToAdd(ptr, mDetector))
                mOut.push_back(ptr);

            return true;
        }

        bool needToAdd(const MWWorld::Ptr& ptr, const MWWorld::Ptr& detector)
        {
            if (mType == World::Detect_Creature)
            {
                // If in werewolf form, this detects only NPCs, otherwise only creatures
                if (detector.getClass().isNpc() && detector.getClass().getNpcStats(detector).isWerewolf())
                {
                    if (ptr.getClass().getType() != ESM::NPC::sRecordId)
                        return false;
                }
                else if (ptr.getClass().getType() != ESM::Creature::sRecordId)
                    return false;

                if (ptr.getClass().getCreatureStats(ptr).isDead())
                    return false;
            }
            if (mType == World::Detect_Key && !ptr.getClass().isKey(ptr))
                return false;
            if (mType == World::Detect_Enchantment && ptr.getClass().getEnchantment(ptr).empty())
                return false;
            return true;
        }
    };

    void World::listDetectedReferences(const Ptr& ptr, std::vector<Ptr>& out, DetectionType type)
    {
        const MWMechanics::MagicEffects& effects = ptr.getClass().getCreatureStats(ptr).getMagicEffects();
        float dist = 0;
        if (type == World::Detect_Creature)
            dist = effects.getOrDefault(ESM::MagicEffect::DetectAnimal).getMagnitude();
        else if (type == World::Detect_Key)
            dist = effects.getOrDefault(ESM::MagicEffect::DetectKey).getMagnitude();
        else if (type == World::Detect_Enchantment)
            dist = effects.getOrDefault(ESM::MagicEffect::DetectEnchantment).getMagnitude();

        if (!dist)
            return;

        dist = feetToGameUnits(dist);

        AddDetectedReferenceVisitor visitor{ out, ptr, dist * dist, type, mStore };

        for (CellStore* cellStore : mWorldScene->getActiveCells())
        {
            cellStore->forEach(visitor);
        }
    }

    float World::feetToGameUnits(float feet)
    {
        // Original engine rounds size upward
        static const float unitsPerFoot = std::ceil(Constants::UnitsPerFoot);
        return feet * unitsPerFoot;
    }

    MWWorld::Ptr World::getPlayerPtr()
    {
        return mPlayer->getPlayer();
    }

    MWWorld::ConstPtr World::getPlayerConstPtr() const
    {
        return mPlayer->getConstPlayer();
    }

    void World::updateDialogueGlobals()
    {
        MWWorld::Ptr player = getPlayerPtr();
        int bounty = player.getClass().getNpcStats(player).getBounty();
        int playerGold = player.getClass().getContainerStore(player).count(ContainerStore::sGoldId);

        static float fCrimeGoldDiscountMult
            = mStore.get<ESM::GameSetting>().find("fCrimeGoldDiscountMult")->mValue.getFloat();
        static float fCrimeGoldTurnInMult
            = mStore.get<ESM::GameSetting>().find("fCrimeGoldTurnInMult")->mValue.getFloat();

        int discount = static_cast<int>(bounty * fCrimeGoldDiscountMult);
        int turnIn = static_cast<int>(bounty * fCrimeGoldTurnInMult);

        if (bounty > 0)
        {
            discount = std::max(1, discount);
            turnIn = std::max(1, turnIn);
        }

        mGlobalVariables[Globals::sPCHasCrimeGold].setInteger((bounty <= playerGold) ? 1 : 0);

        mGlobalVariables[Globals::sPCHasGoldDiscount].setInteger((discount <= playerGold) ? 1 : 0);
        mGlobalVariables[Globals::sCrimeGoldDiscount].setInteger(discount);

        mGlobalVariables[Globals::sCrimeGoldTurnIn].setInteger(turnIn);
        mGlobalVariables[Globals::sPCHasTurnIn].setInteger((turnIn <= playerGold) ? 1 : 0);
    }

    void World::confiscateStolenItems(const Ptr& ptr)
    {
        MWWorld::ConstPtr prisonMarker = getClosestMarker(ptr, ESM::RefId::stringRefId("prisonmarker"));
        if (prisonMarker.isEmpty())
        {
            Log(Debug::Warning) << "Failed to confiscate items: no closest prison marker found.";
            return;
        }
        ESM::RefId prisonName = prisonMarker.getCellRef().getDestCell();
        if (prisonName.empty())
        {
            Log(Debug::Warning) << "Failed to confiscate items: prison marker not linked to prison interior";
            return;
        }
        MWWorld::CellStore& prison = mWorldModel.getCell(prisonName);

        MWWorld::Ptr closestChest = prison.search(ESM::RefId::stringRefId("stolen_goods"));
        if (!closestChest.isEmpty()) // Found a close chest
        {
            MWBase::Environment::get().getMechanicsManager()->confiscateStolenItems(ptr, closestChest);
        }
        else
            Log(Debug::Warning) << "Failed to confiscate items: no stolen_goods container found";
    }

    void World::goToJail()
    {
        const MWWorld::Ptr player = getPlayerPtr();
        if (!mGoToJail)
        {
            // Reset bounty and forget the crime now, but don't change cell yet (the player should be able to read the
            // dialog text first)
            mGoToJail = true;
            mPlayerInJail = true;

            int bounty = player.getClass().getNpcStats(player).getBounty();
            player.getClass().getNpcStats(player).setBounty(0);
            mPlayer->recordCrimeId();
            confiscateStolenItems(player);

            static int iDaysinPrisonMod = mStore.get<ESM::GameSetting>().find("iDaysinPrisonMod")->mValue.getInteger();
            mDaysInPrison = std::max(1, bounty / iDaysinPrisonMod);

            return;
        }
        else
        {
            if (MWBase::Environment::get().getMechanicsManager()->isAttackPreparing(player))
            {
                player.getClass().getCreatureStats(player).setAttackingOrSpell(false);
            }

            mPlayer->setDrawState(MWMechanics::DrawState::Nothing);
            mGoToJail = false;

            MWBase::Environment::get().getWindowManager()->removeGuiMode(MWGui::GM_Dialogue);

            MWBase::Environment::get().getWindowManager()->goToJail(mDaysInPrison);
        }
    }

    bool World::isPlayerInJail() const
    {
        return mPlayerInJail;
    }

    void World::setPlayerTraveling(bool traveling)
    {
        mPlayerTraveling = traveling;
    }

    bool World::isPlayerTraveling() const
    {
        return mPlayerTraveling;
    }

    float World::getTerrainHeightAt(const osg::Vec3f& worldPos, ESM::RefId worldspace) const
    {
        return mRendering->getTerrainHeightAt(worldPos, worldspace);
    }

    osg::Vec3f World::getHalfExtents(const ConstPtr& object, bool rendering) const
    {
        if (!object.getClass().isActor())
            return mRendering->getHalfExtents(object);

        // Handle actors separately because of bodyparts
        if (rendering)
            return mPhysics->getRenderingHalfExtents(object);
        else
            return mPhysics->getHalfExtents(object);
    }

    std::filesystem::path World::exportSceneGraph(const Ptr& ptr)
    {
        auto file = mUserDataPath / "openmw.osgt";
        if (!ptr.isEmpty())
        {
            mRendering->pagingBlacklistObject(mStore.find(ptr.getCellRef().getRefId()), ptr);
            mWorldScene->removeFromPagedRefs(ptr);
        }
        mRendering->exportSceneGraph(ptr, file, "Ascii");
        return file;
    }

    void World::spawnRandomCreature(const ESM::RefId& creatureList)
    {
        const ESM::CreatureLevList* list = mStore.get<ESM::CreatureLevList>().find(creatureList);

        static int iNumberCreatures = mStore.get<ESM::GameSetting>().find("iNumberCreatures")->mValue.getInteger();
        int numCreatures = 1 + Misc::Rng::rollDice(iNumberCreatures, mPrng); // [1, iNumberCreatures]

        for (int i = 0; i < numCreatures; ++i)
        {
            const ESM::RefId& selectedCreature = MWMechanics::getLevelledItem(list, true, mPrng);
            if (selectedCreature.empty())
                continue;

            MWWorld::ManualRef ref(mStore, selectedCreature, 1);

            safePlaceObject(ref.getPtr(), getPlayerPtr(), getPlayerPtr().getCell(), 0, 220.f);
        }
    }

    void World::spawnEffect(VFS::Path::NormalizedView model, const std::string& textureOverride,
        const osg::Vec3f& worldPos, float scale, bool isMagicVFX, bool useAmbientLight, std::string_view effectId,
        bool loop)
    {
        mRendering->spawnEffect(model, textureOverride, worldPos, scale, isMagicVFX, useAmbientLight, effectId, loop);
    }

    void World::spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
        const osg::Vec3f& direction, float intensity, bool power, int bloodType, std::string_view woundKind)
    {
        mRendering->spawnBrutalImpact(kind, position, direction, intensity, power, bloodType, woundKind);
    }

    std::map<std::string, double> World::getBrutalImpactStats() const
    {
        return mRendering->getBrutalImpactStats();
    }

    void World::removeEffect(std::string_view effectId)
    {
        mRendering->removeEffect(effectId);
    }

    struct ResetActorsVisitor
    {
        World& mWorld;

        bool operator()(const Ptr& ptr)
        {
            if (ptr.getClass().isActor() && ptr.getCellRef().hasContentFile())
            {
                if (ptr.getCell()->movedHere(ptr))
                    return true;

                const ESM::Position& origPos = ptr.getCellRef().getPosition();
                mWorld.moveObject(ptr, origPos.asVec3());
                mWorld.rotateObject(ptr, origPos.asRotationVec3());
                ptr.getClass().adjustPosition(ptr, true);
            }
            return true;
        }
    };

    void World::resetActors()
    {
        for (CellStore* cellstore : mWorldScene->getActiveCells())
        {
            ResetActorsVisitor visitor{ *this };
            cellstore->forEach(visitor);
        }
    }

    bool World::isWalkingOnWater(const ConstPtr& actor) const
    {
        const MWPhysics::Actor* physicActor = mPhysics->getActor(actor);
        if (physicActor && physicActor->isWalkingOnWater())
            return true;
        return false;
    }

    MWPhysics::UnderwaterAim World::predictProjectileInWater(const ConstPtr& actor, const osg::Vec3f& aim,
        float speed, float gravity, bool thrown) const
    {
        auto start = actor.getRefData().getPosition().asVec3();
        start.z() += mPhysics->getHalfExtents(actor).z() * 2.f * Constants::TorsoHeight;
        if (const auto plane = mPhysics->getWaterHeight())
            return mPhysics->projectileMedium().predict(start, aim, speed, gravity, *plane, thrown);
        return {};
    }

    osg::Vec3f World::aimToTarget(const ConstPtr& actor, const ConstPtr& target, bool isRangedCombat)
    {
        osg::Vec3f weaponPos = actor.getRefData().getPosition().asVec3();
        float heightRatio = isRangedCombat ? 2.f * Constants::TorsoHeight : 1.f;
        weaponPos.z() += mPhysics->getHalfExtents(actor).z() * heightRatio;
        osg::Vec3f targetPos = mPhysics->getCollisionObjectPosition(target);
        return (targetPos - weaponPos);
    }

    namespace
    {
        void preload(MWWorld::Scene* scene, const ESMStore& store, const ESM::RefId& obj)
        {
            if (obj.empty())
                return;
            try
            {
                MWWorld::ManualRef ref(store, obj);
                std::string model = ref.getPtr().getClass().getCorrectedModel(ref.getPtr());
                if (!model.empty())
                    scene->preload(model, ref.getPtr().getClass().useAnim());
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to preload scene object " << obj << ": " << e.what();
            }
        }
    }

    void World::preloadEffects(const ESM::EffectList* effectList)
    {
        for (const ESM::IndexedENAMstruct& effectInfo : effectList->mList)
        {
            const ESM::MagicEffect* effect = mStore.get<ESM::MagicEffect>().find(effectInfo.mData.mEffectID);

            if (MWMechanics::isSummoningEffect(effectInfo.mData.mEffectID))
            {
                preload(mWorldScene.get(), mStore, ESM::RefId::stringRefId("VFX_Summon_Start"));
                preload(mWorldScene.get(), mStore, MWMechanics::getSummonedCreature(effectInfo.mData.mEffectID));
            }

            preload(mWorldScene.get(), mStore, effect->mCasting);
            preload(mWorldScene.get(), mStore, effect->mHit);

            if (effectInfo.mData.mArea > 0)
                preload(mWorldScene.get(), mStore, effect->mArea);
            if (effectInfo.mData.mRange == ESM::RT_Target)
                preload(mWorldScene.get(), mStore, effect->mBolt);
        }
    }

    DetourNavigator::Navigator* World::getNavigator() const
    {
        return mNavigator.get();
    }

    void World::updateActorPath(const MWWorld::ConstPtr& actor, const std::deque<osg::Vec3f>& path,
        const DetourNavigator::AgentBounds& agentBounds, const osg::Vec3f& start, const osg::Vec3f& end) const
    {
        mRendering->updateActorPath(actor, path, agentBounds, start, end);
    }

    void World::removeActorPath(const MWWorld::ConstPtr& actor) const
    {
        mRendering->removeActorPath(actor);
    }

    void World::setNavMeshNumberToRender(const std::size_t value)
    {
        mRendering->setNavMeshNumber(value);
    }

    DetourNavigator::AgentBounds World::getPathfindingAgentBounds(const MWWorld::ConstPtr& actor) const
    {
        const MWPhysics::Actor* physicsActor = mPhysics->getActor(actor);
        if (physicsActor == nullptr || !actor.isInCell() || actor.getCell()->isExterior())
            return DetourNavigator::AgentBounds{ Settings::game().mActorCollisionShapeType,
                Settings::game().mDefaultActorPathfindHalfExtents };
        else
            return DetourNavigator::AgentBounds{ physicsActor->getCollisionShapeType(),
                physicsActor->getHalfExtents() };
    }

    bool World::hasCollisionWithDoor(
        const MWWorld::ConstPtr& door, const osg::Vec3f& position, const osg::Vec3f& destination) const
    {
        const auto object = mPhysics->getObject(door);

        if (!object)
            return false;

        const auto& shape = *object->getShapeInstance()->mCollisionShape;
        const auto bounds = shape.GetLocalBounds();
        const auto toLocal = osg::Matrixd::inverse(object->getTransform());
        const auto from = Misc::Convert::toJolt<JPH::Vec3>(position * toLocal) - shape.GetCenterOfMass();
        const auto to = Misc::Convert::toJolt<JPH::Vec3>(destination * toLocal) - shape.GetCenterOfMass();
        return JPH::RayAABoxHits(from, JPH::RayInvDirection(to - from), bounds.mMin, bounds.mMax, 1.f);
    }

    bool World::isAreaOccupiedByOtherActor(const MWWorld::ConstPtr& actor, const osg::Vec3f& position) const
    {
        const osg::Vec3f halfExtents = getPathfindingAgentBounds(actor).mHalfExtents;
        const float maxHalfExtent = std::max(halfExtents.x(), std::max(halfExtents.y(), halfExtents.z()));
        return mPhysics->isAreaOccupiedByOtherActor(actor.mRef, position, 2 * maxHalfExtent);
    }

    void World::reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const
    {
        DetourNavigator::reportStats(mNavigator->getStats(), frameNumber, stats);
        mPhysics->reportStats(frameNumber, stats);
        mWorldScene->reportStats(frameNumber, stats);
    }

    std::vector<MWWorld::Ptr> World::getAll(const ESM::RefId& id)
    {
        return mWorldModel.getAll(id);
    }

    Misc::Rng::Generator& World::getPrng()
    {
        return mPrng;
    }

    MWRender::PostProcessor* World::getPostProcessor()
    {
        return mRendering->getPostProcessor();
    }

    void World::setActorActive(const MWWorld::Ptr& ptr, bool value)
    {
        if (MWPhysics::Actor* const actor = mPhysics->getActor(ptr))
            actor->setActive(value);
    }

    float World::getMinDetachedFragmentDistance(const MWWorld::Ptr& ptr, const osg::Vec3f& from) const
    {
        return mPhysics ? mPhysics->getMinDetachedFragmentDistance(ptr, from) : std::numeric_limits<float>::infinity();
    }

    MWWorld::DetachedFragmentValues World::getDetachedFragmentDistances(
        const MWWorld::Ptr& ptr, const osg::Vec3f& from) const
    {
        return mPhysics ? mPhysics->getDetachedFragmentDistances(ptr, from) : MWWorld::DetachedFragmentValues{};
    }
}
