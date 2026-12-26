#include <gtest/gtest.h>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwclass/armor.hpp>
#include <apps/openmw/mwclass/container.hpp>
#include <apps/openmw/mwclass/misc.hpp>
#include <apps/openmw/mwclass/static.hpp>
#include <apps/openmw/mwclass/weapon.hpp>
#include <apps/openmw/mwlua/camerabindings.hpp>
#include <apps/openmw/mwlua/context.hpp>
#include <apps/openmw/mwlua/localscripts.hpp>
#include <apps/openmw/mwlua/luamanagerimp.hpp>
#include <apps/openmw/mwlua/nearbybindings.hpp>
#include <apps/openmw/mwlua/objectlists.hpp>
#include <apps/openmw/mwworld/cell.hpp>
#include <apps/openmw/mwworld/cellstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/inventorystore.hpp>
#include <apps/openmw/mwworld/projectilemanager.hpp>
#include <apps/openmw/mwworld/worldimp.hpp>
#include <apps/openmw/mwworld/worldmodel.hpp>

#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/esm3/loadspel.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/projectilestate.hpp>
#include <components/esm3/readerscache.hpp>
#include <components/esm3/formatversion.hpp>

namespace
{
    using namespace MWWorld;

    ESM::Cell makeCell(std::string_view name)
    {
        ESM::Cell cell;
        cell.blank();
        cell.mData.mFlags = ESM::Cell::Interior;
        cell.mName = name;
        return cell;
    }

    ESM::CellRef makeRef(ESM::RefId id)
    {
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = id;
        return ref;
    }

    struct ReferenceOwnership : testing::Test
    {
        MWBase::Environment mEnv;
        World mWorld{ nullptr, -1, {}, {} };
        ESMStore& mStore = mWorld.getStore();
        WorldModel& mModel = mWorld.getWorldModel();
        ESM::ReadersCache mReaders;
        ESM::Cell mFirst = makeCell("first");
        ESM::Cell mSecond = makeCell("second");
        CellStore mFrom{ Cell(mFirst), mStore, mReaders };
        CellStore mTo{ Cell(mSecond), mStore, mReaders };
        ESM::Static mStatic;

        void SetUp() override
        {
            mEnv.setWorld(mWorld);
            mEnv.setWorldModel(mModel);
            mEnv.setESMStore(mStore);
            MWClass::Static::registerSelf();
            mStatic.blank();
            mStatic.mId = ESM::RefId::stringRefId("fixture");
            mFrom.load();
            mTo.load();
        }

        Ptr addStatic()
        {
            LiveCellRef<ESM::Static> live(makeRef(mStatic.mId), &mStatic);
            Ptr ptr(mFrom.insert(&live), &mFrom);
            mModel.registerPtr(ptr);
            return ptr;
        }
    };

    TEST_F(ReferenceOwnership, OrdinaryLookupBeforeUnloadDoesNotHideRemovedReferences)
    {
        const auto removed = addStatic();
        removed.getCellRef().setCount(0);
        EXPECT_FALSE(mFrom.hasId(mStatic.mId));
        EXPECT_EQ(mFrom.count(), 1u);
        int visited = 0;
        auto visit = [&](const ConstPtr& ptr) {
            EXPECT_EQ(ptr, removed);
            ++visited;
            return true;
        };
        mFrom.forEach(visit);
        EXPECT_EQ(visited, 0);
        mFrom.forEach(visit, true);
        mFrom.forEachConst(visit, true);
        EXPECT_EQ(visited, 2);
        removed.getCellRef().setCount(1);
        EXPECT_EQ(mFrom.searchConst(mStatic.mId), removed);
        removed.getCellRef().setCount(0);
        // Vanilla scripts can still access a content reference whose count is zero.
        auto fromFile = makeRef(mStatic.mId);
        fromFile.mRefNum = { 7, 0 };
        fromFile.mCount = 0;
        LiveCellRef<ESM::Static> original(fromFile, &mStatic);
        const auto* inserted = mFrom.insert(&original);
        EXPECT_EQ(mFrom.search(mStatic.mId).getBase(), inserted);
    }

    TEST_F(ReferenceOwnership, TypedVisitsUseTheSameFilterAfterCellTransfer)
    {
        const auto moved = mFrom.moveTo(addStatic(), &mTo);
        moved.getCellRef().setCount(0);
        int visited = 0;
        auto visit = [&](const Ptr&) { ++visited; return true; };
        mTo.forEachType<ESM::Static>(visit);
        EXPECT_EQ(visited, 0);
        mTo.forEachType<ESM::Static>(visit, true);
        EXPECT_EQ(visited, 1);
    }

    TEST_F(ReferenceOwnership, StoreCopiesDoNotBorrowAnimationListeners)
    {
        ContainerStoreListener source, destination;
        InventoryStoreListener first, second;
        InventoryStore original;
        original.setContListener(&source);
        original.setInvListener(&first);
        InventoryStore copy(original);
        EXPECT_EQ(copy.getContListener(), nullptr);
        EXPECT_EQ(copy.getInvListener(), nullptr);
        copy.setContListener(&destination);
        copy.setInvListener(&second);
        copy = original;
        EXPECT_EQ(copy.getContListener(), &destination);
        EXPECT_EQ(copy.getInvListener(), &second);
    }

    TEST_F(ReferenceOwnership, ContainerCopyPreservesSourceAndGivesItemsIndependentIds)
    {
        MWClass::Container::registerSelf();
        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("item");
        mStore.insertStatic(item);
        ESM::Container container;
        container.blank();
        container.mId = ESM::RefId::stringRefId("owner");
        container.mInventory.mList.push_back({ 3, item.mId });
        mStore.insertStatic(container);
        LiveCellRef<ESM::Container> live(makeRef(container.mId), &container);
        const Ptr original(&live, &mFrom);
        auto& store = original.getClass().getContainerStore(original);
        ASSERT_NE(store.begin(), store.end());
        const Ptr before = *store.begin();
        const auto id = before.getCellRef().getRefNum();
        const auto ownerId = original.getCellRef().getRefNum();

        const Ptr copy = original.getClass().copyToCell(original, mTo, 1);
        auto& cloned = copy.getClass().getContainerStore(copy);
        ASSERT_NE(cloned.begin(), cloned.end());
        const Ptr after = *cloned.begin();
        EXPECT_NE(after.getCellRef().getRefNum(), id);
        EXPECT_EQ(mModel.getPtr(id), before);
        EXPECT_EQ(mModel.getPtr(ownerId), original);
        EXPECT_EQ(mModel.getPtr(after.getCellRef().getRefNum()), after);
        EXPECT_EQ(cloned.getPtr(), copy);
        EXPECT_EQ(store.getPtr(), original);
        EXPECT_EQ(after.getCellRef().getCount(), 3);

        LuaUtil::LuaState lua{ nullptr, nullptr };
        after.getRefData().setLuaScripts(std::make_shared<MWLua::LocalScripts>(&lua, MWLua::LObject(after)));
        ASSERT_NE(after.getRefData().getLuaScripts(), nullptr);

        // Also test a zero-count tombstone item carrying a Lua script.
        ESM::Miscellaneous zeroItem;
        zeroItem.blank();
        zeroItem.mId = ESM::RefId::stringRefId("zero_item");
        mStore.insertStatic(zeroItem);
        ESM::InventoryList extra;
        extra.mList.push_back({ 1, zeroItem.mId });
        cloned.fill(extra, {}, mWorld.getPrng());
        const Ptr zeroPtr = cloned.search(zeroItem.mId);
        ASSERT_FALSE(zeroPtr.isEmpty());
        const auto zeroId = zeroPtr.getCellRef().getRefNum();
        ASSERT_TRUE(zeroId.isSet());
        auto zeroScripts = std::make_shared<MWLua::LocalScripts>(&lua, MWLua::LObject(zeroPtr));
        zeroPtr.getRefData().setLuaScripts(std::shared_ptr<MWLua::LocalScripts>(zeroScripts));
        zeroPtr.getCellRef().setCount(0);
        EXPECT_EQ(zeroScripts.use_count(), 2);

        // Copying a container with scripted live + zero-count tombstone items must clear both on the new copy.
        const Ptr secondCopy = copy.getClass().copyToCell(copy, mFrom, 1);
        auto& secondStore = secondCopy.getClass().getContainerStore(secondCopy);
        ASSERT_NE(secondStore.begin(), secondStore.end());
        EXPECT_EQ(secondStore.begin()->getRefData().getLuaScripts(), nullptr);
        EXPECT_EQ(zeroScripts.use_count(), 2); // Copy did not retain zeroScripts.
        EXPECT_EQ(mModel.getPtr(zeroId), zeroPtr); // Copy did not hijack zeroId.

        // Moving the container transfers both WorldModel registration and LocalScripts for live + zero-count items.
        const Ptr moved = copy.getClass().moveToCell(copy, mFrom);
        auto& transferred = moved.getClass().getContainerStore(moved);
        ASSERT_NE(transferred.begin(), transferred.end());
        EXPECT_EQ(after.getRefData().getLuaScripts(), nullptr);
        EXPECT_EQ(zeroPtr.getRefData().getLuaScripts(), nullptr);
        EXPECT_EQ(zeroScripts.use_count(), 2); // Only local ref + moved container's tombstone, not old copy.
        const Ptr movedZero = mModel.getPtr(zeroId);
        ASSERT_FALSE(movedZero.isEmpty());
        EXPECT_NE(movedZero.getBase(), zeroPtr.getBase());
        EXPECT_EQ(movedZero.getContainerStore(), &transferred);
        EXPECT_EQ(movedZero.getRefData().getLuaScripts(), zeroScripts.get());
        EXPECT_NE(transferred.begin()->getRefData().getLuaScripts(), nullptr);
        transferred.clearAllItemLuaScripts(false);
        EXPECT_EQ(zeroScripts.use_count(), 1);
        zeroScripts.reset();
        EXPECT_EQ(transferred.begin()->getCellRef().getRefNum(), after.getCellRef().getRefNum());
        EXPECT_EQ(mModel.getPtr(after.getCellRef().getRefNum()), *transferred.begin());
        EXPECT_EQ(transferred.getPtr(), moved);
        EXPECT_EQ(mModel.getPtr(ownerId), original);
    }

    TEST_F(ReferenceOwnership, BadStatDoesNotSuppressNeighboursOrFutureUpdates)
    {
        struct Scripts : MWLua::LocalScripts
        {
            using LocalScripts::LocalScripts;
            using LocalScripts::mData;
        };
        MWLua::LuaManager manager{ nullptr, {} };
        LuaUtil::LuaState lua{ nullptr, nullptr };
        const Ptr ptr = addStatic();
        Scripts scripts(&lua, MWLua::LObject(ptr));
        using Stat = MWLua::SelfObject::CachedStat;
        const auto setter = [](const Stat::Index& i, std::string_view, const Ptr& target, const sol::object& value) {
            if (std::get<int>(i) == 0)
                throw std::runtime_error("invalid test stat");
            target.getCellRef().setCharge(value.as<int>());
        };
        const Stat bad(setter, 0, "test");
        const Stat good(setter, 1, "test");
        scripts.mData.cacheStat(manager, bad, sol::make_object(lua.unsafeState(), 0));
        scripts.mData.cacheStat(manager, good, sol::make_object(lua.unsafeState(), 7));
        EXPECT_NO_THROW(scripts.applyStatsCache());
        EXPECT_EQ(scripts.mData.getCachedStat(bad), nullptr);
        EXPECT_EQ(scripts.mData.getCachedStat(good), nullptr);
        EXPECT_EQ(ptr.getCellRef().getCharge(), 7);
        scripts.mData.cacheStat(manager, good, sol::make_object(lua.unsafeState(), 11));
        EXPECT_NO_THROW(scripts.applyStatsCache());
        EXPECT_EQ(ptr.getCellRef().getCharge(), 11);
    }

    struct EquipmentActor final : Class
    {
        EquipmentActor() : Class(ESM::REC_NPC_) {}
        std::string_view getName(const ConstPtr&) const override { return "equipment actor"; }
        float getSkill(const Ptr&, ESM::RefId) const override { return 50.f; }
        int getServices(const ConstPtr&) const override { return 0; }
        InventoryStore& getInventoryStore(const Ptr&) const override { return mInventory; }

        // Count real unstack attempts without requiring a window manager.
        struct Inventory final : InventoryStore
        {
            int mRemovals = 0;
            int remove(const Ptr& item, int count, bool, bool) override
            {
                ++mRemovals;
                item.getCellRef().setCount(item.getCellRef().getCount() - count);
                return count;
            }
        };
        mutable Inventory mInventory;
    };

    TEST_F(ReferenceOwnership, AutoEquipUsesProposedWeaponAndShieldQueriesAreReadOnly)
    {
        MWClass::Armor::registerSelf();
        MWClass::Weapon::registerSelf();
        EquipmentActor actor;
        auto owner = addStatic();
        owner.getBase()->mClass = &actor;
        const Ptr detached(owner.getBase());
        mModel.registerPtr(detached);
        auto& inventory = actor.mInventory;
        inventory.setPtr(detached);

        ESM::WeaponType type;
        type.mId = ESM::RefId::stringRefId("test_two_handed");
        type.mSkill = ESM::Skill::LongBlade;
        type.mFlags = ESM::WeaponType::TwoHanded | ESM::WeaponType::HasHealth;
        mStore.insertStatic(type);
        ESM::Weapon blade;
        blade.blank();
        blade.mId = ESM::RefId::stringRefId("blade");
        blade.mData.mType = type.mId;
        blade.mData.mChop[1] = 15;
        blade.mData.mHealth = 50;
        mStore.insertStatic(blade);
        ESM::Armor shield;
        shield.blank();
        shield.mId = ESM::RefId::stringRefId("shield");
        shield.mData.mType = ESM::Armor::Shield;
        shield.mData.mHealth = 100;
        mStore.insertStatic(shield);
        ESM::InventoryList items;
        items.mList.push_back({ 3, shield.mId });
        items.mList.push_back({ 1, blade.mId });
        inventory.fill(items, {}, mWorld.getPrng());
        ASSERT_NE(inventory.getPreferredShield(), inventory.end());
        EXPECT_EQ(inventory.mRemovals, 0);
        EXPECT_EQ(inventory.getPreferredShield()->getCellRef().getCount(), 3);
        inventory.autoEquip();
        EXPECT_NE(inventory.getSlot(InventoryStore::Slot_CarriedRight), inventory.end());
        EXPECT_NE(inventory.getSlot(InventoryStore::Slot_CarriedLeft), inventory.end());
        EXPECT_EQ(inventory.mRemovals, 1);
        EXPECT_NE(inventory.getPreferredShield(), inventory.end());
        EXPECT_EQ(inventory.mRemovals, 1);
    }

    TEST_F(ReferenceOwnership, CameraFocusRayExposesRayCastingResultProperties)
    {
        LuaUtil::LuaState lua{ nullptr, nullptr };
        MWLua::ObjectLists objectLists;
        MWLua::Context context;
        context.mType = MWLua::Context::Local;
        context.mLua = &lua;
        context.mObjectLists = &objectLists;

        sol::state_view state = lua.unsafeState();
        state["nearby"] = MWLua::initNearbyPackage(context);
        state["camera"] = MWLua::initCameraPackage(state);
        MWPhysics::RayCastingResult hitResult;
        hitResult.mHit = true;
        hitResult.mHitPos = osg::Vec3f(12.f, 34.f, 56.f);
        hitResult.mHitNormal = osg::Vec3f(0.f, 0.f, 1.f);
        hitResult.mHitObject = addStatic();
        state["hitRay"] = MWLua::LuaRayResult(hitResult);
        const sol::table result = state.script(R"(
            local r = camera.getFocusRay()
            return {
                missHit = r.hit,
                missHasPos = r.hitPos ~= nil,
                missHasNormal = r.hitNormal ~= nil,
                missHasObj = r.hitObject ~= nil,
                hit = hitRay.hit,
                hitPos = hitRay.hitPos,
                hitNormal = hitRay.hitNormal,
                hitHasObj = hitRay.hitObject ~= nil,
            }
        )");
        EXPECT_EQ(result.get<sol::object>("missHit").get_type(), sol::type::boolean);
        EXPECT_FALSE(result.get<bool>("missHit"));
        EXPECT_FALSE(result.get<bool>("missHasPos"));
        EXPECT_FALSE(result.get<bool>("missHasNormal"));
        EXPECT_FALSE(result.get<bool>("missHasObj"));
        EXPECT_TRUE(result.get<bool>("hit"));
        EXPECT_EQ(result.get<osg::Vec3f>("hitPos"), hitResult.mHitPos);
        EXPECT_EQ(result.get<osg::Vec3f>("hitNormal"), hitResult.mHitNormal);
        EXPECT_TRUE(result.get<bool>("hitHasObj"));
    }

    TEST_F(ReferenceOwnership, SavedMagicProjectileWithNoTargetEffectsIsSkippedCleanly)
    {
        mStore.insertStatic(mStatic);
        ESM::MagicEffect effect;
        effect.blank();
        effect.mId = ESM::MagicEffect::FireDamage;
        effect.mData.mSpeed = 1.f;
        mStore.insertStatic(effect);

        ESM::Spell touchOnly;
        touchOnly.blank();
        touchOnly.mId = ESM::RefId::stringRefId("touch_only_spell");
        ESM::IndexedENAMstruct enam{};
        enam.mData.mEffectID = effect.mId;
        enam.mData.mRange = ESM::RT_Touch;
        touchOnly.mEffects.mList.push_back(enam);
        mStore.insertStatic(touchOnly);

        ESM::MagicBoltState saved{};
        saved.mId = mStatic.mId;
        saved.mSpellId = touchOnly.mId;
        saved.mSpeed = 100.f;
        saved.mPosition = osg::Vec3f(0.f, 0.f, 0.f);
        saved.mOrientation = osg::Quat(0.f, 0.f, 0.f, 1.f);

        auto buffer = std::make_unique<std::stringstream>(std::ios::in | std::ios::out | std::ios::binary);
        ESM::ESMWriter writer;
        writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
        writer.save(*buffer);
        writer.startRecord(ESM::REC_MPRJ);
        saved.save(writer);
        writer.endRecord(ESM::REC_MPRJ);
        writer.close();

        ESM::ESMReader reader;
        reader.open(std::move(buffer), "memory");
        ASSERT_TRUE(reader.hasMoreRecs());
        const ESM::NAME recName = reader.getRecName();
        ASSERT_EQ(recName.toInt(), ESM::REC_MPRJ);
        reader.getRecHeader();

        osg::ref_ptr<osg::Group> root = new osg::Group;
        ProjectileManager manager(root, nullptr, nullptr, nullptr);
        EXPECT_TRUE(manager.readRecord(reader, ESM::REC_MPRJ));
        EXPECT_EQ(manager.countSavedGameRecords(), 0u);
    }
}
