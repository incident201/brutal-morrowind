#include <components/esm/fourcc.hpp>
#include <components/esm/luascripts.hpp>
#include <components/esm3/aipackage.hpp>
#include <components/esm3/aisequence.hpp>
#include <components/esm3/effectlist.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/fogstate.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/esm3/inventorystate.hpp>
#include <components/esm3/saverecovery.hpp>
#include <components/esm3/loadbook.hpp>
#include <components/esm3/loadclas.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loaddial.hpp>
#include <components/esm3/loadfact.hpp>
#include <components/esm3/loadinfo.hpp>
#include <components/esm3/loadland.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadrace.hpp>
#include <components/esm3/loadregn.hpp>
#include <components/esm3/loadscpt.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm3/player.hpp>
#include <components/esm3/objectstate.hpp>
#include <components/esm3/projectilestate.hpp>
#include <components/esm3/quickkeys.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>

namespace ESM
{
    namespace
    {
        auto tie(const ContItem& value)
        {
            return std::tie(value.mCount, value.mItem);
        }

        auto tie(const ESM::Region::SoundRef& value)
        {
            return std::tie(value.mSound, value.mChance);
        }

        auto tie(const ESM::QuickKeys::QuickKey& value)
        {
            return std::tie(value.mType, value.mId);
        }

        Path makePath(std::string&& value)
        {
            Path result;
            result.set(std::move(value));
            return result;
        }
    }

    inline bool operator==(const ESM::ContItem& lhs, const ESM::ContItem& rhs)
    {
        return tie(lhs) == tie(rhs);
    }

    inline std::ostream& operator<<(std::ostream& stream, const ESM::ContItem& value)
    {
        return stream << "ESM::ContItem {.mCount = " << value.mCount << ", .mItem = '" << value.mItem << "'}";
    }

    inline bool operator==(const ESM::Region::SoundRef& lhs, const ESM::Region::SoundRef& rhs)
    {
        return tie(lhs) == tie(rhs);
    }

    inline std::ostream& operator<<(std::ostream& stream, const ESM::Region::SoundRef& value)
    {
        return stream << "ESM::Region::SoundRef {.mSound = '" << value.mSound << "', .mChance = " << value.mChance
                      << "}";
    }

    inline bool operator==(const ESM::QuickKeys::QuickKey& lhs, const ESM::QuickKeys::QuickKey& rhs)
    {
        return tie(lhs) == tie(rhs);
    }

    inline std::ostream& operator<<(std::ostream& stream, const ESM::QuickKeys::QuickKey& value)
    {
        return stream << "ESM::QuickKeys::QuickKey {.mType = '" << static_cast<std::uint32_t>(value.mType)
                      << "', .mId = " << value.mId << "}";
    }

    inline bool operator==(const ESM::Path& lhs, const ESM::Path& rhs)
    {
        return lhs.getOriginal() == rhs.getOriginal();
    }

    namespace
    {
        using namespace ::testing;

        std::vector<ESM::FormatVersion> getFormats()
        {
            std::vector<ESM::FormatVersion> result({
                CurrentContentFormatVersion,
                MaxLimitedSizeStringsFormatVersion,
                MaxStringRefIdFormatVersion,
            });
            for (ESM::FormatVersion v = result.back() + 1; v <= ESM::CurrentSaveGameFormatVersion; ++v)
                result.push_back(v);
            return result;
        }

        constexpr std::uint32_t fakeRecordId = fourCC("FAKE");

        template <class T>
        concept HasSave = requires(T v, ESMWriter& w)
        {
            v.save(w);
        };

        template <class T>
        concept NotHasSave = !HasSave<T>;

        template <HasSave T>
        auto save(const T& record, ESMWriter& writer)
        {
            record.save(writer);
        }

        void save(const CellRef& record, ESMWriter& writer)
        {
            record.save(writer, true);
        }

        template <NotHasSave T>
        auto save(const T& record, ESMWriter& writer)
        {
            writer.writeComposite(record);
        }

        template <typename T>
        std::unique_ptr<std::istream> makeEsmStream(const T& record, FormatVersion formatVersion)
        {
            ESMWriter writer;
            auto stream = std::make_unique<std::stringstream>();
            writer.setFormatVersion(formatVersion);
            writer.save(*stream);
            writer.startRecord(fakeRecordId);
            save(record, writer);
            writer.endRecord(fakeRecordId);
            return stream;
        }

        template <class T>
        concept HasLoad = requires(T v, ESMReader& r)
        {
            v.load(r);
        };

        template <class T>
        concept HasLoadWithDelete = requires(T v, ESMReader& r, bool& d)
        {
            v.load(r, d);
        };

        template <class T>
        concept NotHasLoad = !HasLoad<T> && !HasLoadWithDelete<T>;

        template <HasLoad T>
        void load(ESMReader& reader, T& record)
        {
            record.load(reader);
        }

        template <HasLoadWithDelete T>
        void load(ESMReader& reader, T& record)
        {
            bool deleted = false;
            record.load(reader, deleted);
        }

        void load(ESMReader& reader, CellRef& record)
        {
            bool deleted = false;
            record.load(reader, deleted, true);
        }

        template <NotHasLoad T>
        void load(ESMReader& reader, T& record)
        {
            reader.getComposite(record);
        }

        void load(ESMReader& reader, Land& record)
        {
            bool deleted = false;
            record.load(reader, deleted);
            if (deleted)
                return;
            record.mLandData = std::make_unique<LandRecordData>();
            reader.restoreContext(record.mContext);
            loadLandRecordData(record.mDataTypes, reader, *record.mLandData);
        }

        template <typename T>
        void saveAndLoadRecord(const T& record, FormatVersion formatVersion, T& result)
        {
            ESMReader reader;
            reader.open(makeEsmStream(record, formatVersion), "stream");
            ASSERT_TRUE(reader.hasMoreRecs());
            ASSERT_EQ(reader.getRecName().toInt(), fakeRecordId);
            reader.getRecHeader();
            load(reader, result);
        }

        void readTestRecord(ESMReader& reader, const auto& write, FormatVersion format = 42)
        {
            ESMWriter writer;
            auto stream = std::make_unique<std::stringstream>();
            writer.setFormatVersion(format);
            writer.save(*stream);
            writer.startRecord(fakeRecordId);
            write(writer);
            writer.writeHNT("NEXT", 42);
            writer.endRecord(fakeRecordId);
            // Bound even the negative test for an overflowed EQIP count.
            stream->exceptions(std::ios::failbit | std::ios::badbit);
            reader.open(std::move(stream), "stream");
            ASSERT_EQ(reader.getRecName().toInt(), fakeRecordId);
            reader.getRecHeader();
        }

        TEST(ESMReaderBounds, InventoryRejectsTruncatedAndMismatchedSlotLists)
        {
            for (const auto& [tag, data] : std::vector<std::pair<NAME, std::vector<uint32_t>>>{
                     { "EQUI", { 1 } }, { "EQUI", { 1, 2, 3 } }, { "EQIP", {} }, { "EQIP", { 1, 3 } },
                     { "EQIP", { 0, 3, 5 } }, { "EQIP", { 0x20000000u } } })
            {
                ESMReader reader;
                readTestRecord(reader, [&](ESMWriter& writer) {
                    writer.startSubRecord(tag);
                    for (auto v : data)
                        writer.writeT(v);
                    writer.endRecord(tag);
                });
                InventoryState inventory;
                EXPECT_THROW(inventory.load(reader), std::runtime_error) << tag.toStringView();
                EXPECT_TRUE(inventory.mEquipmentSlots.empty());
            }
        }

        TEST(ESMReaderBounds, LegacyEquipmentAndNewSlotListRoundTrip)
        {
            ESMReader reader;
            readTestRecord(reader, [](ESMWriter& writer) {
                writer.writeHNT("EQUI", std::array<int32_t, 2>{ 0, 3 });
                writer.writeHNT("EQIP", std::array<int32_t, 3>{ 1, 1, 5 });
                writer.writeHNT("SELE", 1u);
            });
            InventoryState inventory;
            inventory.load(reader);
            EXPECT_THAT(inventory.mEquipmentSlots, ElementsAre(Pair(0u, 3), Pair(1u, 5)));
            EXPECT_EQ(inventory.mSelectedEnchantItem, 1u);
            EXPECT_TRUE(reader.isNextSub("NEXT"));
            InventoryState reloaded;
            saveAndLoadRecord(inventory, CurrentSaveGameFormatVersion, reloaded);
            EXPECT_EQ(reloaded.mEquipmentSlots, inventory.mEquipmentSlots);
            EXPECT_EQ(reloaded.mSelectedEnchantItem, inventory.mSelectedEnchantItem);
        }

        TEST(ESMReaderBounds, RefIdCannotReadFromTheNextField)
        {
            for (auto type : { RefIdType::Empty, RefIdType::FormId, RefIdType::Generated, RefIdType::Index,
                     RefIdType::ESM3ExteriorCell })
            {
                ESMReader reader;
                readTestRecord(reader, [&](ESMWriter& writer) {
                    writer.startSubRecord("NAME");
                    if (type != RefIdType::Empty)
                    {
                        writer.writeT(type);
                        writer.writeT(uint32_t{ 7 });
                    }
                    writer.endRecord("NAME");
                });
                const auto offset = reader.getFileOffset();
                EXPECT_THROW(reader.getHNRefId("NAME"), std::runtime_error);
                EXPECT_LE(reader.getFileOffset(), offset + 8 + reader.getSubSize());
            }
        }

        TEST(ESMReaderBounds, TruncatedLuaPrefixFailsBeforeReadingNeighbour)
        {
            ESMReader reader;
            readTestRecord(reader, [](ESMWriter& writer) {
                writer.writeHNString("LUAS", "test.lua");
                writer.writeHNT("LUAF", 0u);
                writer.startSubRecord("LUAR");
                writer.endRecord("LUAR");
            }, CurrentContentFormatVersion);
            LuaScriptsCfg scripts;
            EXPECT_THROW(scripts.load(reader), std::runtime_error);
            EXPECT_TRUE(reader.isNextSub("NEXT"));
        }

        TEST(ESMReaderBounds, BadFogEntryKeepsItsNeighbourAndRecoversOnce)
        {
            ESMReader reader;
            readTestRecord(reader, [](ESMWriter& writer) {
                writer.writeHNT("FTEX", 17);
                writer.writeHNT("FTEX", std::array<int32_t, 3>{ 2, 3, 1234 });
            });
            SaveRecovery::Report report;
            FogState fog{};
            fog.load(reader);
            EXPECT_TRUE(reader.isNextSub("NEXT"));
            EXPECT_EQ(report.mDiscarded, 1u);
            ASSERT_EQ(fog.mFogTextures.size(), 1u);
            EXPECT_EQ(fog.mFogTextures.front().mX, 2);
            EXPECT_EQ(fog.mFogTextures.front().mY, 3);
            ESMReader second;
            readTestRecord(second, [&](ESMWriter& writer) { fog.save(writer, true); }, CurrentSaveGameFormatVersion);
            FogState loaded{};
            loaded.load(second);
            ASSERT_EQ(loaded.mFogTextures.size(), 1u);
            EXPECT_EQ(loaded.mFogTextures.front().mImageData, fog.mFogTextures.front().mImageData);
            EXPECT_EQ(report.mDiscarded, 1u);
        }

        struct Esm3SaveLoadRecordTest : public TestWithParam<FormatVersion>
        {
            std::minstd_rand mRandom;
            std::uniform_int_distribution<short> mRefIdDistribution{ 'a', 'z' };

            std::string generateRandomString(std::size_t size)
            {
                std::string value;
                while (value.size() < size)
                    value.push_back(static_cast<char>(mRefIdDistribution(mRandom)));
                return value;
            }

            RefId generateRandomRefId(std::size_t size = 33) { return RefId::stringRefId(generateRandomString(size)); }

            template <class T, std::size_t n>
            void generateArray(T (&dst)[n])
            {
                for (auto& v : dst)
                    v = std::uniform_real_distribution<float>{ -1.0f, 1.0f }(mRandom);
            }

            void generateBytes(auto iterator, std::size_t count)
            {
                std::uniform_int_distribution<unsigned short> distribution{ 0,
                    std::numeric_limits<unsigned char>::max() };
                std::generate_n(iterator, count, [&] { return static_cast<unsigned char>(distribution(mRandom)); });
            }

            void generateStrings(auto iterator, std::size_t count)
            {
                std::uniform_int_distribution<std::size_t> distribution{ 1, 13 };
                std::generate_n(iterator, count, [&] { return generateRandomString(distribution(mRandom)); });
            }
        };

        TEST_F(Esm3SaveLoadRecordTest, releasedEquipmentRetainsMotionOnlyInWorld)
        {
            using Motion = ReleasedEquipmentMotion;
            using State = Motion::State;
            auto shape = std::make_shared<ReleasedEquipmentState>();
            shape->mModel = "test.nif";
            auto& drawable = shape->mDrawables.emplace_back();
            drawable.mSourceVertexCount = 3;
            drawable.mVertices = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
            ASSERT_TRUE(shape->valid());
            ObjectState original;
            original.blank();
            original.mRef.mRefID = RefId::stringRefId("test shield");
            original.mReleasedEquipment = shape;
            original.mHasCustomState = false;
            ObjectState restored;
            const auto roundTrip = [&](FormatVersion version, bool inInventory = false) {
                auto stream = std::make_unique<std::stringstream>();
                ESMWriter writer;
                writer.setFormatVersion(version);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                original.save(writer, inInventory);
                writer.endRecord(fakeRecordId);
                writer.close();
                ESMReader reader;
                reader.open(std::move(stream), "stream");
                ASSERT_EQ(reader.getRecName().toInt(), fakeRecordId);
                reader.getRecHeader();
                restored.mRef.loadId(reader, true);
                restored.load(reader);
                EXPECT_FALSE(restored.mHasCustomState);
                EXPECT_FALSE(reader.hasMoreSubs());
                if (inInventory)
                    EXPECT_FALSE(restored.mReleasedEquipment);
                else
                {
                    ASSERT_TRUE(restored.mReleasedEquipment);
                    EXPECT_EQ(restored.mReleasedEquipment->mModel, shape->mModel);
                }
                EXPECT_EQ(restored.mReleasedMotion, inInventory ? Motion{} : original.mReleasedMotion);
            };

            original.mReleasedMotion = { State::Moving, { 31.f, 0.f, -4.f }, { 0.3f, -2.f, 0.f } };
            roundTrip(CurrentSaveGameFormatVersion);
            // 0.5.2 ends the shape directly before HCUS, even for an item that was falling.
            original.mReleasedMotion = {};
            roundTrip(38);
            original.mReleasedMotion.mState = State::Asleep;
            roundTrip(CurrentSaveGameFormatVersion);
            // A drop can start with zero velocity.
            original.mReleasedMotion.mState = State::Moving;
            roundTrip(CurrentSaveGameFormatVersion);
            roundTrip(CurrentSaveGameFormatVersion, true);
        }

        TEST_F(Esm3SaveLoadRecordTest, releasedEquipmentSleepsAfterInvalidMotion)
        {
            ReleasedEquipmentMotion motion;
            motion.mState = ReleasedEquipmentMotion::State::Moving;
            ReleasedEquipmentMotion result;
            motion.mLinear[0] = std::numeric_limits<float>::quiet_NaN();
            EXPECT_NO_THROW(saveAndLoadRecord(motion, CurrentSaveGameFormatVersion, result));
            EXPECT_EQ(result.mState, ReleasedEquipmentMotion::State::Asleep);
            motion.mLinear[0] = 0.f;
            motion.mAngular[1] = std::numeric_limits<float>::max();
            EXPECT_NO_THROW(saveAndLoadRecord(motion, CurrentSaveGameFormatVersion, result));
            EXPECT_EQ(result.mState, ReleasedEquipmentMotion::State::Asleep);
        }

        TEST_F(Esm3SaveLoadRecordTest, brutalProjectileSurvivesWindUpMigration)
        {
            // Write the 0.5.2 layout explicitly. WIND was introduced before BFTG in OpenMW 0.52.
            auto stream = std::make_unique<std::stringstream>();
            ESMWriter writer;
            writer.setFormatVersion(38);
            writer.save(*stream);
            writer.startRecord(fakeRecordId);
            BaseProjectileState{}.save(writer);
            writer.writeHNRefId("BOW_", RefId::stringRefId("long bow"));
            writer.writeHNT("VEL_", Vector3{});
            writer.writeHNT("STR_", 0.75f);
            const RefNum target{ 123, 0 };
            writer.writeFormId(target, true, "BFTG");
            writer.writeHNT("BFSP", 570.f);
            writer.writeHNT("BFTM", 0.125f);
            writer.writeHNT("BFID", std::uint64_t{ 12345678901 });
            writer.writeHNT("BWAS", 600.f);
            writer.endRecord(fakeRecordId);
            writer.close();

            ESMReader reader;
            reader.open(std::move(stream), "stream");
            ASSERT_EQ(reader.getRecName().toInt(), fakeRecordId);
            reader.getRecHeader();
            ProjectileState legacy;
            legacy.load(reader);
            EXPECT_EQ(legacy.mAttackWindUp, -1.f);
            EXPECT_EQ(legacy.mFinisherTarget, target);
            legacy.mAttackWindUp = 0.5f;
            ProjectileState restored;
            saveAndLoadRecord(legacy, CurrentSaveGameFormatVersion, restored);
            EXPECT_EQ(restored.mAttackStrength, 0.75f);
            EXPECT_EQ(restored.mAttackWindUp, 0.5f);
            EXPECT_EQ(restored.mFinisherTarget, target);
            EXPECT_EQ(restored.mFinisherSpeed, 570.f);
            EXPECT_EQ(restored.mFinisherTimeLeft, 0.125f);
            EXPECT_EQ(restored.mFinisherAttackId, 12345678901u);
            EXPECT_EQ(restored.mAirLaunchSpeed, 600.f);
        }

        TEST_F(Esm3SaveLoadRecordTest, headerShouldNotChange)
        {
            const std::string author = generateRandomString(33);
            const std::string description = generateRandomString(257);

            auto stream = std::make_unique<std::stringstream>();

            ESMWriter writer;
            writer.setAuthor(author);
            writer.setDescription(description);
            writer.setFormatVersion(CurrentSaveGameFormatVersion);
            writer.save(*stream);
            writer.close();

            ESMReader reader;
            reader.open(std::move(stream), "stream");
            EXPECT_EQ(reader.getAuthor(), author);
            EXPECT_EQ(reader.getDesc(), description);
        }

        TEST_F(Esm3SaveLoadRecordTest, containerContItemShouldSupportRefIdLongerThan32)
        {
            Container record;
            record.blank();
            record.mInventory.mList.push_back(ESM::ContItem{ .mCount = 42, .mItem = generateRandomRefId(33) });
            record.mInventory.mList.push_back(ESM::ContItem{ .mCount = 13, .mItem = generateRandomRefId(33) });
            Container result;
            saveAndLoadRecord(record, CurrentSaveGameFormatVersion, result);
            EXPECT_EQ(result.mInventory.mList, record.mInventory.mList);
        }

        TEST_F(Esm3SaveLoadRecordTest, regionSoundRefShouldSupportRefIdLongerThan32)
        {
            Region record;
            record.blank();
            record.mSoundList.push_back(ESM::Region::SoundRef{ .mSound = generateRandomRefId(33), .mChance = 42 });
            record.mSoundList.push_back(ESM::Region::SoundRef{ .mSound = generateRandomRefId(33), .mChance = 13 });
            Region result;
            saveAndLoadRecord(record, CurrentSaveGameFormatVersion, result);
            EXPECT_EQ(result.mSoundList, record.mSoundList);
        }

        TEST_F(Esm3SaveLoadRecordTest, scriptSoundRefShouldSupportRefIdLongerThan32)
        {
            Script record;
            record.blank();
            record.mId = generateRandomRefId(33);
            record.mNumShorts = 42;
            Script result;
            saveAndLoadRecord(record, CurrentSaveGameFormatVersion, result);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mNumShorts, record.mNumShorts);
        }

        TEST_P(Esm3SaveLoadRecordTest, playerShouldNotChange)
        {
            // Player state is not saved to vanilla ESM format.
            if (GetParam() == CurrentContentFormatVersion)
                return;
            std::minstd_rand random;
            Player record{};
            record.mObject.blank();
            record.mBirthsign = generateRandomRefId();
            record.mObject.mRef.mRefID = generateRandomRefId();
            std::generate_n(std::inserter(record.mPreviousItems, record.mPreviousItems.end()), 2,
                [&] { return std::make_pair(generateRandomRefId(), generateRandomRefId()); });
            record.mCellId = ESM::RefId::esm3ExteriorCell(0, 0);
            generateArray(record.mLastKnownExteriorPosition);
            record.mHasMark = true;
            record.mMarkedCell = ESM::RefId::esm3ExteriorCell(0, 0);
            generateArray(record.mMarkedPosition.pos);
            generateArray(record.mMarkedPosition.rot);
            record.mCurrentCrimeId = 42;
            record.mPaidCrimeId = 13;
            Player result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(record.mObject.mRef.mRefID, result.mObject.mRef.mRefID);
            EXPECT_EQ(record.mBirthsign, result.mBirthsign);
            EXPECT_EQ(record.mPreviousItems, result.mPreviousItems);
            EXPECT_EQ(record.mPreviousItems, result.mPreviousItems);
            EXPECT_EQ(record.mCellId, result.mCellId);
            EXPECT_THAT(record.mLastKnownExteriorPosition, ElementsAreArray(result.mLastKnownExteriorPosition));
            EXPECT_EQ(record.mHasMark, result.mHasMark);
            EXPECT_EQ(record.mMarkedCell, result.mMarkedCell);
            EXPECT_THAT(record.mMarkedPosition.pos, ElementsAreArray(result.mMarkedPosition.pos));
            EXPECT_THAT(record.mMarkedPosition.rot, ElementsAreArray(result.mMarkedPosition.rot));
            EXPECT_EQ(record.mCurrentCrimeId, result.mCurrentCrimeId);
            EXPECT_EQ(record.mPaidCrimeId, result.mPaidCrimeId);
        }

        TEST_P(Esm3SaveLoadRecordTest, cellRefShouldNotChange)
        {
            CellRef record;
            record.blank();
            record.mRefNum.mIndex = std::numeric_limits<unsigned>::max();
            record.mRefNum.mContentFile = std::numeric_limits<int>::max();
            record.mRefID = generateRandomRefId();
            record.mScale = 2;
            record.mOwner = generateRandomRefId();
            record.mGlobalVariable = generateRandomString(100);
            record.mSoul = generateRandomRefId();
            record.mFaction = generateRandomRefId();
            record.mFactionRank = std::numeric_limits<int>::max();
            record.mChargeInt = std::numeric_limits<int>::max();
            record.mEnchantmentCharge = std::numeric_limits<float>::max();
            record.mCount = std::numeric_limits<int>::max();
            record.mTeleport = true;
            generateArray(record.mDoorDest.pos);
            generateArray(record.mDoorDest.rot);
            record.mDestCell = generateRandomString(100);
            record.mLockLevel = 0;
            record.mIsLocked = true;
            record.mKey = generateRandomRefId();
            record.mTrap = generateRandomRefId();
            record.mReferenceBlocked = std::numeric_limits<signed char>::max();
            generateArray(record.mPos.pos);
            generateArray(record.mPos.rot);
            CellRef result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(record.mRefNum.mIndex, result.mRefNum.mIndex);
            EXPECT_EQ(record.mRefNum.mContentFile, result.mRefNum.mContentFile);
            EXPECT_EQ(record.mRefID, result.mRefID);
            EXPECT_EQ(record.mScale, result.mScale);
            EXPECT_EQ(record.mOwner, result.mOwner);
            EXPECT_EQ(record.mGlobalVariable, result.mGlobalVariable);
            EXPECT_EQ(record.mSoul, result.mSoul);
            EXPECT_EQ(record.mFaction, result.mFaction);
            EXPECT_EQ(record.mFactionRank, result.mFactionRank);
            EXPECT_EQ(record.mChargeInt, result.mChargeInt);
            EXPECT_EQ(record.mEnchantmentCharge, result.mEnchantmentCharge);
            EXPECT_EQ(record.mCount, result.mCount);
            EXPECT_EQ(record.mTeleport, result.mTeleport);
            EXPECT_EQ(record.mDoorDest, result.mDoorDest);
            EXPECT_EQ(record.mDestCell, result.mDestCell);
            EXPECT_EQ(record.mLockLevel, result.mLockLevel);
            EXPECT_EQ(record.mIsLocked, result.mIsLocked);
            EXPECT_EQ(record.mKey, result.mKey);
            EXPECT_EQ(record.mTrap, result.mTrap);
            EXPECT_EQ(record.mReferenceBlocked, result.mReferenceBlocked);
            EXPECT_EQ(record.mPos, result.mPos);
        }

        TEST_P(Esm3SaveLoadRecordTest, creatureStatsShouldNotChange)
        {
            CreatureStats record;
            record.blank();
            record.mLastHitAttemptObject = generateRandomRefId();
            record.mLastHitObject = generateRandomRefId();
            record.mBrutalFleeUntil = 1234.56789;
            CreatureStats result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(record.mLastHitAttemptObject, result.mLastHitAttemptObject);
            EXPECT_EQ(record.mLastHitObject, result.mLastHitObject);
            EXPECT_EQ(record.mBrutalFleeUntil, result.mBrutalFleeUntil);
        }

        TEST_P(Esm3SaveLoadRecordTest, creatureStatsWithoutRetreatShouldClearDeadline)
        {
            CreatureStats record;
            record.blank();
            CreatureStats result;
            result.mBrutalFleeUntil = 1234.56789;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(result.mBrutalFleeUntil, 0.0);
        }

        TEST_F(Esm3SaveLoadRecordTest, creatureStatsBlankShouldClearRetreat)
        {
            CreatureStats record;
            record.mBrutalFleeUntil = 1234.56789;
            record.blank();
            EXPECT_EQ(record.mBrutalFleeUntil, 0.0);
        }

        TEST_P(Esm3SaveLoadRecordTest, containerShouldNotChange)
        {
            Container record;
            record.blank();
            record.mId = generateRandomRefId();
            record.mInventory.mList.push_back(ESM::ContItem{ .mCount = 42, .mItem = generateRandomRefId(32) });
            record.mInventory.mList.push_back(ESM::ContItem{ .mCount = 13, .mItem = generateRandomRefId(32) });
            Container result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mInventory.mList, record.mInventory.mList);
        }

        TEST_P(Esm3SaveLoadRecordTest, regionShouldNotChange)
        {
            Region record;
            record.blank();
            record.mId = generateRandomRefId();
            record.mSoundList.push_back(ESM::Region::SoundRef{ .mSound = generateRandomRefId(32), .mChance = 42 });
            record.mSoundList.push_back(ESM::Region::SoundRef{ .mSound = generateRandomRefId(32), .mChance = 13 });
            Region result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mSoundList, record.mSoundList);
        }

        TEST_P(Esm3SaveLoadRecordTest, scriptShouldNotChange)
        {
            Script record;
            record.blank();
            record.mId = generateRandomRefId(32);
            record.mNumShorts = 3;
            record.mNumFloats = 4;
            record.mNumLongs = 5;
            generateStrings(
                std::back_inserter(record.mVarNames), record.mNumShorts + record.mNumFloats + record.mNumLongs);
            generateBytes(std::back_inserter(record.mScriptData), 13);
            record.mScriptText = generateRandomString(17);

            Script result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mNumShorts, record.mNumShorts);
            EXPECT_EQ(result.mNumFloats, record.mNumFloats);
            EXPECT_EQ(result.mNumShorts, record.mNumShorts);
            EXPECT_EQ(result.mVarNames, record.mVarNames);
            EXPECT_EQ(result.mScriptData, record.mScriptData);
            EXPECT_EQ(result.mScriptText, record.mScriptText);
        }

        TEST_P(Esm3SaveLoadRecordTest, quickKeysShouldNotChange)
        {
            const QuickKeys record {
                .mKeys = {
                    {
                        .mType = QuickKeys::Type::Magic,
                        .mId = generateRandomRefId(32),
                    },
                    {
                        .mType = QuickKeys::Type::MagicItem,
                        .mId = generateRandomRefId(32),
                    },
                },
            };
            QuickKeys result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(result.mKeys, record.mKeys);
        }

        TEST_P(Esm3SaveLoadRecordTest, dialogueShouldNotChange)
        {
            Dialogue record;
            record.blank();
            record.mStringId = generateRandomString(32);
            record.mId = ESM::RefId::stringRefId(record.mStringId);
            Dialogue result;
            saveAndLoadRecord(record, GetParam(), result);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mStringId, record.mStringId);
        }

        TEST_P(Esm3SaveLoadRecordTest, aiSequenceAiWanderShouldNotChange)
        {
            AiSequence::AiWander record;
            record.mData.mDistance = 1;
            record.mData.mDuration = 2;
            record.mData.mTimeOfDay = 3;
            constexpr std::uint8_t idle[8] = { 4, 5, 6, 7, 8, 9, 10, 11 };
            static_assert(std::size(idle) == std::size(record.mData.mIdle));
            std::copy(std::begin(idle), std::end(idle), record.mData.mIdle);
            record.mData.mShouldRepeat = 12;
            record.mDurationData.mRemainingDuration = 13;
            record.mStoredInitialActorPosition = true;
            constexpr float initialActorPosition[3] = { 15, 16, 17 };
            static_assert(std::size(initialActorPosition) == std::size(record.mInitialActorPosition.mValues));
            std::copy(
                std::begin(initialActorPosition), std::end(initialActorPosition), record.mInitialActorPosition.mValues);

            AiSequence::AiWander result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mDistance, record.mData.mDistance);
            EXPECT_EQ(result.mData.mDuration, record.mData.mDuration);
            EXPECT_EQ(result.mData.mTimeOfDay, record.mData.mTimeOfDay);
            EXPECT_THAT(result.mData.mIdle, ElementsAreArray(record.mData.mIdle));
            EXPECT_EQ(result.mData.mShouldRepeat, record.mData.mShouldRepeat);
            EXPECT_EQ(result.mDurationData.mRemainingDuration, record.mDurationData.mRemainingDuration);
            EXPECT_EQ(result.mStoredInitialActorPosition, record.mStoredInitialActorPosition);
            EXPECT_THAT(result.mInitialActorPosition.mValues, ElementsAreArray(record.mInitialActorPosition.mValues));
        }

        TEST_P(Esm3SaveLoadRecordTest, aiSequenceAiTravelShouldNotChange)
        {
            AiSequence::AiTravel record;
            record.mData.mX = 1;
            record.mData.mY = 2;
            record.mData.mZ = 3;
            record.mHidden = true;
            record.mRepeat = true;

            AiSequence::AiTravel result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mX, record.mData.mX);
            EXPECT_EQ(result.mData.mY, record.mData.mY);
            EXPECT_EQ(result.mData.mZ, record.mData.mZ);
            EXPECT_EQ(result.mHidden, record.mHidden);
            EXPECT_EQ(result.mRepeat, record.mRepeat);
        }

        TEST_P(Esm3SaveLoadRecordTest, aiSequenceAiEscortShouldNotChange)
        {
            AiSequence::AiEscort record;
            record.mData.mX = 1;
            record.mData.mY = 2;
            record.mData.mZ = 3;
            record.mData.mDuration = 4;
            record.mTargetActor = RefNum{ .mIndex = 5, .mContentFile = -1 };
            record.mTargetId = generateRandomRefId(32);
            record.mCellId = generateRandomString(257);
            record.mRemainingDuration = 6;
            record.mRepeat = true;

            AiSequence::AiEscort result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mX, record.mData.mX);
            EXPECT_EQ(result.mData.mY, record.mData.mY);
            EXPECT_EQ(result.mData.mZ, record.mData.mZ);
            if (GetParam() <= MaxOldAiPackageFormatVersion)
                EXPECT_EQ(result.mData.mDuration, record.mRemainingDuration);
            else
                EXPECT_EQ(result.mData.mDuration, record.mData.mDuration);
            if (GetParam() > MaxActorIdSaveGameFormatVersion)
            {
                EXPECT_EQ(result.mTargetActor, record.mTargetActor);
            }
            EXPECT_EQ(result.mTargetId, record.mTargetId);
            EXPECT_EQ(result.mCellId, record.mCellId);
            EXPECT_EQ(result.mRemainingDuration, record.mRemainingDuration);
            EXPECT_EQ(result.mRepeat, record.mRepeat);
        }

        TEST_P(Esm3SaveLoadRecordTest, aiDataShouldNotChange)
        {
            AIData record = {
                .mHello = 1,
                .mFight = 2,
                .mFlee = 3,
                .mAlarm = 4,
                .mServices = 5,
            };

            AIData result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mHello, record.mHello);
            EXPECT_EQ(result.mFight, record.mFight);
            EXPECT_EQ(result.mFlee, record.mFlee);
            EXPECT_EQ(result.mAlarm, record.mAlarm);
            EXPECT_EQ(result.mServices, record.mServices);
        }

        TEST_P(Esm3SaveLoadRecordTest, enamShouldNotChange)
        {
            EffectList record;
            record.mList.emplace_back(IndexedENAMstruct{ {
                                                             .mEffectID = ESM::MagicEffect::SwiftSwim,
                                                             .mSkill = ESM::Skill::MediumArmor,
                                                             .mAttribute = ESM::Attribute::Agility,
                                                             .mRange = 4,
                                                             .mArea = 5,
                                                             .mDuration = 6,
                                                             .mMagnMin = 7,
                                                             .mMagnMax = 8,
                                                         },
                0 });

            EffectList result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mList.size(), record.mList.size());
            EXPECT_EQ(result.mList[0].mData.mEffectID, record.mList[0].mData.mEffectID);
            EXPECT_EQ(result.mList[0].mData.mSkill, record.mList[0].mData.mSkill);
            EXPECT_EQ(result.mList[0].mData.mAttribute, record.mList[0].mData.mAttribute);
            EXPECT_EQ(result.mList[0].mData.mRange, record.mList[0].mData.mRange);
            EXPECT_EQ(result.mList[0].mData.mArea, record.mList[0].mData.mArea);
            EXPECT_EQ(result.mList[0].mData.mDuration, record.mList[0].mData.mDuration);
            EXPECT_EQ(result.mList[0].mData.mMagnMin, record.mList[0].mData.mMagnMin);
            EXPECT_EQ(result.mList[0].mData.mMagnMax, record.mList[0].mData.mMagnMax);
        }

        TEST_P(Esm3SaveLoadRecordTest, weaponShouldNotChange)
        {
            Weapon record = {
                .mData = {
                    .mWeight = 0,
                    .mValue = 1,
                    .mType = WeaponType::LongBladeTwoHand,
                    .mHealth = 3,
                    .mSpeed = 4,
                    .mReach = 5,
                    .mEnchant = 6,
                    .mChop = { 7, 8 },
                    .mSlash = { 9, 10 },
                    .mThrust = { 11, 12 },
                    .mFlags = 13,
                },
                .mRecordFlags = 0,
                .mId = generateRandomRefId(32),
                .mEnchant = generateRandomRefId(32),
                .mScript = generateRandomRefId(32),
                .mName = generateRandomString(32),
                .mModel = makePath(generateRandomString(32)),
                .mIcon = makePath(generateRandomString(32)),
            };

            Weapon result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mWeight, record.mData.mWeight);
            EXPECT_EQ(result.mData.mValue, record.mData.mValue);
            EXPECT_EQ(result.mData.mType, record.mData.mType);
            EXPECT_EQ(result.mData.mHealth, record.mData.mHealth);
            EXPECT_EQ(result.mData.mSpeed, record.mData.mSpeed);
            EXPECT_EQ(result.mData.mReach, record.mData.mReach);
            EXPECT_EQ(result.mData.mEnchant, record.mData.mEnchant);
            EXPECT_EQ(result.mData.mChop, record.mData.mChop);
            EXPECT_EQ(result.mData.mSlash, record.mData.mSlash);
            EXPECT_EQ(result.mData.mThrust, record.mData.mThrust);
            EXPECT_EQ(result.mData.mFlags, record.mData.mFlags);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mEnchant, record.mEnchant);
            EXPECT_EQ(result.mScript, record.mScript);
            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mModel, record.mModel);
            EXPECT_EQ(result.mIcon, record.mIcon);
        }

        TEST_P(Esm3SaveLoadRecordTest, infoShouldNotChange)
        {
            DialInfo record = {
                .mData = {
                    .mType = ESM::Dialogue::Topic,
                    .mDisposition = 1,
                    .mRank = 2,
                    .mGender = ESM::DialInfo::NA,
                    .mPCrank = 3,
                },
                .mSelects = {
                    ESM::DialogueCondition{
                        .mVariable = {},
                        .mValue = 42,
                        .mIndex = 0,
                        .mFunction = ESM::DialogueCondition::Function_Level,
                        .mComparison = ESM::DialogueCondition::Comp_Eq
                    },
                    ESM::DialogueCondition{
                        .mVariable = generateRandomString(32),
                        .mValue = 0,
                        .mIndex = 1,
                        .mFunction = ESM::DialogueCondition::Function_NotLocal,
                        .mComparison = ESM::DialogueCondition::Comp_Eq
                    },
                },
                .mId = generateRandomRefId(32),
                .mPrev = generateRandomRefId(32),
                .mNext = generateRandomRefId(32),
                .mActor = generateRandomRefId(32),
                .mRace = generateRandomRefId(32),
                .mClass = generateRandomRefId(32),
                .mFaction = generateRandomRefId(32),
                .mPcFaction = generateRandomRefId(32),
                .mCell = generateRandomRefId(32),
                .mSound = generateRandomString(32),
                .mResponse = generateRandomString(32),
                .mResultScript = generateRandomString(32),
                .mFactionLess = false,
                .mQuestStatus = ESM::DialInfo::QS_None,
            };

            DialInfo result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mType, record.mData.mType);
            EXPECT_EQ(result.mData.mDisposition, record.mData.mDisposition);
            EXPECT_EQ(result.mData.mRank, record.mData.mRank);
            EXPECT_EQ(result.mData.mGender, record.mData.mGender);
            EXPECT_EQ(result.mData.mPCrank, record.mData.mPCrank);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mPrev, record.mPrev);
            EXPECT_EQ(result.mNext, record.mNext);
            EXPECT_EQ(result.mActor, record.mActor);
            EXPECT_EQ(result.mRace, record.mRace);
            EXPECT_EQ(result.mClass, record.mClass);
            EXPECT_EQ(result.mFaction, record.mFaction);
            EXPECT_EQ(result.mPcFaction, record.mPcFaction);
            EXPECT_EQ(result.mCell, record.mCell);
            EXPECT_EQ(result.mSound, record.mSound);
            EXPECT_EQ(result.mResponse, record.mResponse);
            EXPECT_EQ(result.mResultScript, record.mResultScript);
            EXPECT_EQ(result.mFactionLess, record.mFactionLess);
            EXPECT_EQ(result.mQuestStatus, record.mQuestStatus);
            EXPECT_EQ(result.mSelects.size(), record.mSelects.size());
            for (size_t i = 0; i < result.mSelects.size(); ++i)
            {
                const auto& resultS = result.mSelects[i];
                const auto& recordS = record.mSelects[i];
                EXPECT_EQ(resultS.mVariable, recordS.mVariable);
                EXPECT_EQ(resultS.mValue, recordS.mValue);
                EXPECT_EQ(resultS.mIndex, recordS.mIndex);
                EXPECT_EQ(resultS.mFunction, recordS.mFunction);
                EXPECT_EQ(resultS.mComparison, recordS.mComparison);
            }
        }

        TEST_P(Esm3SaveLoadRecordTest, landShouldNotChange)
        {
            LandRecordData data;
            std::iota(data.mHeights.begin(), data.mHeights.end(), 1.0f);
            std::for_each(data.mHeights.begin(), data.mHeights.end(), [](float& v) { v *= Land::sHeightScale; });
            data.mMinHeight = *std::min_element(data.mHeights.begin(), data.mHeights.end());
            data.mMaxHeight = *std::max_element(data.mHeights.begin(), data.mHeights.end());
            std::iota(data.mNormals.begin(), data.mNormals.end(), 2);
            std::iota(data.mTextures.begin(), data.mTextures.end(), 3);
            std::iota(data.mColours.begin(), data.mColours.end(), 4);
            data.mDataLoaded = Land::DATA_VNML | Land::DATA_VHGT | Land::DATA_VCLR | Land::DATA_VTEX;

            Land record;
            record.mFlags = Land::Flag_HeightsNormals | Land::Flag_Colors | Land::Flag_Textures;
            record.mX = 2;
            record.mY = 3;
            record.mDataTypes = Land::DATA_VNML | Land::DATA_VHGT | Land::DATA_WNAM | Land::DATA_VCLR | Land::DATA_VTEX;
            generateWnam(data.mHeights, record.mWnam);
            record.mLandData = std::make_unique<LandRecordData>(data);

            Land result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mFlags, record.mFlags);
            EXPECT_EQ(result.mX, record.mX);
            EXPECT_EQ(result.mY, record.mY);
            EXPECT_EQ(result.mDataTypes, record.mDataTypes);
            EXPECT_EQ(result.mWnam, record.mWnam);
            EXPECT_EQ(result.mLandData->mHeights, record.mLandData->mHeights);
            EXPECT_EQ(result.mLandData->mMinHeight, record.mLandData->mMinHeight);
            EXPECT_EQ(result.mLandData->mMaxHeight, record.mLandData->mMaxHeight);
            EXPECT_EQ(result.mLandData->mNormals, record.mLandData->mNormals);
            EXPECT_EQ(result.mLandData->mTextures, record.mLandData->mTextures);
            EXPECT_EQ(result.mLandData->mColours, record.mLandData->mColours);
            EXPECT_EQ(result.mLandData->mDataLoaded, record.mLandData->mDataLoaded);
        }

        TEST_P(Esm3SaveLoadRecordTest, bookShouldNotChange)
        {
            Book record = {
                .mData = {
                    .mSkillId = Skill::Alchemy,
                    .mWeight = 1,
                    .mValue = 2,
                    .mIsScroll = true,
                    .mEnchant = 3,
                },
                .mName = generateRandomString(32),
                .mModel = makePath(generateRandomString(32)),
                .mIcon = makePath(generateRandomString(32)),
                .mText = generateRandomString(100),
                .mRecordFlags = 0,
                .mId = generateRandomRefId(32),
                .mScript = generateRandomRefId(32),
                .mEnchant = generateRandomRefId(32),
            };

            Book result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mSkillId, record.mData.mSkillId);
            EXPECT_EQ(result.mData.mWeight, record.mData.mWeight);
            EXPECT_EQ(result.mData.mValue, record.mData.mValue);
            EXPECT_EQ(result.mData.mIsScroll, record.mData.mIsScroll);
            EXPECT_EQ(result.mData.mEnchant, record.mData.mEnchant);
            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mModel, record.mModel);
            EXPECT_EQ(result.mIcon, record.mIcon);
            EXPECT_EQ(result.mText, record.mText);
            EXPECT_EQ(result.mRecordFlags, record.mRecordFlags);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mScript, record.mScript);
            EXPECT_EQ(result.mEnchant, record.mEnchant);
        }

        TEST_P(Esm3SaveLoadRecordTest, classShouldNotChange)
        {
            Class record = {
                .mRecordFlags = 0,
                .mName = generateRandomString(32),
                .mDescription = generateRandomString(100),
                .mId = generateRandomRefId(32),
                .mData = {
                    .mAttribute = { Attribute::Agility, Attribute::Luck },
                    .mSpecialization = Class::Magic,
                    .mMinorSkills = { Skill::Acrobatics, Skill::Athletics, Skill::Alchemy, Skill::Armorer, Skill::Alteration },
                    .mMajorSkills = { Skill::Axe, Skill::Block, Skill::BluntWeapon, Skill::Conjuration, Skill::Destruction },
                    .mIsPlayable = true,
                    .mServices = NPC::Services::AllItems,
                },
            };

            Class result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mDescription, record.mDescription);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mData.mAttribute, record.mData.mAttribute);
            EXPECT_EQ(result.mData.mSpecialization, record.mData.mSpecialization);
            EXPECT_EQ(result.mData.mMinorSkills, record.mData.mMinorSkills);
            EXPECT_EQ(result.mData.mMajorSkills, record.mData.mMajorSkills);
            EXPECT_EQ(result.mData.mIsPlayable, record.mData.mIsPlayable);
            EXPECT_EQ(result.mData.mServices, record.mData.mServices);
        }

        TEST_P(Esm3SaveLoadRecordTest, creatureShouldNotChange)
        {
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic push");
            _Pragma("GCC diagnostic ignored \"-Wmaybe-uninitialized\"");
#endif
            Creature record = {
                .mData = {
                    .mAttributes = {
                        { Attribute::Agility, 1 },
                        { Attribute::Endurance, 2 },
                        { Attribute::Intelligence, 3 },
                        { Attribute::Luck, 4 },
                        { Attribute::Personality, 5 },
                        { Attribute::Speed, 6 },
                        { Attribute::Strength, 7 },
                        { Attribute::Willpower, 8 }
                    },
                    .mType = Creature::Daedra,
                    .mLevel = 1,
                    .mHealth = 2,
                    .mMana = 3,
                    .mFatigue = 4,
                    .mSoul = 5,
                    .mCombat = 6,
                    .mMagic = 7,
                    .mStealth = 8,
                    .mAttack = { 9, 10, 11, 12, 13, 14 },
                    .mGold = 15,
                },
                .mBloodType = 16,
                .mFlags = Creature::Base | Creature::Walks,
                .mScale = 1,
                .mRecordFlags = 0,
                .mId = generateRandomRefId(32),
                .mScript = generateRandomRefId(32),
                .mName = generateRandomString(32),
                .mModel = makePath(generateRandomString(32)),
                .mOriginal = generateRandomRefId(32),
                .mInventory{},
                .mSpells{},
                .mAiData = {
                    .mHello = 17,
                    .mFight = 18,
                    .mFlee = 19,
                    .mAlarm = 20,
                    .mServices = NPC::Services::MagicItems,
                },
                .mAiPackage{},
                .mTransport{},
            };
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic pop");
#endif

            Creature result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mData.mAttributes, record.mData.mAttributes);
            EXPECT_EQ(result.mData.mType, record.mData.mType);
            EXPECT_EQ(result.mData.mLevel, record.mData.mLevel);
            EXPECT_EQ(result.mData.mHealth, record.mData.mHealth);
            EXPECT_EQ(result.mData.mMana, record.mData.mMana);
            EXPECT_EQ(result.mData.mFatigue, record.mData.mFatigue);
            EXPECT_EQ(result.mData.mSoul, record.mData.mSoul);
            EXPECT_EQ(result.mData.mCombat, record.mData.mCombat);
            EXPECT_EQ(result.mData.mMagic, record.mData.mMagic);
            EXPECT_EQ(result.mData.mStealth, record.mData.mStealth);
            for (size_t i = 0; i < std::size(result.mData.mAttack); ++i)
                EXPECT_EQ(result.mData.mAttack[i], record.mData.mAttack[i]);
            EXPECT_EQ(result.mData.mGold, record.mData.mGold);
            EXPECT_EQ(result.mBloodType, record.mBloodType);
            EXPECT_EQ(result.mFlags, record.mFlags);
            EXPECT_EQ(result.mScale, record.mScale);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mScript, record.mScript);
            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mModel, record.mModel);
            EXPECT_EQ(result.mOriginal, record.mOriginal);
            EXPECT_EQ(result.mAiData.mHello, record.mAiData.mHello);
            EXPECT_EQ(result.mAiData.mFight, record.mAiData.mFight);
            EXPECT_EQ(result.mAiData.mFlee, record.mAiData.mFlee);
            EXPECT_EQ(result.mAiData.mAlarm, record.mAiData.mAlarm);
            EXPECT_EQ(result.mAiData.mServices, record.mAiData.mServices);
        }

        TEST_P(Esm3SaveLoadRecordTest, factionShouldNotChange)
        {
            RankData rankData = {
                .mAttribute1 = 1,
                .mAttribute2 = 2,
                .mPrimarySkill = 3,
                .mFavouredSkill = 4,
                .mFactReputation = 5,
            };
            Faction record = {
                .mRecordFlags = 0,
                .mName = generateRandomString(32),
                .mId = generateRandomRefId(32),
                .mData = {
                    .mAttribute = { Attribute::Willpower, Attribute::Endurance },
                    .mRankData = {
                        rankData, rankData, rankData, rankData, rankData, rankData, rankData, rankData, rankData, rankData
                    },
                    .mSkills = { Skill::Acrobatics, Skill::Athletics, Skill::Alchemy, {}, {}, {}, {} },
                    .mFlags = Faction::Flags::Hidden,
                },
                .mReactions{},
                .mRanks = { generateRandomString(32), {}, {}, {}, {}, {}, {}, {}, {}, {} },
            };

            Faction result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mData.mAttribute, record.mData.mAttribute);
            for (size_t i = 0; i < result.mData.mRankData.size(); ++i)
            {
                EXPECT_EQ(result.mData.mRankData[i].mAttribute1, record.mData.mRankData[i].mAttribute1);
                EXPECT_EQ(result.mData.mRankData[i].mAttribute2, record.mData.mRankData[i].mAttribute2);
                EXPECT_EQ(result.mData.mRankData[i].mPrimarySkill, record.mData.mRankData[i].mPrimarySkill);
                EXPECT_EQ(result.mData.mRankData[i].mFavouredSkill, record.mData.mRankData[i].mFavouredSkill);
                EXPECT_EQ(result.mData.mRankData[i].mFactReputation, record.mData.mRankData[i].mFactReputation);
            }
            EXPECT_EQ(result.mData.mSkills, record.mData.mSkills);
            EXPECT_EQ(result.mData.mFlags, record.mData.mFlags);
            EXPECT_EQ(result.mRanks, record.mRanks);
        }

        TEST_P(Esm3SaveLoadRecordTest, npcShouldNotChange)
        {
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic push");
            _Pragma("GCC diagnostic ignored \"-Wmaybe-uninitialized\"");
#endif
            NPC record = {
                .mNpdtType = NPC::NPC_DEFAULT,
                .mNpdt = {
                    .mAttributes = {
                        { Attribute::Agility, 1 },
                        { Attribute::Endurance, 2 },
                        { Attribute::Intelligence, 3 },
                        { Attribute::Luck, 4 },
                        { Attribute::Personality, 5 },
                        { Attribute::Speed, 6 },
                        { Attribute::Strength, 7 },
                        { Attribute::Willpower, 8 }
                    },
                    .mSkills = {
                        { Skill::Acrobatics, 125 }
                    },
                    .mLevel = 1,
                    .mHealth = 2,
                    .mMana = 3,
                    .mFatigue = 4,
                    .mDisposition = 5,
                    .mReputation = 6,
                    .mRank = 7,
                    .mGold = 8,
                },
                .mBloodType = 16,
                .mFlags = NPC::Base,
                .mInventory{},
                .mSpells{},
                .mAiData = {
                    .mHello = 17,
                    .mFight = 18,
                    .mFlee = 19,
                    .mAlarm = 20,
                    .mServices = NPC::Services::MagicItems,
                },
                .mTransport{},
                .mAiPackage{},
                .mRecordFlags = 0,
                .mId = generateRandomRefId(32),
                .mRace = generateRandomRefId(32),
                .mClass = generateRandomRefId(32),
                .mFaction = generateRandomRefId(32),
                .mScript = generateRandomRefId(32),
                .mName = generateRandomString(32),
                .mModel = makePath(generateRandomString(32)),
                .mHair = generateRandomRefId(32),
                .mHead = generateRandomRefId(32),
            };
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic pop");
#endif

            NPC result;
            saveAndLoadRecord(record, GetParam(), result);

            EXPECT_EQ(result.mNpdt.mAttributes, record.mNpdt.mAttributes);
            for (const auto& [skill, value] : record.mNpdt.mSkills)
                EXPECT_EQ(result.mNpdt.getSkill(skill), value);
            EXPECT_EQ(result.mNpdt.mLevel, record.mNpdt.mLevel);
            EXPECT_EQ(result.mNpdt.mHealth, record.mNpdt.mHealth);
            EXPECT_EQ(result.mNpdt.mMana, record.mNpdt.mMana);
            EXPECT_EQ(result.mNpdt.mFatigue, record.mNpdt.mFatigue);
            EXPECT_EQ(result.mNpdt.mDisposition, record.mNpdt.mDisposition);
            EXPECT_EQ(result.mNpdt.mReputation, record.mNpdt.mReputation);
            EXPECT_EQ(result.mNpdt.mRank, record.mNpdt.mRank);
            EXPECT_EQ(result.mNpdt.mGold, record.mNpdt.mGold);
            EXPECT_EQ(result.mBloodType, record.mBloodType);
            EXPECT_EQ(result.mFlags, record.mFlags);
            EXPECT_EQ(result.mAiData.mHello, record.mAiData.mHello);
            EXPECT_EQ(result.mAiData.mFight, record.mAiData.mFight);
            EXPECT_EQ(result.mAiData.mFlee, record.mAiData.mFlee);
            EXPECT_EQ(result.mAiData.mAlarm, record.mAiData.mAlarm);
            EXPECT_EQ(result.mAiData.mServices, record.mAiData.mServices);
            EXPECT_EQ(result.mId, record.mId);
            EXPECT_EQ(result.mRace, record.mRace);
            EXPECT_EQ(result.mClass, record.mClass);
            EXPECT_EQ(result.mFaction, record.mFaction);
            EXPECT_EQ(result.mScript, record.mScript);
            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mModel, record.mModel);
            EXPECT_EQ(result.mHair, record.mHair);
            EXPECT_EQ(result.mHead, record.mHead);
        }

        TEST_P(Esm3SaveLoadRecordTest, raceShouldNotChange)
        {
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic push");
            _Pragma("GCC diagnostic ignored \"-Wmaybe-uninitialized\"");
#endif
            Race record = {
                .mData = {
                    .mBonus = { { { .mSkill = Skill::Athletics, .mBonus = 10 }, {}, {}, {}, {}, {}, {} } },
                    .mAttributeValues = { { Attribute::Endurance, { .mMale = 1, .mFemale = 2 } } },
                    .mMaleHeight = 1.f,
                    .mFemaleHeight = 1.1f,
                    .mMaleWeight = 1.2f,
                    .mFemaleWeight = 1.3f,
                    .mFlags = Race::Flags::Playable,
                },
                .mRecordFlags = 0,
                .mName = generateRandomString(32),
                .mDescription = generateRandomString(100),
                .mId = generateRandomRefId(32),
                .mPowers{},
            };
#if !defined(__clang__) && defined(__GNUC__) && __GNUC__ <= 14
            _Pragma("GCC diagnostic pop");
#endif

            Race result;
            saveAndLoadRecord(record, GetParam(), result);

            for (size_t i = 0; i < result.mData.mBonus.size(); ++i)
            {
                EXPECT_EQ(result.mData.mBonus[i].mSkill, record.mData.mBonus[i].mSkill);
                EXPECT_EQ(result.mData.mBonus[i].mBonus, record.mData.mBonus[i].mBonus);
            }
            for (const auto& [attribute, value] : record.mData.mAttributeValues)
            {
                EXPECT_EQ(result.mData.getAttribute(attribute, true), value.mMale);
                EXPECT_EQ(result.mData.getAttribute(attribute, false), value.mFemale);
            }
            EXPECT_EQ(result.mData.mMaleHeight, record.mData.mMaleHeight);
            EXPECT_EQ(result.mData.mFemaleHeight, record.mData.mFemaleHeight);
            EXPECT_EQ(result.mData.mMaleWeight, record.mData.mMaleWeight);
            EXPECT_EQ(result.mData.mFemaleWeight, record.mData.mFemaleWeight);
            EXPECT_EQ(result.mData.mFlags, record.mData.mFlags);
            EXPECT_EQ(result.mName, record.mName);
            EXPECT_EQ(result.mDescription, record.mDescription);
            EXPECT_EQ(result.mId, record.mId);
        }

        TEST(Esm3SaveLoadBrutalHardeningTest, shieldProjectilesApplyContentFileMapping)
        {
            AnimationState input;
            const std::array<float, 16> identity{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
            input.mShieldProjectiles.push_back({ FormId{ 101u, 1 }, identity });
            input.mShieldProjectiles.push_back({ FormId{ 202u, 2 }, identity });
            input.mShieldProjectiles.push_back({ FormId{ 303u, -1 }, identity });

            ESMWriter writer;
            auto stream = std::make_unique<std::stringstream>();
            writer.setFormatVersion(CurrentSaveGameFormatVersion);
            writer.save(*stream);
            writer.startRecord(fakeRecordId);
            input.save(writer);
            writer.endRecord(fakeRecordId);

            std::map<int, int> mapping{ { 1, 4 } }; // Plugin 1 remapped to 4, plugin 2 removed.
            ESMReader reader;
            reader.open(std::move(stream), "shield-projectiles-test");
            reader.setContentFileMapping(&mapping);
            ASSERT_TRUE(reader.hasMoreRecs());
            ASSERT_EQ(reader.getRecName(), fakeRecordId);
            reader.getRecHeader();

            AnimationState output;
            output.load(reader);
            ASSERT_EQ(output.mShieldProjectiles.size(), 2u);
            EXPECT_EQ(output.mShieldProjectiles[0].mReference, (FormId{ 101u, 4 }));
            EXPECT_EQ(output.mShieldProjectiles[1].mReference, (FormId{ 303u, -1 }));
        }

        TEST(Esm3SaveLoadBrutalHardeningTest, visualScriptSkipsNestedWallPinTableAndRecoversOnlyRagdollPose)
        {
            const auto appendU32 = [](std::string& out, std::uint32_t value) {
                out.append(reinterpret_cast<const char*>(&value), sizeof(value));
            };
            const auto appendShortStr = [](std::string& out, std::string_view s) {
                ASSERT_LT(s.size(), 32u);
                out.push_back(static_cast<char>(0x20u | s.size()));
                out.append(s);
            };
            const auto appendLongStr = [&](std::string& out, std::string_view s) {
                out.push_back(char(0x01));
                appendU32(out, static_cast<std::uint32_t>(s.size()));
                out.append(s);
            };

            std::string visual;
            visual.push_back(char(0x00)); // Lua serialization format v0
            visual.push_back(char(0x03)); // TABLE_START
            // Nested wallPin table BEFORE ragdollPose, containing long string, custom compact/full userdata, vec3, nested table.
            appendShortStr(visual, "wallPin");
            visual.push_back(char(0x03)); // TABLE_START
            appendShortStr(visual, "data");
            appendLongStr(visual, "WPN1" + std::string(36, 'w'));
            appendShortStr(visual, "weapon");
            // CUSTOM_COMPACT_FLAG (0x80) | (dataSize=8 << 3) | (typeNameSize=6 - 1)
            visual.push_back(static_cast<char>(0x80u | (8u << 3u) | 5u));
            visual.append("RefNum");
            visual.append(8, '\x11');
            appendShortStr(visual, "surface");
            // CUSTOM_FULL_FLAG (0x40) | (typeNameSize=10 - 1) + 4-byte dataSize
            visual.push_back(static_cast<char>(0x40u | 9u));
            appendU32(visual, 4u);
            visual.append("CustomType");
            visual.append(4, '\x22');
            appendShortStr(visual, "dir");
            visual.push_back(char(0x11)); // VEC3 (24 bytes)
            visual.append(24, '\x33');
            appendShortStr(visual, "nested");
            visual.push_back(char(0x03)); // inner TABLE_START
            appendShortStr(visual, "ok");
            visual.push_back(char(0x02)); // BOOLEAN
            visual.push_back(char(0x01));
            appendShortStr(visual, "n");
            visual.push_back(char(0x00)); // NUMBER (8 bytes)
            visual.append(8, '\x44');
            visual.push_back(char(0x04)); // inner TABLE_END
            visual.push_back(char(0x04)); // wallPin TABLE_END

            appendShortStr(visual, "ragdollPose");
            appendLongStr(visual, "RGB3" + std::string(40, 'p'));
            visual.push_back(char(0x04)); // root TABLE_END

            ESMWriter writer;
            std::ostringstream stream;
            writer.setFormatVersion(CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(stream);
            const auto record = [&](NAME type, const auto& body) {
                writer.startRecord(type);
                body();
                writer.endRecord(type);
            };
            record("SAVE", [&] { writer.writeHNString("PLNA", "Player"); });
            record("LUAM", [&] {
                writer.writeHNString("LUAP", "scripts/brutal_morrowind/ragdoll_local.lua");
                writer.writeHNString("LUAP", "scripts/quest.lua");
            });
            record("CSTA", [&] {
                writer.writeHNString("OBJE", "pinned corpse");
                writer.writeHNT("LUAS", 0);
                writer.writeHNString("LUAD", visual);
                writer.writeHNT("LUAS", 1);
                writer.writeHNString("LUAD", "quest progress");
                writer.writeHNString("OBJE", "next actor");
            });
            record("PLAY", [&] { writer.writeHNString("NAME", "player"); });
            record("GLOB", [&] { writer.writeHNString("NAME", "CharGenState"); });
            record("WTHR", [&] { writer.writeHNT("TIME", 7); });
            record("KEYS", [&] { writer.writeHNT("TYPE", 0); });
            writer.close();

            std::string sealed = stream.str();
            SaveRecovery::seal(sealed);

            // Clean round-trip reports zero discards and keeps both wallPin and ragdollPose.
            {
                std::string clean = sealed;
                SaveRecovery::Report report;
                SaveRecovery::prepare(clean);
                EXPECT_EQ(report.mDiscarded, 0u);
                EXPECT_NE(clean.find("WPN1"), std::string::npos);
                EXPECT_NE(clean.find("RGB3"), std::string::npos);
            }

            // Flip a bit inside ragdollPose: only ragdollPose is cleared, wallPin survives, and re-seal/prepare is clean.
            {
                std::string damaged = sealed;
                const auto at = damaged.find("RGB3");
                ASSERT_NE(at, std::string::npos);
                damaged[at + 6] ^= 1;

                SaveRecovery::Report report;
                SaveRecovery::prepare(damaged);
                EXPECT_EQ(report.mDiscarded, 1u);
                EXPECT_EQ(damaged.find("RGB3"), std::string::npos);
                EXPECT_EQ(damaged.find("pppppppp"), std::string::npos);
                EXPECT_NE(damaged.find("wallPin"), std::string::npos);
                EXPECT_NE(damaged.find("WPN1"), std::string::npos);
                EXPECT_NE(damaged.find("quest progress"), std::string::npos);
                EXPECT_NE(damaged.find("next actor"), std::string::npos);

                SaveRecovery::seal(damaged);
                SaveRecovery::Report secondReport;
                SaveRecovery::prepare(damaged);
                EXPECT_EQ(secondReport.mDiscarded, 0u);
                EXPECT_NE(damaged.find("WPN1"), std::string::npos);
            }

            // Flip a bit inside wallPin (part of the envelope): entire visual LUAD is dropped, quest script survives.
            {
                std::string damagedPin = sealed;
                const auto at = damagedPin.find("WPN1");
                ASSERT_NE(at, std::string::npos);
                damagedPin[at + 5] ^= 1;

                SaveRecovery::Report report;
                SaveRecovery::prepare(damagedPin);
                EXPECT_EQ(report.mDiscarded, 1u);
                EXPECT_EQ(damagedPin.find("WPN1"), std::string::npos);
                EXPECT_EQ(damagedPin.find("RGB3"), std::string::npos);
                EXPECT_NE(damagedPin.find("quest progress"), std::string::npos);
                EXPECT_NE(damagedPin.find("next actor"), std::string::npos);
            }
        }

        TEST(Esm3SaveLoadBrutalHardeningTest, creatureStatsDamagedOptionalFieldsPreserveValidNeighbours)
        {
            // Nonfinite values are omitted on save (reporting save discards) so clean reload reports zero discards.
            {
                CreatureStats input;
                input.blank();
                input.mBrutalFleeUntil = std::numeric_limits<double>::quiet_NaN();
                input.mBrutalFortifyFatigueBonus = std::numeric_limits<float>::infinity();
                input.mBrutalDroppedGear.push_back({ FormId{ 10u, -1 }, 16, std::numeric_limits<double>::quiet_NaN() });
                input.mBrutalDroppedGear.push_back({ FormId{ 20u, -1 }, 17, 42.5 });

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                {
                    SaveRecovery::Report saveReport;
                    input.save(writer);
                    EXPECT_EQ(saveReport.mDiscarded, 3u);
                }
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), "creaturestats-save-sanitize");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                CreatureStats loaded;
                loaded.blank();
                SaveRecovery::Report report;
                loaded.load(reader);
                EXPECT_EQ(report.mDiscarded, 0u);
                EXPECT_EQ(loaded.mBrutalFleeUntil, 0.0);
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 0.f);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 1u);
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mItem, (FormId{ 20u, -1 }));
                EXPECT_DOUBLE_EQ(loaded.mBrutalDroppedGear[0].mDroppedAt, 42.5);
            }

            // Damaged optional subrecords discard only the invalid entries and preserve valid neighbours.
            {
                CreatureStats base;
                base.blank();
                base.mDead = false;

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                base.save(writer);
                writer.writeHNT("BFLE", std::numeric_limits<double>::quiet_NaN());
                writer.writeHNT("BCPS", true);
                writer.writeHNT("BWST", 10.0);
                writer.writeHNT("BWDL", 5.0); // invalid negative duration
                writer.writeHNT("BWPO", false);
                writer.writeHNT("BWHN", std::array<float, 6>{});
                writer.writeHNT("BWMK", static_cast<std::uint8_t>(3));
                writer.writeHNT("BFFB", -5.f);
                writer.writeHNT("BSXE", true);
                writer.writeHNT("BSBM", std::numeric_limits<float>::quiet_NaN());
                writer.writeHNT("BSBT", 0.5f);
                writer.writeHNT("BSBM", 12.f);
                writer.writeHNT("BSBT", 0.5f);
                writer.writeFormId(FormId{ 11u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(-1));
                writer.writeHNT("BDTM", 10.0);
                writer.writeFormId(FormId{ 42u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(16));
                writer.writeHNT("BDTM", 99.0);
                writer.writeHNT("EQIP", int32_t(777));
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), "creaturestats-damaged-neighbours");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                CreatureStats loaded;
                loaded.blank();
                SaveRecovery::Report report;
                loaded.load(reader);
                EXPECT_EQ(report.mDiscarded, 5u);
                EXPECT_EQ(loaded.mBrutalFleeUntil, 0.0);
                EXPECT_TRUE(loaded.mHasSavedCorpsePosition);
                EXPECT_FALSE(loaded.mWristWound.active());
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 0.f);
                EXPECT_TRUE(loaded.mBrutalStaminaExhausted);
                ASSERT_EQ(loaded.mBrutalInstantRestores.size(), 1u);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[0].mMagnitude, 12.f);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[0].mTimeLeft, 0.5f);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 1u);
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mItem, (FormId{ 42u, -1 }));
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mSlot, 16);
                EXPECT_DOUBLE_EQ(loaded.mBrutalDroppedGear[0].mDroppedAt, 99.0);
                int32_t sentinel = 0;
                reader.getHNT(sentinel, "EQIP");
                EXPECT_EQ(sentinel, 777);

                // Second save and reload after recovery reports no errors.
                ESMWriter writer2;
                auto stream2 = std::make_unique<std::stringstream>();
                writer2.setFormatVersion(CurrentSaveGameFormatVersion);
                writer2.save(*stream2);
                writer2.startRecord(fakeRecordId);
                loaded.save(writer2);
                writer2.endRecord(fakeRecordId);

                ESMReader reader2;
                reader2.open(std::move(stream2), "creaturestats-resave");
                ASSERT_EQ(reader2.getRecName(), fakeRecordId);
                reader2.getRecHeader();

                CreatureStats reloaded;
                reloaded.blank();
                SaveRecovery::Report secondReport;
                reloaded.load(reader2);
                EXPECT_EQ(secondReport.mDiscarded, 0u);
                EXPECT_TRUE(reloaded.mBrutalStaminaExhausted);
                ASSERT_EQ(reloaded.mBrutalInstantRestores.size(), 1u);
                EXPECT_FLOAT_EQ(reloaded.mBrutalInstantRestores[0].mMagnitude, 12.f);
                ASSERT_EQ(reloaded.mBrutalDroppedGear.size(), 1u);
                EXPECT_EQ(reloaded.mBrutalDroppedGear[0].mItem, (FormId{ 42u, -1 }));
            }

            // Partial BWST failure (wrong subrecord size on BWDL) must not leave mWristWound half-populated.
            {
                CreatureStats base;
                base.blank();

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                base.save(writer);
                writer.writeHNT("BWST", 10.0);
                writer.writeHNT("BWDL", int32_t(123)); // wrong size for double
                writer.writeHNT("BFFB", 15.f);
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), "creaturestats-partial-bwst");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                CreatureStats loaded;
                loaded.blank();
                SaveRecovery::Report report;
                loaded.load(reader);
                EXPECT_EQ(report.mDiscarded, 1u);
                EXPECT_EQ(loaded.mWristWound.mStart, 0.0);
                EXPECT_FALSE(loaded.mWristWound.active());
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 15.f);
            }

            // Finite out-of-range BDRP slot (>= 19), BFLE flee timer, BFFB bonus, and BDTM timestamp
            // must be discarded individually while preserving valid neighbours and round-tripping cleanly.
            {
                CreatureStats base;
                base.blank();

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                base.save(writer);
                writer.writeHNT("BFLE", 1e200);
                writer.writeHNT("BFFB", 1e20f);
                writer.writeHNT("BSXE", true);
                writer.writeFormId(FormId{ 51u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(19)); // out of range (>= InventoryStore::Slots)
                writer.writeHNT("BDTM", 12.0);
                writer.writeFormId(FormId{ 52u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(999)); // out of range
                writer.writeHNT("BDTM", 12.0);
                writer.writeFormId(FormId{ 53u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(16));
                writer.writeHNT("BDTM", -5.0); // negative timestamp
                writer.writeFormId(FormId{ 54u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(16));
                writer.writeHNT("BDTM", 1e200); // huge timestamp
                writer.writeFormId(FormId{ 55u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(18)); // max valid slot (Slot_Ammunition)
                writer.writeHNT("BDTM", 123.5);
                writer.writeHNT("EQIP", int32_t(888));
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), "creaturestats-upper-bounds");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                CreatureStats loaded;
                loaded.blank();
                SaveRecovery::Report report;
                loaded.load(reader);
                EXPECT_EQ(report.mDiscarded, 6u);
                EXPECT_EQ(loaded.mBrutalFleeUntil, 0.0);
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 0.f);
                EXPECT_TRUE(loaded.mBrutalStaminaExhausted);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 1u);
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mItem, (FormId{ 55u, -1 }));
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mSlot, 18);
                EXPECT_DOUBLE_EQ(loaded.mBrutalDroppedGear[0].mDroppedAt, 123.5);
                int32_t sentinel = 0;
                reader.getHNT(sentinel, "EQIP");
                EXPECT_EQ(sentinel, 888);

                // Second save and reload after recovery reports zero discards.
                ESMWriter writer2;
                auto stream2 = std::make_unique<std::stringstream>();
                writer2.setFormatVersion(CurrentSaveGameFormatVersion);
                writer2.save(*stream2);
                writer2.startRecord(fakeRecordId);
                loaded.save(writer2);
                writer2.endRecord(fakeRecordId);

                ESMReader reader2;
                reader2.open(std::move(stream2), "creaturestats-upper-bounds-resave");
                ASSERT_EQ(reader2.getRecName(), fakeRecordId);
                reader2.getRecHeader();

                CreatureStats reloaded;
                reloaded.blank();
                SaveRecovery::Report secondReport;
                reloaded.load(reader2);
                EXPECT_EQ(secondReport.mDiscarded, 0u);
                EXPECT_TRUE(reloaded.mBrutalStaminaExhausted);
                ASSERT_EQ(reloaded.mBrutalDroppedGear.size(), 1u);
                EXPECT_EQ(reloaded.mBrutalDroppedGear[0].mItem, (FormId{ 55u, -1 }));
                EXPECT_EQ(reloaded.mBrutalDroppedGear[0].mSlot, 18);
                EXPECT_DOUBLE_EQ(reloaded.mBrutalDroppedGear[0].mDroppedAt, 123.5);
            }
        }

        TEST(Esm3SaveLoadBrutalHardeningTest, creatureStatsSharedReadWriteBoundsAndCaps)
        {
            const auto roundTrip = [](const CreatureStats& src, CreatureStats& dst, unsigned& saveDiscards,
                                       unsigned& loadDiscards, const char* tag) {
                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                {
                    SaveRecovery::Report report;
                    src.save(writer);
                    saveDiscards = report.mDiscarded;
                }
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), tag);
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                dst.blank();
                {
                    SaveRecovery::Report report;
                    dst.load(reader);
                    loadDiscards = report.mDiscarded;
                }
            };

            // 1. Default zero / inactive values must never trigger SaveRecovery::discard() on save or load.
            {
                CreatureStats blankStats;
                blankStats.blank();
                CreatureStats loaded;
                unsigned saveDiscards = 99u;
                unsigned loadDiscards = 99u;
                roundTrip(blankStats, loaded, saveDiscards, loadDiscards, "creaturestats-default-zero");
                EXPECT_EQ(saveDiscards, 0u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_FALSE(loaded.mWristWound.active());
                EXPECT_EQ(loaded.mBrutalFleeUntil, 0.0);
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 0.f);
                EXPECT_TRUE(loaded.mBrutalInstantRestores.empty());
                EXPECT_TRUE(loaded.mBrutalDroppedGear.empty());
            }

            // 2. Clean round-trip of valid BWST, BSBM (including <= 1.f boundary), and BDRP.
            {
                CreatureStats input;
                input.blank();
                input.mBrutalFleeUntil = 1234.5;
                input.mBrutalFortifyFatigueBonus = 25.f;
                input.mWristWound.mStart = 100.0;
                input.mWristWound.mDeadline = 106.5;
                input.mWristWound.mPowered = true;
                input.mWristWound.mMask = 2;
                input.mWristWound.mHands = { 1.f, 2.f, 3.f, 0.f, 0.f, 0.f, 1.f, 4.f, 5.f, 6.f, 0.f, 0.f, 0.f, 1.f };
                input.mBrutalInstantRestores.push_back({ 8.f, 0.25f });
                input.mBrutalInstantRestores.push_back({ 14.f, 1.0f });
                input.mBrutalDroppedGear.push_back({ FormId{ 101u, -1 }, 16, 40.0 });
                input.mBrutalDroppedGear.push_back({ FormId{ 102u, -1 }, 17, 45.5 });

                CreatureStats loaded;
                unsigned saveDiscards = 99u;
                unsigned loadDiscards = 99u;
                roundTrip(input, loaded, saveDiscards, loadDiscards, "creaturestats-clean-roundtrip");
                EXPECT_EQ(saveDiscards, 0u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_DOUBLE_EQ(loaded.mBrutalFleeUntil, 1234.5);
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 25.f);
                EXPECT_TRUE(loaded.mWristWound.active());
                EXPECT_DOUBLE_EQ(loaded.mWristWound.mStart, 100.0);
                EXPECT_DOUBLE_EQ(loaded.mWristWound.mDeadline, 106.5);
                EXPECT_TRUE(loaded.mWristWound.mPowered);
                EXPECT_EQ(loaded.mWristWound.mMask, 2u);
                EXPECT_EQ(loaded.mWristWound.mHands, input.mWristWound.mHands);
                ASSERT_EQ(loaded.mBrutalInstantRestores.size(), 2u);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[0].mMagnitude, 8.f);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[0].mTimeLeft, 0.25f);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[1].mMagnitude, 14.f);
                EXPECT_FLOAT_EQ(loaded.mBrutalInstantRestores[1].mTimeLeft, 1.0f);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 2u);
                EXPECT_EQ(loaded.mBrutalDroppedGear[0].mItem, (FormId{ 101u, -1 }));
                EXPECT_EQ(loaded.mBrutalDroppedGear[1].mItem, (FormId{ 102u, -1 }));
            }

            // 3. Save-side validation enforces shared BWST/BSBM/BDRP bounds & caps, reports discards on save,
            // sanitizes non-finite BWST hands, and reloads with zero discards.
            {
                CreatureStats input;
                input.blank();
                input.mBrutalFleeUntil = -5.0; // invalid -> 1 discard
                input.mBrutalFortifyFatigueBonus = -1.f; // invalid -> 1 discard
                input.mWristWound.mStart = 1e13; // > sMaxSavedSimTime -> 1 discard
                input.mWristWound.mDeadline = 1e13 + 5.0;
                // 1 invalid (mTimeLeft > 1.f) + 66 valid (2 excess over cap of 64) -> 3 discards
                input.mBrutalInstantRestores.push_back({ 10.f, 1.5f });
                for (int i = 0; i < 66; ++i)
                    input.mBrutalInstantRestores.push_back({ 5.f + static_cast<float>(i), 0.5f });
                // 1 invalid slot + 10 valid (2 excess over cap of 8) -> 3 discards
                input.mBrutalDroppedGear.push_back({ FormId{ 1u, -1 }, 19, 10.0 });
                for (uint32_t i = 0; i < 10; ++i)
                    input.mBrutalDroppedGear.push_back({ FormId{ 200u + i, -1 }, 16, 10.0 + static_cast<double>(i) });

                CreatureStats loaded;
                unsigned saveDiscards = 0u;
                unsigned loadDiscards = 99u;
                roundTrip(input, loaded, saveDiscards, loadDiscards, "creaturestats-save-caps");
                EXPECT_EQ(saveDiscards, 9u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_EQ(loaded.mBrutalFleeUntil, 0.0);
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 0.f);
                EXPECT_FALSE(loaded.mWristWound.active());
                ASSERT_EQ(loaded.mBrutalInstantRestores.size(), 64u);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 8u);
                EXPECT_EQ(loaded.mBrutalDroppedGear.front().mItem, (FormId{ 200u, -1 }));
                EXPECT_EQ(loaded.mBrutalDroppedGear.back().mItem, (FormId{ 207u, -1 }));

                // Second save/reload after recovery is completely clean.
                CreatureStats reloaded;
                unsigned saveDiscards2 = 99u;
                unsigned loadDiscards2 = 99u;
                roundTrip(loaded, reloaded, saveDiscards2, loadDiscards2, "creaturestats-save-caps-resave");
                EXPECT_EQ(saveDiscards2, 0u);
                EXPECT_EQ(loadDiscards2, 0u);
                EXPECT_EQ(reloaded.mBrutalInstantRestores.size(), 64u);
                EXPECT_EQ(reloaded.mBrutalDroppedGear.size(), 8u);
            }

            // 4. Active valid BWST with non-finite mHands sanitizes mHands to {} on both save and load while keeping wound.
            {
                CreatureStats input;
                input.blank();
                input.mWristWound.mStart = 50.0;
                input.mWristWound.mDeadline = 58.0;
                input.mWristWound.mPowered = true;
                input.mWristWound.mMask = 1;
                input.mWristWound.mHands[3] = std::numeric_limits<float>::quiet_NaN();

                CreatureStats loaded;
                unsigned saveDiscards = 99u;
                unsigned loadDiscards = 99u;
                roundTrip(input, loaded, saveDiscards, loadDiscards, "creaturestats-bwst-nan-hands");
                EXPECT_EQ(saveDiscards, 0u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_TRUE(loaded.mWristWound.active());
                EXPECT_DOUBLE_EQ(loaded.mWristWound.mStart, 50.0);
                EXPECT_DOUBLE_EQ(loaded.mWristWound.mDeadline, 58.0);
                EXPECT_EQ(loaded.mWristWound.mMask, 1u);
                EXPECT_EQ(loaded.mWristWound.mHands, (std::array<float, 14>{}));
            }

            // 5. Load-side damaged BWST (sim-clock > 1e12, duration > 11), BSBM (> 1.f & > 64 cap), and BDRP (> 8 cap)
            // discard only damaged/excess entries, preserve valid neighbours, and round-trip cleanly afterward.
            {
                CreatureStats base;
                base.blank();

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                base.save(writer);
                // Damaged BWST: start/deadline exceed sMaxSavedSimTime (1e12)
                writer.writeHNT("BWST", 1e13);
                writer.writeHNT("BWDL", 1e13 + 4.0);
                writer.writeHNT("BWPO", false);
                writer.writeHNT("BWHN", std::array<float, 14>{});
                writer.writeHNT("BWMK", static_cast<std::uint8_t>(3));
                // Valid neighbour immediately after BWST
                writer.writeHNT("BFFB", 18.f);
                // 1 invalid BSBM (mTimeLeft > 1.f) + 66 valid BSBM (2 excess over 64 cap) -> 3 discards
                writer.writeHNT("BSBM", 10.f);
                writer.writeHNT("BSBT", 1.25f);
                for (int i = 0; i < 66; ++i)
                {
                    writer.writeHNT("BSBM", 4.f + static_cast<float>(i));
                    writer.writeHNT("BSBT", 0.25f);
                }
                // 1 invalid BDRP + 10 valid BDRP (2 excess over 8 cap) -> 3 discards
                writer.writeFormId(FormId{ 9u, -1 }, true, "BDRP");
                writer.writeHNT("BDSL", int32_t(19));
                writer.writeHNT("BDTM", 10.0);
                for (uint32_t i = 0; i < 10; ++i)
                {
                    writer.writeFormId(FormId{ 300u + i, -1 }, true, "BDRP");
                    writer.writeHNT("BDSL", int32_t(16));
                    writer.writeHNT("BDTM", 20.0 + static_cast<double>(i));
                }
                writer.writeHNT("EQIP", int32_t(999));
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), "creaturestats-load-caps-neighbours");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                CreatureStats loaded;
                loaded.blank();
                {
                    SaveRecovery::Report report;
                    loaded.load(reader);
                    EXPECT_EQ(report.mDiscarded, 7u);
                }
                EXPECT_FALSE(loaded.mWristWound.active());
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 18.f);
                ASSERT_EQ(loaded.mBrutalInstantRestores.size(), 64u);
                ASSERT_EQ(loaded.mBrutalDroppedGear.size(), 8u);
                EXPECT_EQ(loaded.mBrutalDroppedGear.front().mItem, (FormId{ 300u, -1 }));
                EXPECT_EQ(loaded.mBrutalDroppedGear.back().mItem, (FormId{ 307u, -1 }));
                int32_t sentinel = 0;
                reader.getHNT(sentinel, "EQIP");
                EXPECT_EQ(sentinel, 999);

                // Second save and reload after recovery reports zero discards and preserves all recovered entries.
                CreatureStats reloaded;
                unsigned saveDiscards = 99u;
                unsigned loadDiscards = 99u;
                roundTrip(loaded, reloaded, saveDiscards, loadDiscards, "creaturestats-load-caps-resave");
                EXPECT_EQ(saveDiscards, 0u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_FALSE(reloaded.mWristWound.active());
                EXPECT_FLOAT_EQ(reloaded.mBrutalFortifyFatigueBonus, 18.f);
                ASSERT_EQ(reloaded.mBrutalInstantRestores.size(), 64u);
                ASSERT_EQ(reloaded.mBrutalDroppedGear.size(), 8u);
                EXPECT_EQ(reloaded.mBrutalDroppedGear.front().mItem, (FormId{ 300u, -1 }));
                EXPECT_EQ(reloaded.mBrutalDroppedGear.back().mItem, (FormId{ 307u, -1 }));
            }

            // 6. BWST duration > 11 on load is discarded while preserving valid neighbour; duration > 11 on save discards too.
            {
                CreatureStats input;
                input.blank();
                input.mWristWound.mStart = 10.0;
                input.mWristWound.mDeadline = 25.0; // duration 15 > 11
                input.mBrutalFortifyFatigueBonus = 7.f;

                CreatureStats loaded;
                unsigned saveDiscards = 0u;
                unsigned loadDiscards = 99u;
                roundTrip(input, loaded, saveDiscards, loadDiscards, "creaturestats-bwst-duration-save");
                EXPECT_EQ(saveDiscards, 1u);
                EXPECT_EQ(loadDiscards, 0u);
                EXPECT_FALSE(loaded.mWristWound.active());
                EXPECT_FLOAT_EQ(loaded.mBrutalFortifyFatigueBonus, 7.f);
            }
        }

        TEST(Esm3SaveLoadBrutalHardeningTest, releasedEquipmentRejectsOversizedStringSubrecordsBeforeAllocation)
        {
            const auto runObjectStateCase = [](bool oversizeRdgn) {
                ObjectState base;
                base.blank();
                base.mRef.mRefID = RefId::stringRefId("iron_longsword");
                base.mRef.mCount = 3;
                base.mEnabled = 1;
                base.mHasCustomState = true;

                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                base.save(writer, false);
                writer.writeHNT("RELS", uint32_t(1));
                if (!oversizeRdgn)
                {
                    writer.writeHNString("RMDL", std::string(5000, 'm'));
                }
                else
                {
                    writer.writeHNString("RMDL", "meshes/w/w_longsword.nif");
                    writer.writeHNT("RMS_", 5.f);
                    writer.writeHNT("RNUM", uint32_t(1));
                    writer.writeHNString("RDGN", std::string(5000, 'd'));
                }
                writer.writeHNT("RMOT", uint8_t(0));
                writer.writeHNT("HCUS", false);
                writer.endRecord(fakeRecordId);

                ESMReader reader;
                reader.open(std::move(stream), oversizeRdgn ? "rels-oversized-rdgn" : "rels-oversized-rmdl");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                ObjectState loaded;
                loaded.blank();
                SaveRecovery::Report report;
                loaded.mRef.loadId(reader, true);
                loaded.load(reader);
                EXPECT_EQ(report.mDiscarded, 1u);
                EXPECT_EQ(loaded.mReleasedEquipment, nullptr);
                EXPECT_EQ(loaded.mRef.mRefID, RefId::stringRefId("iron_longsword"));
                EXPECT_EQ(loaded.mRef.mCount, 3);
                EXPECT_EQ(loaded.mReleasedMotion.mState, ReleasedEquipmentMotion::State::Asleep);
                EXPECT_FALSE(loaded.mHasCustomState);

                // Second save and reload after recovery reports no errors.
                ESMWriter writer2;
                auto stream2 = std::make_unique<std::stringstream>();
                writer2.setFormatVersion(CurrentSaveGameFormatVersion);
                writer2.save(*stream2);
                writer2.startRecord(fakeRecordId);
                loaded.save(writer2, false);
                writer2.endRecord(fakeRecordId);

                ESMReader reader2;
                reader2.open(std::move(stream2), "rels-resave");
                ASSERT_EQ(reader2.getRecName(), fakeRecordId);
                reader2.getRecHeader();

                ObjectState reloaded;
                reloaded.blank();
                SaveRecovery::Report secondReport;
                reloaded.mRef.loadId(reader2, true);
                reloaded.load(reader2);
                EXPECT_EQ(secondReport.mDiscarded, 0u);
                EXPECT_EQ(reloaded.mRef.mRefID, RefId::stringRefId("iron_longsword"));
                EXPECT_EQ(reloaded.mRef.mCount, 3);
                EXPECT_EQ(reloaded.mReleasedMotion.mState, ReleasedEquipmentMotion::State::Asleep);
                EXPECT_FALSE(reloaded.mHasCustomState);
            };

            runObjectStateCase(false);
            runObjectStateCase(true);

            // Corrupt 2GB declared subrecord length in RMDL must throw immediately before attempting allocation.
            {
                ESMWriter writer;
                auto stream = std::make_unique<std::stringstream>();
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(*stream);
                writer.startRecord(fakeRecordId);
                writer.writeHNT("RELS", uint32_t(1));
                writer.writeHNString("RMDL", "abcd");
                writer.endRecord(fakeRecordId);

                std::string bytes = stream->str();
                const auto pos = bytes.find("RMDL");
                ASSERT_NE(pos, std::string::npos);
                const std::uint32_t hugeSize = 0x7fffffffu;
                std::memcpy(bytes.data() + pos + 4, &hugeSize, sizeof(hugeSize));

                ESMReader reader;
                reader.open(std::make_unique<std::stringstream>(bytes), "rels-huge-rmdl");
                ASSERT_EQ(reader.getRecName(), fakeRecordId);
                reader.getRecHeader();

                ReleasedEquipmentState state;
                EXPECT_THROW(state.load(reader), std::runtime_error);
            }
        }

        INSTANTIATE_TEST_SUITE_P(FormatVersions, Esm3SaveLoadRecordTest, ValuesIn(getFormats()));
    }
}
