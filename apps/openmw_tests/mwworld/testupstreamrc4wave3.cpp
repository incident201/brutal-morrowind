#include <gtest/gtest.h>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwclass/container.hpp>
#include <apps/openmw/mwclass/misc.hpp>
#include <apps/openmw/mwinput/actions.hpp>
#include <apps/openmw/mwinput/bindingsmanager.hpp>
#include <apps/openmw/mwsound/openaloutput.hpp>
#include <apps/openmw/mwsound/sound.hpp>
#include <apps/openmw/mwsound/sounddecoder.hpp>
#include <apps/openmw/mwsound/soundmanagerimp.hpp>
#include <apps/openmw/mwworld/cellpreloader.hpp>
#include <apps/openmw/mwworld/containerstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/worldimp.hpp>
#include <apps/openmw/mwworld/worldmodel.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/loadinglistener/loadinglistener.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/resource/niffilemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/cullsafeboundsvisitor.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/terrain/view.hpp>
#include <components/terrain/world.hpp>
#include <components/testing/util.hpp>
#include <components/vfs/file.hpp>

#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osg/PrimitiveSet>
#include <osgUtil/CullVisitor>
#include <osgUtil/UpdateVisitor>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace MWWorld
{
    float selectGroundDropZ(float fallbackZ, std::optional<float> physicsHitZ, std::optional<float> renderHitZ);
}

namespace
{
    class BlockingDecoder final : public MWSound::SoundDecoder
    {
    public:
        BlockingDecoder(std::promise<void>& enteredRead, std::shared_future<void> releaseRead, int totalChunks = 8)
            : MWSound::SoundDecoder(nullptr)
            , mEnteredRead(enteredRead)
            , mReleaseRead(std::move(releaseRead))
            , mTotalChunks(totalChunks)
        {
        }

        void open(VFS::Path::NormalizedView) override {}
        void close() override {}
        std::string getName() override { return "wave3_blocking_decoder"; }

        void getInfo(int* samplerate, MWSound::ChannelConfig* chans, MWSound::SampleType* type) override
        {
            *samplerate = 8000;
            *chans = MWSound::ChannelConfig_Mono;
            *type = MWSound::SampleType_Int16;
        }

        size_t read(char* buffer, size_t bytes) override
        {
            if (mChunksRead == 0 && !mSignaled.exchange(true))
            {
                mEnteredRead.set_value();
                mReleaseRead.wait_for(std::chrono::milliseconds(500));
            }
            if (mChunksRead >= mTotalChunks)
                return 0;
            ++mChunksRead;
            std::memset(buffer, 0, bytes);
            mSampleOffset += bytes / 2;
            return bytes;
        }

        size_t getSampleOffset() override { return mSampleOffset.load(); }

    private:
        std::promise<void>& mEnteredRead;
        std::shared_future<void> mReleaseRead;
        int mTotalChunks;
        int mChunksRead = 0;
        std::atomic<bool> mSignaled{ false };
        std::atomic<size_t> mSampleOffset{ 0 };
    };

    class SingleChunkEofDecoder final : public MWSound::SoundDecoder
    {
    public:
        explicit SingleChunkEofDecoder(std::promise<void>* readDone = nullptr)
            : MWSound::SoundDecoder(nullptr)
            , mReadDone(readDone)
        {
        }

        void open(VFS::Path::NormalizedView) override {}
        void close() override {}
        std::string getName() override { return "wave3_short_eof_decoder"; }

        void getInfo(int* samplerate, MWSound::ChannelConfig* chans, MWSound::SampleType* type) override
        {
            *samplerate = 8000;
            *chans = MWSound::ChannelConfig_Mono;
            *type = MWSound::SampleType_Int16;
        }

        size_t read(char* buffer, size_t bytes) override
        {
            if (mDone)
                return 0;
            mDone = true;
            // Return less than full buffer size so EOF triggers on the very first read,
            // while still queuing enough PCM (~400 ms at 8 kHz mono 16-bit) for OpenAL to play.
            const size_t got = std::min<size_t>(bytes * 3 / 4, bytes);
            std::memset(buffer, 0, got);
            mSampleOffset += got / 2;
            if (mReadDone != nullptr)
                mReadDone->set_value();
            return got;
        }

        size_t getSampleOffset() override { return mSampleOffset.load(); }

    private:
        bool mDone = false;
        std::promise<void>* mReadDone;
        std::atomic<size_t> mSampleOffset{ 0 };
    };

    // -------------------------------------------------------------------------
    // Wave 3.3: OpenALOutput::StreamThread must not block main-thread queries
    // while a decoder is blocked in read().
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, OpenALStreamThreadDoesNotStallMainThreadOnSlowRead)
    {
        const auto vfs = TestingOpenMW::createTestVFS({});
        MWSound::SoundManager manager(vfs.get(), false);
        MWSound::OpenALOutput output(manager);
        if (!output.init("", "", MWSound::HrtfMode::Disable))
            GTEST_SKIP() << "OpenAL null/default device unavailable in test environment";

        std::promise<void> enteredRead;
        auto enteredFuture = enteredRead.get_future();
        std::promise<void> releaseRead;
        auto releaseFuture = releaseRead.get_future().share();

        MWSound::Stream stream;
        MWSound::SoundParams params;
        params.mFlags = static_cast<int>(MWSound::Type::Voice) | static_cast<int>(MWSound::PlayMode::NoScaling)
            | static_cast<int>(MWSound::PlayMode::NoEnv);
        stream.init(params);

        MWSound::DecoderPtr decoder = std::make_shared<BlockingDecoder>(enteredRead, releaseFuture);
        ASSERT_TRUE(output.streamSound(decoder, &stream, /*getLoudnessData=*/true));

        ASSERT_EQ(enteredFuture.wait_for(std::chrono::seconds(2)), std::future_status::ready);

        // Release the decoder from a helper thread after 200 ms so a stalled main thread cannot hang forever.
        std::thread releaser([&releaseRead]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            releaseRead.set_value();
        });

        const auto t0 = std::chrono::steady_clock::now();
        const bool playing = output.isStreamPlaying(&stream);
        const float offset = output.getStreamOffset(&stream);
        const float loudness = output.getStreamLoudness(&stream);
        const auto elapsedMs
            = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();

        releaser.join();
        output.finishStream(&stream);
        output.deinit();

        EXPECT_TRUE(playing);
        EXPECT_GE(offset, 0.f);
        EXPECT_GE(loudness, 0.f);
        // Main-thread queries must not wait on the 200 ms blocked decoder read().
        EXPECT_LT(elapsedMs, 80);
    }

    // -------------------------------------------------------------------------
    // Wave 3.3 edge case: short single-chunk EOF stream must stay playing until
    // OpenAL actually finishes playback, and finishStream during active decode
    // must join cleanly without deadlock.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, OpenALShortStreamAndConcurrentFinishDoNotRaceOrDeadlock)
    {
        const auto vfs = TestingOpenMW::createTestVFS({});
        MWSound::SoundManager manager(vfs.get(), false);
        MWSound::OpenALOutput output(manager);
        if (!output.init("", "", MWSound::HrtfMode::Disable))
            GTEST_SKIP() << "OpenAL null/default device unavailable in test environment";

        MWSound::Stream shortStream;
        MWSound::SoundParams params;
        params.mFlags = static_cast<int>(MWSound::Type::Voice) | static_cast<int>(MWSound::PlayMode::NoScaling)
            | static_cast<int>(MWSound::PlayMode::NoEnv);
        shortStream.init(params);

        std::promise<void> shortReadDone;
        auto shortReadFuture = shortReadDone.get_future();
        ASSERT_TRUE(output.streamSound(std::make_shared<SingleChunkEofDecoder>(&shortReadDone), &shortStream, true));
        // Wait until StreamThread has actually decoded the short EOF chunk and queued it to OpenAL.
        ASSERT_EQ(shortReadFuture.wait_for(std::chrono::seconds(2)), std::future_status::ready);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        // Even after EOF sets mIsFinished=true, isStreamPlaying() must still report true while OpenAL plays the buffer.
        EXPECT_TRUE(output.isStreamPlaying(&shortStream));
        output.finishStream(&shortStream);

        // Now start a slow stream and call finishStream() while it is blocked in read().
        std::promise<void> enteredRead;
        auto enteredFuture = enteredRead.get_future();
        std::promise<void> releaseRead;
        auto releaseFuture = releaseRead.get_future().share();

        MWSound::Stream slowStream;
        slowStream.init(params);
        ASSERT_TRUE(output.streamSound(std::make_shared<BlockingDecoder>(enteredRead, releaseFuture, 32), &slowStream, false));
        ASSERT_EQ(enteredFuture.wait_for(std::chrono::seconds(2)), std::future_status::ready);

        std::thread releaser([&releaseRead]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            releaseRead.set_value();
        });
        output.finishStream(&slowStream);
        releaser.join();
        output.deinit();
    }

    // -------------------------------------------------------------------------
    // Wave 3.2: RigGeometry::computeBoundingBox() returns tight unpadded skinned
    // bounds for CullSafeBoundsVisitor while preserving padded frustum bounds.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, RigGeometryComputeBoundingBoxReturnsTightSkinnedBounds)
    {
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton();
        skeleton->setActive(SceneUtil::Skeleton::Active);

        osg::ref_ptr<osg::MatrixTransform> boneNode = new osg::MatrixTransform();
        boneNode->setName("bip01");
        boneNode->setMatrix(osg::Matrix::translate(100.0, 0.0, 0.0));
        skeleton->addChild(boneNode.get());

        osg::ref_ptr<osg::Geometry> src = new osg::Geometry();
        osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array();
        verts->push_back(osg::Vec3f(-5.f, -5.f, -5.f));
        verts->push_back(osg::Vec3f(5.f, 5.f, 5.f));
        src->setVertexArray(verts.get());

        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry();
        osg::ref_ptr<osg::StateSet> rigSS = new osg::StateSet();
        rigSS->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
        rig->setStateSet(rigSS.get());
        rig->setSourceGeometry(src.get());
        rig->setRootBone("bip01");
        rig->setTransform(osg::Matrixf::identity());

        std::vector<SceneUtil::RigGeometry::BoneInfo> bones(1);
        bones[0].mName = "bip01";
        bones[0].mBoundSphere = osg::BoundingSpheref(osg::Vec3f(0.f, 0.f, 0.f), 5.f);
        bones[0].mInvBindMatrix = osg::Matrixf::identity();
        rig->setBoneInfo(std::move(bones));
        skeleton->addChild(rig.get());

        osg::ref_ptr<osgUtil::UpdateVisitor> uv = new osgUtil::UpdateVisitor();
        uv->setTraversalNumber(1);
        skeleton->accept(*uv);

        // Frustum culling bound keeps the padded active-skeleton margin.
        const osg::BoundingBox cullBox = rig->getBoundingBox();
        ASSERT_TRUE(cullBox.valid());
        EXPECT_GT(cullBox.xMax() - cullBox.xMin(), 30.f);

        // CullSafeBoundsVisitor (used by object:getBoundingBox()) calls computeBoundingBox()
        // and must receive the tight unpadded skinned bounds around x = 100 +/- 5.
        SceneUtil::CullSafeBoundsVisitor boundsVisitor;
        skeleton->accept(boundsVisitor);
        ASSERT_TRUE(boundsVisitor.mBoundingBox.valid());
        EXPECT_NEAR(boundsVisitor.mBoundingBox.xMin(), 95.f, 0.5f);
        EXPECT_NEAR(boundsVisitor.mBoundingBox.xMax(), 105.f, 0.5f);
    }

    // -------------------------------------------------------------------------
    // Wave 3.2: MorphGeometry::computeBoundingBox() concurrent calls safety
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, MorphGeometryComputeBoundingBoxConcurrent)
    {
        osg::ref_ptr<osg::Geometry> src = new osg::Geometry();
        osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array();
        verts->push_back(osg::Vec3f(0.f, 0.f, 0.f));
        verts->push_back(osg::Vec3f(10.f, 10.f, 10.f));
        src->setVertexArray(verts.get());

        osg::ref_ptr<SceneUtil::MorphGeometry> morph = new SceneUtil::MorphGeometry();
        morph->setSourceGeometry(src.get());
        morph->addMorphTarget(verts.get(), 0.f);

        osg::ref_ptr<osg::Vec3Array> delta = new osg::Vec3Array();
        delta->push_back(osg::Vec3f(0.f, 0.f, 0.f));
        delta->push_back(osg::Vec3f(5.f, 0.f, 0.f));
        morph->addMorphTarget(delta.get(), 1.f);

        std::vector<std::thread> threads;
        std::atomic<int> validCount{ 0 };
        for (int t = 0; t < 4; ++t)
        {
            threads.emplace_back([&]() {
                for (int i = 0; i < 64; ++i)
                {
                    const osg::BoundingBox bb = morph->computeBoundingBox();
                    if (bb.valid() && bb.xMax() >= 14.9f)
                        ++validCount;
                }
            });
        }
        for (auto& th : threads)
            th.join();

        EXPECT_EQ(validCount.load(), 4 * 64);
    }

    class SlowCountingVfsFile final : public VFS::File
    {
    public:
        SlowCountingVfsFile(std::string content, int delayMs, bool failFirst = false)
            : mContent(std::move(content))
            , mDelayMs(delayMs)
            , mFailFirst(failFirst)
        {
        }

        Files::IStreamPtr open() override
        {
            const int n = ++mOpens;
            if (mDelayMs > 0)
                std::this_thread::sleep_for(std::chrono::milliseconds(mDelayMs));
            if (mFailFirst && n == 1)
                throw std::runtime_error("simulated transient VFS read error");
            return std::make_unique<std::istringstream>(mContent, std::ios_base::in | std::ios_base::binary);
        }

        std::filesystem::file_time_type getLastModified() const override { return {}; }
        std::string getStem() const override { return "slow_counting"; }

        std::atomic<int> mOpens{ 0 };

    private:
        std::string mContent;
        int mDelayMs;
        bool mFailFirst;
    };

    std::string makeMinimalTga1x1()
    {
        std::string tga(18 + 3, '\0');
        tga[2] = 2; // uncompressed true-color
        tga[12] = 1; // width = 1
        tga[14] = 1; // height = 1
        tga[16] = 24; // 24 bpp
        tga[18] = '\x10';
        tga[19] = '\x20';
        tga[20] = '\x30';
        return tga;
    }

    // -------------------------------------------------------------------------
    // Wave 3.5: ImageManager deduplicates concurrent in-flight loads of the same key
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, ImageManagerDeduplicatesConcurrentLoads)
    {
        constexpr VFS::Path::NormalizedView path("textures/wave3_dedup.tga");
        SlowCountingVfsFile file(makeMinimalTga1x1(), 60);
        const auto vfs = TestingOpenMW::createTestVFS({ { path, &file } });
        Resource::ImageManager manager(vfs.get(), 10.0);

        constexpr int kThreads = 4;
        std::promise<void> go;
        auto goFuture = go.get_future().share();
        std::vector<osg::ref_ptr<osg::Image>> results(kThreads);
        std::vector<std::thread> threads;

        for (int i = 0; i < kThreads; ++i)
        {
            threads.emplace_back([&, i]() {
                goFuture.wait();
                results[i] = manager.getImage(path);
            });
        }
        go.set_value();
        for (auto& th : threads)
            th.join();

        ASSERT_NE(results[0].get(), nullptr);
        for (int i = 1; i < kThreads; ++i)
            EXPECT_EQ(results[i].get(), results[0].get());
        EXPECT_EQ(file.mOpens.load(), 1);
    }

    // -------------------------------------------------------------------------
    // Wave 3.5 edge case: NifFileManager exception during in-flight load must not
    // hang waiting threads and must allow subsequent loads to proceed.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, NifFileManagerInFlightExceptionDoesNotHangWaiters)
    {
        constexpr VFS::Path::NormalizedView path("meshes/wave3_fail.nif");
        SlowCountingVfsFile file("not a valid nif", 40, /*failFirst=*/true);
        const auto vfs = TestingOpenMW::createTestVFS({ { path, &file } });
        Resource::NifFileManager manager(vfs.get(), nullptr);

        std::promise<void> go;
        auto goFuture = go.get_future().share();
        std::atomic<int> threwCount{ 0 };
        std::vector<std::thread> threads;

        for (int i = 0; i < 3; ++i)
        {
            threads.emplace_back([&]() {
                goFuture.wait();
                try
                {
                    (void)manager.get(path);
                }
                catch (const std::exception&)
                {
                    ++threwCount;
                }
            });
        }
        go.set_value();
        for (auto& th : threads)
            th.join();

        EXPECT_EQ(threwCount.load(), 3);
    }

    // -------------------------------------------------------------------------
    // Wave 3 regression: ContainerStore::unstack() / add() on an unresolved
    // container must NOT free the referenced Ptr inside resolve().
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, ContainerStoreUnstackAndAddFromUnresolvedContainerDoesNotFreeTarget)
    {
        MWBase::Environment env;
        MWWorld::World world{ nullptr, -1, {}, {} };
        MWWorld::ESMStore& store = world.getStore();
        MWWorld::WorldModel& worldModel = world.getWorldModel();
        env.setWorld(world);
        env.setESMStore(store);
        env.setWorldModel(worldModel);
        MWClass::Container::registerSelf();
        MWClass::Miscellaneous::registerSelf();

        ESM::Miscellaneous itemA;
        itemA.blank();
        itemA.mId = ESM::RefId::stringRefId("wave3_cont_item_a");
        itemA.mData.mWeight = 1.f;
        store.insertStatic(itemA);

        ESM::Miscellaneous itemB;
        itemB.blank();
        itemB.mId = ESM::RefId::stringRefId("wave3_cont_item_b");
        itemB.mData.mWeight = 1.f;
        store.insertStatic(itemB);

        ESM::Container contRec;
        contRec.blank();
        contRec.mId = ESM::RefId::stringRefId("wave3_unresolved_cont");
        contRec.mInventory.mList.push_back(ESM::ContItem{ 3, itemA.mId });
        contRec.mInventory.mList.push_back(ESM::ContItem{ 2, itemB.mId });
        store.insertStatic(contRec);

        ESM::CellRef contCellRef;
        contCellRef.blank();
        contCellRef.mRefID = contRec.mId;
        MWWorld::LiveCellRef<ESM::Container> contLiveRef(contCellRef, store.get<ESM::Container>().find(contRec.mId));
        MWWorld::Ptr contPtr(&contLiveRef);

        // First test: unstack() on an unresolved container.
        {
            MWWorld::ContainerStore& cstore = contPtr.getClass().getContainerStore(contPtr);
            ASSERT_FALSE(cstore.isResolved());
            MWWorld::Ptr ptrA;
            MWWorld::Ptr ptrB;
            for (const auto& p : cstore)
            {
                if (p.getCellRef().getRefId() == itemA.mId)
                    ptrA = p;
                else if (p.getCellRef().getRefId() == itemB.mId)
                    ptrB = p;
            }
            ASSERT_FALSE(ptrA.isEmpty());
            ASSERT_FALSE(ptrB.isEmpty());
            const ESM::RefNum numA{ .mIndex = 1001, .mContentFile = -1 };
            const ESM::RefNum numB{ .mIndex = 1002, .mContentFile = -1 };
            ptrA.getCellRef().setRefNum(numA);
            ptrB.getCellRef().setRefNum(numB);
            worldModel.registerPtr(ptrA);
            worldModel.registerPtr(ptrB);

            // unstack() calls resolveImpl(ptrA.getBase()) before reading ptrA.getCellRef().getCount().
            // ptrA MUST remain alive (registered in WorldModel with count==0), while unrelated ptrB IS erased.
            (void)cstore.unstack(ptrA, 1);
            EXPECT_FALSE(worldModel.getPtr(numA).isEmpty());
            EXPECT_EQ(ptrA.getCellRef().getCount(), 0);
            EXPECT_TRUE(worldModel.getPtr(numB).isEmpty());
        }

        // Second test: remove(ptr, ...) on an unresolved container (Lua item:remove() pattern).
        {
            MWWorld::LiveCellRef<ESM::Container> contLiveRef3(
                contCellRef, store.get<ESM::Container>().find(contRec.mId));
            MWWorld::Ptr contPtr3(&contLiveRef3);
            MWWorld::ContainerStore& cstore = contPtr3.getClass().getContainerStore(contPtr3);
            ASSERT_FALSE(cstore.isResolved());
            MWWorld::Ptr ptrA;
            MWWorld::Ptr ptrB;
            for (const auto& p : cstore)
            {
                if (p.getCellRef().getRefId() == itemA.mId)
                    ptrA = p;
                else if (p.getCellRef().getRefId() == itemB.mId)
                    ptrB = p;
            }
            ASSERT_FALSE(ptrA.isEmpty());
            ASSERT_FALSE(ptrB.isEmpty());
            const ESM::RefNum numA{ .mIndex = 1004, .mContentFile = -1 };
            const ESM::RefNum numB{ .mIndex = 1005, .mContentFile = -1 };
            ptrA.getCellRef().setRefNum(numA);
            ptrB.getCellRef().setRefNum(numB);
            worldModel.registerPtr(ptrA);
            worldModel.registerPtr(ptrB);

            EXPECT_EQ(cstore.remove(ptrA, 1, false, true), 0);
            EXPECT_FALSE(worldModel.getPtr(numA).isEmpty());
            EXPECT_EQ(ptrA.getCellRef().getCount(), 0);
            EXPECT_TRUE(worldModel.getPtr(numB).isEmpty());
        }
    }

    // -------------------------------------------------------------------------
    // Wave 3 regression (brutal-morrowind): RigGeometry::tryUpdateDynamicSkinFastPath()
    // must keep mTightBoundingBox in sync with animated bone movement.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, RigGeometryDynamicSkinFastPathUpdatesTightBounds)
    {
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton();
        skeleton->setActive(SceneUtil::Skeleton::Active);

        osg::ref_ptr<osg::MatrixTransform> boneNode = new osg::MatrixTransform();
        boneNode->setName("bip01");
        boneNode->setMatrix(osg::Matrix::translate(100.0, 0.0, 0.0));
        skeleton->addChild(boneNode.get());

        osg::ref_ptr<osg::Geometry> src = new osg::Geometry();
        osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array();
        verts->push_back(osg::Vec3f(-5.f, -5.f, -5.f));
        verts->push_back(osg::Vec3f(5.f, -5.f, -5.f));
        verts->push_back(osg::Vec3f(5.f, 5.f, 5.f));
        src->setVertexArray(verts.get());
        osg::ref_ptr<osg::DrawElementsUShort> prim = new osg::DrawElementsUShort(GL_TRIANGLES);
        prim->push_back(0);
        prim->push_back(1);
        prim->push_back(2);
        src->addPrimitiveSet(prim.get());

        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry();
        osg::ref_ptr<osg::StateSet> rigSS = new osg::StateSet();
        rigSS->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
        rig->setStateSet(rigSS.get());
        rig->setSourceGeometry(src.get());
        rig->setRootBone("bip01");
        rig->setTransform(osg::Matrixf::identity());

        std::vector<SceneUtil::RigGeometry::BoneInfo> bones(1);
        bones[0].mName = "bip01";
        bones[0].mBoundSphere = osg::BoundingSpheref(osg::Vec3f(0.f, 0.f, 0.f), 5.f);
        bones[0].mInvBindMatrix = osg::Matrixf::identity();
        rig->setBoneInfo(std::move(bones));
        std::vector<SceneUtil::RigGeometry::BoneWeights> influences(3, { { 0, 1.0f } });
        rig->setInfluences(influences);
        skeleton->addChild(rig.get());

        // Frame 1: update + cull so rig is marked visible, then frame 2 update + flushParallelSkinning builds DynamicSkinBatch.
        osg::ref_ptr<osgUtil::UpdateVisitor> uv = new osgUtil::UpdateVisitor();
        uv->setTraversalNumber(1);
        skeleton->accept(*uv);

        osg::ref_ptr<osgUtil::CullVisitor> cv = new osgUtil::CullVisitor();
        osg::ref_ptr<osgUtil::StateGraph> sg = new osgUtil::StateGraph();
        osg::ref_ptr<osgUtil::RenderStage> rs = new osgUtil::RenderStage();
        osg::ref_ptr<osg::Viewport> vp = new osg::Viewport(0, 0, 512, 512);
        rs->setViewport(vp.get());
        cv->setStateGraph(sg.get());
        cv->setRenderStage(rs.get());
        cv->reset();
        cv->setCurrentRenderBin(rs.get());
        cv->setCullingMode(osg::CullSettings::NO_CULLING);
        cv->setTraversalNumber(1);
        cv->pushViewport(vp.get());
        cv->pushProjectionMatrix(new osg::RefMatrix(osg::Matrixd::perspective(60.0, 1.0, 1.0, 10000.0)));
        cv->pushModelViewMatrix(new osg::RefMatrix(osg::Matrixd::lookAt(
                                    osg::Vec3d(100, -200, 0), osg::Vec3d(100, 0, 0), osg::Vec3d(0, 0, 1))),
            osg::Transform::RELATIVE_RF);
        skeleton->accept(*cv);

        uv->setTraversalNumber(2);
        skeleton->accept(*uv);
        SceneUtil::RigGeometry::flushParallelSkinning(2);

        // Move bone to x = 250 (without bumping structureVersion) and run frame 3 through tryUpdateDynamicSkinFastPath().
        boneNode->setMatrix(osg::Matrix::translate(250.0, 0.0, 0.0));
        uv->setTraversalNumber(3);
        ASSERT_TRUE(SceneUtil::RigGeometry::tryUpdateDynamicSkinFastPath(*skeleton, uv.get()));

        SceneUtil::CullSafeBoundsVisitor boundsVisitor;
        skeleton->accept(boundsVisitor);
        ASSERT_TRUE(boundsVisitor.mBoundingBox.valid());
        EXPECT_NEAR(boundsVisitor.mBoundingBox.xMin(), 245.f, 0.5f);
        EXPECT_NEAR(boundsVisitor.mBoundingBox.xMax(), 255.f, 0.5f);
    }

    // -------------------------------------------------------------------------
    // Performance regression: Skeleton::tryComputeDynamicSkinBound() must stay
    // active when rigid parts are masked out of main cull (e.g. Mask_ActorPickOnly
    // from DynamicRigidBatcher) and still include their animated bounds.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, SkeletonDynamicSkinBoundIncludesExcludedPickOnlyRigidParts)
    {
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton();
        skeleton->setActive(SceneUtil::Skeleton::Active);

        osg::ref_ptr<osg::MatrixTransform> pelvis = new osg::MatrixTransform();
        pelvis->setName("bip01");
        pelvis->setMatrix(osg::Matrix::translate(100.0, 0.0, 0.0));
        skeleton->addChild(pelvis.get());

        osg::ref_ptr<osg::MatrixTransform> headBone = new osg::MatrixTransform();
        headBone->setName("bip01 head");
        headBone->setMatrix(osg::Matrix::translate(0.0, 0.0, 60.0));
        pelvis->addChild(headBone.get());

        // Rigid head geometry hidden from main cull mask (0x1) via pick-only mask (0x80).
        osg::ref_ptr<osg::Geometry> rigidHead = new osg::Geometry();
        osg::ref_ptr<osg::Vec3Array> headVerts = new osg::Vec3Array();
        headVerts->push_back(osg::Vec3f(-6.f, -6.f, -6.f));
        headVerts->push_back(osg::Vec3f(6.f, -6.f, -6.f));
        headVerts->push_back(osg::Vec3f(6.f, 6.f, 6.f));
        rigidHead->setVertexArray(headVerts.get());
        osg::ref_ptr<osg::DrawElementsUShort> headPrim = new osg::DrawElementsUShort(GL_TRIANGLES);
        headPrim->push_back(0);
        headPrim->push_back(1);
        headPrim->push_back(2);
        rigidHead->addPrimitiveSet(headPrim.get());
        rigidHead->setNodeMask(0x80u);
        headBone->addChild(rigidHead.get());

        osg::ref_ptr<osg::Geometry> src = new osg::Geometry();
        osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array();
        verts->push_back(osg::Vec3f(-5.f, -5.f, -5.f));
        verts->push_back(osg::Vec3f(5.f, -5.f, -5.f));
        verts->push_back(osg::Vec3f(5.f, 5.f, 5.f));
        src->setVertexArray(verts.get());
        osg::ref_ptr<osg::DrawElementsUShort> prim = new osg::DrawElementsUShort(GL_TRIANGLES);
        prim->push_back(0);
        prim->push_back(1);
        prim->push_back(2);
        src->addPrimitiveSet(prim.get());

        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry();
        osg::ref_ptr<osg::StateSet> rigSS = new osg::StateSet();
        rigSS->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
        rig->setStateSet(rigSS.get());
        rig->setSourceGeometry(src.get());
        rig->setRootBone("bip01");
        rig->setTransform(osg::Matrixf::identity());

        std::vector<SceneUtil::RigGeometry::BoneInfo> bones(1);
        bones[0].mName = "bip01";
        bones[0].mBoundSphere = osg::BoundingSpheref(osg::Vec3f(0.f, 0.f, 0.f), 5.f);
        bones[0].mInvBindMatrix = osg::Matrixf::identity();
        rig->setBoneInfo(std::move(bones));
        std::vector<SceneUtil::RigGeometry::BoneWeights> influences(3, { { 0, 1.0f } });
        rig->setInfluences(influences);
        skeleton->addChild(rig.get());

        osg::ref_ptr<osgUtil::UpdateVisitor> uv = new osgUtil::UpdateVisitor();
        osg::ref_ptr<osgUtil::CullVisitor> cv = new osgUtil::CullVisitor();
        osg::ref_ptr<osgUtil::StateGraph> sg = new osgUtil::StateGraph();
        osg::ref_ptr<osgUtil::RenderStage> rs = new osgUtil::RenderStage();
        osg::ref_ptr<osg::Viewport> vp = new osg::Viewport(0, 0, 512, 512);
        rs->setViewport(vp.get());
        cv->setStateGraph(sg.get());
        cv->setRenderStage(rs.get());
        cv->setTraversalMask(0x1u);
        auto runCull = [&](unsigned frame) {
            cv->reset();
            cv->setCurrentRenderBin(rs.get());
            cv->setCullingMode(osg::CullSettings::NO_CULLING);
            cv->setTraversalNumber(frame);
            cv->pushViewport(vp.get());
            cv->pushProjectionMatrix(new osg::RefMatrix(osg::Matrixd::perspective(60.0, 1.0, 1.0, 10000.0)));
            cv->pushModelViewMatrix(new osg::RefMatrix(osg::Matrixd::lookAt(
                                        osg::Vec3d(100, -300, 30), osg::Vec3d(100, 0, 30), osg::Vec3d(0, 0, 1))),
                osg::Transform::RELATIVE_RF);
            skeleton->accept(*cv);
        };

        uv->setTraversalNumber(1);
        skeleton->accept(*uv);
        runCull(1);
        uv->setTraversalNumber(2);
        skeleton->accept(*uv);
        SceneUtil::RigGeometry::flushParallelSkinning(2);
        runCull(2); // Builds cull fast-path cache and captures excluded rigidHead.

        // Move headBone far out to z = 140; fast bound must stay active and encompass it.
        headBone->setMatrix(osg::Matrix::translate(0.0, 0.0, 140.0));
        osg::BoundingSphere bs;
        ASSERT_TRUE(SceneUtil::RigGeometry::tryComputeDynamicSkinBound(*skeleton, bs));
        EXPECT_TRUE(bs.contains(osg::Vec3f(100.f, 0.f, 0.f)));
        EXPECT_TRUE(bs.contains(osg::Vec3f(100.f, 0.f, 140.f)));
    }

    // -------------------------------------------------------------------------
    // Upstream #8435: Ground drop height selection must prefer an invisible
    // physics collider over a lower visual floor while preserving visual fallback.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, GroundDropHeightSelectionPrefersHigherPhysicsColliderOverVisualFloor)
    {
        // Invisible collision wall at Z=500 above visual floor at Z=100 -> collider wins.
        EXPECT_FLOAT_EQ(MWWorld::selectGroundDropZ(500.f, 500.f, 100.f), 500.f);
        // Invisible collision wall over void (no visual hit) -> collider wins.
        EXPECT_FLOAT_EQ(MWWorld::selectGroundDropZ(500.f, 500.f, std::nullopt), 500.f);
        // Non-colliding visual rug/plank slightly above physics floor -> higher visual surface wins.
        EXPECT_FLOAT_EQ(MWWorld::selectGroundDropZ(105.f, 100.f, 105.f), 105.f);
        // Visual-only floor with no physics hit -> visual floor used.
        EXPECT_FLOAT_EQ(MWWorld::selectGroundDropZ(120.f, std::nullopt, 100.f), 100.f);
        // Neither ray hits -> actor's fallback Z preserved.
        EXPECT_FLOAT_EQ(MWWorld::selectGroundDropZ(250.f, std::nullopt, std::nullopt), 250.f);
    }

    // -------------------------------------------------------------------------
    // Upstream #8892: Gamepad X/Y chords defer ToggleWeapon/ToggleSpell until
    // release, suppress toggle when a cycle chord was used, and keep keyboard
    // ToggleWeapon/ToggleSpell immediate on press.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave3, GamepadChordDefersToggleUntilReleaseAndSuppressesAfterCycle)
    {
        MWInput::GamepadChordState chord;
        int remapped = -1;

        // 1. Gamepad X press + release (no chord) -> fires ToggleWeapon on release only.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 1.f, 0.f, true, false, false, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 0.f, 1.f, true, true, false, remapped),
            std::optional<int>(MWInput::A_ToggleWeapon));

        // 2. Gamepad X press + RT (Use) + release -> fires CycleWeaponRight, suppresses ToggleWeapon on release.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 1.f, 0.f, true, false, false, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Use, 1.f, 0.5f, true, true, false, remapped),
            std::optional<int>(MWInput::A_CycleWeaponRight));
        EXPECT_EQ(remapped, MWInput::A_CycleWeaponRight);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Use, 0.5f, 1.f, true, true, false, remapped),
            std::nullopt);
        EXPECT_EQ(remapped, MWInput::A_CycleWeaponRight);
        // Second cycle during the same hold also works.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Use, 1.f, 0.5f, true, true, false, remapped),
            std::optional<int>(MWInput::A_CycleWeaponRight));
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Use, 0.5f, 1.f, true, true, false, remapped),
            std::nullopt);
        // Releasing X after cycling must NOT fire ToggleWeapon (no holster / _requestWeaponWipe).
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 0.f, 1.f, true, true, false, remapped),
            std::nullopt);

        // 3. Gamepad Y press + LT (Jump) + release -> fires CycleSpellLeft, suppresses ToggleSpell on release.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 1.f, 0.f, true, false, false, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Jump, 1.f, 0.5f, true, false, true, remapped),
            std::optional<int>(MWInput::A_CycleSpellLeft));
        EXPECT_EQ(remapped, MWInput::A_CycleSpellLeft);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_Jump, 0.5f, 1.f, true, false, true, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 0.f, 1.f, true, false, true, remapped),
            std::nullopt);

        // 4. Gamepad Y press + release (no chord) -> fires ToggleSpell on release.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 1.f, 0.f, true, false, false, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 0.f, 1.f, true, false, true, remapped),
            std::optional<int>(MWInput::A_ToggleSpell));

        // 5. Keyboard F / R (gamepadChordsActive == false) -> fires immediately on press, nothing on release.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 1.f, 0.f, false, false, false, remapped),
            std::optional<int>(MWInput::A_ToggleWeapon));
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 0.f, 1.f, false, true, false, remapped),
            std::nullopt);
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 1.f, 0.f, false, false, false, remapped),
            std::optional<int>(MWInput::A_ToggleSpell));
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleSpell, 0.f, 1.f, false, false, true, remapped),
            std::nullopt);

        // 6. Reset while held (e.g. GUI mode / drag-drop) suppresses stale release.
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 1.f, 0.f, true, false, false, remapped),
            std::nullopt);
        chord.reset();
        EXPECT_EQ(chord.handleActionValueChanged(MWInput::A_ToggleWeapon, 0.f, 1.f, true, false, false, remapped),
            std::nullopt);
    }

    class CountingTerrainView final : public Terrain::View
    {
    public:
        explicit CountingTerrainView(std::atomic<int>& liveViews)
            : mLiveViews(liveViews)
        {
            ++mLiveViews;
        }

        ~CountingTerrainView() override { --mLiveViews; }

        void reset() override {}

    private:
        std::atomic<int>& mLiveViews;
    };

    class ThrowingTerrainWorld final : public Terrain::World
    {
    public:
        ThrowingTerrainWorld(osg::Group* parent, std::atomic<int>& liveViews)
            : Terrain::World(parent, nullptr, 0, ESM::RefId())
            , mLiveViews(liveViews)
        {
        }

        std::unique_ptr<Terrain::View> createView() override
        {
            return std::make_unique<CountingTerrainView>(mLiveViews);
        }

        void preload(Terrain::View*, const osg::Vec3f&, const osg::Vec4i&, std::atomic<bool>&,
            Loading::Reporter&) override
        {
            throw std::runtime_error("simulated terrain preload failure");
        }

    private:
        std::atomic<int>& mLiveViews;
    };

    class BlockingTerrainWorld final : public Terrain::World
    {
    public:
        BlockingTerrainWorld(osg::Group* parent, std::atomic<int>& liveViews, std::promise<void>& entered,
            std::shared_future<void> release, std::atomic<bool>& sawAbort, std::atomic<bool>& finished)
            : Terrain::World(parent, nullptr, 0, ESM::RefId())
            , mLiveViews(liveViews)
            , mEntered(entered)
            , mRelease(std::move(release))
            , mSawAbort(sawAbort)
            , mFinished(finished)
        {
        }

        std::unique_ptr<Terrain::View> createView() override
        {
            return std::make_unique<CountingTerrainView>(mLiveViews);
        }

        void preload(Terrain::View*, const osg::Vec3f&, const osg::Vec4i&, std::atomic<bool>& abort,
            Loading::Reporter&) override
        {
            if (!mSignaled.exchange(true))
                mEntered.set_value();
            mRelease.wait_for(std::chrono::seconds(2));
            if (abort.load())
                mSawAbort.store(true);
            mFinished.store(true);
        }

    private:
        std::atomic<int>& mLiveViews;
        std::promise<void>& mEntered;
        std::shared_future<void> mRelease;
        std::atomic<bool>& mSawAbort;
        std::atomic<bool>& mFinished;
        std::atomic<bool> mSignaled{ false };
    };

    TEST(UpstreamRc4Wave3, CellPreloaderTerrainExceptionCompletesAndSetTerrainClearsViews)
    {
        const VFS::Manager vfs;
        Resource::ResourceSystem resources(&vfs, 1.0, nullptr);
        osg::ref_ptr<osg::Group> root = new osg::Group;

        std::atomic<int> liveViews1{ 0 };
        std::atomic<int> liveViews2{ 0 };
        ThrowingTerrainWorld terrain1(root.get(), liveViews1);
        ThrowingTerrainWorld terrain2(root.get(), liveViews2);

        MWWorld::CellPreloader preloader(&resources, nullptr, &terrain1, nullptr);
        auto queue = std::make_shared<SceneUtil::WorkQueue>(1);
        preloader.setWorkQueue(queue);

        const std::array<MWWorld::PositionCellGrid, 1> positions{ { { osg::Vec3f(0.f, 0.f, 0.f),
            osg::Vec4i(-1, -1, 1, 1) } } };
        preloader.setTerrainPreloadPositions(positions);

        Loading::Listener listener;
        // Must return cleanly rather than hanging when Terrain::World::preload throws.
        preloader.syncTerrainLoad(listener);

        EXPECT_GT(liveViews1.load(), 0);
        preloader.setTerrain(&terrain2);
        EXPECT_EQ(liveViews1.load(), 0);
    }

    TEST(UpstreamRc4Wave3, CellPreloaderClearWaitsForDetachedTasks)
    {
        const VFS::Manager vfs;
        Resource::ResourceSystem resources(&vfs, 1.0, nullptr);
        osg::ref_ptr<osg::Group> root = new osg::Group;

        std::atomic<int> liveViews{ 0 };
        std::promise<void> entered;
        auto enteredFuture = entered.get_future();
        std::promise<void> release;
        auto releaseFuture = release.get_future().share();
        std::atomic<bool> sawAbort{ false };
        std::atomic<bool> finished{ false };

        BlockingTerrainWorld terrain(root.get(), liveViews, entered, releaseFuture, sawAbort, finished);
        MWWorld::CellPreloader preloader(&resources, nullptr, &terrain, nullptr);
        auto queue = std::make_shared<SceneUtil::WorkQueue>(1);
        preloader.setWorkQueue(queue);

        const std::array<MWWorld::PositionCellGrid, 1> positions1{ { { osg::Vec3f(0.f, 0.f, 0.f),
            osg::Vec4i(-1, -1, 1, 1) } } };
        const std::array<MWWorld::PositionCellGrid, 1> positions2{ { { osg::Vec3f(1000.f, 0.f, 0.f),
            osg::Vec4i(2, 2, 4, 4) } } };

        preloader.setTerrainPreloadPositions(positions1);
        ASSERT_EQ(enteredFuture.wait_for(std::chrono::seconds(2)), std::future_status::ready);

        // Detach the running terrain preload item with a different grid target.
        preloader.setTerrainPreloadPositions(positions2);

        std::thread releaser([&release]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            release.set_value();
        });

        preloader.clear();
        EXPECT_TRUE(finished.load());
        EXPECT_TRUE(sawAbort.load());

        releaser.join();
    }
}
