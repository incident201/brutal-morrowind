#include <gtest/gtest.h>

#include <apps/openmw/mwsound/openaloutput.hpp>
#include <apps/openmw/mwsound/sound.hpp>
#include <apps/openmw/mwsound/sounddecoder.hpp>
#include <apps/openmw/mwsound/soundmanagerimp.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/resource/niffilemanager.hpp>
#include <components/sceneutil/cullsafeboundsvisitor.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/testing/util.hpp>
#include <components/vfs/file.hpp>

#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osgUtil/UpdateVisitor>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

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
        SingleChunkEofDecoder()
            : MWSound::SoundDecoder(nullptr)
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
            // while still queuing enough PCM (~60 ms) for OpenAL to play.
            const size_t got = std::min<size_t>(bytes / 2, bytes);
            std::memset(buffer, 0, got);
            mSampleOffset += got / 2;
            return got;
        }

        size_t getSampleOffset() override { return mSampleOffset.load(); }

    private:
        bool mDone = false;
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

        ASSERT_TRUE(output.streamSound(std::make_shared<SingleChunkEofDecoder>(), &shortStream, true));
        // Immediately after queuing a ~60 ms single-chunk stream, isStreamPlaying() must report true.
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
}
