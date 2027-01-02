#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwlua/animationbindings.hpp>
#include <apps/openmw/mwlua/context.hpp>
#include <apps/openmw/mwlua/localscripts.hpp>
#include <apps/openmw/mwrender/animation.hpp>
#include <apps/openmw/mwrender/globalmap.hpp>
#include <apps/openmw/mwrender/pingpongcanvas.hpp>
#include <apps/openmw/mwrender/skyutil.hpp>
#include <apps/openmw/mwworld/positioncellgrid.hpp>
#include <apps/openmw/mwworld/scene.hpp>
#include <apps/openmw_tests/scopedglcontext.hpp>

#include <components/esm3/loadcell.hpp>
#include <components/fx/technique.hpp>
#include <components/lua/luastate.hpp>
#include <components/misc/constants.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/batchdrawstate.hpp>
#include <components/sceneutil/mwshadowtechnique.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/shader/removedalphafunc.hpp>
#include <components/testing/util.hpp>

#include <osg/Array>
#include <osg/Callback>
#include <osg/Camera>
#include <osg/GLExtensions>
#include <osg/Group>
#include <osg/Image>
#include <osg/OcclusionQueryNode>
#include <osg/State>
#include <osg/Texture2D>
#include <osg/VertexArrayState>
#include <osgUtil/CullVisitor>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_set>
#include <vector>

namespace
{
    class BinaryWriter
    {
    public:
        void writeRaw(std::string_view text) { mData.append(text.data(), text.size()); }

        template <typename T>
        void write(T value)
        {
            static_assert(std::is_trivially_copyable_v<T>);
            const auto offset = mData.size();
            mData.resize(offset + sizeof(T));
            std::memcpy(mData.data() + offset, &value, sizeof(T));
        }

        void writeSizedString(std::string_view text)
        {
            write<std::uint32_t>(static_cast<std::uint32_t>(text.size()));
            writeRaw(text);
        }

        std::string take() { return std::move(mData); }

    private:
        std::string mData;
    };

    void writeNiNode(BinaryWriter& out, std::string_view name, const std::vector<std::int32_t>& children)
    {
        out.writeSizedString("NiNode");
        // NiObjectNET
        out.writeSizedString(name);
        out.write<std::int32_t>(-1); // mExtra
        out.write<std::int32_t>(-1); // mController
        // NiAVObject (v4.0.0.2)
        out.write<std::uint16_t>(0); // mFlags
        out.write<float>(0.f);
        out.write<float>(0.f);
        out.write<float>(0.f); // mTranslation
        // Identity 3x3 rotation
        const float identity[9] = { 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f };
        for (float v : identity)
            out.write<float>(v);
        out.write<float>(1.f); // mScale
        out.write<float>(0.f);
        out.write<float>(0.f);
        out.write<float>(0.f); // mVelocity
        out.write<std::uint32_t>(0); // mProperties
        out.write<std::int32_t>(0); // hasBounds (4-byte bool in v4.0.0.2)
        // NiNode
        out.write<std::uint32_t>(static_cast<std::uint32_t>(children.size()));
        for (std::int32_t child : children)
            out.write<std::int32_t>(child);
        out.write<std::uint32_t>(0); // mEffects
    }

    std::string makeMinimalSkeletonNif()
    {
        BinaryWriter out;
        out.writeRaw("NetImmerse File Format, Version 4.0.0.2\n");
        out.write<std::uint32_t>(0x04000002u);
        out.write<std::uint32_t>(2u); // 2 records: Root + Bip01
        writeNiNode(out, "Root", { 1 });
        writeNiNode(out, "Bip01", {});
        out.write<std::uint32_t>(1u); // 1 root
        out.write<std::int32_t>(0);
        return out.take();
    }

    std::string makeMinimalIdleKf()
    {
        BinaryWriter out;
        out.writeRaw("NetImmerse File Format, Version 4.0.0.2\n");
        out.write<std::uint32_t>(0x04000002u);
        out.write<std::uint32_t>(5u);

        // Record 0: NiSequenceStreamHelper (NiObjectNET)
        out.writeSizedString("NiSequenceStreamHelper");
        out.writeSizedString("Bip01");
        out.write<std::int32_t>(1); // mExtra -> NiTextKeyExtraData
        out.write<std::int32_t>(3); // mController -> NiKeyframeController

        // Record 1: NiTextKeyExtraData
        out.writeSizedString("NiTextKeyExtraData");
        out.write<std::int32_t>(2); // mNext -> NiStringExtraData
        out.write<std::uint32_t>(0); // mRecordSize
        out.write<std::uint32_t>(5u); // 5 text keys
        out.write<float>(0.0f);
        out.writeSizedString("idle: start");
        out.write<float>(0.0f);
        out.writeSizedString("idle: loop start");
        out.write<float>(0.5f);
        out.writeSizedString("idle: ping");
        out.write<float>(1.0f);
        out.writeSizedString("idle: loop stop");
        out.write<float>(1.0f);
        out.writeSizedString("idle: stop");

        // Record 2: NiStringExtraData
        out.writeSizedString("NiStringExtraData");
        out.write<std::int32_t>(-1); // mNext
        out.write<std::uint32_t>(0); // mRecordSize
        out.writeSizedString("Bip01");

        // Record 3: NiKeyframeController
        out.writeSizedString("NiKeyframeController");
        out.write<std::int32_t>(-1); // mNext
        out.write<std::uint16_t>(0x0008u); // mFlags (active)
        out.write<float>(1.0f); // mFrequency
        out.write<float>(0.0f); // mPhase
        out.write<float>(0.0f); // mTimeStart
        out.write<float>(1.0f); // mTimeStop
        out.write<std::int32_t>(-1); // mTarget
        out.write<std::int32_t>(4); // mData -> NiKeyframeData

        // Record 4: NiKeyframeData (empty key maps)
        out.writeSizedString("NiKeyframeData");
        out.write<std::uint32_t>(0u); // mRotations
        out.write<std::uint32_t>(0u); // mTranslations
        out.write<std::uint32_t>(0u); // mScales

        out.write<std::uint32_t>(1u); // 1 root
        out.write<std::int32_t>(0);
        return out.take();
    }

    class TestAnimation : public MWRender::Animation
    {
    public:
        TestAnimation(osg::ref_ptr<osg::Group> parentNode, Resource::ResourceSystem* resourceSystem)
            : MWRender::Animation(MWWorld::Ptr(), std::move(parentNode), resourceSystem)
        {
        }

        void loadRoot(const std::string& model) { setObjectRoot(model, false, false, false); }

        void loadAnimSource(VFS::Path::NormalizedView kf, const std::string& baseModel)
        {
            addSingleAnimSource(kf, baseModel);
        }

        void clearSources() { clearAnimSources(); }

        osg::Node* accumRoot() const { return mAccumRoot.get(); }
        const void* resetAccumRootCallbackPtr() const { return mResetAccumRootCallback.get(); }
    };

    class CountingTextKeyListener final : public MWRender::Animation::TextKeyListener
    {
    public:
        void handleTextKey(
            std::string_view /*groupname*/, SceneUtil::TextKeyMap::ConstIterator key, const SceneUtil::TextKeyMap&) override
        {
            ++mTotalKeys;
            if (key->second == "idle: ping")
                ++mPingCount;
        }

        std::uint32_t mTotalKeys = 0;
        std::uint32_t mPingCount = 0;
    };

    class SentinelUpdateCallback final : public osg::Callback
    {
    public:
        bool run(osg::Object* object, osg::Object* data) override { return traverse(object, data); }
    };

    bool hasCallbackInChain(const osg::Callback* head, const osg::Callback* target)
    {
        for (const osg::Callback* cb = head; cb != nullptr; cb = cb->getNestedCallback())
            if (cb == target)
                return true;
        return false;
    }

    class TestGlobalMap : public MWRender::GlobalMap
    {
    public:
        TestGlobalMap(osg::Group* root, const std::shared_ptr<SceneUtil::WorkQueue>& workQueue, int width, int height)
            : MWRender::GlobalMap(root, workQueue)
        {
            mWidth = width;
            mHeight = height;
        }

        void setOverlayImage(osg::ref_ptr<osg::Image> image) { mOverlayImage = std::move(image); }
        osg::Image* overlayImage() const { return mOverlayImage.get(); }
    };

    // -------------------------------------------------------------------------
    // #8899: Lua animation bindings must reject inf/NaN/negative speed and
    // non-finite startPoint before queueing or playing animations.
    // -------------------------------------------------------------------------
    TEST(UpstreamRenderFixes, LuaAnimationBindingsRejectInvalidSpeedAndStartPoint)
    {
        MWBase::Environment env;
        LuaUtil::LuaState luaState(nullptr, nullptr);
        MWLua::Context context;
        context.mType = MWLua::Context::Local;
        context.mLua = &luaState;

        sol::state_view lua = luaState.unsafeState();
        lua["anim"] = MWLua::initAnimationPackage(context);
        lua["selfObj"] = MWLua::SelfObject(MWLua::LObject(MWLua::ObjectId{ 1, 0 }));

        const char* badCalls[] = {
            "anim.playQueued(selfObj, 'idle', { speed = math.huge })",
            "anim.playQueued(selfObj, 'idle', { speed = -math.huge })",
            "anim.playQueued(selfObj, 'idle', { speed = 0/0 })",
            "anim.playQueued(selfObj, 'idle', { speed = -1.0 })",
            "anim.playBlended(selfObj, 'idle', { speed = math.huge })",
            "anim.playBlended(selfObj, 'idle', { speed = -math.huge })",
            "anim.playBlended(selfObj, 'idle', { speed = 0/0 })",
            "anim.playBlended(selfObj, 'idle', { speed = -0.5 })",
            "anim.playBlended(selfObj, 'idle', { startPoint = math.huge })",
            "anim.playBlended(selfObj, 'idle', { startPoint = -math.huge })",
            "anim.playBlended(selfObj, 'idle', { startPoint = 0/0 })",
            "anim.setSpeed(selfObj, 'idle', math.huge)",
            "anim.setSpeed(selfObj, 'idle', 0/0)",
            "anim.setSpeed(selfObj, 'idle', -2.0)",
        };

        for (const char* script : badCalls)
        {
            sol::protected_function_result result = lua.safe_script(script, sol::script_pass_on_error);
            ASSERT_FALSE(result.valid()) << "Expected error for: " << script;
            const sol::error err = result;
            EXPECT_NE(std::string_view(err.what()).find("finite"), std::string_view::npos)
                << "Unexpected error for " << script << ": " << err.what();
        }
    }

    // -------------------------------------------------------------------------
    // #8899: MWRender::Animation rejects non-finite/negative speed and bounds
    // loop iterations for extreme finite speeds without breaking normal keys.
    // -------------------------------------------------------------------------
    TEST(UpstreamRenderFixes, AnimationHardensAgainstInvalidAndExtremeSpeeds)
    {
        MWBase::Environment env;
        TestingOpenMW::VFSTestFile nifFile(makeMinimalSkeletonNif());
        TestingOpenMW::VFSTestFile kfFile(makeMinimalIdleKf());
        constexpr VFS::Path::NormalizedView nifPath("meshes/test_anim_root.nif");
        constexpr VFS::Path::NormalizedView kfPath("meshes/test_anim_root.kf");
        const auto vfs = TestingOpenMW::createTestVFS({ { nifPath, &nifFile }, { kfPath, &kfFile } });
        Resource::ResourceSystem resources(vfs.get(), 1.0, nullptr);

        osg::ref_ptr<osg::Group> parent = new osg::Group;
        TestAnimation anim(parent, &resources);
        anim.loadRoot("meshes/test_anim_root.nif");
        anim.loadAnimSource(kfPath, "meshes/test_anim_root.nif");
        ASSERT_TRUE(anim.hasAnimation("idle"));

        CountingTextKeyListener listener;
        anim.setTextKeyListener(&listener);

        const float inf = std::numeric_limits<float>::infinity();
        const float nan = std::numeric_limits<float>::quiet_NaN();

        // play() must ignore non-finite/negative speed or non-finite startPoint.
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, inf, "start", "stop", 0.f, 100);
        EXPECT_FALSE(anim.isPlaying("idle"));
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, nan, "start", "stop", 0.f, 100);
        EXPECT_FALSE(anim.isPlaying("idle"));
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, -1.f, "start", "stop", 0.f, 100);
        EXPECT_FALSE(anim.isPlaying("idle"));
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, 1.f, "start", "stop", nan, 100);
        EXPECT_FALSE(anim.isPlaying("idle"));

        // Normal playback delivers text keys cleanly.
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f,
            std::numeric_limits<std::uint32_t>::max(), true);
        ASSERT_TRUE(anim.isPlaying("idle"));

        // adjustSpeedMult must reject invalid values without clobbering valid speed.
        anim.adjustSpeedMult("idle", inf);
        anim.adjustSpeedMult("idle", nan);
        anim.adjustSpeedMult("idle", -3.f);
        float speed = 0.f;
        ASSERT_TRUE(anim.getInfo("idle", nullptr, &speed, nullptr));
        EXPECT_FLOAT_EQ(speed, 1.f);

        // Normal realistic advance (2.25s = 2 full loops + 0.25s) delivers exactly 2 pings.
        anim.runAnimation(2.25f);
        EXPECT_EQ(listener.mPingCount, 2u);

        // Non-finite or negative durations must not advance or hang.
        const float timeBefore = anim.getCurrentTime("idle");
        anim.runAnimation(inf);
        anim.runAnimation(nan);
        anim.runAnimation(-1.f);
        EXPECT_FLOAT_EQ(anim.getCurrentTime("idle"), timeBefore);

        // Extreme finite speed with max loop count must fast-forward in bounded iterations.
        listener.mTotalKeys = 0;
        listener.mPingCount = 0;
        anim.adjustSpeedMult("idle", 1e9f);
        anim.runAnimation(1.0f);
        EXPECT_LT(listener.mPingCount, 32u);
        EXPECT_LT(listener.mTotalKeys, 256u);
    }

    // -------------------------------------------------------------------------
    // !5899: Animation::setObjectRoot() must reset mResetAccumRootCallback so
    // callbacks nested after it on the old root never leak onto the new root.
    // -------------------------------------------------------------------------
    TEST(UpstreamRenderFixes, SetObjectRootResetsAccumRootCallback)
    {
        MWBase::Environment env;
        TestingOpenMW::VFSTestFile nifFile(makeMinimalSkeletonNif());
        TestingOpenMW::VFSTestFile kfFile(makeMinimalIdleKf());
        constexpr VFS::Path::NormalizedView nifPath("meshes/test_accum_root.nif");
        constexpr VFS::Path::NormalizedView kfPath("meshes/test_accum_root.kf");
        const auto vfs = TestingOpenMW::createTestVFS({ { nifPath, &nifFile }, { kfPath, &kfFile } });
        Resource::ResourceSystem resources(vfs.get(), 1.0, nullptr);

        osg::ref_ptr<osg::Group> parent = new osg::Group;
        TestAnimation anim(parent, &resources);
        anim.loadRoot("meshes/test_accum_root.nif");
        anim.loadAnimSource(kfPath, "meshes/test_accum_root.nif");
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f, 0);

        osg::ref_ptr<osg::Node> oldAccumRoot = anim.accumRoot();
        const void* const oldResetCb = anim.resetAccumRootCallbackPtr();
        ASSERT_NE(oldAccumRoot.get(), nullptr);
        ASSERT_NE(oldResetCb, nullptr);

        // Attach a sentinel callback after mResetAccumRootCallback on the old accumulation root.
        osg::ref_ptr<SentinelUpdateCallback> sentinel = new SentinelUpdateCallback;
        oldAccumRoot->addUpdateCallback(sentinel);
        ASSERT_TRUE(hasCallbackInChain(oldAccumRoot->getUpdateCallback(), sentinel.get()));

        // Rebuild the object root; mResetAccumRootCallback must be reset and the old sentinel must not carry over.
        anim.clearSources();
        anim.loadRoot("meshes/test_accum_root.nif");
        EXPECT_EQ(anim.resetAccumRootCallbackPtr(), nullptr);

        anim.loadAnimSource(kfPath, "meshes/test_accum_root.nif");
        anim.play("idle", MWRender::AnimPriority(1), MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f, 0);

        osg::Node* const newAccumRoot = anim.accumRoot();
        const void* const newResetCb = anim.resetAccumRootCallbackPtr();
        ASSERT_NE(newAccumRoot, nullptr);
        ASSERT_NE(newResetCb, nullptr);
        EXPECT_NE(newAccumRoot, oldAccumRoot.get());
        EXPECT_NE(newResetCb, oldResetCb);
        EXPECT_FALSE(hasCallbackInChain(newAccumRoot->getUpdateCallback(), sentinel.get()));
    }

    // -------------------------------------------------------------------------
    // #9499: Exterior teleport doors populate exteriorPositions for terrain
    // preloading, while interior doors and foreign worldspaces do not.
    // -------------------------------------------------------------------------
    TEST(UpstreamRenderFixes, ExteriorTeleportDoorPopulatesTerrainPreloadPositions)
    {
        std::vector<MWWorld::PositionCellGrid> exteriorPositions;
        const ESM::RefId defaultWorldspace = ESM::Cell::sDefaultWorldspaceId;
        const ESM::RefId esm4Worldspace = ESM::RefId::stringRefId("esm4_tamriel");

        // Interior door must not append terrain preload position.
        EXPECT_FALSE(MWWorld::Scene::appendExteriorDoorTerrainPreload(
            exteriorPositions, osg::Vec3f(100.f, 200.f, 0.f), false, osg::Vec2i(0, 0), defaultWorldspace, defaultWorldspace));
        EXPECT_TRUE(exteriorPositions.empty());

        // Exterior door in mismatched worldspace must not append against another terrain's worldspace.
        EXPECT_FALSE(MWWorld::Scene::appendExteriorDoorTerrainPreload(
            exteriorPositions, osg::Vec3f(100.f, 200.f, 0.f), true, osg::Vec2i(1, 2), esm4Worldspace, defaultWorldspace));
        EXPECT_TRUE(exteriorPositions.empty());

        // Exterior door in matching ESM3 worldspace appends expected position and cell bounds.
        const osg::Vec3f destPos(-12000.f, 20000.f, 512.f);
        const osg::Vec2i destCell(-2, 2);
        ASSERT_TRUE(MWWorld::Scene::appendExteriorDoorTerrainPreload(
            exteriorPositions, destPos, true, destCell, defaultWorldspace, defaultWorldspace));
        ASSERT_EQ(exteriorPositions.size(), 1u);
        EXPECT_EQ(exteriorPositions[0].mPosition, destPos);
        EXPECT_EQ(exteriorPositions[0].mCellBounds,
            osg::Vec4i(destCell.x() - Constants::CellGridRadius, destCell.y() - Constants::CellGridRadius,
                destCell.x() + Constants::CellGridRadius + 1, destCell.y() + Constants::CellGridRadius + 1));

        // Exterior door in matching ESM4 worldspace uses ESM4CellGridRadius.
        const osg::Vec3f esm4Pos(4096.f, -4096.f, 64.f);
        const osg::Vec2i esm4Cell(1, -1);
        ASSERT_TRUE(MWWorld::Scene::appendExteriorDoorTerrainPreload(
            exteriorPositions, esm4Pos, true, esm4Cell, esm4Worldspace, esm4Worldspace));
        ASSERT_EQ(exteriorPositions.size(), 2u);
        EXPECT_EQ(exteriorPositions[1].mPosition, esm4Pos);
        EXPECT_EQ(exteriorPositions[1].mCellBounds,
            osg::Vec4i(esm4Cell.x() - Constants::ESM4CellGridRadius, esm4Cell.y() - Constants::ESM4CellGridRadius,
                esm4Cell.x() + Constants::ESM4CellGridRadius + 1, esm4Cell.y() + Constants::ESM4CellGridRadius + 1));
    }

    TEST(UpstreamRenderFixes, InitialFboCreationConsumesPendingRebuild)
    {
        using Canvas = MWRender::PingPongCanvas;
        std::atomic<bool> dirty{ true };
        EXPECT_TRUE(Canvas::needsFboRebuild(0, dirty));
        EXPECT_FALSE(Canvas::needsFboRebuild(1, dirty));
        dirty.store(true);
        EXPECT_TRUE(Canvas::needsFboRebuild(1, dirty));
        EXPECT_FALSE(Canvas::needsFboRebuild(1, dirty));
        EXPECT_TRUE(Canvas::needsFboRebuild(0, dirty));
    }

    // -------------------------------------------------------------------------
    // #9446: GlobalMap::clear() and read()'s image adoption must never mutate
    // an osg::Image buffer still owned by a live Texture2D / DrawThread.
    // -------------------------------------------------------------------------
    TEST(UpstreamRenderFixes, PostProcessingCanvasesHaveIndependentMutableState)
    {
        Fx::DispatchArray source(1);
        osg::ref_ptr<osg::Texture2D> texture = new osg::Texture2D;
        auto& root = *source.front().mRootStateSet;
        root.addUniform(new osg::Uniform("intensity", 0.25f));
        root.setTextureAttribute(0, texture);

        Fx::DispatchArray first(source);
        Fx::DispatchArray second(1);
        second = source;
        auto& draw = *first.front().mRootStateSet;
        auto& cull = *second.front().mRootStateSet;
        EXPECT_NE(&draw, &root);
        EXPECT_NE(&cull, &root);
        ASSERT_NE(cull.getUniform("intensity"), nullptr);
        ASSERT_NE(draw.getUniform("intensity"), nullptr);
        EXPECT_NE(cull.getUniform("intensity"), draw.getUniform("intensity"));
        cull.getUniform("intensity")->set(0.75f);
        draw.setTextureAttribute(0, new osg::Texture2D);
        float value = 0.f;
        ASSERT_TRUE(draw.getUniform("intensity")->get(value));
        EXPECT_FLOAT_EQ(value, 0.25f);
        EXPECT_EQ(cull.getTextureAttribute(0, osg::StateAttribute::TEXTURE), texture.get());
        EXPECT_EQ(root.getTextureAttribute(0, osg::StateAttribute::TEXTURE), texture.get());
    }

    TEST(UpstreamRenderFixes, ShadowCameraRejectsDisjointAndCollapsedBounds)
    {
        osg::ref_ptr<osgUtil::CullVisitor> visitor = new osgUtil::CullVisitor;
        visitor->setComputeNearFarMode(osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR);
        visitor->pushViewport(new osg::Viewport(0, 0, 800, 600));
        visitor->pushProjectionMatrix(new osg::RefMatrix(osg::Matrix::perspective(60., 1., 0.1, 100.)));
        visitor->pushModelViewMatrix(new osg::RefMatrix, osg::Transform::ABSOLUTE_RF);
        SceneUtil::MWShadowTechnique::Frustum frustum(visitor, 0.1, 100.);
        frustum.init();
        visitor->popModelViewMatrix();
        visitor->popProjectionMatrix();
        visitor->popViewport();

        osg::ref_ptr<SceneUtil::MWShadowTechnique> shadows = new SceneUtil::MWShadowTechnique;
        osg::ref_ptr<osg::Camera> camera = new osg::Camera;
        std::vector<osg::Plane> planes;
        for (const auto& projection : { osg::Matrixd::ortho(1000., 1010., -100., 100., 0.1, 100.),
                 osg::Matrixd::scale(0., 1., 1.) })
        {
            camera->setProjectionMatrix(projection);
            EXPECT_FALSE(shadows->cropShadowCameraToMainFrustum(frustum, camera, 1., 10., planes));
            EXPECT_EQ(camera->getProjectionMatrix(), projection);
            EXPECT_TRUE(planes.empty());
        }

        camera->setProjectionMatrixAsOrtho(-100., 100., -100., 100., 0.1, 100.);
        EXPECT_TRUE(shadows->cropShadowCameraToMainFrustum(frustum, camera, 1., 10., planes));
        EXPECT_EQ(planes.size(), 5u);
        EXPECT_TRUE(camera->getProjectionMatrix().valid());
    }

    TEST(UpstreamRenderFixes, GlobalMapClearAndCloneDoNotMutateSubmittedTextureImage)
    {
        osg::ref_ptr<osg::Group> root = new osg::Group;
        auto workQueue = std::make_shared<SceneUtil::WorkQueue>(0);
        constexpr int width = 16;
        constexpr int height = 16;
        TestGlobalMap map(root, workQueue, width, height);

        // Simulate an image decoded by GlobalMap::read() and attached to a live RTT Texture2D.
        osg::ref_ptr<osg::Image> submittedToTexture = MWRender::GlobalMap::createEmptyOverlayImage(width, height);
        std::memset(submittedToTexture->data(), 0x5A, submittedToTexture->getTotalSizeInBytes());
        osg::ref_ptr<osg::Texture2D> liveTexture = new osg::Texture2D;
        liveTexture->setImage(submittedToTexture);

        // Adopting the image for CPU state must deep-copy so Texture2D and mOverlayImage never alias.
        osg::ref_ptr<osg::Image> cpuCopy = MWRender::GlobalMap::cloneOverlayImage(*submittedToTexture);
        ASSERT_NE(cpuCopy.get(), submittedToTexture.get());
        ASSERT_NE(cpuCopy->data(), submittedToTexture->data());
        ASSERT_EQ(cpuCopy->getTotalSizeInBytes(), submittedToTexture->getTotalSizeInBytes());
        EXPECT_EQ(std::memcmp(cpuCopy->data(), submittedToTexture->data(), cpuCopy->getTotalSizeInBytes()), 0);

        // Even if an external reference still holds mOverlayImage when clear() runs,
        // clear() must allocate a fresh zeroed image rather than memset()ing the old buffer in place.
        map.setOverlayImage(submittedToTexture);
        map.clear();

        osg::Image* const cleared = map.overlayImage();
        ASSERT_NE(cleared, nullptr);
        EXPECT_NE(cleared, submittedToTexture.get());
        EXPECT_NE(cleared->data(), submittedToTexture->data());
        ASSERT_EQ(cleared->getTotalSizeInBytes(), submittedToTexture->getTotalSizeInBytes());

        // The newly allocated overlay image must be all zeros.
        for (unsigned int i = 0; i < cleared->getTotalSizeInBytes(); ++i)
            ASSERT_EQ(cleared->data()[i], 0u);

        // The previously submitted texture image buffer must remain completely untouched.
        for (unsigned int i = 0; i < submittedToTexture->getTotalSizeInBytes(); ++i)
            ASSERT_EQ(submittedToTexture->data()[i], 0x5Au);
    }

    TEST(UpstreamRenderFixes, RemovedAlphaFuncGetInstanceIsThreadSafe)
    {
        constexpr std::size_t kFuncCount = GL_ALWAYS - GL_NEVER + 1;
        constexpr int kNumThreads = 8;
        constexpr int kIterations = 500;

        std::atomic<int> ready{ 0 };
        std::atomic<bool> start{ false };
        std::array<std::array<const Shader::RemovedAlphaFunc*, kFuncCount>, kNumThreads> seen{};
        std::vector<std::thread> threads;
        threads.reserve(kNumThreads);

        for (int t = 0; t < kNumThreads; ++t)
        {
            threads.emplace_back([t, &ready, &start, &seen] {
                ready.fetch_add(1, std::memory_order_acq_rel);
                while (!start.load(std::memory_order_acquire))
                    std::this_thread::yield();

                for (int iter = 0; iter < kIterations; ++iter)
                {
                    for (GLenum func = GL_NEVER; func <= GL_ALWAYS; ++func)
                    {
                        const std::size_t idx = static_cast<std::size_t>(func - GL_NEVER);
                        osg::ref_ptr<Shader::RemovedAlphaFunc> inst = Shader::RemovedAlphaFunc::getInstance(func);
                        ASSERT_NE(inst.get(), nullptr);
                        EXPECT_EQ(inst->getFunction(), static_cast<osg::AlphaFunc::ComparisonFunction>(func));
                        if (iter == 0)
                            seen[t][idx] = inst.get();
                        else
                            EXPECT_EQ(seen[t][idx], inst.get());
                    }
                }
            });
        }

        while (ready.load(std::memory_order_acquire) < kNumThreads)
            std::this_thread::yield();
        start.store(true, std::memory_order_release);

        for (std::thread& th : threads)
            th.join();

        std::unordered_set<const Shader::RemovedAlphaFunc*> uniqueInstances;
        for (std::size_t idx = 0; idx < kFuncCount; ++idx)
        {
            const Shader::RemovedAlphaFunc* expected = seen[0][idx];
            ASSERT_NE(expected, nullptr);
            uniqueInstances.insert(expected);
            for (int t = 1; t < kNumThreads; ++t)
                EXPECT_EQ(seen[t][idx], expected);
        }
        EXPECT_EQ(uniqueInstances.size(), kFuncCount);
    }

    TEST(UpstreamRenderFixes, VertexArrayStateVboFlagAndAttributeCleanup)
    {
        [[maybe_unused]] TestingOpenMW::ScopedGLContext glContext;

        class TestVboState : public osg::State
        {
        public:
            void setVboSupported(bool supported) { _isVertexBufferObjectSupported = supported; }
        };

        struct CountingArrayDispatch final : osg::VertexArrayState::ArrayDispatch
        {
            const char* className() const override { return "CountingArrayDispatch"; }
            void disable(osg::State&) override { ++disableCount; }
            int disableCount = 0;
        };

        static std::vector<std::pair<GLenum, GLuint>>* sBindLog = nullptr;
        auto spyBindBuffer = +[](GLenum target, GLuint buffer) {
            if (sBindLog)
                sBindLog->emplace_back(target, buffer);
        };
        std::vector<std::pair<GLenum, GLuint>> bindLog;
        sBindLog = &bindLog;
        struct ClearLogGuard
        {
            ~ClearLogGuard() { sBindLog = nullptr; }
        } clearGuard;

        osg::ref_ptr<TestVboState> state = new TestVboState();
        state->setContextID(0);
        osg::ref_ptr<osg::GLExtensions> ext = new osg::GLExtensions(0);
        ext->isBufferObjectSupported = true;
        ext->glBindBuffer = spyBindBuffer;
        state->set<osg::GLExtensions>(ext.get());
        state->setVboSupported(true);

        osg::ref_ptr<osg::VertexArrayState> vas = new osg::VertexArrayState(state.get());
        state->setCurrentVertexArrayState(vas.get());

        // Simulate CompositeMapRenderer leaking VBO-disabled state into VertexArrayState, then restore via production helper.
        vas->setVertexBufferObjectSupported(false);
        EXPECT_FALSE(vas->isVertexBufferObjectSupported());
        SceneUtil::BatchVertexArrayUtil::restoreVboSupport(*state, *vas);
        EXPECT_TRUE(vas->isVertexBufferObjectSupported());

        // Non-shrinking texcoord dispatcher growth guard via production helper.
        vas->assignTexCoordArrayDispatcher(2);
        EXPECT_EQ(vas->_texCoordArrays.size(), 2u);
        SceneUtil::BatchVertexArrayUtil::ensureTexCoordUnits(*vas, 8);
        EXPECT_EQ(vas->_texCoordArrays.size(), 8u);

        vas->assignTexCoordArrayDispatcher(12);
        EXPECT_EQ(vas->_texCoordArrays.size(), 12u);
        SceneUtil::BatchVertexArrayUtil::ensureTexCoordUnits(*vas, 8);
        EXPECT_EQ(vas->_texCoordArrays.size(), 12u);

        // Null VBO/EBO fallback must issue raw glBindBuffer(..., 0) even when OSG's cached VBO/EBO is already null
        // (e.g. after BatchStream::skin().ensureUploaded() bound a raw streaming VBO behind OSG's back).
        bindLog.clear();
        SceneUtil::BatchVertexArrayUtil::bindOrUnbindVbo(*state, *vas, nullptr);
        ASSERT_EQ(bindLog.size(), 1u);
        EXPECT_EQ(bindLog[0].first, GL_ARRAY_BUFFER_ARB);
        EXPECT_EQ(bindLog[0].second, 0u);

        bindLog.clear();
        SceneUtil::BatchVertexArrayUtil::bindOrUnbindEbo(*state, *vas, nullptr);
        ASSERT_EQ(bindLog.size(), 1u);
        EXPECT_EQ(bindLog[0].first, GL_ELEMENT_ARRAY_BUFFER_ARB);
        EXPECT_EQ(bindLog[0].second, 0u);

        // cleanup() must disable active vertex attributes and unbind both EBO and VBO to 0.
        osg::ref_ptr<CountingArrayDispatch> dispatch = new CountingArrayDispatch;
        osg::ref_ptr<osg::Vec3Array> dummyArray = new osg::Vec3Array;
        dispatch->array = dummyArray.get();
        dispatch->modifiedCount = 7;
        dispatch->active = true;
        vas->_activeDispatchers.push_back(dispatch.get());

        bindLog.clear();
        SceneUtil::BatchVertexArrayUtil::cleanup(*state, *vas);
        EXPECT_EQ(dispatch->disableCount, 1);
        EXPECT_FALSE(dispatch->active);
        EXPECT_EQ(dispatch->array, nullptr);
        EXPECT_EQ(dispatch->modifiedCount, 0xffffffffu);
        EXPECT_TRUE(vas->_activeDispatchers.empty());
        EXPECT_TRUE(vas->_previous_activeDispatchers.empty());
        ASSERT_GE(bindLog.size(), 2u);
        EXPECT_EQ(bindLog[bindLog.size() - 2].first, GL_ELEMENT_ARRAY_BUFFER_ARB);
        EXPECT_EQ(bindLog[bindLog.size() - 2].second, 0u);
        EXPECT_EQ(bindLog[bindLog.size() - 1].first, GL_ARRAY_BUFFER_ARB);
        EXPECT_EQ(bindLog[bindLog.size() - 1].second, 0u);
    }

    TEST(UpstreamRenderFixes, OcclusionCallbackPrunesExpiredCameras)
    {
        class TestOcclusionCallback : public MWRender::OcclusionCallback
        {
        public:
            using OcclusionCallback::OcclusionCallback;
            float query(osg::Camera* camera) { return getVisibleRatio(camera); }
            std::size_t trackedCount() const { return getTrackedCameraCount(); }
        };

        MWBase::Environment env;
        env.setFrameDuration(0.1f);

        osg::ref_ptr<osg::OcclusionQueryNode> visible = new osg::OcclusionQueryNode;
        osg::ref_ptr<osg::OcclusionQueryNode> total = new osg::OcclusionQueryNode;
        TestOcclusionCallback callback(visible, total);

        osg::ref_ptr<osg::Camera> liveCamera = new osg::Camera;
        {
            osg::ref_ptr<osg::Camera> tempCamera1 = new osg::Camera;
            osg::ref_ptr<osg::Camera> tempCamera2 = new osg::Camera;
            EXPECT_FLOAT_EQ(callback.query(tempCamera1.get()), 0.f);
            EXPECT_FLOAT_EQ(callback.query(tempCamera2.get()), 0.f);
            EXPECT_FLOAT_EQ(callback.query(liveCamera.get()), 0.f);
            EXPECT_EQ(callback.trackedCount(), 3u);
        }

        // After tempCamera1 and tempCamera2 are destroyed, the next query must prune expired observers.
        EXPECT_FLOAT_EQ(callback.query(liveCamera.get()), 0.f);
        EXPECT_EQ(callback.trackedCount(), 1u);

        // Null camera must not be tracked.
        EXPECT_FLOAT_EQ(callback.query(nullptr), 0.f);
        EXPECT_EQ(callback.trackedCount(), 1u);
    }
}
