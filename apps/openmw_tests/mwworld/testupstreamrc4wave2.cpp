#include <gtest/gtest.h>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwclass/misc.hpp>
#include <apps/openmw/mwclass/static.hpp>
#include <apps/openmw/mwmechanics/pathgrid.hpp>
#include <apps/openmw/mwscript/scriptmanagerimp.hpp>
#include <apps/openmw/mwworld/cell.hpp>
#include <apps/openmw/mwworld/cellstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/localscripts.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/esm3/loadpgrd.hpp>
#include <components/esm3/loadscpt.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/readerscache.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/terrain/compositemaprenderer.hpp>

#include <osg/Camera>
#include <osg/GLExtensions>
#include <osg/Geometry>
#include <osg/RenderInfo>
#include <osg/State>
#include <osg/Texture2D>
#include <osgUtil/CullVisitor>

#include "../mwscript/testutils.hpp"

#include <chrono>
#include <memory>
#include <vector>

namespace
{
    // -------------------------------------------------------------------------
    // Wave 2.1: CellStore lazy RefId filter avoids scanning/dirtying non-matching cells
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, CellStoreSearchMissingDoesNotMarkHasStateAndFindsSecondDuplicate)
    {
        MWClass::Static::registerSelf();

        ESM::Static stat;
        stat.blank();
        stat.mId = ESM::RefId::stringRefId("wave2_stat");

        ESM::Cell esmCell;
        esmCell.blank();
        esmCell.mName = "wave2_cell";
        esmCell.mData.mFlags = ESM::Cell::Interior;

        MWWorld::ESMStore store;
        store.insert(stat);

        ESM::ReadersCache readers;
        MWWorld::Cell cell(esmCell);
        MWWorld::CellStore cellStore(std::move(cell), store, readers);
        cellStore.load();

        // Cell loaded with no modifications has mHasState == false.
        ASSERT_FALSE(cellStore.hasState());

        // Searching for an absent RefId must return empty without flipping mHasState.
        EXPECT_TRUE(cellStore.search(ESM::RefId::stringRefId("wave2_absent")).isEmpty());
        EXPECT_FALSE(cellStore.hasState());

        // Insert two duplicates; first is deleted so search must fall through to the second.
        ESM::CellRef ref1;
        ref1.blank();
        ref1.mRefID = stat.mId;
        ref1.mRefNum = ESM::RefNum{ .mIndex = 1, .mContentFile = 0 };
        MWWorld::LiveCellRef<ESM::Static> live1(ref1, &stat);
        live1.mData.setDeletedByContentFile(true);
        cellStore.insert(&live1);

        ESM::CellRef ref2;
        ref2.blank();
        ref2.mRefID = stat.mId;
        ref2.mRefNum = ESM::RefNum{ .mIndex = 2, .mContentFile = 0 };
        MWWorld::LiveCellRef<ESM::Static> live2(ref2, &stat);
        MWWorld::LiveCellRefBase* base2 = cellStore.insert(&live2);

        MWWorld::Ptr found = cellStore.search(stat.mId);
        ASSERT_FALSE(found.isEmpty());
        EXPECT_EQ(found.getBase(), base2);
    }

    // -------------------------------------------------------------------------
    // Wave 2.2: LocalScripts side index preserves iteration order and clear() resets mIter
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, LocalScriptsOrderDuplicateRemovalAndClearResetsIter)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        TestCompilerContext compilerContext;
        MWScript::ScriptManager scriptManager(store, compilerContext, 0);
        env.setESMStore(store);
        env.setScriptManager(scriptManager);
        MWClass::Miscellaneous::registerSelf();

        const ESM::RefId scriptId = ESM::RefId::stringRefId("wave2_local_script");
        const ESM::RefId itemId = ESM::RefId::stringRefId("wave2_local_item");

        ESM::Script script;
        script.mId = scriptId;
        script.blank();
        script.mScriptText = "begin wave2_local_script\nend\n";
        store.insertStatic(script);

        ESM::Miscellaneous item;
        item.blank();
        item.mId = itemId;
        item.mScript = scriptId;
        store.insertStatic(item);

        MWWorld::LocalScripts localScripts(store);

        ESM::CellRef cref;
        cref.blank();
        cref.mRefID = itemId;
        const ESM::Miscellaneous* base = store.get<ESM::Miscellaneous>().find(itemId);
        MWWorld::LiveCellRef<ESM::Miscellaneous> r1(cref, base);
        MWWorld::LiveCellRef<ESM::Miscellaneous> r2(cref, base);
        MWWorld::LiveCellRef<ESM::Miscellaneous> r3(cref, base);
        MWWorld::Ptr p1(&r1);
        MWWorld::Ptr p2(&r2);
        MWWorld::Ptr p3(&r3);

        localScripts.add(scriptId, p1);
        localScripts.add(scriptId, p2);
        localScripts.add(scriptId, p3);
        EXPECT_TRUE(localScripts.isRunning(scriptId, p2));

        // Duplicate add moves p1 to the back.
        localScripts.add(scriptId, p1);
        localScripts.startIteration();
        std::pair<ESM::RefId, MWWorld::Ptr> next;
        ASSERT_TRUE(localScripts.getNext(next));
        EXPECT_EQ(next.second, p2);
        // Removing next-in-line p3 by CellRef* during active iteration advances mIter cleanly to p1.
        localScripts.remove(&p3.getCellRef());
        EXPECT_FALSE(localScripts.isRunning(scriptId, p3));
        ASSERT_TRUE(localScripts.getNext(next));
        EXPECT_EQ(next.second, p1);
        EXPECT_FALSE(localScripts.getNext(next));

        // Clearing while an active iterator is mid-list must reset mIter safely.
        localScripts.startIteration();
        localScripts.clear();
        EXPECT_FALSE(localScripts.isRunning(scriptId, p1));
        EXPECT_FALSE(localScripts.getNext(next));
    }

    // -------------------------------------------------------------------------
    // Wave 2.3: PathgridGraph start==goal contract, A* shortest path, Tarjan SCC
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, PathgridGraphStartEqualsGoalAndDenseScc)
    {
        ESM::Pathgrid pg;
        pg.blank();
        constexpr int kRing = 800;
        pg.mPoints.resize(kRing + 2);
        for (int i = 0; i < kRing; ++i)
            pg.mPoints[i] = ESM::Pathgrid::Point(i * 10, 0, 0);
        pg.mPoints[kRing] = ESM::Pathgrid::Point(0, 1000, 0);
        pg.mPoints[kRing + 1] = ESM::Pathgrid::Point(100, 1000, 0);

        // Strongly connected cycle of kRing nodes + a separate 2-node component.
        for (int i = 0; i < kRing; ++i)
            pg.mEdges.push_back(ESM::Pathgrid::Edge{ static_cast<uint64_t>(i), static_cast<uint64_t>((i + 1) % kRing) });
        pg.mEdges.push_back(ESM::Pathgrid::Edge{ kRing, kRing + 1 });
        pg.mEdges.push_back(ESM::Pathgrid::Edge{ kRing + 1, kRing });

        MWMechanics::PathgridGraph graph(pg);
        EXPECT_TRUE(graph.isPointConnected(0, kRing - 1));
        EXPECT_FALSE(graph.isPointConnected(0, kRing));
        EXPECT_TRUE(graph.isPointConnected(kRing, kRing + 1));

        // AiWander relies on aStarSearch(s, s) returning a 1-element deque containing mPoints[s].
        const auto selfPath = graph.aStarSearch(5, 5);
        ASSERT_EQ(selfPath.size(), 1u);
        EXPECT_EQ(selfPath.front().mX, 50);

        // Disconnected returns empty.
        EXPECT_TRUE(graph.aStarSearch(0, kRing).empty());

        // Forward path 0 -> 1 -> 2 -> 3.
        const auto shortPath = graph.aStarSearch(0, 3);
        ASSERT_EQ(shortPath.size(), 4u);
        EXPECT_EQ(shortPath.front().mX, 0);
        EXPECT_EQ(shortPath.back().mX, 30);
    }

    // -------------------------------------------------------------------------
    // Wave 2.6: LightManagerCullCallback prunes destroyed cameras after grace period
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, LightManagerPrunesDeadCameras)
    {
        SceneUtil::LightSettings settings;
        osg::ref_ptr<SceneUtil::LightManager> lm = new SceneUtil::LightManager(settings);
        lm->setLightingMask(1u);
        lm->setSunlight(std::make_shared<SceneUtil::Light>());

        osg::ref_ptr<SceneUtil::LightManagerCullCallback> cb
            = dynamic_cast<SceneUtil::LightManagerCullCallback*>(lm->getCullCallback());
        ASSERT_NE(cb, nullptr);

        {
            osg::ref_ptr<osg::Camera> ephemeralCam = new osg::Camera();
            ephemeralCam->setProjectionMatrixAsPerspective(60.0, 1.5, 1.0, 1000.0);
            ephemeralCam->setViewMatrix(osg::Matrixd::identity());

            osg::ref_ptr<osgUtil::CullVisitor> cv = new osgUtil::CullVisitor();
            osg::ref_ptr<osgUtil::StateGraph> stateGraph = new osgUtil::StateGraph();
            osg::ref_ptr<osgUtil::RenderStage> stage = new osgUtil::RenderStage();
            osg::ref_ptr<osg::Viewport> viewport = new osg::Viewport(0, 0, 512, 512);
            stage->setViewport(viewport.get());
            stage->setCamera(ephemeralCam.get());
            stage->setInitialViewMatrix(new osg::RefMatrix(osg::Matrixd::identity()));
            cv->setStateGraph(stateGraph.get());
            cv->setRenderStage(stage.get());
            cv->reset();
            cv->setCurrentRenderBin(stage.get());
            cv->setTraversalMask(1u);
            cv->setTraversalNumber(1);
            cv->pushViewport(viewport.get());
            cv->pushProjectionMatrix(new osg::RefMatrix(ephemeralCam->getProjectionMatrix()));
            cv->pushModelViewMatrix(new osg::RefMatrix(osg::Matrixd::identity()), osg::Transform::RELATIVE_RF);

            (*cb)(lm.get(), cv.get());
            EXPECT_EQ(cb->mCache.size(), 1u);
        }

        // Ephemeral camera is destroyed; after 3+ update frames, mCache must prune it.
        lm->update(2);
        lm->update(3);
        lm->update(4);
        lm->update(5);
        EXPECT_EQ(cb->mCache.size(), 0u);
    }

    // -------------------------------------------------------------------------
    // Wave 2.8: CompositeMapRenderer drops FBO-unsupported maps instead of spinning forever
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, CompositeMapRendererDropsFailedFboWithoutSpinning)
    {
        osg::ref_ptr<Terrain::CompositeMapRenderer> renderer = new Terrain::CompositeMapRenderer();
        renderer->setMinimumTimeAvailableForCompile(0.05);

        auto map = std::make_shared<Terrain::CompositeMap>();
        map->mTexture = new osg::Texture2D();
        map->mDrawables.push_back(new osg::Geometry());
        // Hold an external ref on mTexture so referenceCount() > 1 (simulating active TerrainDrawable).
        osg::ref_ptr<osg::Texture2D> keepAlive = map->mTexture;

        renderer->addCompositeMap(map, false);
        ASSERT_EQ(renderer->getCompileSetSize(), 1u);

        osg::ref_ptr<osg::State> state = new osg::State();
        state->setContextID(0);
        osg::ref_ptr<osg::GLExtensions> ext = new osg::GLExtensions(0);
        ext->isFrameBufferObjectSupported = false;
        state->set<osg::GLExtensions>(ext.get());

        osg::RenderInfo renderInfo(state.get(), nullptr);

        const auto t0 = std::chrono::steady_clock::now();
        renderer->drawImplementation(renderInfo);
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0)
                                   .count();

        EXPECT_EQ(renderer->getCompileSetSize(), 0u);
        EXPECT_LT(elapsedMs, 25);
    }
}
