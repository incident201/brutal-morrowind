#include <gtest/gtest.h>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwclass/misc.hpp>
#include <apps/openmw/mwclass/static.hpp>
#include <apps/openmw/mwlua/luamanagerimp.hpp>
#include <apps/openmw/mwmechanics/actor.hpp>
#include <apps/openmw/mwmechanics/aipackage.hpp>
#include <apps/openmw/mwmechanics/pathgrid.hpp>
#include <apps/openmw/mwscript/scriptmanagerimp.hpp>
#include <apps/openmw/mwworld/cell.hpp>
#include <apps/openmw/mwworld/cellstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/localscripts.hpp>
#include <apps/openmw/mwworld/worldimp.hpp>
#include <apps/openmw/mwworld/worldmodel.hpp>
#include <apps/openmw_tests/scopedglcontext.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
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
#include <sstream>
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
        [[maybe_unused]] TestingOpenMW::ScopedGLContext glContext;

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

    // -------------------------------------------------------------------------
    // Wave 2 regression: CellStore::readReferences ReadRefLookup must distinguish
    // same RefNum with different RefId once hash bucket builds (> 16 entries).
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, CellStoreReadReferencesSameRefNumDifferentRefIdDoesNotDuplicate)
    {
        MWBase::Environment env;
        MWWorld::World world{ nullptr, -1, {}, {} };
        MWWorld::ESMStore& store = world.getStore();
        MWWorld::WorldModel& worldModel = world.getWorldModel();
        MWLua::LuaManager luaManager{ nullptr, {} };
        env.setWorld(world);
        env.setESMStore(store);
        env.setWorldModel(worldModel);
        env.setLuaManager(luaManager);
        MWClass::Static::registerSelf();

        ESM::Static statA;
        statA.blank();
        statA.mId = ESM::RefId::stringRefId("wave2_stat_a");
        store.insertStatic(statA);

        ESM::Static statB;
        statB.blank();
        statB.mId = ESM::RefId::stringRefId("wave2_stat_b");
        store.insertStatic(statB);

        ESM::Cell esmCell;
        esmCell.blank();
        esmCell.mName = "wave2_readrefs_cell";
        esmCell.mData.mFlags = ESM::Cell::Interior;

        ESM::ReadersCache readers;
        MWWorld::CellStore cellStore(MWWorld::Cell(esmCell), store, readers);
        cellStore.load();

        const ESM::Static* baseA = store.get<ESM::Static>().find(statA.mId);
        const ESM::Static* baseB = store.get<ESM::Static>().find(statB.mId);

        const ESM::RefId factionId = ESM::RefId::stringRefId("wave2_faction");
        // Insert 18 filler refs + 2 refs sharing the same RefNum with different RefIds.
        for (unsigned int i = 1; i <= 18; ++i)
        {
            ESM::CellRef cref;
            cref.blank();
            cref.mRefID = statA.mId;
            cref.mRefNum = ESM::RefNum{ .mIndex = i, .mContentFile = 0 };
            MWWorld::LiveCellRef<ESM::Static> live(cref, baseA);
            if (i <= 2)
                live.mRef.setFaction(factionId);
            cellStore.insert(&live);
        }
        {
            ESM::CellRef crefA;
            crefA.blank();
            crefA.mRefID = statA.mId;
            crefA.mRefNum = ESM::RefNum{ .mIndex = 999, .mContentFile = 0 };
            MWWorld::LiveCellRef<ESM::Static> liveA(crefA, baseA);
            liveA.mRef.setFaction(factionId);
            cellStore.insert(&liveA);

            ESM::CellRef crefB;
            crefB.blank();
            crefB.mRefID = statB.mId;
            crefB.mRefNum = ESM::RefNum{ .mIndex = 999, .mContentFile = 0 };
            MWWorld::LiveCellRef<ESM::Static> liveB(crefB, baseB);
            liveB.mRef.setFaction(factionId);
            cellStore.insert(&liveB);
        }
        ASSERT_EQ(cellStore.count(), 20u);

        // Serialize all modified references and read them back into the same CellStore
        // after mutating statB's faction so we verify readReferences actually updates statB in place.
        auto stream = std::make_unique<std::stringstream>(std::ios::in | std::ios::out | std::ios::binary);
        {
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.save(*stream);
            writer.startRecord(ESM::REC_CELL);
            cellStore.writeReferences(writer);
            writer.endRecord(ESM::REC_CELL);
        }
        ASSERT_GT(stream->str().size(), 100u);

        MWWorld::Ptr liveBPtr = cellStore.search(statB.mId);
        ASSERT_FALSE(liveBPtr.isEmpty());
        liveBPtr.getCellRef().setFaction(ESM::RefId::stringRefId("wave2_other_faction"));

        ESM::ESMReader reader;
        reader.open(std::move(stream), "wave2_readrefs.ess");
        std::map<int, int> contentFileMap{ { 0, 0 } };
        reader.setContentFileMapping(&contentFileMap);
        ASSERT_TRUE(reader.hasMoreRecs());
        ASSERT_EQ(reader.getRecName().toInt(), ESM::REC_CELL);
        reader.getRecHeader();
        cellStore.readReferences(reader, nullptr);

        // Every OBJE should overwrite its matching (RefNum, RefId) entry without duplicating or dropping statB.
        EXPECT_EQ(cellStore.count(), 20u);
        EXPECT_EQ(liveBPtr.getCellRef().getFaction(), factionId);
    }

    // -------------------------------------------------------------------------
    // Wave 2 regression: Actor::stepHeadTrackTimer preserves stagger phase across
    // frame hitches (duration > interval) without double-firing.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, ActorHeadTrackTimerPreservesPhaseAcrossHitch)
    {
        float t0 = 0.0f;
        float t4 = 4.0f * (0.3f / 16.0f); // 0.075s stagger offset

        // Large 0.5s frame hitch (> 0.3s interval): both fire once on the hitch frame.
        EXPECT_TRUE(MWMechanics::Actor::stepHeadTrackTimer(t0, 0.5f, 0.3f));
        EXPECT_TRUE(MWMechanics::Actor::stepHeadTrackTimer(t4, 0.5f, 0.3f));

        // Next normal 16ms frame: neither must double-fire, and their phases remain distinct.
        EXPECT_FALSE(MWMechanics::Actor::stepHeadTrackTimer(t0, 0.016f, 0.3f));
        EXPECT_FALSE(MWMechanics::Actor::stepHeadTrackTimer(t4, 0.016f, 0.3f));
        EXPECT_GT(std::abs(t0 - t4), 0.05f);
    }

    // -------------------------------------------------------------------------
    // Wave 2/3 regression: LocalScripts ExecutingScope nesting + clearCell + isRunning mismatch
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, LocalScriptsExecutingScopeNestingAndClearCell)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        TestCompilerContext compilerContext;
        MWScript::ScriptManager scriptManager(store, compilerContext, 0);
        env.setESMStore(store);
        env.setScriptManager(scriptManager);
        MWClass::Miscellaneous::registerSelf();

        const ESM::RefId scriptId = ESM::RefId::stringRefId("wave2_scope_script");
        const ESM::RefId otherScriptId = ESM::RefId::stringRefId("wave2_other_script");
        const ESM::RefId itemId = ESM::RefId::stringRefId("wave2_scope_item");

        ESM::Script script;
        script.mId = scriptId;
        script.blank();
        script.mScriptText = "begin wave2_scope_script\nend\n";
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

        ESM::Cell esmCell;
        esmCell.blank();
        esmCell.mName = "wave2_scope_cell";
        esmCell.mData.mFlags = ESM::Cell::Interior;
        ESM::ReadersCache readers;
        MWWorld::CellStore cellStore(MWWorld::Cell(esmCell), store, readers);

        MWWorld::Ptr p1(&r1, &cellStore);
        MWWorld::Ptr p2(&r2, nullptr);
        localScripts.add(scriptId, p1);
        localScripts.add(scriptId, p2);

        EXPECT_TRUE(localScripts.isRunning(scriptId, p1));
        EXPECT_FALSE(localScripts.isRunning(otherScriptId, p1));

        {
            MWWorld::LocalScripts::ExecutingScope outer(localScripts, &p1.getCellRef());
            EXPECT_TRUE(localScripts.isExecuting(&p1.getCellRef()));
            EXPECT_FALSE(localScripts.isExecuting(&p2.getCellRef()));
            {
                MWWorld::LocalScripts::ExecutingScope inner(localScripts, &p2.getCellRef());
                EXPECT_TRUE(localScripts.isExecuting(&p2.getCellRef()));
                EXPECT_FALSE(localScripts.isExecuting(&p1.getCellRef()));
            }
            // Outer executing ref must be restored after inner scope exits.
            EXPECT_TRUE(localScripts.isExecuting(&p1.getCellRef()));
        }
        EXPECT_FALSE(localScripts.isExecuting(&p1.getCellRef()));

        localScripts.clearCell(&cellStore);
        EXPECT_FALSE(localScripts.isRunning(scriptId, p1));
        EXPECT_TRUE(localScripts.isRunning(scriptId, p2));
    }

    // -------------------------------------------------------------------------
    // Wave 2 regression: PathgridGraph A* open-set relaxation skips stale heap entries
    // and clearPathgridGraphCache() runs safely.
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave2, PathgridGraphAStarRelaxationFindsOptimalPathAndClearsCache)
    {
        ESM::Pathgrid pg;
        pg.blank();
        // 0 -> 2 directly via expensive detour node 1, or cheaper via 3 -> 4 -> 2
        // Wait: make 0 -> 1 -> 2 cost 100 + 100 = 200 (pushed early), while 0 -> 3 -> 2 costs 30 + 30 = 60.
        pg.mPoints = {
            ESM::Pathgrid::Point(0, 0, 0),      // 0: start
            ESM::Pathgrid::Point(100, 100, 0),  // 1: high-cost hop to 2
            ESM::Pathgrid::Point(200, 0, 0),    // 2: target
            ESM::Pathgrid::Point(50, 0, 0),     // 3: cheap intermediate
            ESM::Pathgrid::Point(100, 0, 0),    // 4: cheap intermediate
        };
        // Edges: 0->2 direct (cost 200), 0->3 (50), 3->4 (50), 4->2 (100) — actually make 0->1->2 (282) vs 0->3->1->2
        // To trigger relaxing an already-open node (node 4):
        // 0->4 (via (0,0)->(100,100) = 200), 0->3 ((0,0)->(50,0)=50) -> 3->4 (|50-100|+|0-100|=150? same).
        // Use non-collinear coordinates so direct edge 0->4 has Manhattan cost 120, while 0->3->4 has 10+10? No, triangle inequality holds for Manhattan!
        // Instead, node 2 is reached via 0->1->2 AND 0->3->2 where 0->1 has smaller h(1) so 1 expands first, pushing 2,
        // then 3 expands and relaxes 2 with smaller gScore:
        pg.mPoints = {
            ESM::Pathgrid::Point(0, 0, 0),      // 0: start
            ESM::Pathgrid::Point(80, 100, 0),   // 1: dist(0,1)=180, dist(1,2)=120 -> total 300
            ESM::Pathgrid::Point(100, 0, 0),    // 2: goal
            ESM::Pathgrid::Point(20, 0, 0),     // 3: dist(0,3)=20, dist(3,4)=20
            ESM::Pathgrid::Point(40, 0, 0),     // 4: dist(4,2)=60 -> total 100
        };
        pg.mEdges = {
            { 0, 1 }, { 1, 0 },
            { 1, 2 }, { 2, 1 },
            { 0, 3 }, { 3, 0 },
            { 3, 4 }, { 4, 3 },
            { 4, 2 }, { 2, 4 },
        };
        MWMechanics::PathgridGraph graph(pg);
        const auto path = graph.aStarSearch(0, 2);
        ASSERT_EQ(path.size(), 4u);
        EXPECT_EQ(path[0].mX, 0);
        EXPECT_EQ(path[1].mX, 20);
        EXPECT_EQ(path[2].mX, 40);
        EXPECT_EQ(path[3].mX, 100);

        MWMechanics::AiPackage::clearPathgridGraphCache();
    }
}
