#include "liquiddiagnostics.hpp"

#include <cstdlib>
#include <format>
#include <iomanip>

#include <MyGUI_Gui.h>
#include <MyGUI_TextBox.h>

#include <components/liquid/experiment.hpp>
#include <components/liquid/projection.hpp>

#include "liquidrenderer.hpp"

namespace MWRender
{
    namespace
    {
        constexpr char panelName[] = "BrutalLiquidStats";
        constexpr char textName[] = "BrutalLiquidStatsText";

        template <class First, class... Fields>
        void row(std::ostream& out, First first, Fields... fields)
        {
            out << first;
            ((out << ',' << fields), ...);
            out << '\n';
        }

        void trace(std::ofstream& output, const char* name, const char* header)
        {
            if (const char* path = std::getenv(name); path && *path)
            {
                output.open(path, std::ios::out | std::ios::app);
                if (output && output.tellp() == 0)
                    output << header << '\n';
                output << std::setprecision(12);
            }
        }
    }

    LiquidDiagnostics::LiquidDiagnostics()
    {
        trace(mFrames, "BRUTAL_LIQUID_TRACE",
            "frame,unix,frame_ms,time,dt,paused,scale,profile,quality,seed,flags,eye_x,eye_y,eye_z,dir_x,dir_y,dir_z,"
            "sources,pending,blobs,stream,rain,free,generation1,generation2,fine,mist,links,crowns,splits,breaks,"
            "patches,marks,moving,trail_samples,oldest_wet,emitted_ml,flying_ml,surface_ml,transferred_ml,dried_ml,"
            "dispersed_ml,rejected_ml,"
            "spheres,rays,support,probes,contacts,static,terrain,door,prop,actor,ragdoll,water,invalid,"
            "merged,evicted,skipped_marks,edges,decals,queued,queued_s,areas,cached,triangles_in,projected,vertices,"
            "skipped,stale,"
            "instancing,visible,quads,triangles,batches,drop_bytes,spray_bytes,sheet_bytes,wet_bytes,"
            "on_ms,simulation_ms,query_ms,geometry_ms,projection_ms,sort_ms,total_ms,"
            "sphere_limit,ray_limit,support_limit,drop_limit,fine_limit,mist_limit,link_limit,crown_limit,source_limit,"
            "portion_limit,"
            "patch_limit,mark_limit,deposit_limit,flow_limit,queue_limit,area_limit,mesh_limit,triangle_limit,vertex_"
            "limit,decal_limit,"
            "peak_drops,peak_fine,peak_mist,peak_links,peak_crowns,peak_patches,peak_marks,peak_decals,peak_queued,"
            "peak_vertices,pose_queries,pose_cached,pose_hits,pose_faces,pose_limit,pose_ms,pose_nodes,pose_checks,"
            "pose_candidates,indices,peak_indices,debug_lines,debug_bytes,debug_limit,trace_limit,active_kb,reserved_"
            "kb,profiles,profile_bytes,lenses,lens_pixels,lens_limit,joint_rays,wraps,beads,drips,dripped_ml,bead_"
            "limit,tracked,dislodged,caps,edge_cuts,passed_ml,pushes,carried_ml,item_queries,item_candidates,"
            "moving_parts,impulses,impulse_errors,support_moves,strands_ml,tipped_ml,coalesced,pools_ml,marks_ml,"
            "pending_ml,attached_ml,mist_ml,budget_ml,removed_ml,residue_ml,skins,skin_ml,skin_bindings,"
            "skin_vertices,skin_drips,skin_dripped_ml,skin_limit,skin_rebinds,sleep_culls,bounds_culls,paths,resting_"
            "parts,crowd_limit,immersed_ml,ripples,ripple_merged,ripple_limit,ripple_radius,area_work,projection_work");
        trace(mEvents, "BRUTAL_LIQUID_EVENTS",
            "frame,time,event,emission,id,index,surface,receiver,x,y,z,nx,ny,nz,amount_ml,vx,vy,vz,mode,region,"
            "candidates,vertices,distance,alignment,passing_ml,surface_vx,surface_vy,surface_vz,body_kg,jx,jy,jz");
    }

    void LiquidDiagnostics::activated()
    {
        mOnMs = std::chrono::duration<double, std::milli>(Clock::now() - mCreated).count();
    }

    LiquidDiagnostics::~LiquidDiagnostics()
    {
        hide();
    }

    void LiquidDiagnostics::hide()
    {
        auto* gui = MyGUI::Gui::getInstancePtr();
        if (mShowing && gui)
            if (auto* panel = gui->findWidget<MyGUI::Widget>(panelName, false))
                gui->destroyWidget(panel);
        mShowing = false;
    }

    void LiquidDiagnostics::reset()
    {
        mCosts = {};
        mPeakMs = 0;
        mLastOverlay = {};
    }

    std::string LiquidDiagnostics::timing() const
    {
        return std::format("\nCPU {:.3f} ms, peak {:.3f} ms, enable {:.3f} ms. Contacts use current pose.",
            mCosts.total, mPeakMs, mOnMs);
    }

    void LiquidDiagnostics::overlay(const Liquid::Experiment& experiment, const Liquid::Projection& projection,
        const LiquidRenderStats& r, float scale)
    {
        auto* gui = MyGUI::Gui::getInstancePtr();
        if (!gui || (mShowing && Clock::now() - mLastOverlay < std::chrono::milliseconds(125)))
            return;
        auto* label = gui->findWidget<MyGUI::TextBox>(textName, false);
        if (!label)
        {
            auto* panel = gui->createWidget<MyGUI::Widget>(
                "BlackBG", { 16, 44, 535, 128 }, MyGUI::Align::Default, "Notification", panelName);
            panel->setNeedMouseFocus(false);
            panel->setNeedKeyFocus(false);
            panel->setAlpha(.82f);
            label = panel->createWidget<MyGUI::TextBox>(
                "SandBrightText", { 10, 4, 516, 120 }, MyGUI::Align::Default, textName);
            label->setNeedMouseFocus(false);
            label->setNeedKeyFocus(false);
            label->setTextAlign(MyGUI::Align::Left | MyGUI::Align::Top);
        }
        mShowing = true;
        mLastOverlay = Clock::now();
        const auto& s = experiment.simulation();
        const auto water = s.inventory();
        const auto& c = s.counters();
        const auto& p = projection.stats();
        const auto limits = c.sphereLimit + c.rayLimit + c.supportLimit + c.dropLimit + c.fineLimit + c.mistLimit
            + c.linkLimit + c.crownLimit + c.portionLimit + c.patchLimit + c.markLimit + c.depositLimit + c.flowLimit
            + c.beadLimit + p.queueLimit + p.areaLimit + p.vertexLimit + p.triangleLimit + p.decalLimit;
        label->setCaption(
            std::format("Liquid  {}   {:.2f}x    {} sources   {} drops   {} spray\n"
                        "{} pools / {} marks   {} decals   {} batches   {}\n"
                        "CPU {:.3f} ms   Jolt {:.3f} ms   surfaces {:.3f} ms\n"
                        "{} rays / {} sweeps   queue {}   limits {}   max {:.2f} ms\n"
                        "{:.1f} ml in   {:.1f} flying   {:.1f} wet   {:.1f} gone",
                experiment.name(), scale, s.sources().size(), s.drops().size(), s.fine().size() + s.mist().size(),
                s.patches().size(), s.marks().size(), projection.decals().size(), r.batches,
                r.instanced ? "instanced" : "quads", mCosts.total, c.queryMs, mCosts.projection, c.rays, c.spheres,
                p.queued, limits, mPeakMs, c.emitted, water.airborne, water.surface(), c.dried + c.dispersed));
    }

    void LiquidDiagnostics::frame(unsigned frame, float dt, bool paused, float scale, const Liquid::Aim& a,
        const Liquid::Experiment& e, const Liquid::Projection& projection, const LiquidRenderStats& r,
        LiquidCosts costs, Liquid::BufferUsage bytes)
    {
        const auto& s = e.simulation();
        const auto& c = s.counters();
        const auto& p = projection.stats();
        if (!paused)
        {
            mCosts = costs;
            mPeakMs = std::max(mPeakMs, costs.total);
        }
        if (e.overlay())
            overlay(e, projection, r, scale);
        if (mFrames.is_open())
        {
            const auto now = Clock::now();
            const auto wall
                = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            const double interval
                = mLast == Clock::time_point{} ? 0 : std::chrono::duration<double, std::milli>(now - mLast).count();
            mLast = now;
            const auto& o = s.options;
            const unsigned flags = o.collision | (o.deformation << 1) | (o.secondary << 2) | (o.surface << 3)
                | (o.decals << 4) | (o.render << 5) | ((o.layerOverride == Liquid::Layer::Glow) << 6)
                | (o.refraction << 7) | (o.push << 8) | (o.reflection << 9);
            unsigned k[4]{}, generation[3]{}, moving = 0, samples = 0, tracked = 0, paths = 0;
            double oldest = 0, strands = 0;
            for (const auto& d : s.drops())
            {
                ++k[unsigned(d.kind == Liquid::Kind::Drip ? Liquid::Kind::Free : d.kind)];
                ++generation[d.generation];
                if (d.largeDrip())
                    strands += d.volume;
            }
            for (const auto& patch : s.patches())
            {
                paths += 1 + patch.branches;
                for (unsigned i = 0; i <= patch.branches; ++i)
                {
                    moving += patch.path(i).stop == Liquid::FlowStop::Moving;
                    samples += patch.path(i).count;
                }
                tracked += patch.surface == Liquid::Surface::Prop;
                oldest = std::max(oldest, s.time() - patch.wetted);
            }
            const auto& hits = c.hits;
            const auto water = s.inventory();
            const bool tick = !paused && costs.total > 0;
            row(mFrames, frame, wall, interval, s.time(), dt, paused, scale, e.name(), unsigned(o.quality), e.seed(),
                flags, a.eye.x(), a.eye.y(), a.eye.z(), a.direction.x(), a.direction.y(), a.direction.z(),
                s.sources().size(), e.pending(), k[0], k[1], k[2], k[3], generation[1], generation[2], s.fine().size(),
                s.mist().size(), s.links().size(), s.crowns().size(), c.splits, c.broken, s.patches().size(),
                s.marks().size(), moving, samples, oldest, c.emitted, water.airborne, c.deposited, c.transferred,
                c.dried, c.dispersed, c.rejected, tick ? c.spheres : 0, tick ? c.rays : 0, tick ? c.support : 0,
                costs.probes, tick ? s.contacts().size() : 0, hits[1], hits[2], hits[3], hits[4], hits[5], hits[6],
                hits[7], c.invalid, c.merged, c.evicted, c.skippedMarks, c.edges, projection.decals().size(), p.queued,
                p.oldest, tick ? p.areas : 0, tick ? p.cached : 0, tick ? p.collected : 0, tick ? p.projected : 0,
                projection.vertices().size(), p.skipped, p.stale, r.instanced, r.drops, r.billboards, r.triangles,
                r.batches, tick ? r.dropBytes : 0, tick ? r.sprayBytes : 0, tick ? r.sheetBytes : 0,
                tick ? r.wetBytes : 0, mOnMs, costs.simulation, tick ? c.queryMs : 0, tick ? r.geometryMs : 0,
                costs.projection, tick ? r.sortMs : 0, costs.total, c.sphereLimit, c.rayLimit, c.supportLimit,
                c.dropLimit, c.fineLimit, c.mistLimit, c.linkLimit, c.crownLimit, c.sourceLimit, c.portionLimit,
                c.patchLimit, c.markLimit, c.depositLimit, c.flowLimit, p.queueLimit, p.areaLimit, costs.meshLimits,
                p.triangleLimit, p.vertexLimit, p.decalLimit, c.peakDrops, c.peakFine, c.peakMist, c.peakLinks,
                c.peakCrowns, c.peakPatches, c.peakMarks, p.peakDecals, p.peakQueued, p.peakVertices, costs.poseQueries,
                costs.poseReused, costs.poseHits, costs.poseFaces, costs.poseLimit, costs.poseMs, costs.poseNodes,
                costs.poseChecks, costs.poseCandidates, projection.indices().size(), p.peakIndices, r.debugLines,
                tick ? r.debugBytes : 0, r.debugLimit, c.traceLimit, bytes.active / 1024., bytes.reserved / 1024.,
                r.profiles, tick ? r.profileBytes : 0, r.lenses, r.lensPixels, r.lensLimit, costs.jointRays, c.wraps,
                s.beads().size(), c.drips, c.dripped, c.beadLimit, tracked, c.dislodged, r.caps, c.cuts, c.passed,
                c.pushes, c.carried, costs.itemQueries, costs.itemCandidates, costs.movingParts, costs.impulses,
                costs.impulseErrors, tick ? s.supportMotions().size() : 0, strands, c.tipped, c.coalesced, water.pools,
                water.marks, water.pending, water.attached, c.lost(Liquid::Loss::Mist), c.lost(Liquid::Loss::Budget),
                c.lost(Liquid::Loss::Removed), c.lost(Liquid::Loss::Residue), s.coatings().size(), water.skins,
                tick ? c.bindings : 0, r.skinVertices, c.filmDrips, c.filmDripped, c.filmLimit, c.rebindings,
                costs.sleepCulls, costs.boundsCulls, paths, costs.restingParts, costs.crowdLimit,
                c.lost(Liquid::Loss::Immersed), costs.ripples, costs.rippleMerged, costs.rippleLimit,
                costs.maxRippleRadius, tick ? p.areaWork : 0, tick ? p.projectionWork : 0);
        }
        if (mEvents.is_open() && !paused && costs.total > 0)
        {
            for (const auto& h : s.contacts())
                row(mEvents, frame, h.time, "hit", h.emission, 0, h.generation, unsigned(h.surface), h.receiver,
                    h.point.x(), h.point.y(), h.point.z(), h.normal.x(), h.normal.y(), h.normal.z(), h.volume,
                    h.velocity.x(), h.velocity.y(), h.velocity.z(), -1, h.region, 0, 0, 0, 0, h.passing,
                    h.surfaceVelocity.x(), h.surfaceVelocity.y(), h.surfaceVelocity.z(), h.impulseMass, h.impulse.x(),
                    h.impulse.y(), h.impulse.z());
            for (const auto& f : s.coatings())
                row(mEvents, frame, s.time(), "skin", f.emission, f.id, f.pose.region, unsigned(f.surface), f.receiver,
                    f.point.x(), f.point.y(), f.point.z(), f.normal.x(), f.normal.y(), f.normal.z(), f.volume, 0, 0, 0,
                    f.pose.revision, 0, 0, f.binding->vertices().size(), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            for (const auto& event : s.wettings())
            {
                const auto& h = event.spot;
                row(mEvents, frame, h.wetted,
                    event.folded()    ? "fold"
                        : event.index ? "flow"
                                      : "spot",
                    h.emission, h.id, event.index, unsigned(h.surface), h.receiver, h.point.x(), h.point.y(),
                    h.point.z(), h.normal.x(), h.normal.y(), h.normal.z(), h.volume, 0, 0, 0, int(event.branch), 0, 0,
                    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            }
            for (const auto& release : s.releases())
            {
                const auto& h = release.lip;
                if (const auto* d = s.find(release.drop))
                    row(mEvents, frame, s.time(), release.coating ? "skin_drip" : "drip", d->emission, release.patch,
                        d->id, unsigned(h.surface), h.receiver, h.point.x(), h.point.y(), h.point.z(), h.normal.x(),
                        h.normal.y(), h.normal.z(), d->volume, d->velocity.x(), d->velocity.y(), d->velocity.z(), -1, 0,
                        0, 0, d->size, d->stretch, 0, 0, 0, 0, 0, 0, 0, 0);
            }
            for (const auto& sample : projection.samples())
            {
                const auto& h = sample.hit;
                row(mEvents, frame, s.time(), "clip", sample.emission, sample.id, sample.index, unsigned(h.surface),
                    h.receiver, h.point.x(), h.point.y(), h.point.z(), h.normal.x(), h.normal.y(), h.normal.z(), 0, 0,
                    0, 0, unsigned(sample.type), sample.collected, sample.candidates, sample.vertices, sample.distance,
                    sample.alignment, 0, 0, 0, 0, 0, 0, 0, 0);
            }
        }
    }
}
