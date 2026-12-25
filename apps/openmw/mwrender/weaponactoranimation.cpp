#include "weaponactoranimation.hpp"
#include "vismask.hpp"

#include "../mwmechanics/npcpairedcombat.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osg/TriangleIndexFunctor>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    // A few two-handed models have a one-hand hilt. Lengthen only the
    // wrap behind the primary palm in this equipped instance. Moving
    // the whole model would bury the guard in the fingers. The pommel moves
    // as a unit and the striking end, world model and hand tracks stay intact.
    struct ExtendGrip final : osg::NodeVisitor
    {
        const float mAmount;
        const float mPommel;

        ExtendGrip(float amount, float pommel)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mAmount(amount)
            , mPommel(pommel)
        {
            setTraversalMask(~(MWRender::Mask_UpdateVisitor | MWRender::Mask_Effect | MWRender::Mask_ParticleSystem));
        }

        void apply(osg::Geometry& geometry) override
        {
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
            if (!vertices || vertices->size() > 300000)
                return;
            const osg::Matrixf toGrip = osg::computeLocalToWorld(getNodePath());
            osg::Matrixf fromGrip;
            if (!fromGrip.invert(toGrip))
                return;
            osg::ref_ptr<osg::Vec3Array> adjusted;
            for (std::size_t i = 0; i < vertices->size(); ++i)
            {
                osg::Vec3f point = (*vertices)[i] * toGrip;
                if (point.y() >= 0.f)
                    continue;
                if (!adjusted)
                    adjusted = new osg::Vec3Array(*vertices);
                point.y() -= mAmount * std::min(point.y() / mPommel, 1.f);
                (*adjusted)[i] = point * fromGrip;
            }
            if (adjusted)
            {
                geometry.setVertexArray(adjusted);
                geometry.dirtyBound();
                geometry.dirtyGLObjects();
            }
        }
    };
}

namespace MWRender
{
    void WeaponActorAnimation::restoreShieldProjectiles(const MWWorld::ConstPtr& item, osg::Group* shield)
    {
        const auto& saved = item.getRefData().getAnimationState().mEquippedShieldProjectiles;
        if (shield && !saved.empty() && std::ranges::none_of(mStuckProjectiles,
                [shield](const auto& missile) { return missile.mParent.get() == shield; }))
            for (const auto& missile : saved)
                restoreStuckProjectile(*shield, missile.mItem, osg::Matrixf(missile.mTransform.data()));
    }

    void WeaponActorAnimation::updateNpcPairedFamily()
    {
        if (mNpcPairedModel.empty() || !mPtr.getClass().hasInventoryStore(mPtr))
            return;

        std::string_view family;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
            family = MWMechanics::NpcPairedCombat::family(right->get<ESM::Weapon>()->mBase->mData.mType);
        selectNpcMeleeFamily(family, mNpcPairedModel);
    }

    void WeaponActorAnimation::fitMeleeHandle(osg::ref_ptr<osg::Node>& attached, VFS::Path::NormalizedView model,
        std::string_view bonename, Grip grip, bool left)
    {
        const bool pairedNpcWeapon = grip == Grip::PairedNpc;
        // Seat a melee weapon (vanilla or modded) into the closed fist by
        // slicing its actual handle cross-section along the blade/haft axis (+Y), mirroring
        // the runtime shield-strap fit. Centers off-axis hilts, balances handle thickness
        // against the palm, and clears low crossguards from the thumb and index finger.
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto slot = left ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                            : MWWorld::InventoryStore::Slot_CarriedRight;
        const auto item = inv.getSlot(slot);
        const auto weaponType = item != inv.end() && item->getType() == ESM::Weapon::sRecordId
            ? item->get<ESM::Weapon>()->mBase->mData.mType
            : ESM::RefId{};
        const bool meleeHilt = pairedNpcWeapon || weaponType == ESM::WeaponType::ShortBladeOneHand
            || weaponType == ESM::WeaponType::LongBladeOneHand || weaponType == ESM::WeaponType::LongBladeTwoHand
            || weaponType == ESM::WeaponType::BluntOneHand || weaponType == ESM::WeaponType::BluntTwoClose
            || weaponType == ESM::WeaponType::AxeOneHand || weaponType == ESM::WeaponType::AxeTwoHand;
        if (meleeHilt)
        {
            const auto source = mResourceSystem->getSceneManager()->getTemplate(model);
            const auto key = std::make_tuple(std::string(model.value()), weaponType,
                grip, left);
            auto cached = mWeaponHandleSeats.find(key);
            if (cached == mWeaponHandleSeats.end() || cached->second.source.get() != source.get())
            {
                const auto measureSeat = [&] {
                    WeaponHandleSeat seat;
                    seat.source = source;
                    struct WeaponTriangleCollector : osg::NodeVisitor
                    {
                        struct Tri
                        {
                            osg::Vec3f a, b, c;
                        };
                        std::vector<Tri> tris;
                        bool tooComplex = false;
                        osg::Matrixf matrix;
                        float yMin = std::numeric_limits<float>::max();
                        float yMax = std::numeric_limits<float>::lowest();
                        WeaponTriangleCollector()
                            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                        {
                            setTraversalMask(~(MWRender::Mask_UpdateVisitor | MWRender::Mask_Effect | MWRender::Mask_ParticleSystem));
                        }
                        void apply(osg::Transform& node) override
                        {
                            const osg::Matrixf prev = matrix;
                            osg::Matrixd next(matrix);
                            node.computeLocalToWorldMatrix(next, this);
                            matrix = osg::Matrixf(next);
                            traverse(node);
                            matrix = prev;
                        }
                        void apply(osg::Geometry& geom) override
                        {
                            if (tooComplex)
                                return;
                            const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom.getVertexArray());
                            if (!verts || verts->empty())
                                return;
                            struct BoundedTriangles
                            {
                                std::vector<std::array<unsigned, 3>> triangles;
                                std::size_t limit = 0;
                                bool exceeded = false;
                                void operator()(unsigned a, unsigned b, unsigned c)
                                {
                                    if (triangles.size() < limit)
                                        triangles.push_back({ a, b, c });
                                    else
                                        exceeded = true;
                                }
                            };
                            osg::TriangleIndexFunctor<BoundedTriangles> faces;
                            faces.limit = 100000 - tris.size();
                            geom.accept(faces);
                            // Bound both temporary storage and subsequent fitting work.
                            if (faces.exceeded)
                            {
                                tooComplex = true;
                                return;
                            }
                            tris.reserve(tris.size() + faces.triangles.size());
                            for (const auto& f : faces.triangles)
                            {
                                if (f[0] >= verts->size() || f[1] >= verts->size() || f[2] >= verts->size())
                                    continue;
                                const osg::Vec3f a = (*verts)[f[0]] * matrix;
                                const osg::Vec3f b = (*verts)[f[1]] * matrix;
                                const osg::Vec3f c = (*verts)[f[2]] * matrix;
                                yMin = std::min({ yMin, a.y(), b.y(), c.y() });
                                yMax = std::max({ yMax, a.y(), b.y(), c.y() });
                                tris.push_back({ a, b, c });
                            }
                        }
                    };

                    WeaponTriangleCollector collector;
                    attached->accept(collector);
                    const bool shortBlade = grip == Grip::ShortBlade;
                    // Some improvised short blades are authored crosswise
                    // like utensils. Turn the wider end out of the palm.
                    if (shortBlade && !collector.tooComplex && collector.yMax - collector.yMin < 8.f)
                    {
                        osg::BoundingBox box;
                        for (const auto& tri : collector.tris)
                            for (const auto& point : { tri.a, tri.b, tri.c })
                                box.expandBy(point);
                        if (box.valid() && box.xMin() < -6.f && box.xMax() > 6.f
                            && box.xMax() - box.xMin() > 3.f * std::max(box.yMax() - box.yMin(), box.zMax() - box.zMin()))
                        {
                            float widths[2]{};
                            for (const auto& tri : collector.tris)
                                for (const auto& point : { tri.a, tri.b, tri.c })
                                {
                                    auto& width = widths[point.x() > 0.f];
                                    width = std::max(width, std::abs(point.y() - box.center().y()));
                                }
                            seat.turn = widths[1] > widths[0] ? osg::PI_2 : -osg::PI_2;
                            const osg::Matrixf turn = osg::Matrixf::rotate(seat.turn, osg::Z_AXIS);
                            collector.yMin = widths[1] > widths[0] ? box.xMin() : -box.xMax();
                            collector.yMax = widths[1] > widths[0] ? box.xMax() : -box.xMin();
                            seat.shift.y() = -6.5f - collector.yMin;
                            for (auto& tri : collector.tris)
                            {
                                tri.a = tri.a * turn;
                                tri.b = tri.b * turn;
                                tri.c = tri.c * turn;
                            }
                        }
                    }
                    if (!collector.tooComplex && collector.tris.size() >= 4
                        && (collector.yMax - collector.yMin) >= 8.f)
                    {
                        struct Seg2D
                        {
                            float x0, z0, x1, z1;
                            float minX, maxX, minZ, maxZ;
                        };
                        struct SliceCluster
                        {
                            float minX = 0.f, maxX = 0.f;
                            float minZ = 0.f, maxZ = 0.f;
                            float cx = 0.f, cz = 0.f;
                            float rx = 0.f, rz = 0.f;
                            float rMax = 0.f;
                            float dist0 = 0.f;
                            float distCenter = 0.f;
                            unsigned count = 0;
                        };
                        struct SliceStats
                        {
                            float y = 0.f;
                            float cx = 0.f, cz = 0.f;
                            float rx = 0.f, rz = 0.f;
                            float rMax = 0.f;
                            unsigned count = 0;
                        };

                        const auto ptSegDist2 = [](float px, float pz, const Seg2D& s) -> float {
                            const float vx = s.x1 - s.x0;
                            const float vz = s.z1 - s.z0;
                            const float wx = px - s.x0;
                            const float wz = pz - s.z0;
                            const float vv = vx * vx + vz * vz;
                            const float t = vv > 1e-12f ? std::clamp((wx * vx + wz * vz) / vv, 0.f, 1.f) : 0.f;
                            const float dx = px - (s.x0 + t * vx);
                            const float dz = pz - (s.z0 + t * vz);
                            return dx * dx + dz * dz;
                        };
                        const auto segmentsIntersect = [](const Seg2D& a, const Seg2D& b) -> bool {
                            if (a.maxX < b.minX || b.maxX < a.minX || a.maxZ < b.minZ || b.maxZ < a.minZ)
                                return false;
                            const auto orient = [](float ax, float az, float bx, float bz, float cx, float cz) {
                                return (bx - ax) * (cz - az) - (bz - az) * (cx - ax);
                            };
                            const float o1 = orient(a.x0, a.z0, a.x1, a.z1, b.x0, b.z0);
                            const float o2 = orient(a.x0, a.z0, a.x1, a.z1, b.x1, b.z1);
                            const float o3 = orient(b.x0, b.z0, b.x1, b.z1, a.x0, a.z0);
                            const float o4 = orient(b.x0, b.z0, b.x1, b.z1, a.x1, a.z1);
                            return ((o1 > 0.f && o2 < 0.f) || (o1 < 0.f && o2 > 0.f))
                                && ((o3 > 0.f && o4 < 0.f) || (o3 < 0.f && o4 > 0.f));
                        };

                        // Partition each Y-plane cross-section into 2D connected components so
                        // detached knuckle-bows, basket hilts, swept prongs, or downturned
                        // crossguard tips never merge with the actual grip shaft.
                        constexpr float kClusterGap = 0.6f;
                        constexpr float kClusterGap2 = kClusterGap * kClusterGap;
                        const auto segWithinGap = [&](const Seg2D& a, const Seg2D& b) -> bool {
                            if (segmentsIntersect(a, b))
                                return true;
                            return std::min({ ptSegDist2(a.x0, a.z0, b), ptSegDist2(a.x1, a.z1, b),
                                       ptSegDist2(b.x0, b.z0, a), ptSegDist2(b.x1, b.z1, a) })
                                <= kClusterGap2;
                        };
                        std::size_t comparisons = 0;
                        constexpr std::size_t maxComparisons = 250000;
                        const auto sliceClusters = [&](float y0) -> std::vector<SliceCluster> {
                            if (collector.tooComplex)
                                return {};
                            std::vector<Seg2D> segs;
                            for (const auto& tri : collector.tris)
                            {
                                if (std::max({ tri.a.y(), tri.b.y(), tri.c.y() }) < y0
                                    || std::min({ tri.a.y(), tri.b.y(), tri.c.y() }) > y0)
                                    continue;
                                float px[3], pz[3];
                                unsigned np = 0;
                                const auto testEdge = [&](const osg::Vec3f& p0, const osg::Vec3f& p1) {
                                    if ((p0.y() <= y0 && p1.y() >= y0) || (p1.y() <= y0 && p0.y() >= y0))
                                    {
                                        const float dy = p1.y() - p0.y();
                                        const float t = std::abs(dy) > 1e-6f
                                            ? std::clamp((y0 - p0.y()) / dy, 0.f, 1.f)
                                            : 0.5f;
                                        px[np] = p0.x() + t * (p1.x() - p0.x());
                                        pz[np] = p0.z() + t * (p1.z() - p0.z());
                                        ++np;
                                    }
                                };
                                testEdge(tri.a, tri.b);
                                testEdge(tri.b, tri.c);
                                testEdge(tri.c, tri.a);
                                if (np < 2)
                                    continue;
                                unsigned i0 = 0, i1 = 1;
                                if (np == 3)
                                {
                                    const auto d2 = [&](unsigned a, unsigned b) {
                                        const float dx = px[a] - px[b];
                                        const float dz = pz[a] - pz[b];
                                        return dx * dx + dz * dz;
                                    };
                                    float best = d2(0, 1);
                                    if (const float cand = d2(0, 2); cand > best)
                                    {
                                        best = cand;
                                        i0 = 0;
                                        i1 = 2;
                                    }
                                    if (const float cand = d2(1, 2); cand > best)
                                    {
                                        i0 = 1;
                                        i1 = 2;
                                    }
                                }
                                segs.push_back({ px[i0], pz[i0], px[i1], pz[i1], std::min(px[i0], px[i1]),
                                    std::max(px[i0], px[i1]), std::min(pz[i0], pz[i1]), std::max(pz[i0], pz[i1]) });
                            }
                            const size_t nSeg = segs.size();
                            if (nSeg < 3)
                                return {};

                            std::sort(segs.begin(), segs.end(),
                                [](const Seg2D& a, const Seg2D& b) { return a.minX < b.minX; });

                            std::vector<size_t> uf(nSeg);
                            for (size_t i = 0; i < nSeg; ++i)
                                uf[i] = i;
                            const auto findRoot = [&](size_t i) {
                                while (uf[i] != i)
                                {
                                    uf[i] = uf[uf[i]];
                                    i = uf[i];
                                }
                                return i;
                            };

                            for (size_t i = 0; i < nSeg; ++i)
                            {
                                const Seg2D& a = segs[i];
                                for (size_t j = i + 1; j < nSeg; ++j)
                                {
                                    if (++comparisons > maxComparisons)
                                    {
                                        collector.tooComplex = true;
                                        return {};
                                    }
                                    const Seg2D& b = segs[j];
                                    if (b.minX > a.maxX + kClusterGap)
                                        break;
                                    if (b.minZ > a.maxZ + kClusterGap || a.minZ > b.maxZ + kClusterGap)
                                        continue;
                                    const size_t ra = findRoot(i);
                                    const size_t rb = findRoot(j);
                                    if (ra != rb && segWithinGap(a, b))
                                        uf[ra] = rb;
                                }
                            }

                            std::vector<SliceCluster> accum(nSeg);
                            for (size_t i = 0; i < nSeg; ++i)
                            {
                                const size_t r = findRoot(i);
                                SliceCluster& c = accum[r];
                                if (c.count == 0)
                                {
                                    c.minX = segs[i].minX;
                                    c.maxX = segs[i].maxX;
                                    c.minZ = segs[i].minZ;
                                    c.maxZ = segs[i].maxZ;
                                }
                                else
                                {
                                    c.minX = std::min(c.minX, segs[i].minX);
                                    c.maxX = std::max(c.maxX, segs[i].maxX);
                                    c.minZ = std::min(c.minZ, segs[i].minZ);
                                    c.maxZ = std::max(c.maxZ, segs[i].maxZ);
                                }
                                ++c.count;
                            }

                            std::vector<SliceCluster> clusters;
                            for (auto& c : accum)
                            {
                                if (c.count < 3)
                                    continue;
                                c.cx = 0.5f * (c.minX + c.maxX);
                                c.cz = 0.5f * (c.minZ + c.maxZ);
                                c.rx = 0.5f * (c.maxX - c.minX);
                                c.rz = 0.5f * (c.maxZ - c.minZ);
                                c.rMax = std::max(c.rx, c.rz);
                                const float ox = c.minX > 0.f ? c.minX : (c.maxX < 0.f ? -c.maxX : 0.f);
                                const float oz = c.minZ > 0.f ? c.minZ : (c.maxZ < 0.f ? -c.maxZ : 0.f);
                                c.dist0 = std::hypot(ox, oz);
                                c.distCenter = std::hypot(c.cx, c.cz);
                                clusters.push_back(c);
                            }
                            return clusters;
                        };

                        const auto measureSlice = [&](float y0) -> SliceStats {
                            const auto clusters = sliceClusters(y0);
                            SliceStats s;
                            s.y = y0;
                            if (clusters.empty())
                                return s;
                            // Pick the handle shaft: closest component to the authored NIF grip origin (0,0);
                            // if concentric components enclose (0,0), prefer the inner shaft (smaller rMax).
                            const auto best = std::min_element(
                                clusters.begin(), clusters.end(), [](const SliceCluster& a, const SliceCluster& b) {
                                    if (std::abs(a.dist0 - b.dist0) > 1e-4f)
                                        return a.dist0 < b.dist0;
                                    if (a.dist0 <= 1e-4f && std::abs(a.rMax - b.rMax) > 1e-4f)
                                        return a.rMax < b.rMax;
                                    return a.distCenter < b.distCenter;
                                });
                            s.cx = best->cx;
                            s.cz = best->cz;
                            s.rx = best->rx;
                            s.rz = best->rz;
                            s.rMax = best->rMax;
                            s.count = best->count;
                            return s;
                        };

                        const bool isDaggerSet = grip == Grip::Dagger;
                        const bool isPairedSet = pairedNpcWeapon || grip == Grip::Paired;
                        const bool npcShaft = pairedNpcWeapon && weaponType != ESM::WeaponType::LongBladeTwoHand;
                        const bool pole = pairedNpcWeapon && (weaponType == ESM::WeaponType::SpearTwoWide
                            || weaponType == ESM::WeaponType::BluntTwoWide);
                        const float winLo = isDaggerSet || shortBlade ? -5.5f : -3.0f;
                        const float winHi = isDaggerSet || shortBlade ? -1.0f : 1.0f;

                        std::vector<SliceStats> slices;
                        float minR = std::numeric_limits<float>::max();
                        for (float y0 = winLo; y0 <= winHi + 0.01f; y0 += 0.5f)
                        {
                            const SliceStats s = measureSlice(y0);
                            if (s.count >= 3)
                            {
                                minR = std::min(minR, s.rMax);
                                slices.push_back(s);
                            }
                        }
                        constexpr float kMaxHandleRadius = 3.0f;
                        if (!slices.empty() && minR <= kMaxHandleRadius)
                        {
                            const float keepMax = std::max(minR * 1.4f, minR + 0.35f);
                            float cx = 0.f, cz = 0.f, rx = 0.f, rz = 0.f;
                            unsigned n = 0;
                            for (const auto& s : slices)
                            {
                                if (s.rMax <= keepMax)
                                {
                                    cx += s.cx;
                                    cz += s.cz;
                                    rx += s.rx;
                                    rz += s.rz;
                                    ++n;
                                }
                            }
                            if (n > 0)
                            {
                                cx /= static_cast<float>(n);
                                cz /= static_cast<float>(n);
                                rx /= static_cast<float>(n);
                                rz /= static_cast<float>(n);

                                float dy = seat.shift.y();
                                if (!isDaggerSet && seat.turn == 0.f)
                                {
                                    // The upper hand slides up a haft during the windup.
                                    // Ignore narrow ferrules, but keep the palm below the head.
                                    const float guardThresh = std::max(npcShaft ? 3.2f : 2.1f, 1.75f * std::max(rx, rz));
                                    std::optional<float> yGuard;
                                    const float scanHi = std::min(npcShaft ? 17.f : 10.f, collector.yMax);
                                    for (float y0 = npcShaft ? 6.f : 0.f; y0 <= scanHi; y0 += 0.5f)
                                    {
                                        const auto clusters = sliceClusters(y0);
                                        const bool hasGuard = std::any_of(
                                            clusters.begin(), clusters.end(), [&](const SliceCluster& c) {
                                                return c.minX <= cx && cx <= c.maxX && c.minZ <= cz && cz <= c.maxZ
                                                    && c.rMax > guardThresh;
                                            });
                                        if (hasGuard)
                                        {
                                            yGuard = y0;
                                            break;
                                        }
                                    }
                                    const float kTargetGuard = pole ? 17.f : npcShaft ? 13.f
                                        : pairedNpcWeapon ? 3.f : shortBlade || isPairedSet ? 2.5f : 2.75f;
                                    if (yGuard && *yGuard < kTargetGuard)
                                    {
                                        const float maxLift = std::clamp(-4.5f - collector.yMin, 0.f, npcShaft ? 4.f : 2.f);
                                        dy = std::min(kTargetGuard - *yGuard, maxLift);
                                    }
                                    else if (!isPairedSet && yGuard && *yGuard > 4.5f)
                                    {
                                        dy = -std::min(1.5f, *yGuard - 4.5f);
                                    }
                                }

                                // The rear fingers sweep to -16.9 on a two-hand
                                // take and -6 on a short blade, including regrips.
                                if ((isPairedSet || shortBlade) && seat.turn == 0.f && collector.yMin < -4.f)
                                {
                                    const float rear = pole && weaponType == ESM::WeaponType::SpearTwoWide ? -43.f
                                        : pole ? -33.f : npcShaft ? -16.f
                                        : pairedNpcWeapon ? -14.f : isPairedSet ? -17.5f : -6.25f;
                                    seat.pommel = collector.yMin + 1.5f;
                                    seat.extension = std::clamp(collector.yMin + dy - rear, 0.f,
                                        std::min(8.f, -seat.pommel));
                                }
                                const float dx = std::clamp(-cx, -1.5f, 1.5f);
                                const float dzCenter = std::clamp(-cz, -1.5f, 1.5f);
                                // In Weapon Bone local space (+Z = dorsal / back-of-hand, -Z = palm/fingers):
                                // shift slightly toward the fingers (-Z) for unusually thick shafts and
                                // slightly toward the palm (+Z) for slim blades so every hilt sits flush.
                                // NPC palms rotate around the shaft during the swing.
                                // Keep its centre on the axis shared by both fists.
                                const float dzThick = pairedNpcWeapon ? 0.f
                                    : -std::clamp((rz - 0.85f) * 0.35f, -0.25f, 0.45f);
                                const osg::Vec3f shift(dx, dy, dzCenter + dzThick);
                                seat.shift = shift;
                                seat.cx = cx;
                                seat.cz = cz;
                                seat.rx = rx;
                                seat.rz = rz;
                            }
                        }
                    }
                    if (collector.tooComplex)
                    {
                        seat.shift = osg::Vec3f();
                        seat.turn = seat.extension = 0.f;
                        Log(Debug::Verbose)
                            << "Weapon handle seat: complexity budget exceeded for " << model.value();
                    }
                    if (pairedNpcWeapon && !collector.tooComplex && std::isfinite(collector.yMax)
                        && collector.yMax > 0.f)
                    {
                        seat.tip = collector.yMax + seat.shift.y();
                        seat.butt = seat.extension - (collector.yMin + seat.shift.y());
                    }
                    return seat;
                };
                if (mWeaponHandleSeats.size() >= 256)
                    mWeaponHandleSeats.clear();
                cached = mWeaponHandleSeats.insert_or_assign(key, measureSeat()).first;
            }
            const auto& seat = cached->second;
            if (pairedNpcWeapon)
            {
                mNpcWeaponTip = seat.tip;
                mNpcWeaponButt = seat.butt;
            }
            if (seat.extension > .01f && attached->getNumParents() > 0)
            {
                auto* parent = attached->getParent(0);
                osg::ref_ptr<osg::Node> fitted = osg::clone(attached.get(),
                    osg::CopyOp(osg::CopyOp::DEEP_COPY_NODES | osg::CopyOp::DEEP_COPY_DRAWABLES));
                ExtendGrip extend(seat.extension, seat.pommel);
                fitted->accept(extend);
                parent->replaceChild(attached, fitted);
                attached = fitted;
            }
            if (seat.shift.length2() > 1e-4f || seat.turn != 0.f)
            {
                if (osg::Group* parent = attached->getNumParents() > 0 ? attached->getParent(0) : nullptr)
                {
                    osg::ref_ptr<osg::MatrixTransform> wrapper
                        = new osg::MatrixTransform(osg::Matrixf::rotate(seat.turn, osg::Z_AXIS)
                            * osg::Matrixf::translate(seat.shift));
                    wrapper->addChild(attached);
                    parent->replaceChild(attached, wrapper);
                    attached = wrapper;
                    Log(Debug::Verbose) << (pairedNpcWeapon ? "Paired NPC" : "First-person")
                                        << " weapon handle seat (" << bonename << "): c=(" << seat.cx
                                        << "," << seat.cz << ") r=(" << seat.rx << "," << seat.rz << ") shift=("
                                        << seat.shift.x() << "," << seat.shift.y() << "," << seat.shift.z() << ")";
                }
            }
        }
    }
}
