#include "weaponsweepdebug.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <osg/BlendFunc>
#include <osg/LineWidth>
#include <osg/StateSet>

#include <components/esm3/loadarmo.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/material.hpp>

#include "../mwbase/environment.hpp"
#include "../mwlua/limbcontact.hpp"
#include "../mwlua/waistcontact.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwworld/class.hpp"
#include "animation.hpp"
#include "npcanimation.hpp"
#include "renderbin.hpp"
#include "vismask.hpp"
#include "weaponsweep.hpp"

namespace MWRender
{
    namespace
    {
        constexpr std::size_t sMaxTimedLines = 16000;
        constexpr std::size_t sMaxContactLines = 8192;
        constexpr std::size_t sMaxFrameLines = 12288;

        bool finiteVec(const osg::Vec3f& v)
        {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        }

        osg::Vec4f contactColor(SweepContactKind kind, int hitPart)
        {
            switch (kind)
            {
                case SweepContactKind::Wall:
                    return { 1.0f, 0.90f, 0.15f, 1.0f }; // Bright yellow: wall / scenery
                case SweepContactKind::Guard:
                    return { 0.10f, 0.95f, 1.0f, 1.0f }; // Bright cyan: shield / weapon parry
                case SweepContactKind::Actor:
                    if (hitPart == ESM::PRT_Head || hitPart == ESM::PRT_Hair || hitPart == ESM::PRT_Neck)
                        return { 1.0f, 0.12f, 0.12f, 1.0f }; // Bright red: head / neck
                    if (hitPart == ESM::PRT_LHand || hitPart == ESM::PRT_RHand || hitPart == ESM::PRT_LWrist
                        || hitPart == ESM::PRT_RWrist || hitPart == ESM::PRT_LForearm || hitPart == ESM::PRT_RForearm
                        || hitPart == ESM::PRT_LUpperarm || hitPart == ESM::PRT_RUpperarm)
                        return { 0.35f, 1.0f, 0.45f, 1.0f }; // Bright mint-green: arm / hand
                    return { 0.15f, 0.95f, 0.25f, 1.0f }; // Vivid green: torso / legs / body
                case SweepContactKind::Ragdoll:
                    return { 0.85f, 0.30f, 1.0f, 1.0f }; // Magenta-purple: corpse ragdoll
                case SweepContactKind::Prop:
                    return { 0.60f, 0.45f, 1.0f, 1.0f }; // Violet: dynamic prop
                case SweepContactKind::None:
                default:
                    return { 0.7f, 0.7f, 0.7f, 0.8f };
            }
        }
    }

    WeaponSweepDebug::WeaponSweepDebug(osg::Group* sceneRoot)
        : mSceneRoot(sceneRoot)
    {
    }

    WeaponSweepDebug::~WeaponSweepDebug()
    {
        destroyGeometry();
    }

    void WeaponSweepDebug::setEnabled(bool enabled)
    {
        if (mEnabled == enabled)
            return;
        mEnabled = enabled;
        if (!mEnabled)
        {
            clear();
            destroyGeometry();
        }
        else
            ensureGeometry();
    }

    void WeaponSweepDebug::clear()
    {
        mTimedLines.clear();
        mContactLines.clear();
        mFrameLines.clear();
        if (mWorldVertices)
        {
            mWorldVertices->clear();
            mWorldColors->clear();
            mWorldDrawArrays->setCount(0);
            mWorldVertices->dirty();
            mWorldColors->dirty();
            mWorldGeometry->dirtyBound();
        }
        if (mOverlayVertices)
        {
            mOverlayVertices->clear();
            mOverlayColors->clear();
            mOverlayDrawArrays->setCount(0);
            mOverlayVertices->dirty();
            mOverlayColors->dirty();
            mOverlayGeometry->dirtyBound();
        }
    }

    void WeaponSweepDebug::ensureGeometry()
    {
        if (mRoot || !mSceneRoot)
            return;

        mRoot = new osg::MatrixTransform;
        mRoot->setName("WeaponSweepDebug");
        mRoot->setNodeMask(Mask_Debug);
        mRoot->setDataVariance(osg::Object::DYNAMIC);

        const auto makeLineGeom = [](osg::ref_ptr<osg::Geometry>& geom, osg::ref_ptr<osg::Vec3Array>& verts,
                                      osg::ref_ptr<osg::Vec4Array>& cols, osg::ref_ptr<osg::DrawArrays>& draw,
                                      bool overlay) {
            geom = new osg::Geometry;
            geom->setNodeMask(Mask_Debug);
            geom->setUseDisplayList(false);
            geom->setUseVertexBufferObjects(true);
            geom->setDataVariance(osg::Object::DYNAMIC);
            geom->setCullingActive(false);

            verts = new osg::Vec3Array;
            cols = new osg::Vec4Array;
            draw = new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 0);

            geom->setVertexArray(verts);
            geom->setColorArray(cols, osg::Array::BIND_PER_VERTEX);
            geom->addPrimitiveSet(draw);

            osg::ref_ptr<osg::StateSet> ss = new osg::StateSet;
            ss->setMode(GL_BLEND, osg::StateAttribute::ON);
            ss->setAttributeAndModes(
                new osg::BlendFunc(osg::BlendFunc::SRC_ALPHA, osg::BlendFunc::ONE_MINUS_SRC_ALPHA),
                osg::StateAttribute::ON);
            ss->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
            osg::ref_ptr<SceneUtil::Material> material
                = new SceneUtil::Material({ .mVertexColorMode = SceneUtil::VertexColorModes::AmbientAndDiffuse });
            ss->setAttribute(material);
            ss->setAttributeAndModes(new osg::LineWidth(overlay ? 2.5f : 1.5f), osg::StateAttribute::ON);
            if (overlay)
            {
                ss->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF);
                ss->setAttributeAndModes(
                    new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, false), osg::StateAttribute::ON);
                ss->setRenderBinDetails(RenderBin_SunGlare, "RenderBin");
            }
            else
            {
                ss->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
                ss->setAttributeAndModes(
                    new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0.0, 1.0, false), osg::StateAttribute::ON);
                ss->setRenderBinDetails(RenderBin_DepthSorted, "RenderBin");
            }
            geom->setStateSet(ss);
            MWBase::Environment::get().getResourceSystem()->getSceneManager()->recreateShaders(geom, "debug");
        };

        makeLineGeom(mWorldGeometry, mWorldVertices, mWorldColors, mWorldDrawArrays, false);
        makeLineGeom(mOverlayGeometry, mOverlayVertices, mOverlayColors, mOverlayDrawArrays, true);

        mRoot->addChild(mWorldGeometry);
        mRoot->addChild(mOverlayGeometry);
        mSceneRoot->addChild(mRoot);
    }

    void WeaponSweepDebug::destroyGeometry()
    {
        if (mRoot && mSceneRoot)
            mSceneRoot->removeChild(mRoot);
        mRoot = nullptr;
        mWorldGeometry = nullptr;
        mWorldVertices = nullptr;
        mWorldColors = nullptr;
        mWorldDrawArrays = nullptr;
        mOverlayGeometry = nullptr;
        mOverlayVertices = nullptr;
        mOverlayColors = nullptr;
        mOverlayDrawArrays = nullptr;
    }

    void WeaponSweepDebug::pushLine(std::vector<TimedLine>& target, const osg::Vec3f& a, const osg::Vec3f& b,
        const osg::Vec4f& color, float ttl, bool overlay)
    {
        if (!finiteVec(a) || !finiteVec(b))
            return;
        const std::size_t cap = (&target == &mFrameLines) ? sMaxFrameLines
            : (&target == &mContactLines)                 ? sMaxContactLines
                                                          : sMaxTimedLines;
        if (target.size() >= cap)
        {
            if (&target == &mFrameLines)
                return;
            // Drop oldest chunk to keep bounded memory.
            target.erase(target.begin(), target.begin() + static_cast<std::ptrdiff_t>(cap / 8));
        }
        target.push_back({ a, b, color, 0.f, ttl, overlay });
    }

    void WeaponSweepDebug::recordLiveWeapon(const std::vector<osg::Vec3f>& vertices,
        const std::vector<std::pair<std::size_t, std::size_t>>& edges, const osg::Matrixf& matrix,
        const ESM::RefId& weaponType, float base, float tip, bool activeSwing, bool isPlayer,
        const WeaponColliderAdjust* combatAdjust, const osg::Matrixf* combatMatrix)
    {
        if (!mEnabled || vertices.empty() || edges.empty())
            return;
        for (const auto& [i, j] : edges)
        {
            if (i >= vertices.size() || j >= vertices.size())
                continue;
            const osg::Vec3f localMid = (vertices[i] + vertices[j]) * 0.5f;
            const WeaponZone zone = classifyWeaponZone(localMid, weaponType, base, tip);
            osg::Vec4f color;
            if (activeSwing)
            {
                if (zone == WeaponZone::Blade)
                    color = isPlayer ? osg::Vec4f(1.0f, 0.65f, 0.05f, 0.95f) : osg::Vec4f(1.0f, 0.25f, 0.60f, 0.95f);
                else
                    color = { 0.45f, 0.70f, 1.0f, 0.65f };
            }
            else
            {
                color = zone == WeaponZone::Blade
                    ? (isPlayer ? osg::Vec4f(0.15f, 0.85f, 0.95f, 0.45f) : osg::Vec4f(0.85f, 0.45f, 0.85f, 0.35f))
                    : osg::Vec4f(0.35f, 0.55f, 0.70f, 0.25f);
            }
            pushLine(mFrameLines, vertices[i] * matrix, vertices[j] * matrix, color, 0.f, activeSwing && isPlayer);
        }
        // Also draw the active combat-only extension envelope so what is tested is honestly visible in debug!
        if (activeSwing && combatAdjust)
        {
            const osg::Matrixf& cm = combatMatrix ? *combatMatrix : matrix;
            const osg::Vec4f extCol = isPlayer ? osg::Vec4f(0.20f, 1.0f, 0.95f, 0.65f)
                                               : osg::Vec4f(1.0f, 0.55f, 0.80f, 0.65f);
            const float extTip = tip + std::max(combatAdjust->tipExtension, 0.f);
            const float midY = base + (tip - base) * 0.55f;
            const float w = std::max(combatAdjust->halfWidth, 0.f);
            if (combatAdjust->tipExtension > 0.1f)
                pushLine(mFrameLines, osg::Vec3f(0.f, tip, 0.f) * cm, osg::Vec3f(0.f, extTip, 0.f) * cm, extCol, 0.f,
                    false);
            if (w > 0.1f)
            {
                pushLine(mFrameLines, osg::Vec3f(w, midY, 0.f) * cm, osg::Vec3f(w, extTip, 0.f) * cm, extCol, 0.f, false);
                pushLine(
                    mFrameLines, osg::Vec3f(-w, midY, 0.f) * cm, osg::Vec3f(-w, extTip, 0.f) * cm, extCol, 0.f, false);
                pushLine(
                    mFrameLines, osg::Vec3f(w, extTip, 0.f) * cm, osg::Vec3f(-w, extTip, 0.f) * cm, extCol, 0.f, false);
            }
            if (combatAdjust->baseExtension > 0.1f)
            {
                const float extBase = base - combatAdjust->baseExtension;
                const float lowMidY = base + (tip - base) * 0.45f;
                pushLine(mFrameLines, osg::Vec3f(0.f, base, 0.f) * cm, osg::Vec3f(0.f, extBase, 0.f) * cm, extCol, 0.f,
                    false);
                if (w > 0.1f)
                {
                    pushLine(mFrameLines, osg::Vec3f(w, lowMidY, 0.f) * cm, osg::Vec3f(w, extBase, 0.f) * cm, extCol,
                        0.f, false);
                    pushLine(mFrameLines, osg::Vec3f(-w, lowMidY, 0.f) * cm, osg::Vec3f(-w, extBase, 0.f) * cm, extCol,
                        0.f, false);
                    pushLine(mFrameLines, osg::Vec3f(w, extBase, 0.f) * cm, osg::Vec3f(-w, extBase, 0.f) * cm, extCol,
                        0.f, false);
                }
            }
            if (combatAdjust->forwardBias > 0.1f && combatAdjust->aimForward.length2() > 0.01f)
            {
                osg::Vec3f fwd = combatAdjust->aimForward;
                fwd.normalize();
                const bool doubleEnded = combatAdjust->baseExtension > 0.1f;
                const osg::Vec3f p0 = osg::Vec3f(0.f, doubleEnded ? extTip : tip, 0.f) * cm;
                pushLine(mFrameLines, p0, p0 + fwd * combatAdjust->forwardBias, extCol, 0.f, false);
                if (doubleEnded)
                {
                    const osg::Vec3f b0 = osg::Vec3f(0.f, base - combatAdjust->baseExtension, 0.f) * cm;
                    pushLine(mFrameLines, b0, b0 + fwd * combatAdjust->forwardBias, extCol, 0.f, false);
                }
            }
        }
    }

    void WeaponSweepDebug::recordSweepTrail(const osg::Vec3f& from, const osg::Vec3f& to, WeaponZone zone,
        bool isPlayer, bool isMotion, bool wallOnly)
    {
        if (!mEnabled)
            return;
        osg::Vec4f color;
        if (wallOnly)
            color = isMotion ? osg::Vec4f(0.85f, 0.82f, 0.35f, 0.32f) : osg::Vec4f(0.75f, 0.72f, 0.30f, 0.18f);
        else if (zone == WeaponZone::Blade)
        {
            if (isPlayer)
                color = isMotion ? osg::Vec4f(1.0f, 0.55f, 0.08f, 0.75f) : osg::Vec4f(1.0f, 0.85f, 0.25f, 0.45f);
            else
                color = isMotion ? osg::Vec4f(1.0f, 0.25f, 0.70f, 0.75f) : osg::Vec4f(0.95f, 0.45f, 0.85f, 0.40f);
        }
        else
        {
            color = isMotion ? osg::Vec4f(0.35f, 0.55f, 0.85f, 0.35f) : osg::Vec4f(0.30f, 0.45f, 0.65f, 0.22f);
        }
        pushLine(mTimedLines, from, to, color, wallOnly ? 0.6f : 1.8f, false);
    }

    void WeaponSweepDebug::recordContact(SweepContactKind kind, const osg::Vec3f& position, const osg::Vec3f& normal,
        const osg::Vec3f& sweepFrom, const osg::Vec3f& sweepTo, int hitPart, bool /*isPlayer*/)
    {
        if (!mEnabled || !finiteVec(position))
            return;
        const osg::Vec4f col = contactColor(kind, hitPart);
        constexpr float ttl = 2.6f;

        // Draw an always-visible 3D octahedron + cross at the exact contact point.
        constexpr float r = 3.2f;
        const std::array<osg::Vec3f, 6> pts{
            position + osg::Vec3f(r, 0, 0), position + osg::Vec3f(-r, 0, 0),
            position + osg::Vec3f(0, r, 0), position + osg::Vec3f(0, -r, 0),
            position + osg::Vec3f(0, 0, r), position + osg::Vec3f(0, 0, -r),
        };
        pushLine(mContactLines, pts[0], pts[1], col, ttl, true);
        pushLine(mContactLines, pts[2], pts[3], col, ttl, true);
        pushLine(mContactLines, pts[4], pts[5], col, ttl, true);
        // Diamond octahedron edges
        for (int axis = 0; axis < 2; ++axis)
            for (int sign = 0; sign < 2; ++sign)
            {
                const auto& a = pts[axis * 2 + sign];
                pushLine(mContactLines, a, pts[4], col, ttl, true);
                pushLine(mContactLines, a, pts[5], col, ttl, true);
            }
        pushLine(mContactLines, pts[0], pts[2], col, ttl, true);
        pushLine(mContactLines, pts[2], pts[1], col, ttl, true);
        pushLine(mContactLines, pts[1], pts[3], col, ttl, true);
        pushLine(mContactLines, pts[3], pts[0], col, ttl, true);

        // Contact surface normal arrow
        osg::Vec3f n = normal;
        if (finiteVec(n) && n.normalize() > 1e-4f)
        {
            const osg::Vec3f tip = position + n * 14.f;
            const osg::Vec4f normalCol(1.0f, 1.0f, 1.0f, 1.0f);
            pushLine(mContactLines, position, tip, normalCol, ttl, true);
            osg::Vec3f side = n ^ osg::Vec3f(0, 0, 1);
            if (side.normalize() < 1e-3f)
                side = n ^ osg::Vec3f(1, 0, 0);
            side.normalize();
            const osg::Vec3f up = (n ^ side);
            const osg::Vec3f barb = tip - n * 3.5f;
            pushLine(mContactLines, tip, barb + side * 2.2f, normalCol, ttl, true);
            pushLine(mContactLines, tip, barb - side * 2.2f, normalCol, ttl, true);
            pushLine(mContactLines, tip, barb + up * 2.2f, normalCol, ttl, true);
            pushLine(mContactLines, tip, barb - up * 2.2f, normalCol, ttl, true);
        }

        // Winning swept segment highlight
        if (finiteVec(sweepFrom) && finiteVec(sweepTo) && (sweepTo - sweepFrom).length2() > 1e-6f)
        {
            const osg::Vec4f segCol(col.r(), col.g(), col.b(), 1.0f);
            pushLine(mContactLines, sweepFrom, sweepTo, segCol, ttl, true);
        }
    }

    void WeaponSweepDebug::recordImpactOutline(const std::vector<osg::Vec3f>& vertices,
        const std::vector<std::pair<std::size_t, std::size_t>>& edges, const osg::Matrixf& matrix,
        const osg::Vec4f& color, float ttl)
    {
        if (!mEnabled || vertices.empty() || edges.empty())
            return;
        for (const auto& [i, j] : edges)
        {
            if (i >= vertices.size() || j >= vertices.size())
                continue;
            pushLine(mContactLines, vertices[i] * matrix, vertices[j] * matrix, color, ttl, true);
        }
    }

    void WeaponSweepDebug::recordActorAnatomicalZones(const MWWorld::Ptr& actor, const Animation* animation)
    {
        if (!mEnabled || actor.isEmpty() || !animation)
            return;

        const auto caps = MWPhysics::classifyDismemberment(actor, animation);
        if (!caps.allowed && !caps.animal)
            return;

        const auto bone = [animation](const char* name) -> std::optional<osg::Vec3f> {
            const std::string resolved = MWPhysics::resolveHumanoidBoneName(*animation, name);
            if (resolved.empty())
                return {};
            if (const auto m = animation->getBoneWorldMatrix(resolved))
                return osg::Vec3f(m->getTrans());
            return {};
        };

        const auto drawRing = [&](const osg::Vec3f& center, osg::Vec3f axis, float radius, const osg::Vec4f& col,
                                  int segments = 12) {
            if (!finiteVec(center) || !finiteVec(axis) || radius <= 0.1f || axis.normalize() < 1e-4f)
                return;
            osg::Vec3f u = axis ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (u.normalize() < 1e-3f)
                u = axis ^ osg::Vec3f(1.f, 0.f, 0.f);
            u.normalize();
            const osg::Vec3f v = axis ^ u;
            constexpr float twoPi = 6.283185307f;
            osg::Vec3f prev = center + u * radius;
            for (int i = 1; i <= segments; ++i)
            {
                const float a = twoPi * static_cast<float>(i) / static_cast<float>(segments);
                const osg::Vec3f curr = center + (u * std::cos(a) + v * std::sin(a)) * radius;
                pushLine(mFrameLines, prev, curr, col, 0.f, false);
                prev = curr;
            }
        };

        const float scale = std::clamp(caps.torsoScale, 0.5f, 2.5f);
        const auto head = bone("Bip01 Head");
        const auto neck = bone("Bip01 Neck");
        const auto spine1 = bone("Bip01 Spine1");
        const auto pelvis = bone("Bip01 Pelvis");

        // 1. Head / Neck dismemberment zone (Red)
        if (caps.canDecapitate && head && neck)
        {
            osg::Vec3f axis = *head - *neck;
            const float len = axis.normalize();
            if (len > 0.1f)
            {
                const osg::Vec4f headCol(1.0f, 0.18f, 0.18f, 0.78f);
                const osg::Vec3f neckCut = *neck - axis * (3.f * scale);
                const osg::Vec3f crown = *head + axis * (len * 0.6f);
                drawRing(neckCut, axis, 9.5f * scale, headCol, 12);
                drawRing(crown, axis, 8.5f * scale, headCol, 12);
                pushLine(mFrameLines, neckCut, crown, headCol, 0.f, false);
            }
        }

        // 2. Torso / Waist bisection zone (Cyan-Blue)
        if (caps.canBisect && pelvis && spine1 && neck)
        {
            if (const auto waist = MWLua::WaistContact::make(*pelvis, *spine1, *neck))
            {
                const osg::Vec4f waistCol(0.18f, 0.68f, 1.0f, 0.65f);
                const osg::Vec4f bandCol(0.18f, 0.68f, 1.0f, 0.35f);
                const float r = 15.f * scale;
                drawRing(waist->center, waist->axis, r, waistCol, 14);
                drawRing(waist->center + waist->axis * waist->lower, waist->axis, r * 0.92f, bandCol, 10);
                drawRing(waist->center + waist->axis * waist->upper, waist->axis, r * 0.92f, bandCol, 10);
            }
        }

        // 3. Arms dismemberment zones (Mint-Green)
        if (caps.canSeverArms)
        {
            const osg::Vec4f armCol(0.28f, 1.0f, 0.45f, 0.70f);
            const auto drawArm = [&](const char* upper, const char* fore, const char* hand) {
                const auto u = bone(upper), f = bone(fore), h = bone(hand);
                if (!u || !f || !h)
                    return;
                pushLine(mFrameLines, *u, *f, armCol, 0.f, false);
                pushLine(mFrameLines, *f, *h, armCol, 0.f, false);
                drawRing(*u, *f - *u, 6.5f * scale, armCol, 10);
                drawRing(*f, *h - *f, 5.5f * scale, armCol, 10);
            };
            drawArm("Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand");
            drawArm("Bip01 R UpperArm", "Bip01 R Forearm", "Bip01 R Hand");
        }

        // 4. Wrists / Hands sever zones (Bright Orange-Yellow — inner wrist + outer sweep capture radius)
        if (caps.canSeverArms || actor.getClass().isNpc())
        {
            const osg::Vec4f wristCol(1.0f, 0.85f, 0.12f, 0.88f);
            const osg::Vec4f sweepCol(1.0f, 0.75f, 0.10f, 0.36f);
            osg::Vec3f lw, rw;
            const auto* npcAnim = dynamic_cast<const NpcAnimation*>(animation);
            if (npcAnim && npcAnim->getMeleeWrists(lw, rw, false))
            {
                const auto lf = bone("Bip01 L Forearm");
                const auto rf = bone("Bip01 R Forearm");
                const osg::Vec3f la = lf ? (lw - *lf) : osg::Vec3f(0.f, 0.f, 1.f);
                const osg::Vec3f ra = rf ? (rw - *rf) : osg::Vec3f(0.f, 0.f, 1.f);
                drawRing(lw, la, 7.0f * scale, wristCol, 10);
                drawRing(rw, ra, 7.0f * scale, wristCol, 10);
                drawRing(lw, la, 16.0f * scale, sweepCol, 12);
                drawRing(rw, ra, 16.0f * scale, sweepCol, 12);
            }
        }

        // 5. Legs dismemberment zones (Violet)
        if (caps.canSeverLegs)
        {
            const osg::Vec4f legCol(0.78f, 0.34f, 1.0f, 0.70f);
            const auto lf = bone("Bip01 L Foot"), rf = bone("Bip01 R Foot");
            if (pelvis && neck && lf && rf)
            {
                if (const auto legs = MWLua::LimbContact::legs(*pelvis, *neck, *lf, *rf))
                    drawRing(legs->pelvis + legs->axis * legs->upper, legs->axis, 14.5f * scale, legCol, 12);
            }
            const auto drawLeg = [&](const char* thigh, const char* calf, const char* foot) {
                const auto t = bone(thigh), c = bone(calf), f = bone(foot);
                if (!t || !c || !f)
                    return;
                pushLine(mFrameLines, *t, *c, legCol, 0.f, false);
                pushLine(mFrameLines, *c, *f, legCol, 0.f, false);
                drawRing(*c, *f - *c, 6.5f * scale, legCol, 10);
            };
            drawLeg("Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot");
            drawLeg("Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot");
        }
    }

    void WeaponSweepDebug::recordActorCollider(const MWWorld::Ptr& actor, const Animation* animation,
        const osg::Vec3f& position, const osg::Vec3f& halfExtents, bool isDead)
    {
        if (!mEnabled || !finiteVec(position) || !finiteVec(halfExtents))
            return;

        const float rx = std::max(halfExtents.x(), 4.f);
        const float ry = std::max(halfExtents.y(), 4.f);
        const float height = std::max(halfExtents.z() * 2.f, 12.f);
        const osg::Vec4f hullCol = isDead ? osg::Vec4f(0.55f, 0.55f, 0.60f, 0.32f)
                                          : osg::Vec4f(0.20f, 0.92f, 0.55f, 0.45f);

        constexpr int segs = 12;
        const float step = 2.f * osg::PIf / static_cast<float>(segs);
        const auto drawEllipse = [&](float zOff) {
            for (int i = 0; i < segs; ++i)
            {
                const float a0 = step * static_cast<float>(i);
                const float a1 = step * static_cast<float>((i + 1) % segs);
                const osg::Vec3f p0 = position + osg::Vec3f(std::cos(a0) * rx, std::sin(a0) * ry, zOff);
                const osg::Vec3f p1 = position + osg::Vec3f(std::cos(a1) * rx, std::sin(a1) * ry, zOff);
                pushLine(mFrameLines, p0, p1, hullCol, 0.f, false);
            }
        };
        drawEllipse(1.5f);
        drawEllipse(height * 0.5f);
        drawEllipse(height);
        for (int i = 0; i < 4; ++i)
        {
            const float a = static_cast<float>(i) * osg::PI_2f;
            const osg::Vec3f off(std::cos(a) * rx, std::sin(a) * ry, 0.f);
            pushLine(mFrameLines, position + off + osg::Vec3f(0.f, 0.f, 1.5f),
                position + off + osg::Vec3f(0.f, 0.f, height), hullCol, 0.f, false);
        }

        // Draw raised active guard/parry geometry for ANY weapon or shield (1H, 2H, dagger, polearm, shield)
        // plus its effective guardMargin sweep envelope and live IK requested/intercept target!
        if (!isDead && actor.getClass().isActor())
        {
            const auto& stats = actor.getClass().getCreatureStats(actor);
            if (stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing)
            {
                if (const auto* weapAnim = dynamic_cast<const WeaponActorAnimation*>(animation))
                {
                    const float margin = npcGuardSweepMargin(stats.mBrutalParry);
                    const osg::Vec4f meshCol = stats.mBrutalParry
                        ? osg::Vec4f(0.10f, 0.98f, 1.0f, 0.85f)
                        : osg::Vec4f(0.10f, 0.90f, 1.0f, 0.65f);
                    const osg::Vec4f zoneCol(0.08f, 0.85f, 1.0f, 0.35f);

                    WeaponActorAnimation::PreparedNpcGuardMesh guardMesh;
                    if (weapAnim->prepareNpcGuardMeshForCombat(guardMesh, margin))
                    {
                        const std::size_t stride = std::max<std::size_t>(1, guardMesh.triangles.size() / 64);
                        for (std::size_t i = 0; i < guardMesh.triangles.size(); i += stride)
                        {
                            const auto& v = guardMesh.triangles[i].v;
                            pushLine(mFrameLines, v[0], v[1], meshCol, 0.f, true);
                            pushLine(mFrameLines, v[1], v[2], meshCol, 0.f, true);
                            pushLine(mFrameLines, v[2], v[0], meshCol, 0.f, true);
                        }
                        // Draw effective padded guardMargin bounding box so the exact parry capture envelope is visible.
                        if (guardMesh.bounds.valid())
                        {
                            const osg::Vec3f mn = guardMesh.bounds._min;
                            const osg::Vec3f mx = guardMesh.bounds._max;
                            const std::array<osg::Vec3f, 8> c{
                                osg::Vec3f(mn.x(), mn.y(), mn.z()), osg::Vec3f(mx.x(), mn.y(), mn.z()),
                                osg::Vec3f(mx.x(), mx.y(), mn.z()), osg::Vec3f(mn.x(), mx.y(), mn.z()),
                                osg::Vec3f(mn.x(), mn.y(), mx.z()), osg::Vec3f(mx.x(), mn.y(), mx.z()),
                                osg::Vec3f(mx.x(), mx.y(), mx.z()), osg::Vec3f(mn.x(), mx.y(), mx.z()),
                            };
                            constexpr std::array<std::pair<int, int>, 12> boxEdges{ {
                                { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
                                { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
                                { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
                            } };
                            for (const auto& [a, b] : boxEdges)
                                pushLine(mFrameLines, c[a], c[b], zoneCol, 0.f, false);
                        }
                    }
                    else if (!stats.mBrutalParry)
                    {
                        const auto tris = weapAnim->getProjectileShieldTriangles();
                        const std::size_t stride = std::max<std::size_t>(1, tris.size() / 48);
                        for (std::size_t i = 0; i < tris.size(); i += stride)
                        {
                            pushLine(mFrameLines, tris[i][0], tris[i][1], meshCol, 0.f, false);
                            pushLine(mFrameLines, tris[i][1], tris[i][2], meshCol, 0.f, false);
                            pushLine(mFrameLines, tris[i][2], tris[i][0], meshCol, 0.f, false);
                        }
                    }

                    // Visualize live IK requestedTarget (yellow cross) -> interceptPoint (white-cyan)
                    const auto& geom = weapAnim->getNpcGuardGeometryForAudit();
                    if (geom.enabled && finiteVec(geom.requestedTarget))
                    {
                        const osg::Vec4f ikCol(1.0f, 0.95f, 0.15f, 0.95f);
                        const osg::Vec3f p = geom.requestedTarget;
                        pushLine(mFrameLines, p - osg::Vec3f(3.f, 0, 0), p + osg::Vec3f(3.f, 0, 0), ikCol, 0.f, true);
                        pushLine(mFrameLines, p - osg::Vec3f(0, 3.f, 0), p + osg::Vec3f(0, 3.f, 0), ikCol, 0.f, true);
                        pushLine(mFrameLines, p - osg::Vec3f(0, 0, 3.f), p + osg::Vec3f(0, 0, 3.f), ikCol, 0.f, true);
                        if (finiteVec(geom.interceptPoint) && (geom.interceptPoint - p).length2() > 0.25f)
                            pushLine(mFrameLines, p, geom.interceptPoint, osg::Vec4f(0.8f, 1.0f, 1.0f, 0.85f), 0.f, true);
                    }
                }
            }
        }
    }

    void WeaponSweepDebug::recordPropCollider(const osg::BoundingBox& bounds, bool isFurniture)
    {
        if (!mEnabled || !bounds.valid())
            return;
        const osg::Vec3f mn(bounds._min.x(), bounds._min.y(), bounds._min.z());
        const osg::Vec3f mx(bounds._max.x(), bounds._max.y(), bounds._max.z());
        if (!finiteVec(mn) || !finiteVec(mx))
            return;
        const osg::Vec4f col = isFurniture ? osg::Vec4f(1.0f, 0.62f, 0.14f, 0.52f)
                                           : osg::Vec4f(0.62f, 0.52f, 1.0f, 0.55f);
        const std::array<osg::Vec3f, 8> c{
            osg::Vec3f(mn.x(), mn.y(), mn.z()),
            osg::Vec3f(mx.x(), mn.y(), mn.z()),
            osg::Vec3f(mx.x(), mx.y(), mn.z()),
            osg::Vec3f(mn.x(), mx.y(), mn.z()),
            osg::Vec3f(mn.x(), mn.y(), mx.z()),
            osg::Vec3f(mx.x(), mn.y(), mx.z()),
            osg::Vec3f(mx.x(), mx.y(), mx.z()),
            osg::Vec3f(mn.x(), mx.y(), mx.z()),
        };
        constexpr std::array<std::pair<int, int>, 12> edges{ {
            { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
            { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
            { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
        } };
        for (const auto& [a, b] : edges)
            pushLine(mFrameLines, c[a], c[b], col, 0.f, false);
    }

    void WeaponSweepDebug::recordKickBootCollider(
        const osg::Vec3f& from, const osg::Vec3f& to, float radius, float soleDrop)
    {
        if (!mEnabled || !finiteVec(from) || !finiteVec(to))
            return;
        const float r = std::max(radius, 2.f);
        const osg::Vec4f liveCol(0.75f, 1.0f, 0.12f, 0.92f);
        const osg::Vec4f trailCol(0.75f, 1.0f, 0.12f, 0.58f);
        const auto drawSphere = [&](std::vector<TimedLine>& dst, const osg::Vec3f& center, const osg::Vec4f& col,
                                    float ttl) {
            constexpr int segs = 10;
            const float step = 2.f * osg::PIf / static_cast<float>(segs);
            for (int i = 0; i < segs; ++i)
            {
                const float a0 = step * static_cast<float>(i);
                const float a1 = step * static_cast<float>((i + 1) % segs);
                const float c0 = std::cos(a0) * r, s0 = std::sin(a0) * r;
                const float c1 = std::cos(a1) * r, s1 = std::sin(a1) * r;
                pushLine(dst, center + osg::Vec3f(c0, s0, 0.f), center + osg::Vec3f(c1, s1, 0.f), col, ttl, true);
                pushLine(dst, center + osg::Vec3f(c0, 0.f, s0), center + osg::Vec3f(c1, 0.f, s1), col, ttl, true);
                pushLine(dst, center + osg::Vec3f(0.f, c0, s0), center + osg::Vec3f(0.f, c1, s1), col, ttl, true);
            }
        };
        drawSphere(mFrameLines, to, liveCol, 0.f);
        pushLine(mTimedLines, from, to, trailCol, 1.4f, true);
        if (soleDrop > 0.5f)
        {
            const osg::Vec3f drop(0.f, 0.f, -soleDrop);
            const osg::Vec4f soleCol(1.0f, 0.85f, 0.15f, 0.55f);
            pushLine(mTimedLines, from + drop, to + drop, soleCol, 1.4f, true);
            pushLine(mFrameLines, to, to + drop, soleCol, 0.f, true);
        }
    }

    void WeaponSweepDebug::recordSlideFootCollider(
        const osg::Vec3f& position, const osg::Vec3f& forward, const osg::Vec3f& halfExtents, int slidePhase)
    {
        if (!mEnabled || slidePhase == 0 || !finiteVec(position) || !finiteVec(forward))
            return;
        osg::Vec3f fwd(forward.x(), forward.y(), 0.f);
        if (fwd.normalize() < 1e-3f)
            return;
        const osg::Vec3f side(-fwd.y(), fwd.x(), 0.f);
        const bool activeTrip = (slidePhase == 1 || slidePhase == 2);
        const osg::Vec4f rayCol = activeTrip ? osg::Vec4f(0.12f, 1.0f, 0.88f, 0.90f)
                                             : osg::Vec4f(0.45f, 0.78f, 0.90f, 0.55f);
        // Exact 3-lane low foot sweep used by slide.lua (lanes -14, 0, +14 at z+20, reach 66u).
        const float reach = activeTrip ? 66.f : 46.f;
        for (const float lane : { -14.f, 0.f, 14.f })
        {
            const osg::Vec3f a = position + osg::Vec3f(0.f, 0.f, 20.f) + side * lane;
            const osg::Vec3f b = a + fwd * reach;
            pushLine(mFrameLines, a, b, rayCol, 0.f, true);
            pushLine(mTimedLines, a, b, osg::Vec4f(rayCol.r(), rayCol.g(), rayCol.b(), 0.35f), 0.7f, false);
        }
        // Front boot crossbar & lowered slide hull outline
        const osg::Vec3f frontL = position + osg::Vec3f(0.f, 0.f, 20.f) - side * 14.f + fwd * reach;
        const osg::Vec3f frontR = position + osg::Vec3f(0.f, 0.f, 20.f) + side * 14.f + fwd * reach;
        pushLine(mFrameLines, frontL, frontR, rayCol, 0.f, true);
        const float r = std::max(halfExtents.x(), 14.f);
        const float h = std::max(halfExtents.z() * 1.1f, 32.f);
        const osg::Vec4f hullCol(0.18f, 0.95f, 0.75f, 0.50f);
        pushLine(mFrameLines, position - side * r + osg::Vec3f(0, 0, 6.f), position + side * r + osg::Vec3f(0, 0, 6.f),
            hullCol, 0.f, false);
        pushLine(mFrameLines, position - side * r + osg::Vec3f(0, 0, h), position + side * r + osg::Vec3f(0, 0, h),
            hullCol, 0.f, false);
    }

    void WeaponSweepDebug::update(float dt)
    {
        if (!mEnabled)
            return;
        ensureGeometry();
        if (!mWorldVertices || !mOverlayVertices)
            return;

        const float step = std::max(dt, 0.f);
        const auto ageAndPrune = [step](std::vector<TimedLine>& lines) {
            for (auto& line : lines)
                line.age += step;
            lines.erase(std::remove_if(lines.begin(), lines.end(),
                            [](const TimedLine& l) { return l.age >= l.ttl; }),
                lines.end());
        };
        ageAndPrune(mTimedLines);
        ageAndPrune(mContactLines);

        mWorldVertices->clear();
        mWorldColors->clear();
        mOverlayVertices->clear();
        mOverlayColors->clear();

        // Anchor debug vertices relative to a local origin on mRoot so GPU float vertices stay
        // crisp and jitter-free even at large Tamriel Rebuilt / Narsis coordinates (±350,000+ units).
        osg::Vec3d anchor(0.0, 0.0, 0.0);
        if (!mFrameLines.empty())
            anchor = osg::Vec3d(mFrameLines.front().a);
        else if (!mContactLines.empty())
            anchor = osg::Vec3d(mContactLines.front().a);
        else if (!mTimedLines.empty())
            anchor = osg::Vec3d(mTimedLines.front().a);
        if (mRoot)
            mRoot->setMatrix(osg::Matrixd::translate(anchor));

        const auto emit = [&](const TimedLine& line, float alphaScale) {
            osg::Vec4f c = line.color;
            c.a() *= alphaScale;
            if (c.a() <= 0.01f)
                return;
            const osg::Vec3f relA(osg::Vec3d(line.a) - anchor);
            const osg::Vec3f relB(osg::Vec3d(line.b) - anchor);
            if (line.overlay)
            {
                mOverlayVertices->push_back(relA);
                mOverlayVertices->push_back(relB);
                mOverlayColors->push_back(c);
                mOverlayColors->push_back(c);
            }
            else
            {
                mWorldVertices->push_back(relA);
                mWorldVertices->push_back(relB);
                mWorldColors->push_back(c);
                mWorldColors->push_back(c);
            }
        };

        const auto emitTimed = [&](const std::vector<TimedLine>& lines) {
            for (const auto& line : lines)
            {
                const float remaining = std::clamp(1.f - line.age / std::max(line.ttl, 0.01f), 0.f, 1.f);
                // Hold brightness for the first half of TTL, then fade smoothly.
                const float fade = remaining >= 0.5f ? 1.f : (remaining * 2.f);
                emit(line, fade);
            }
        };
        emitTimed(mTimedLines);
        emitTimed(mContactLines);
        for (const auto& line : mFrameLines)
            emit(line, 1.f);
        mFrameLines.clear();

        const auto toGLsizei = [](std::size_t count) {
            constexpr auto maxCount = static_cast<std::size_t>(std::numeric_limits<GLsizei>::max());
            return static_cast<GLsizei>(std::min(count, maxCount));
        };

        mWorldDrawArrays->setCount(toGLsizei(mWorldVertices->size()));
        mWorldVertices->dirty();
        mWorldColors->dirty();
        mWorldGeometry->dirtyBound();

        mOverlayDrawArrays->setCount(toGLsizei(mOverlayVertices->size()));
        mOverlayVertices->dirty();
        mOverlayColors->dirty();
        mOverlayGeometry->dirtyBound();
    }
}
