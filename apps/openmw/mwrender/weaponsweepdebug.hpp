#ifndef OPENMW_MWRENDER_WEAPONSWEEPDEBUG_H
#define OPENMW_MWRENDER_WEAPONSWEEPDEBUG_H

#include <array>
#include <cstddef>
#include <utility>
#include <vector>

#include <osg/Array>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/Matrixf>
#include <osg/PrimitiveSet>
#include <osg/Vec3f>
#include <osg/Vec4f>
#include <osg/ref_ptr>

#include <components/esm/refid.hpp>

#include "../mwworld/ptr.hpp"

namespace MWRender
{
    class Animation;
    enum class WeaponZone : unsigned char;
    enum class SweepContactKind : unsigned char;

    class WeaponSweepDebug
    {
    public:
        explicit WeaponSweepDebug(osg::Group* sceneRoot);
        ~WeaponSweepDebug();

        void setEnabled(bool enabled);
        bool isEnabled() const { return mEnabled; }

        void clear();
        void update(float dt);

        void recordLiveWeapon(const std::vector<osg::Vec3f>& vertices,
            const std::vector<std::pair<std::size_t, std::size_t>>& edges, const osg::Matrixf& matrix,
            const ESM::RefId& weaponType, float base, float tip, bool activeSwing, bool isPlayer,
            const struct WeaponColliderAdjust* combatAdjust = nullptr, const osg::Matrixf* combatMatrix = nullptr);

        void recordSweepTrail(const osg::Vec3f& from, const osg::Vec3f& to, WeaponZone zone, bool isPlayer,
            bool isMotion, bool wallOnly = false);

        void recordContact(SweepContactKind kind, const osg::Vec3f& position, const osg::Vec3f& normal,
            const osg::Vec3f& sweepFrom, const osg::Vec3f& sweepTo, int hitPart, bool isPlayer);

        void recordImpactOutline(const std::vector<osg::Vec3f>& vertices,
            const std::vector<std::pair<std::size_t, std::size_t>>& edges, const osg::Matrixf& matrix,
            const osg::Vec4f& color, float ttl = 2.0f);

        // Visualize anatomical dismemberment cut zones (head/neck, wrists, arms, torso/waist, legs)
        // on a nearby actor or ragdoll in 3D when weapon sweep debug mode is enabled.
        void recordActorAnatomicalZones(const MWWorld::Ptr& actor, const Animation* animation);

        // Visualize NPC physical hull/capsule collider (and active guard shield triangles if raised).
        void recordActorCollider(const MWWorld::Ptr& actor, const Animation* animation, const osg::Vec3f& position,
            const osg::Vec3f& halfExtents, bool isDead);

        // Visualize nearby dynamic physical props (bottles, cups, crates, furniture) bounding wireframes.
        void recordPropCollider(const osg::BoundingBox& bounds, bool isFurniture);

        // Visualize player kick boot swept sphere capsule (exact from->to + radius + optional sole drop).
        void recordKickBootCollider(const osg::Vec3f& from, const osg::Vec3f& to, float radius, float soleDrop);

        // Visualize player slide boot/trip 3-lane collider while mBrutalSlidePhase != 0.
        void recordSlideFootCollider(
            const osg::Vec3f& position, const osg::Vec3f& forward, const osg::Vec3f& halfExtents, int slidePhase);

    private:
        struct TimedLine
        {
            osg::Vec3f a, b;
            osg::Vec4f color;
            float age = 0.f;
            float ttl = 1.8f;
            bool overlay = false;
        };

        void ensureGeometry();
        void destroyGeometry();
        void pushLine(std::vector<TimedLine>& target, const osg::Vec3f& a, const osg::Vec3f& b,
            const osg::Vec4f& color, float ttl, bool overlay);

        osg::ref_ptr<osg::Group> mSceneRoot;
        osg::ref_ptr<osg::MatrixTransform> mRoot;
        osg::ref_ptr<osg::Geometry> mWorldGeometry;
        osg::ref_ptr<osg::Vec3Array> mWorldVertices;
        osg::ref_ptr<osg::Vec4Array> mWorldColors;
        osg::ref_ptr<osg::DrawArrays> mWorldDrawArrays;

        osg::ref_ptr<osg::Geometry> mOverlayGeometry;
        osg::ref_ptr<osg::Vec3Array> mOverlayVertices;
        osg::ref_ptr<osg::Vec4Array> mOverlayColors;
        osg::ref_ptr<osg::DrawArrays> mOverlayDrawArrays;

        std::vector<TimedLine> mTimedLines;
        std::vector<TimedLine> mContactLines;
        std::vector<TimedLine> mFrameLines;
        bool mEnabled = false;
    };
}

#endif
