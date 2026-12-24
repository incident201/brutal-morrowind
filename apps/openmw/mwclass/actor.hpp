#ifndef GAME_MWCLASS_MOBILE_H
#define GAME_MWCLASS_MOBILE_H

#include "../mwworld/class.hpp"

#include "../mwmechanics/magiceffects.hpp"

#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadskil.hpp>

namespace ESM
{
    struct GameSetting;
}

namespace MWClass
{
    /// \brief Class holding functionality common to Creature and NPC
    class Actor : public MWWorld::Class
    {
    protected:
        explicit Actor(unsigned type)
            : Class(type)
        {
        }

        template <class GMST>
        float getSwimSpeedImpl(const MWWorld::Ptr& ptr, const GMST& gmst, const MWMechanics::MagicEffects& mageffects,
            float baseSpeed) const
        {
            return baseSpeed * (1.0f + 0.01f * mageffects.getOrDefault(ESM::MagicEffect::SwiftSwim).getMagnitude())
                * (gmst.fSwimRunBase->mValue.getFloat()
                    + 0.01f * getSkill(ptr, ESM::Skill::Athletics) * gmst.fSwimRunAthleticsMult->mValue.getFloat());
        }

        struct HitResponse
        {
            double time;
            bool light;
            bool charged;
            bool allowed;
            bool interruptsLeap(const MWWorld::Ptr& ptr, const MWMechanics::CreatureStats& stats) const;
            void record(MWMechanics::CreatureStats& stats, float healthDamage, bool weak) const;
        };
        static bool queueMeleeFall(
            const MWWorld::Ptr& ptr, const MWWorld::Ptr& attacker, MWMechanics::CreatureStats& stats);
        static HitResponse hitResponse(const MWMechanics::CreatureStats& stats, bool melee,
            bool charged, bool weak, bool ignoreStagger);

    public:
        ~Actor() override = default;

        // Creatures with compatible melee equipment join the same hit resolution
        // as NPCs. Other creature attacks have their own natural attack damage.
        void hit(const MWWorld::Ptr& ptr, float attackStrength, float attackWindUp, int type, const MWWorld::Ptr& victim,
            const osg::Vec3f& hitPosition, bool success, int contactPart, bool groundFinisher,
            const MWWorld::Ptr* followThroughWeapon,
            const MWMechanics::MeleeSweepHitInfo* sweepInfo = nullptr) const override;

        void adjustPosition(const MWWorld::Ptr& ptr, bool force) const override;
        ///< Adjust position to stand on ground. Must be called post model load
        /// @param force do this even if the ptr is flying

        void insertObject(const MWWorld::Ptr& ptr, const std::string& model, const osg::Quat& rotation,
            MWPhysics::PhysicsSystem& physics) const override;

        bool useAnim() const override;

        osg::Vec3f getRotationVector(const MWWorld::Ptr& ptr) const override;
        ///< Return desired rotations, as euler angles. Sets getMovementSettings(ptr).mRotation to zero.

        float getEncumbrance(const MWWorld::Ptr& ptr) const override;
        ///< Returns total weight of objects inside this object (including modifications from magic
        /// effects). Throws an exception, if the object can't hold other objects.

        bool allowTelekinesis(const MWWorld::ConstPtr& ptr) const override;
        ///< Return whether this class of object can be activated with telekinesis

        bool isActor() const override;

        /// Return current movement speed.
        float getCurrentSpeed(const MWWorld::Ptr& ptr) const override;

        bool consume(const MWWorld::Ptr& consumable, const MWWorld::Ptr& actor) const override;

        // not implemented
        Actor(const Actor&) = delete;
        Actor& operator=(const Actor&) = delete;
    };
}

#endif
