#ifndef MWLUA_NEARBYBINDINGS_H
#define MWLUA_NEARBYBINDINGS_H

#include <optional>
#include <type_traits>

#include <osg/Vec3f>
#include <sol/forward.hpp>
#include <sol/traits.hpp>

#include "../mwphysics/raycasting.hpp"
#include "object.hpp"

namespace MWLua
{
    struct Context;

    // A result can outlive the scene, even for a synchronous ray kept by a script.
    struct LuaRayResult
    {
        bool mHit;
        osg::Vec3f mHitPos;
        osg::Vec3f mHitNormal;
        std::optional<ObjectId> mHitObject;

        explicit LuaRayResult(const MWPhysics::RayCastingResult& result)
            : mHit(result.mHit)
            , mHitPos(result.mHitPos)
            , mHitNormal(result.mHitNormal)
        {
            if (!result.mHitObject.isEmpty())
                mHitObject = getId(result.mHitObject);
        }
    };

    sol::table initNearbyPackage(const Context& context);
}

namespace sol
{
    template <>
    struct is_automagical<MWLua::LuaRayResult> : std::false_type
    {
    };
}

#endif // MWLUA_NEARBYBINDINGS_H
