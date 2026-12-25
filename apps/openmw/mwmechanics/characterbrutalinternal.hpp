/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (characterbrutalinternal.hpp) is part of the OpenMW package.
 *
 * OpenMW is distributed as free software: you can redistribute it
 * and/or modify it under the terms of the GNU General Public License
 * version 3, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * version 3 along with this program. If not, see
 * https://www.gnu.org/licenses/ .
 */

#ifndef GAME_MWMECHANICS_CHARACTERBRUTALINTERNAL_HPP
#define GAME_MWMECHANICS_CHARACTERBRUTALINTERNAL_HPP

#include <string>
#include <string_view>

#include <osg/Vec2f>

#include <components/esm/refid.hpp>

#include "../mwphysics/joltlayers.hpp"

#include "brutalnpccombat.hpp"

namespace MWMechanics::CharacterBrutal
{
    extern const std::string sGroundFinisher;
    extern const std::string sBackstabOut;
    extern const std::string sImpaleSword;
    extern const std::string sDaggerThrow;

    inline constexpr std::string_view sBowKick = "brutal_npc_bow_kick";
    inline constexpr std::string_view sCrossbowKick = "brutal_npc_crossbow_kick";

    inline constexpr int sFinisherGround
        = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP;
    inline constexpr int sBackstabObstruction = sFinisherGround | MWPhysics::Layers::DYNAMIC_WORLD;

    std::string_view rangedSearchGroup(const ESM::RefId& type);
    std::string_view brutalNpcActionGroupName(BrutalNpcAction action);
    osg::Vec2f sampleBrutalNpcActionPos(BrutalNpcAction action, float time);
    bool isBrutalOneHanded(ESM::RefId weaponType);
    float brutalComboPush(float impactCoeff);
    double brutalSimulationTime();
}

#endif /* GAME_MWMECHANICS_CHARACTERBRUTALINTERNAL_HPP */
