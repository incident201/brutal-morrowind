-- Compatibility bridge for Mercy: CAO (and similar OpenMW Lua combat AI overhauls).
-- Runs with zero per-frame overhead when Mercy: CAO is not installed.
-- Coordinates Mercy's non-fighting states (STAND_GROUND, MERCY, RETREAT, HIDE, custom casts)
-- and pick-only Magic Windows with Brutal Morrowind's C++ tactical combat overlay without
-- modifying Mercy itself.
local I = require('openmw.interfaces')
local omwself = require('openmw.self')
local types = require('openmw.types')

local SOURCE = 'BrutalMorrowind'
local POST_ACTION_COMBAT_PAUSE = 0.35

local mercy = nil
local checked = false
local extensionsRegistered = false
local hasPartSwitches = false

local lastSuppress = nil
local lastManaged = nil
local lastBlockNative = nil
local lastPauseCombat = false
local lastPauseLocomotion = false
local wantPauseCombat = false
local wantPauseLocomotion = false
local prevLock = 0
local postActionTimer = 0

local function setSuppress(v)
    if lastSuppress == v then
        return
    end
    lastSuppress = v
    if omwself._setBrutalExternalAiSuppress then
        omwself:_setBrutalExternalAiSuppress(v)
    end
end

local function setManaged(v)
    if lastManaged == v then
        return
    end
    lastManaged = v
    if omwself._setBrutalExternalAiManaged then
        omwself:_setBrutalExternalAiManaged(v)
    end
end

local function setBlockNative(v)
    if lastBlockNative == v then
        return
    end
    lastBlockNative = v
    if omwself._setBrutalExternalAiBlockNative then
        omwself:_setBrutalExternalAiBlockNative(v)
    end
end

local function applyPause(pauseCombat, pauseLocomotion)
    wantPauseCombat = pauseCombat
    wantPauseLocomotion = pauseLocomotion
    if not mercy or not hasPartSwitches then
        return
    end
    if lastPauseCombat ~= pauseCombat then
        lastPauseCombat = pauseCombat
        mercy.combatEnabled(SOURCE, not pauseCombat)
    end
    if lastPauseLocomotion ~= pauseLocomotion then
        lastPauseLocomotion = pauseLocomotion
        mercy.locomotionEnabled(SOURCE, not pauseLocomotion)
    end
end

local function attachMercy()
    if checked then
        return mercy ~= nil
    end
    checked = true
    local iface = I.MercyCAO
    if not iface then
        return false
    end
    mercy = iface
    hasPartSwitches = type(mercy.combatEnabled) == 'function'
        and type(mercy.locomotionEnabled) == 'function'

    -- Fallback for older Mercy: CAO releases that lack combatEnabled/locomotionEnabled.
    -- Registered on first activation, before Mercy finishes building its behaviour trees.
    if not hasPartSwitches and not extensionsRegistered and type(mercy.addExtension) == 'function' then
        extensionsRegistered = true
        mercy.addExtension('Combat', 'FIGHT', 'Any', {
            name = 'BrutalMorrowind_CombatPause',
            run = function(task)
                if wantPauseCombat then
                    return task:running()
                end
                return task:fail()
            end,
        })
        mercy.addExtension('Locomotion', 'FIGHT', 'Any', {
            name = 'BrutalMorrowind_LocomotionPause',
            run = function(task)
                if wantPauseLocomotion then
                    return task:running()
                end
                return task:fail()
            end,
        })
    end
    return true
end

-- Mercy caches record reach until the weapon changes. For one behaviour-tree
-- tick, use the visible reach of this two-hand pose as the preferred gap. Never
-- leave that value in its cache or overwrite a new decision on a weapon change.
local savedState, savedReach, appliedReach
local function setReach(state, reach)
    state.reach = reach
end

local function limitRange(limit)
    local state = mercy.state
    if not state or type(state.reach) ~= 'number' or state.reach <= limit then
        return
    end
    local old = state.reach
    -- Other external AI versions may expose a read-only state.
    if pcall(setReach, state, limit) then
        savedState, savedReach, appliedReach = state, old, limit
    end
end

local function restoreRange()
    if savedState and savedState.reach == appliedReach then
        pcall(setReach, savedState, savedReach)
    end
    savedState, savedReach, appliedReach = nil, nil, nil
end

local function releaseAll()
    restoreRange()
    prevLock = 0
    postActionTimer = 0
    applyPause(false, false)
    setSuppress(false)
    setManaged(false)
    setBlockNative(false)
end

-- The script is built in, so its onUpdate runs before Mercy. Read the decision
-- after Mercy has updated, including the first frame of a fight or spell window.
local function onExternalAiUpdated()
    restoreRange()
    if not mercy or mercy.enabled == false then
        releaseAll()
        return
    end
    local st = mercy.state
    local fightState = (st and st.COMBAT_STATE and st.COMBAT_STATE.FIGHT) or 'FIGHT'
    local inFight = st ~= nil
        and st.combatState == fightState
        and not st.castingCustom
        and not st.repositioning
    local blockNative = st ~= nil
        and (st.blockEngineAttack == true or (st.magicBusy == true and st.vanillaBehavior == true))

    -- On entry to FIGHT or a weapon change Mercy fills its cache *after*
    -- our pre-update. A burst can already have been queued at the old reach.
    -- Reject only a new out-of-range button press, never release a windup,
    -- interrupt a cast or change Mercy's movement/target selection.
    if inFight and not blockNative and not st.vanillaBehavior and not st.attackGroup
        and type(st.range) == 'number' and omwself.controls.use ~= omwself.ATTACK_TYPE.NoAttack
        and omwself.controls.use == st.attack and types.Actor.getStance(omwself) == types.Actor.STANCE.Weapon then
        local _, _, _, range, planted = omwself:_getBrutalExternalAiState()
        if range and range > 0 and not planted and st.range > range + 2 then
            omwself.controls.use = omwself.ATTACK_TYPE.NoAttack
        end
    end

    setSuppress(not inFight or blockNative)
    -- Native follow-ups must respect the same pause if Mercy hands navigation back.
    setBlockNative(blockNative or (inFight and postActionTimer > 0))
end

local function onUpdate(dt)
    if dt <= 0 then
        return
    end
    if not attachMercy() then
        return
    end
    if mercy.enabled == false or types.Actor.isDead(omwself) then
        releaseAll()
        return
    end

    setManaged(true)
    -- Apply the engine lock before Mercy can start another swing or strafe.
    local inFight = lastSuppress == false
    local lock, fullStagger, hitRecovery, range, planted = omwself:_getBrutalExternalAiState()
    if inFight and range and range > 0 then
        limitRange(range)
    end

    -- After a full-body Brutal action finishes (e.g. AttackFast/AttackRight/Bash/Kick), give a
    -- brief combat-only breather while immediately releasing Locomotion so Mercy's paused
    -- StartAttack node does not glue an instant 0ms follow-up swing onto the action's last frame.
    if prevLock >= 3 and lock < 3 and inFight then
        postActionTimer = POST_ACTION_COMBAT_PAUSE
    elseif postActionTimer > 0 then
        postActionTimer = math.max(0, postActionTimer - dt)
    end
    if not inFight then
        postActionTimer = 0
    end
    prevLock = lock

    local pauseCombat = false
    -- Keep normal charge/release under Mercy control. The attack already
    -- contains the step and weight transfer, so don't strafe out of contact.
    local pauseLocomotion = inFight and planted == true
    if lock >= 3 then
        -- Full-body engine ownership (weapon/shield pickup, BrutalNpcAction, bow kick,
        -- leap, lunge, grab and throw, sword clinch, backstab, ground finisher).
        pauseCombat = true
        pauseLocomotion = true
    elseif inFight then
        if lock == 2 or fullStagger then
            -- Braced melee guard or full-body Brutal stagger/knockdown/standup.
            pauseCombat = true
            pauseLocomotion = true
        elseif lock == 1 or hitRecovery or postActionTimer > 0 then
            -- Advancing under missile shield guard, minor upper-body flinch, or brief
            -- post-action breather: keep Mercy's locomotion running while holding back attacks.
            pauseCombat = true
        end
    end

    applyPause(pauseCombat, pauseLocomotion)
end

return {
    engineHandlers = {
        onActive = function()
            if not mercy then
                checked = false
            end
            attachMercy()
        end,
        onInactive = function()
            releaseAll()
        end,
        onLoad = function()
            restoreRange()
            checked = false
            mercy = nil
            lastSuppress = nil
            lastManaged = nil
            lastBlockNative = nil
            lastPauseCombat = false
            lastPauseLocomotion = false
            wantPauseCombat = false
            wantPauseLocomotion = false
            prevLock = 0
            postActionTimer = 0
        end,
        onUpdate = onUpdate,
        _onBrutalExternalAiUpdated = onExternalAiUpdated,
    },
}
