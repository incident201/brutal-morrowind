-- Compatibility bridge for external OpenMW Lua combat/AI mods:
--   * Mercy: CAO (MercyCAO)
--   * Take Cover (TakeCover)
--   * Fair Care (FairCare)
--   * N'Garde fallback guard (NGardeFencer)
-- Runs with zero per-frame overhead when none of these mods are installed.
-- Coordinates non-fighting routines (Mercy STAND_GROUND/MERCY/RETREAT/HIDE/casts,
-- Take Cover hiding/fleeing/repositioning, Fair Care healing/item-heal windows)
-- with Brutal Morrowind's C++ tactical combat overlay without modifying any mod.
local async = require('openmw.async')
local core = require('openmw.core')
local I = require('openmw.interfaces')
local omwself = require('openmw.self')
local types = require('openmw.types')
local S = require('scripts.brutal_morrowind.settings')

local SOURCE = 'BrutalMorrowind'
local POST_ACTION_COMBAT_PAUSE = 0.35

local hasMercyContent = core.contentFiles and core.contentFiles.has('mercycao.omwscripts') or false
local hasTakeCoverContent = core.contentFiles and core.contentFiles.has('takecover.omwscripts') or false
local hasFairCareContent = core.contentFiles and core.contentFiles.has('faircare.omwscripts') or false
local hasNGardeContent = core.contentFiles and core.contentFiles.has('ngarde.omwscripts') or false
local anyKnownModContent = hasMercyContent or hasTakeCoverContent or hasFairCareContent or hasNGardeContent

local mercy = nil
local mercyChecked = false
local extensionsRegistered = false
local hasPartSwitches = false
local ngardeStopped = false

local lastSuppress = nil
local lastManaged = nil
local lastBlockNative = nil
local lastObserve = nil
local lastRangedHasTC = nil
local lastRangedOccupied = nil
local lastPauseCombat = false
local lastPauseLocomotion = false
local wantPauseCombat = false
local wantPauseLocomotion = false
local prevLock = 0
local postActionTimer = 0
local prevMercyCombatState = nil
local prevHpRatio = 1
local fallbackProbeScheduled = false
local fallbackActive = false
local fallbackLastTime = nil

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

local function setObserve(v)
    if lastObserve == v then
        return
    end
    lastObserve = v
    if omwself._setBrutalExternalAiObserve then
        omwself:_setBrutalExternalAiObserve(v)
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
    if mercyChecked then
        return mercy ~= nil
    end
    mercyChecked = true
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

local function shouldSuppressNGarde()
    if not S.get('enabled') then
        return false
    end
    return S.get('activeBlockEnabled') or S.get('parryEnabled') or S.get('npcAiTweaks')
end

local function enforceNGardeStop()
    local ng = I.NGardeFencer
    if not ng then
        ngardeStopped = false
        return
    end
    if not shouldSuppressNGarde() then
        ngardeStopped = false
        return
    end
    -- Primary suppression uses N'Garde's NGarde_disableModKey so fencer.lua keeps
    -- its target state intact if the user later disables Brutal mid-fight. Only
    -- invoke stopProcessing() as a fallback if a newer N'Garde ignores disableMod.
    local activeParry = (type(ng.isParrying) == 'function' and ng.isParrying())
        or (type(ng.startedParry) == 'function' and ng.startedParry())
        or (type(ng.isAttackForbidden) == 'function' and ng.isAttackForbidden())
    if activeParry then
        if type(ng.stopProcessing) == 'function' then
            ng.stopProcessing()
        elseif type(ng.forceLowerGuard) == 'function' then
            ng.forceLowerGuard()
        end
        ngardeStopped = true
    end
end

local function readOtherModStates()
    local tc = I.TakeCover
    local fc = I.FairCare
    local tcSuppress, tcEvading = false, false
    if tc then
        local hidden = type(tc.isHidden) == 'function' and tc.isHidden() == true
        local running = type(tc.isRunningToHidingSpot) == 'function' and tc.isRunningToHidingSpot() == true
        local repositioning = type(tc.isRepositioning) == 'function' and tc.isRepositioning() == true
        local fleeing = type(tc.isFleeing) == 'function' and tc.isFleeing() == true
        tcEvading = type(tc.isEvading) == 'function' and tc.isEvading() == true
        tcSuppress = hidden or running or repositioning or fleeing
    end
    local fcSuppress = false
    if fc then
        local healing = type(fc.isHealing) == 'function' and fc.isHealing() == true
        local itemHealWait = false
        if not healing and type(fc.getState) == 'function' then
            local st = fc.getState()
            itemHealWait = st ~= nil and st.wounded ~= nil and st.wounded.waitingAiSelfHealTime ~= nil
        end
        fcSuppress = healing or itemHealWait
    end
    return tc ~= nil, fc ~= nil, tcSuppress or fcSuppress, tcEvading
end

local function setCombatState(state, value)
    state.combatState = value
end

local function isValidObject(obj)
    return type(obj) == 'userdata' and obj:isValid()
end

local function actorHasInvisibility(actor)
    if not isValidObject(actor) then
        return false
    end
    local effects = types.Actor.activeEffects(actor)
    local inv = effects and core.magic and core.magic.EFFECT_TYPE
        and effects:getEffect(core.magic.EFFECT_TYPE.Invisibility)
    return inv ~= nil and inv.magnitude > 0
end

local function targetHasInvisibility(target)
    if not isValidObject(target) or not types.Player.objectIsInstance(target) then
        return false
    end
    return actorHasInvisibility(target)
end

local function targetIsMagicallyHidden(target)
    if not isValidObject(target) or not types.Player.objectIsInstance(target) then
        return false
    end
    local effects = types.Actor.activeEffects(target)
    if not effects or not core.magic or not core.magic.EFFECT_TYPE then
        return false
    end
    local inv = effects:getEffect(core.magic.EFFECT_TYPE.Invisibility)
    if inv and inv.magnitude > 0 then
        return true
    end
    local cham = effects:getEffect(core.magic.EFFECT_TYPE.Chameleon)
    return cham ~= nil and cham.magnitude >= 75
end

local function releaseMercyOnly()
    restoreRange()
    prevLock = 0
    postActionTimer = 0
    prevMercyCombatState = nil
    prevHpRatio = 1
    applyPause(false, false)
end

-- Take Cover may hold a shot before isRepositioning() becomes true. C++ also
-- checks for a pending Lua control write in that window. Never pause either mod
-- just because a bow is drawn.
local function setRangedControl(hasTC, occupied)
    if lastRangedHasTC == hasTC and lastRangedOccupied == occupied then
        return
    end
    lastRangedHasTC = hasTC
    lastRangedOccupied = occupied
    if omwself._setBrutalRangedControl then
        omwself:_setBrutalRangedControl(hasTC, occupied)
    end
end

local function releaseAll()
    setRangedControl(false, false)
    releaseMercyOnly()
    setSuppress(false)
    setManaged(false)
    setBlockNative(false)
    setObserve(false)
end

-- The script is built in, so its onUpdate runs before mod scripts. Read the final
-- decision after Mercy, Take Cover and Fair Care have updated, including the
-- first frame of a fight, spell window, hiding run or heal.
local function onExternalAiUpdated()
    restoreRange()
    if types.Actor.isDead(omwself) then
        releaseAll()
        return
    end
    enforceNGardeStop()

    local hasTC, hasFC, otherSuppress, tcEvading = readOtherModStates()
    local mercyActive = mercy ~= nil and mercy.enabled ~= false

    if not mercyActive then
        setRangedControl(hasTC, otherSuppress or tcEvading)
        releaseMercyOnly()
        setObserve(hasTC or hasFC)
        -- If Mercy is installed and only paused by Take Cover's ranged dodge,
        -- keep native mBrutalNpcFlee disabled for that brief evasion window.
        setManaged(mercy ~= nil and tcEvading)
        setSuppress(otherSuppress)
        setBlockNative(otherSuppress)
        return
    end

    local st = mercy.state
    local fightState = (st and st.COMBAT_STATE and st.COMBAT_STATE.FIGHT) or 'FIGHT'
    local retreatState = (st and st.COMBAT_STATE and st.COMBAT_STATE.RETREAT) or 'RETREAT'
    local hideState = (st and st.COMBAT_STATE and st.COMBAT_STATE.HIDE) or 'HIDE'
    local hp = types.Actor.stats.dynamic.health(omwself)
    local hpRatio = (hp and hp.base > 0) and (hp.current / hp.base) or 1
    local enemy = st and st.enemyActor or nil
    if not isValidObject(enemy) then
        enemy = nil
        if I.AI and I.AI.getActiveTarget then
            enemy = I.AI.getActiveTarget('Combat')
        end
    end
    local isInvisFlightState = st ~= nil and (st.combatState == retreatState
        or (st.combatState == hideState and not actorHasInvisibility(omwself)))
    if S.get('enabled') and isInvisFlightState and not otherSuppress
        and hpRatio >= 0.45 and hpRatio >= prevHpRatio - 0.15
        and (prevMercyCombatState == fightState or (prevMercyCombatState == nil and hpRatio >= 0.85)) then
        if targetHasInvisibility(enemy) then
            -- Mercy: CAO rolls a 50% Invisibility-only RETREAT before its pause checks,
            -- and its Locomotion tree can synchronously transition RETREAT -> HIDE on the same frame.
            -- Preserve legitimate low-HP retreats and Mercy's own Vanish-to-hide spell, but route
            -- healthy NPCs back to FIGHT so Brutal's blind-combat AI handles Invisibility consistently.
            pcall(setCombatState, st, fightState)
        end
    end
    prevMercyCombatState = st and st.combatState or nil
    prevHpRatio = hpRatio
    local enemyHidden = S.get('enabled') and targetIsMagicallyHidden(enemy)
    if enemyHidden then
        postActionTimer = 0
    end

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
    if inFight and not blockNative and not otherSuppress and not st.vanillaBehavior and not st.attackGroup
        and type(st.range) == 'number' and omwself.controls.use ~= omwself.ATTACK_TYPE.NoAttack
        and omwself.controls.use == st.attack and types.Actor.getStance(omwself) == types.Actor.STANCE.Weapon then
        local _, _, _, range, planted = omwself:_getBrutalExternalAiState()
        if range and range > 0 and not planted and st.range > range + 2 then
            omwself.controls.use = omwself.ATTACK_TYPE.NoAttack
        end
    end

    setObserve(hasTC or hasFC)
    -- Mercy clears vanillaBehavior before it can return through a fallback
    -- path with engine AI enabled. After a kick this can persist indefinitely.
    -- Explicit locks still win. Otherwise use actual AI ownership and control
    -- writes in AiCombat so Brutal can choose a blade on the first free tick.
    setRangedControl(hasTC, otherSuppress or tcEvading or not inFight or blockNative)
    setSuppress(not inFight or blockNative or otherSuppress)
    -- Native follow-ups must respect the same pause if Mercy hands navigation back,
    -- but never let a brief post-action breather block blind combat against a hidden player.
    setBlockNative(blockNative or otherSuppress or tcEvading or (inFight and postActionTimer > 0 and not enemyHidden))
end

local function onUpdate(dt)
    if dt <= 0 then
        return
    end
    if not anyKnownModContent and not mercy
        and not I.MercyCAO and not I.TakeCover and not I.FairCare and not I.NGardeFencer then
        return
    end
    if types.Actor.isDead(omwself) then
        releaseAll()
        return
    end

    enforceNGardeStop()

    local hasMercy = attachMercy()
    local hasTC = I.TakeCover ~= nil
    local hasFC = I.FairCare ~= nil
    setObserve(hasTC or hasFC)

    if not hasMercy then
        if not hasTC and not hasFC then
            setSuppress(false)
            setManaged(false)
            setBlockNative(false)
        end
        return
    end
    if mercy.enabled == false then
        releaseMercyOnly()
        local _, _, otherSuppress, tcEvading = readOtherModStates()
        setManaged(tcEvading)
        setSuppress(otherSuppress)
        setBlockNative(otherSuppress)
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

-- When none of the known external combat .omwscripts content files are active,
-- omit the per-frame onUpdate engine handler entirely (true zero per-frame cost),
-- while still probing once after activation in case a user renamed a mod file.
local fallbackTimerGen = 0

local function needsFallbackTick()
    if types.Actor.isDead(omwself) then
        return false
    end
    return mercy ~= nil or I.MercyCAO ~= nil or I.TakeCover ~= nil or I.FairCare ~= nil
end

local function stopFallbackTick()
    fallbackActive = false
    fallbackLastTime = nil
    fallbackTimerGen = fallbackTimerGen + 1
end

local function scheduleFallbackTick(gen)
    async:newUnsavableSimulationTimer(0.016, function()
        if not fallbackActive or gen ~= fallbackTimerGen then
            return
        end
        if not needsFallbackTick() then
            releaseAll()
            stopFallbackTick()
            return
        end
        local now = core.getSimulationTime()
        local dt = fallbackLastTime and math.max(0, now - fallbackLastTime) or 0.016
        fallbackLastTime = now
        if dt > 0 then
            onUpdate(dt)
        end
        if fallbackActive and gen == fallbackTimerGen then
            if needsFallbackTick() then
                scheduleFallbackTick(gen)
            else
                stopFallbackTick()
            end
        end
    end)
end

local function probeRenamedMods()
    fallbackProbeScheduled = false
    if anyKnownModContent or fallbackActive then
        return
    end
    if needsFallbackTick() then
        fallbackActive = true
        fallbackLastTime = core.getSimulationTime()
        fallbackTimerGen = fallbackTimerGen + 1
        local gen = fallbackTimerGen
        onUpdate(0.016)
        if fallbackActive and gen == fallbackTimerGen then
            if needsFallbackTick() then
                scheduleFallbackTick(gen)
            else
                stopFallbackTick()
            end
        end
    end
end

local function scheduleFallbackProbe()
    if anyKnownModContent or fallbackActive or fallbackProbeScheduled then
        return
    end
    fallbackProbeScheduled = true
    async:newUnsavableSimulationTimer(0, probeRenamedMods)
end

local engineHandlers = {
    onInit = function()
        scheduleFallbackProbe()
    end,
    onActive = function()
        if not mercy then
            mercyChecked = false
        end
        attachMercy()
        enforceNGardeStop()
        scheduleFallbackProbe()
    end,
    onInactive = function()
        releaseAll()
        ngardeStopped = false
        stopFallbackTick()
    end,
    onLoad = function()
        restoreRange()
        mercyChecked = false
        mercy = nil
        ngardeStopped = false
        fallbackProbeScheduled = false
        stopFallbackTick()
        lastSuppress = nil
        lastManaged = nil
        lastBlockNative = nil
        lastObserve = nil
        lastRangedHasTC = nil
        lastRangedOccupied = nil
        lastPauseCombat = false
        lastPauseLocomotion = false
        wantPauseCombat = false
        wantPauseLocomotion = false
        prevLock = 0
        postActionTimer = 0
        prevMercyCombatState = nil
        prevHpRatio = 1
        scheduleFallbackProbe()
    end,
    _onBrutalExternalAiUpdated = onExternalAiUpdated,
}
if anyKnownModContent then
    engineHandlers.onUpdate = onUpdate
end

return {
    interfaceName = 'BrutalExternalAiCompat',
    interface = {
        status = function()
            return {
                mercy = mercy ~= nil and mercy.enabled ~= false,
                takeCover = I.TakeCover ~= nil,
                fairCare = I.FairCare ~= nil,
                ngarde = I.NGardeFencer ~= nil,
                ngardeStopped = ngardeStopped,
                suppress = lastSuppress == true,
                managed = lastManaged == true,
                blockNative = lastBlockNative == true,
                observe = lastObserve == true,
                pauseCombat = lastPauseCombat,
                pauseLocomotion = lastPauseLocomotion,
            }
        end,
    },
    engineHandlers = engineHandlers,
    eventHandlers = {},
}
