local AI = require("openmw.interfaces").AI
local self = require("openmw.self")
local types = require("openmw.types")
local nearby = require("openmw.nearby")

local targets = {}
local idleWait = 0
local actorStagger
local function staggerOffset()
    if actorStagger == nil then
        local id = tostring(self.id or "")
        local h = 0
        for i = 1, #id do
            h = (h * 31 + id:byte(i)) % 19
        end
        actorStagger = h * 0.05
    end
    return actorStagger
end

local function emitTargetsChanged()
    for _, actor in ipairs(nearby.players) do
        actor:sendEvent("OMWMusicCombatTargetsChanged", { actor = self, targets = targets })
    end
end

local function onUpdate(dt)
    if idleWait > dt and next(targets) == nil then
        idleWait = idleWait - dt
        return
    end
    if types.Actor.isDeathFinished(self) then
        if next(targets) ~= nil then
            targets = {}
            emitTargetsChanged()
        end
        idleWait = 1.5 + staggerOffset()
        return
    end
    idleWait = 0
    if not types.Actor.isInActorsProcessingRange(self) then
        if next(targets) ~= nil then
            targets = {}
            emitTargetsChanged()
        end

        idleWait = 0.25 + staggerOffset() * 0.2
        return
    end

    -- Early-out for actors without targets and without combat state when the game is not paused
    -- TODO: use events or engine handlers to detect when targets change
    local isStanceNothing = types.Actor.getStance(self) == types.Actor.STANCE.Nothing
    if isStanceNothing and next(targets) == nil and not AI.isFleeing() and dt > 0 then
        idleWait = 0.15 + staggerOffset() * 0.1
        return
    end

    local newTargets = AI.getTargets("Combat")

    local changed = false
    if #newTargets ~= #targets then
        changed = true
    else
        for i, target in ipairs(targets) do
            if target ~= newTargets[i] then
                changed = true
                break
            end
        end
    end

    targets = newTargets
    if changed then
        emitTargetsChanged()
    end
end

local function onInactive()
    if next(targets) ~= nil then
        targets = {}
        emitTargetsChanged()
    end
end

return {
    engineHandlers = {
        onUpdate = onUpdate,
        onInactive = onInactive,
    },
}
