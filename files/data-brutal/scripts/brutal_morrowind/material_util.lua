-- Shared armor/weapon material classification for shield sounds and impact sparks.
local types = require('openmw.types')

local METALS = {
    'iron', 'steel', 'silver', 'ebony', 'dwemer', 'dwarven', 'daedric', 'adamantium', 'orcish',
    'imperial', 'nordic', 'indoril', 'herhand', 'royal', 'metal', 'chain', 'plate', 'brass', 'bronze', 'dwrv',
}
local NONMETAL = {
    'wood', 'chitin', 'bone', 'glass', 'crystal', 'bamboo', 'leather', 'cloth',
    'fur', 'hide', 'netch', 'boiled', 'studded', 'dreugh',
}
local WEAPON_METALS = { 'metal', 'bronze', 'brass', 'nordic', 'adamant', 'dwrv' }

local function mentions(name, materials)
    for _, material in ipairs(materials) do
        if string.find(name, material, 1, true) then
            return true
        end
    end
    return false
end

local function materialName(record)
    return string.lower((record.id or '') .. ' ' .. (record.model or ''))
end

-- Morrowind has no per-armor physics material. Match known metal families;
-- reject explicit nonmetal materials before checking broad faction names.
local function isMetalItem(item)
    if not item or not item:isValid() then
        return false
    end
    local record
    if types.Armor.objectIsInstance(item) then
        record = types.Armor.record(item)
    elseif types.Weapon.objectIsInstance(item) then
        record = types.Weapon.record(item)
    else
        return false
    end
    if not record then
        return false
    end
    local name = materialName(record)
    if mentions(name, NONMETAL) then
        return false
    end
    return mentions(name, METALS)
end

local function isMetalWeaponClash(weapon, guardWeaponId, guardTexture)
    if not weapon or not weapon:isValid() or not types.Weapon.objectIsInstance(weapon) then
        return false
    end
    if mentions(materialName(types.Weapon.record(weapon)), NONMETAL) then
        return false
    end
    local record = types.Weapon.records[guardWeaponId]
    if not record then
        return false
    end
    local name = materialName(record)
    -- The wooden staff borrows a steel battle axe texture. Conversely an
    -- iron spear has an explicitly wooden shaft. Check both the record and
    -- the diffuse map on the triangle that actually stopped this strike.
    local texture = string.lower(guardTexture or '')
    if mentions(name, NONMETAL) or mentions(texture, NONMETAL) then
        return false
    end
    return mentions(name, METALS) or mentions(texture, METALS)
        or mentions(name, WEAPON_METALS) or mentions(texture, WEAPON_METALS)
end

return {
    METALS = METALS,
    NONMETAL = NONMETAL,
    WEAPON_METALS = WEAPON_METALS,
    mentions = mentions,
    materialName = materialName,
    isMetalItem = isMetalItem,
    isMetalWeaponClash = isMetalWeaponClash,
}
