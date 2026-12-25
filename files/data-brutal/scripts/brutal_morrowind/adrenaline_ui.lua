-- Vertical gauge right of the native health/magicka/fatigue bars, exactly their height.
-- The engine's HUD layout moves the weapon/spell/sneak boxes 18 units right to make room,
-- leaving the native 4-unit gap between boxes on both sides of the gauge.
local ui=require('openmw.ui')
local util=require('openmw.util')
local I=require('openmw.interfaces')
local v2=util.vector2
local track=ui.texture{path='textures/menu_bar_gray.dds'}
-- openmw_hud.layout: the bars span x 13..78 and y 146..188 of a 200-unit bottom-anchored HUD.
local LEFT,TOP,WIDTH,HEIGHT=82,-54,14,42
local INNER=HEIGHT-2
local GOLD,BRIGHT=util.color.rgb(1,.8,.25),util.color.rgb(1,.97,.75)
local element,lastAmount,lastReady,lastPulse,lastScreen,shown=nil,nil,nil,nil,nil,false
local function destroy()
    if element then element:destroy();element=nil end
    lastAmount,lastReady,lastPulse,lastScreen=nil,nil,nil,nil
    shown=false
end
local function hudLayerSize()
    local idx=ui.layers and ui.layers.indexOf and ui.layers.indexOf('HUD')
    if idx and ui.layers[idx] then return ui.layers[idx].size end
    return ui.screenSize()
end
local function draw(amount,capacity,visible,time)
    if not visible then destroy();return end
    if type(amount)~='number' or amount~=amount then amount=0 end
    if type(capacity)~='number' or capacity~=capacity or capacity<=0 then capacity=100 end
    local ready=amount>=capacity
    local pulse=ready and math.floor((0.5+0.5*math.sin(time*4))*12)/12 or 0
    if element then
        shown=true
        if amount==lastAmount and ready==lastReady and pulse==lastPulse then
            local screen=hudLayerSize()
            if lastScreen and screen and screen.x==lastScreen.x and screen.y==lastScreen.y then return end
            lastScreen=screen
            element:update()
            return
        end
    end
    local screen=hudLayerSize()
    local height=math.floor(INNER*math.max(0,math.min(1,amount/capacity))+.5)
    local fillColor=ready and util.color.rgb(GOLD.r+(BRIGHT.r-GOLD.r)*pulse,GOLD.g+(BRIGHT.g-GOLD.g)*pulse,
        GOLD.b+(BRIGHT.b-GOLD.b)*pulse) or GOLD
    if not element then
        element=ui.create{
            type=ui.TYPE.Widget,layer='HUD',name='BrutalAdrenaline',
            -- HUD-layer coordinates inherit native GUI scaling, like the layout itself.
            props={position=v2(LEFT,TOP),relativePosition=v2(0,1),size=v2(WIDTH,HEIGHT)},
            content=ui.content{
                {type=ui.TYPE.Image,props={resource=track,position=v2(1,1),size=v2(WIDTH-2,INNER),color=util.color.rgb(.11,.09,.06)}},
                {name='fill',type=ui.TYPE.Image,props={resource=track,position=v2(1,1+INNER-height),size=v2(WIDTH-2,height),color=fillColor}},
                {type=ui.TYPE.Widget,template=I.MWUI.templates.borders,props={position=v2(0,0),size=v2(WIDTH,HEIGHT)}},
            },
        }
        shown=true
        lastAmount,lastReady,lastPulse,lastScreen=amount,ready,pulse,screen
        return
    end
    local fill=element.layout.content.fill.props
    fill.position=v2(1,1+INNER-height)
    fill.size=v2(WIDTH-2,height)
    fill.color=fillColor
    element:update()
    lastAmount,lastReady,lastPulse,lastScreen=amount,ready,pulse,screen
end
return {draw=draw,destroy=destroy,isVisible=function() return shown end}
