sim=require('sim')
-- Scripted Event 4 trader on a fixed timetable: piecewise-linear {t, x, y, yaw} keyframes in referee seconds.
-- It never reacts to our car. Hidden before its first keyframe and after its last (it has left the field).
-- simulation_fixtures.keyframe_track computes the same pose for the oracle tracks.
function sysCall_init()
    body=sim.getObject('..');vehicle=sim.getObject('/AGV')
    cfg=sim.unpackTable(sim.readCustomDataBlock(body,'SIM_SCENARIO'))
end
local function wrap(a) return math.atan(math.sin(a),math.cos(a)) end
function sysCall_actuation()
    local raw=sim.readCustomDataBlock(vehicle,'SIM_REFEREE')
    local referee=raw and sim.unpackTable(raw) or {}
    local k=cfg.keyframes;local x,y,yaw,visible=k[1][2],k[1][3],k[1][4],false
    if referee.active then
        local now=math.min(sim.getSimulationTime(),referee.stop_s or math.huge)-referee.start_s
        if now>=k[1][1] and now<=k[#k][1] then
            visible=true
            local a,b=k[1],k[#k]
            for i=1,#k-1 do if now<=k[i+1][1] then a,b=k[i],k[i+1];break end end
            local dt=b[1]-a[1];local f=dt>0 and (now-a[1])/dt or 1
            x=a[2]+f*(b[2]-a[2]);y=a[3]+f*(b[3]-a[3]);yaw=a[4]+f*wrap(b[4]-a[4])
        end
    end
    sim.setObjectPosition(body,-1,{x,y,visible and cfg.height_m/2 or -2})
    sim.setObjectOrientation(body,-1,{0,0,yaw})
end
