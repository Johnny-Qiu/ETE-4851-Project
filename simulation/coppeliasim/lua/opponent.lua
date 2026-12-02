sim=require('sim')
-- Deliberately scripted kinematic opponent, not a model of another real car.
function sysCall_init()
    body=sim.getObject('..');vehicle=sim.getObject('/AGV')
    cfg=sim.unpackTable(sim.readCustomDataBlock(body,'SIM_SCENARIO'))
end
function sysCall_actuation()
    local raw=sim.readCustomDataBlock(vehicle,'SIM_REFEREE')
    local referee=raw and sim.unpackTable(raw) or {};local elapsed=-1
    if referee.active then elapsed=math.min(sim.getSimulationTime(),referee.stop_s or math.huge)-referee.start_s end
    local active=elapsed>=cfg.spawn_at_s
    local x,y=cfg.points[1][1],cfg.points[1][2];local vx,vy=0,0;local yaw=cfg.parked_yaw
    if active then
        local moving=math.max(0,elapsed-cfg.move_at_s);local remaining=moving*cfg.speed_mps;local finished=true
        for i=1,#cfg.points-1 do
            local a,b=cfg.points[i],cfg.points[i+1];local dx,dy=b[1]-a[1],b[2]-a[2];local length=math.sqrt(dx*dx+dy*dy)
            if length>0 and remaining<length then
                local f=remaining/length;x=a[1]+f*dx;y=a[2]+f*dy;finished=false
                if moving>0 then vx=cfg.speed_mps*dx/length;vy=cfg.speed_mps*dy/length;yaw=math.atan(vy,vx) end
                break
            end
            remaining=remaining-length;x=b[1];y=b[2]
        end
    end
    if referee.stop_s and sim.getSimulationTime()>=referee.stop_s then vx=0;vy=0 end
    sim.setObjectPosition(body,-1,{x,y,active and cfg.height_m/2 or -2})
    sim.setObjectOrientation(body,-1,{0,0,yaw})
    sim.writeCustomDataBlock(body,'SIM_OPPONENT_STATE',sim.packTable({time=sim.getSimulationTime(),active=active,x=x,y=y,yaw=yaw,vx=vx,vy=vy}))
end
