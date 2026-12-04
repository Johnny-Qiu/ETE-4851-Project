sim=require('sim')
-- Deliberately scripted kinematic opponent, not a model of another real car.
-- Optional deploy_points/deploy_at_s/deploy_speed_mps: a scripted deployment drive
-- ending at points[1], before move_at_s (simulation_fixtures.oracle_track matches).
function sysCall_init()
    body=sim.getObject('..');vehicle=sim.getObject('/AGV')
    cfg=sim.unpackTable(sim.readCustomDataBlock(body,'SIM_SCENARIO'))
end
local function along(points,remaining,speed)
    for i=1,#points-1 do
        local a,b=points[i],points[i+1];local dx,dy=b[1]-a[1],b[2]-a[2];local length=math.sqrt(dx*dx+dy*dy)
        if length>0 and remaining<length then
            local f=remaining/length
            return a[1]+f*dx,a[2]+f*dy,speed*dx/length,speed*dy/length,false
        end
        remaining=remaining-length
    end
    local last=points[#points];return last[1],last[2],0,0,true
end
function sysCall_actuation()
    local raw=sim.readCustomDataBlock(vehicle,'SIM_REFEREE')
    local referee=raw and sim.unpackTable(raw) or {};local elapsed=-1
    if referee.active then elapsed=math.min(sim.getSimulationTime(),referee.stop_s or math.huge)-referee.start_s end
    local active=elapsed>=cfg.spawn_at_s
    -- A reactive opponent's move time is decided by the referee (sim_game_inputs).
    local move_at=referee.opponent_move_at_s or cfg.move_at_s
    local x,y=cfg.points[1][1],cfg.points[1][2];local vx,vy=0,0;local yaw=cfg.parked_yaw
    if active then
        local deployed=true
        if cfg.deploy_points and elapsed<move_at then
            local speed=cfg.deploy_speed_mps or cfg.speed_mps;local moving=math.max(0,elapsed-cfg.deploy_at_s)
            local dx,dy,dvx,dvy,finished=along(cfg.deploy_points,moving*speed,speed)
            if not finished then
                deployed=false;x,y=dx,dy
                if moving>0 then vx,vy=dvx,dvy;yaw=math.atan(vy,vx) end
            end
        end
        if deployed then
            local moving=math.max(0,elapsed-move_at)
            local fx,fy,fvx,fvy,finished=along(cfg.points,moving*cfg.speed_mps,cfg.speed_mps)
            x,y=fx,fy
            if moving>0 and not finished then vx,vy=fvx,fvy;yaw=math.atan(vy,vx) end
        end
    end
    if referee.stop_s and sim.getSimulationTime()>=referee.stop_s then vx=0;vy=0 end
    sim.setObjectPosition(body,-1,{x,y,active and cfg.height_m/2 or -2})
    sim.setObjectOrientation(body,-1,{0,0,yaw})
    sim.writeCustomDataBlock(body,'SIM_OPPONENT_STATE',sim.packTable({time=sim.getSimulationTime(),active=active,x=x,y=y,yaw=yaw,vx=vx,vy=vy}))
end
