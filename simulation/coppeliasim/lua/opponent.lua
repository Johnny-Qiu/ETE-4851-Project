sim=require('sim')
-- Kinematic fixtures: legacy timed paths and the Friday differential-drive policy.
-- Optional deploy_points/deploy_at_s/deploy_speed_mps: a scripted deployment drive
-- ending at points[1], before move_at_s (simulation_fixtures.oracle_track matches).
local body,vehicle,base,cfg,actor,latest
local function distance(a,b)
    local dx,dy=a[1]-b[1],a[2]-b[2]
    return math.sqrt(dx*dx+dy*dy)
end

local function crosses(a,b,box,margin)
    local c,s=math.cos(box[3]),math.sin(box[3])
    local ax,ay=a[1]-box[1],a[2]-box[2]
    local dx,dy=b[1]-a[1],b[2]-a[2]
    local x,y=ax*c+ay*s,-ax*s+ay*c
    local u,v=dx*c+dy*s,-dx*s+dy*c
    local low,high=0,1
    local function clip(p,d,half)
        if math.abs(d)<1e-10 then return math.abs(p)<=half end
        local f,g=(-half-p)/d,(half-p)/d
        low=math.max(low,math.min(f,g))
        high=math.min(high,math.max(f,g))
        return low<=high
    end
    return clip(x,u,box[4]/2+margin) and clip(y,v,box[5]/2+margin)
end

local function driveClear(a,b)
    for _,box in ipairs(cfg.obstacles) do
        if crosses(a,b,box,actor.clearance) then return false end
    end
    return true
end

local function clearSight(a,b,sensorHeight)
    for _,box in ipairs(cfg.sensor_obstacles) do
        if sensorHeight<box[6] and crosses(a,b,box,0) then return false end
    end
    return true
end

local function inView(point,fov)
    if not fov or fov>=360 then return true end
    local bearing=math.atan(point[2]-actor.position[2],point[1]-actor.position[1])
    return math.abs(math.atan(math.sin(bearing-actor.yaw),math.cos(bearing-actor.yaw)))<=math.rad(fov)/2
end

local function sense(point,range,height,fov)
    return distance(actor.position,point)<=range and inView(point,fov) and clearSight(actor.position,point,height)
end

local function updateSight(own,elapsed)
    local fov=(cfg.role=='hunter' or cfg.camera_range_m) and cfg.sensing_fov_deg
    local lidar=sense(own,cfg.sensing_range_m,cfg.sensing_height_m,fov)
    if not cfg.camera_range_m then
        actor.sees_our_robot=lidar
        return
    end
    -- Both detectors face forward. Their independent height tests model a low
    -- LiDAR behind cover and the stereo camera's view over that same cover.
    local camera=sense(own,cfg.camera_range_m,cfg.camera_height_m,cfg.camera_fov_deg)
    actor.lidar_sees_our_robot,actor.camera_sees_our_robot=lidar,camera
    actor.sees_our_robot=lidar or camera
    if lidar and not actor.lidar_first_seen_s then actor.lidar_first_seen_s=elapsed end
    if camera and not actor.camera_first_seen_s then actor.camera_first_seen_s=elapsed end
end

local function markDiscovery(elapsed)
    if actor.first_discovery_s then return end
    actor.first_discovery_s=elapsed
    if actor.lidar_sees_our_robot and actor.camera_sees_our_robot then
        actor.discovery_sensor='both'
    elseif actor.lidar_sees_our_robot then
        actor.discovery_sensor='lidar'
    elseif actor.camera_sees_our_robot then
        actor.discovery_sensor='camera'
    end
end

local function startActor()
    actor={position=cfg.points[1],yaw=cfg.parked_yaw,state='WAIT',patrol_index=1,
        clearance=math.sqrt(cfg.length_m^2+cfg.width_m^2)/2+.02,turn_ready=0,
        nodes={},edges={},route={},moving_for=0,approach_s=0}
    local pad=actor.clearance+.025
    for _,box in ipairs(cfg.obstacles) do
        local c,s=math.cos(box[3]),math.sin(box[3])
        for _,i in ipairs({-1,1}) do
            for _,j in ipairs({-1,1}) do
                local x,y=i*(box[4]/2+pad),j*(box[5]/2+pad)
                table.insert(actor.nodes,{box[1]+x*c-y*s,box[2]+x*s+y*c})
            end
        end
    end
    for i,a in ipairs(actor.nodes) do
        actor.edges[i]={}
        for j,b in ipairs(actor.nodes) do
            if i~=j and driveClear(a,b) then actor.edges[i][j]=distance(a,b) end
        end
    end
end

local function plan(start,goal)
    if driveClear(start,goal) then return {goal} end
    local cost,parent,done={},{},{}
    for i,node in ipairs(actor.nodes) do
        if driveClear(start,node) then cost[i]=distance(start,node) end
    end
    local best,best_cost=nil,math.huge
    for _=1,#actor.nodes do
        local selected,value=nil,best_cost
        for i=1,#actor.nodes do
            if not done[i] and (cost[i] or math.huge)<value then selected,value=i,cost[i] end
        end
        if not selected then break end
        local node=actor.nodes[selected]
        done[selected]=true
        if driveClear(node,goal) and value+distance(node,goal)<best_cost then
            best,best_cost=selected,value+distance(node,goal)
        end
        for j,step in pairs(actor.edges[selected]) do
            if value+step<(cost[j] or math.huge) then
                parent[j],cost[j]=selected,value+step
            end
        end
    end
    if not best then return {} end
    local route={goal}
    while best do
        table.insert(route,1,actor.nodes[best])
        best=parent[best]
    end
    return route
end

local function go(goal,elapsed,dt)
    if not actor.goal or distance(actor.goal,goal)>.16 or #actor.route==0 then
        if elapsed>=actor.turn_ready then
            actor.route=plan(actor.position,goal)
            actor.goal=goal
            actor.turn_ready=elapsed+.18
        end
    end
    local nextPoint=actor.route[1]
    if not nextPoint then return 0,0 end
    local d=distance(actor.position,nextPoint)
    if d<1e-6 then table.remove(actor.route,1);return 0,0 end
    local x,y=actor.position[1],actor.position[2]
    local dx,dy=nextPoint[1]-x,nextPoint[2]-y
    local desired=math.atan(dy,dx)
    local angle=math.atan(math.sin(desired-actor.yaw),math.cos(desired-actor.yaw))
    local turn=cfg.yaw_rate_rps*dt
    if math.abs(angle)>turn then
        actor.yaw=actor.yaw+(angle>0 and turn or -turn)
        return 0,0
    end
    actor.yaw=desired
    local advance=math.min(d,cfg.speed_mps*dt)
    actor.position={x+dx/d*advance,y+dy/d*advance}
    return dx/d*advance/dt,dy/d*advance/dt
end

local function face(point,dt)
    local desired=math.atan(point[2]-actor.position[2],point[1]-actor.position[1])
    local angle=math.atan(math.sin(desired-actor.yaw),math.cos(desired-actor.yaw))
    local turn=cfg.yaw_rate_rps*dt
    if math.abs(angle)<=turn then actor.yaw=desired;return true end
    actor.yaw=actor.yaw+(angle>0 and turn or -turn)
    return false
end

function sysCall_init()
    body=sim.getObject('..');vehicle=sim.getObject('/AGV')
    cfg=sim.unpackTable(sim.readCustomDataBlock(body,'SIM_SCENARIO'))
    if cfg.policy=='typical_diff' then
        base=sim.getObject('/AGV/base_link')
        startActor()
    end
end

local function bound(value)
    return math.max(-cfg.field_limit_m,math.min(cfg.field_limit_m,value))
end

local function approach(own)
    local position=actor.position
    if distance(position,own)<=.55 and clearSight(position,own,0) then return nil end
    local bearing=math.atan(position[2]-own[2],position[1]-own[1])
    -- Try the near side first. A tall opponent can sense over cover, but
    -- it still has to go around it to arrive at a clear shot position.
    for _,step in ipairs({0,1,-1,2,-2,3,-3,4}) do
        local heading=bearing+step*math.pi/4
        local goal={bound(own[1]+.53*math.cos(heading)),bound(own[2]+.53*math.sin(heading))}
        if driveClear(goal,goal) and clearSight(goal,own,0) then return goal end
    end
    return nil
end

-- Optional memory_s/memory_lead_s (strong Hunter, match2d MemoryHunter): the last seen position,
-- pushed ahead along the last seen velocity for up to memory_lead_s, until memory_s has passed.
local function lastSeen(elapsed)
    local m=actor.memory
    if not cfg.memory_s or not m then return nil end
    if elapsed-m[1]>cfg.memory_s then actor.memory=nil;return nil end
    local lead=math.min(cfg.memory_lead_s or 0,elapsed-m[1])
    return {bound(m[2]+m[4]*lead),bound(m[3]+m[5]*lead)}
end

local function typical(referee,elapsed,active)
    local dt=sim.getSimulationTimeStep()
    local now=sim.getSimulationTime()
    local own=sim.getObjectPosition(base,-1)
    local vx,vy=0,0
    local frozen=referee.stop_s and now>=referee.stop_s
    if not referee.active then
        -- Reset the kinematic state if the explicit authority drops.
        if actor.started then startActor() end
    elseif active and not frozen then
        actor.started=true
        local goal
        if cfg.role=='hunter' then
            updateSight(own,elapsed)
            if cfg.memory_s and actor.sees_our_robot then
                local last=actor.previous_own or own
                actor.memory={elapsed,own[1],own[2],(own[1]-last[1])/dt,(own[2]-last[2])/dt}
            end
            actor.state=elapsed<cfg.move_at_s and 'SCAN' or 'PATROL'
            if elapsed>=cfg.move_at_s then
                local remembered=not actor.sees_our_robot and lastSeen(elapsed)
                if actor.sees_our_robot then
                    actor.state='CHASE'
                    goal=approach(own)
                elseif remembered then
                    -- Lost sight: go where our robot was last seen; there, face it, then forget it.
                    actor.state='SEARCH_LAST_SEEN'
                    goal=approach(remembered)
                    if not goal and face(remembered,dt) then actor.memory=nil end
                else
                    local patrol=cfg.patrol[actor.patrol_index]
                    if distance(actor.position,patrol)<.08 then
                        actor.patrol_index=actor.patrol_index%#cfg.patrol+1
                        patrol=cfg.patrol[actor.patrol_index]
                    end
                    goal=patrol
                end
            end
        else
            if elapsed>=60 then
                updateSight(own,elapsed)
            else
                actor.sees_our_robot=false
            end
            if not actor.hide_s then
                actor.state='DEPLOY'
                goal=cfg.hide
                -- Arrived: stop on this tick. Reporting the last approach speed with hide_s set made
                -- FridayReferee call a stationary-minute violation at arrival (Claude planner 2026-12-08).
                if distance(actor.position,goal)<.025 then actor.hide_s=elapsed;goal=nil end
            else
                actor.state=actor.fleeing and 'FLEE' or 'HIDE'
                if not actor.fleeing and actor.sees_our_robot and actor.previous_own then
                    local dx,dy=actor.position[1]-own[1],actor.position[2]-own[2]
                    local mx,my=own[1]-actor.previous_own[1],own[2]-actor.previous_own[2]
                    local d,m=distance(actor.position,own),math.sqrt(mx*mx+my*my)
                    if m>.08*dt and dx*mx+dy*my>.8*d*m then
                        actor.approach_s=actor.approach_s+dt
                    else
                        actor.approach_s=0
                    end
                    if actor.approach_s>=.35 or d<1.1 then markDiscovery(elapsed) end
                else
                    actor.approach_s=0
                end
                if actor.fleeing or actor.first_discovery_s or elapsed>=actor.hide_s+60 then
                    actor.fleeing=true
                    actor.state='FLEE'
                    goal=cfg.escape
                end
            end
        end
        actor.previous_own=own
        if goal then vx,vy=go(goal,elapsed,dt) end
        if cfg.role=='hunter' and actor.state=='CHASE' and
           (vx~=0 or vy~=0 or distance(actor.position,own)<=.55) then
            markDiscovery(elapsed)
        end
        actor.moving_for=(vx~=0 or vy~=0) and (actor.moving_for+dt) or 0
    end
    local state={time=now,active=active,x=actor.position[1],y=actor.position[2],yaw=actor.yaw,
        vx=vx,vy=vy,moving_for=actor.moving_for,state=actor.state,hide_s=actor.hide_s,
        sees_our_robot=actor.sees_our_robot or false,first_discovery_s=actor.first_discovery_s}
    if cfg.camera_range_m then
        state.lidar_sees_our_robot=actor.lidar_sees_our_robot or false
        state.camera_sees_our_robot=actor.camera_sees_our_robot or false
        state.lidar_first_seen_s=actor.lidar_first_seen_s
        state.camera_first_seen_s=actor.camera_first_seen_s
        state.discovery_sensor=actor.discovery_sensor
    end
    return state
end

local function place(state)
    latest=state
    sim.setObjectPosition(body,-1,{state.x,state.y,state.active and cfg.height_m/2 or -2})
    sim.setObjectOrientation(body,-1,{0,0,state.yaw})
    local packed=sim.packTable(state)
    sim.writeCustomDataBlock(body,'SIM_OPPONENT_STATE',packed)
    sim.writeCustomDataBlock(vehicle,'SIM_OPPONENT_STATE',packed)
end

function getOpponentState()
    return latest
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
    if cfg.policy=='typical_diff' then place(typical(referee,elapsed,active));return end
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
    place({time=sim.getSimulationTime(),active=active,x=x,y=y,yaw=yaw,vx=vx,vy=vy})
end
