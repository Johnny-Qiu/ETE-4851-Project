sim=require('sim')
local function clamp(v,a,b)return math.max(a,math.min(b,v))end
function sysCall_init()
    body=sim.getObject('..');base=sim.getObject('../base_link');cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'));g=cfg.geometry
    joints={};lastApply=-1;lastFeedback=-1;vx=0;wz=0;reason='waiting for TwistStamped'
    for _,axle in ipairs({'Front','Rear'}) do for _,side in ipairs({'Left','Right'}) do
        local tag=axle..side;local steer=sim.getObject('../'..tag..'Steer');local wheel=sim.getObject('../'..tag..'Steer/'..tag..'KnuckleBody/'..tag..'Wheel')
        joints[#joints+1]={steer=steer,wheel=wheel,name=string.lower(axle)..'_'..string.lower(side),x=(axle=='Front' and 1 or -1)*g.wheelbase_m/2,y=(side=='Left' and 1 or -1)*g.track_width_m/2}
    end end
end
function sysCall_actuation()
    local t=sim.getSimulationTime()
    if t-lastApply<1/g.command_rate_hz-.001 then return end;lastApply=t
    local raw=sim.readCustomDataBlock(body,'TWIST_COMMAND');local cmd=raw and sim.unpackTable(raw) or {};vx=0;wz=0;reason='watchdog stop'
    if cmd.time and t>=cmd.time and t-cmd.time<=.5 then
        vx=clamp(cmd.vx or 0,-g.top_speed_mps_measured,g.top_speed_mps_measured);wz=cmd.wz or 0;reason='opposite-phase'
        if math.abs(cmd.vy or 0)>.0001 then vx=0;wz=0;reason='crab disabled'
        elseif math.abs(vx)<.0001 then vx=0;wz=0;reason='stop: spin-in-place unsupported'
        elseif math.abs(wz)>.0001 and not cfg.steeringMeasured then vx=0;wz=0;reason='UNMEASURED_LOCK_ANGLE: turn rejected'
        elseif math.abs(wz)>.0001 then
            local lock=math.rad(math.min(g.max_steer_angle_deg_front,g.max_steer_angle_deg_rear));local minR=g.wheelbase_m/(2*math.tan(lock));wz=clamp(wz,-math.abs(vx)/minR,math.abs(vx)/minR)
        end
    end
    local k=math.abs(vx)>.0001 and wz/vx or 0
    for _,j in ipairs(joints) do
        -- Equivalent bicycle steering at each axle. Common wheel speeds model a locked axle.
        local delta=math.atan(j.x*k)
        sim.setJointTargetPosition(j.steer,delta);sim.setJointTargetForce(j.steer,cfg.simulationOnly.steerJointForceNm)
        sim.setJointTargetVelocity(j.wheel,vx*math.sqrt(1+(g.wheelbase_m*k/2)^2)/g.wheel_radius_m);sim.setJointTargetForce(j.wheel,cfg.simulationOnly.wheelJointForceNm)
    end
end
function sysCall_sensing()
    local t=sim.getSimulationTime();if t-lastFeedback<1/g.telemetry_rate_hz-.001 then return end;lastFeedback=t
    local speed=0;local front=0;local rear=0;local names={};local positions={};local velocities={}
    for i,j in ipairs(joints) do
        local d=sim.getJointPosition(j.steer);local w=sim.getJointVelocity(j.wheel)
        speed=speed+w*g.wheel_radius_m*math.cos(d)/4
        if i<=2 then front=front+d/2 else rear=rear+d/2 end
        names[#names+1]=j.name..'_steer';positions[#positions+1]=d;velocities[#velocities+1]=sim.getJointVelocity(j.steer)
        names[#names+1]=j.name..'_wheel_joint';positions[#positions+1]=sim.getJointPosition(j.wheel);velocities[#velocities+1]=w
    end
    local p=sim.getObjectPose(base,-1);local v,w=sim.getObjectVelocity(body)
    sim.writeCustomDataBlock(body,'SIM_STATE',sim.packTable({time=t,pose=p,worldVelocity=v,worldAngularVelocity=w,wheelVx=speed,wheelVy=0,wheelWz=speed*(math.tan(front)-math.tan(rear))/g.wheelbase_m,jointNames=names,jointPositions=positions,jointVelocities=velocities,status=reason,commandVx=vx,commandWz=wz}))
end
