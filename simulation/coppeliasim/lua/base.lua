sim=require('sim')
local function clamp(v,a,b)return math.max(a,math.min(b,v))end
local function sign(v)return v<0 and -1 or 1 end
function sysCall_init()
    body=sim.getObject('..');base=sim.getObject('../base_link');cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'));g=cfg.geometry;p=cfg.plant
    joints={};lastApply=-1;lastFeedback=-1;vx=0;vy=0;wz=0;actualV=0;frontAxleAngle=0;rearAxleAngle=0;steerMode='4ws';reason='waiting for TwistStamped';travel=0;encoderTravel=0;extraFront=0;launchStart=-100;coastStart=nil;coastPose=nil;coastV=0
    for _,axle in ipairs({'Front','Rear'}) do for _,side in ipairs({'Left','Right'}) do
        local tag=axle..side;local steer=sim.getObject('../'..tag..'Steer');local wheel=sim.getObject('../'..tag..'Steer/'..tag..'KnuckleBody/'..tag..'Wheel')
        joints[#joints+1]={steer=steer,wheel=wheel,name=string.lower(axle)..'_'..string.lower(side),x=(axle=='Front' and 1 or -1)*g.wheelbase_m/2,y=(side=='Left' and 1 or -1)*g.track_width_m/2,angle=0}
    end end
end
function sysCall_actuation()
    local t=sim.getSimulationTime();local dt=sim.getSimulationTimeStep()
    local raw=sim.readCustomDataBlock(body,'TWIST_COMMAND');local cmd=raw and sim.unpackTable(raw) or {}
    -- A received release must not wait for a second command-period hold.
    if t-lastApply>=1/g.command_rate_hz-.001 or (cmd.vx==0 and vx~=0) then
        lastApply=t;vx=0;vy=0;wz=0;reason='watchdog coast'
        if cmd.time and t>=cmd.time-.00001 and t-cmd.time<=.5 then
            local requested=cmd.steer_mode or '4ws'
            if requested=='4ws' or requested=='front' or requested=='rear' then steerMode=requested end
            vx=clamp(cmd.vx or 0,-p.max_speed_mps,p.max_speed_mps);wz=cmd.wz or 0;reason='steering '..steerMode
            if requested~='4ws' and requested~='front' and requested~='rear' then vx=0;wz=0;reason='invalid steering mode'
            elseif math.abs(cmd.vy or 0)>.0001 and not (cmd.crab and steerMode=='4ws') then vx=0;wz=0;reason='crab disabled'
            elseif math.abs(vx)<.0001 then vx=0;wz=0;reason='stop: spin-in-place unsupported'
            elseif math.abs(cmd.vy or 0)>.0001 then vy=cmd.vy;reason='crab 4ws'   -- base_node allow_crab (2026-12-09): same-phase axles
            elseif math.abs(wz)>.0001 and not cfg.steeringMeasured then vx=0;wz=0;reason='UNMEASURED_LOCK_ANGLE: turn rejected'
            elseif math.abs(wz)>.0001 then
                local factor=steerMode=='4ws' and 2 or 1
                local minR=g.wheelbase_m/(factor*math.tan(math.rad(g.steering_lock_angle_deg)));wz=clamp(wz,-math.abs(vx)/minR,math.abs(vx)/minR)
            end
        end
    end
    local old=actualV
    if vx==0 then
        if not coastStart then coastStart=t;coastV=actualV;coastPose=sim.getObjectPosition(base,-1) end
        local duration=p.coast_stop_time_s*math.abs(coastV)/p.max_speed_mps
        actualV=duration>0 and coastV*math.max(0,1-(t+dt-coastStart)/duration)^p.coast_exponent or 0
    else
        if math.abs(actualV)<.001 then
            local pts=p.throttle_speed_mps;local threshold=0
            for i=2,#pts do
                if p.launch_slip_min_throttle<=pts[i][1] then
                    local a=pts[i-1];local b=pts[i];threshold=a[2]+(b[2]-a[2])*(p.launch_slip_min_throttle-a[1])/(b[1]-a[1]);break
                end
            end
            if math.abs(vx)>=threshold then launchStart=t end
        end
        coastStart=nil;coastPose=nil;actualV=vx+(actualV-vx)*math.exp(-dt*math.log(10)/p.speed_90_percent_s)
    end
    travel=travel+(old+actualV)*dt/2
    local rearMeasured=0
    for i=3,4 do local j=joints[i];rearMeasured=rearMeasured+sim.getJointVelocity(j.wheel)*g.wheel_radius_m*math.cos(sim.getJointPosition(j.steer))/2 end
    encoderTravel=encoderTravel+rearMeasured*dt
    local overlap=math.max(0,math.min(t+dt-launchStart,p.launch_slip_duration_s)-math.max(0,t-launchStart))
    local slipV=sign(vx)*p.front_launch_extra_distance_m/p.launch_slip_duration_s*overlap/dt
    extraFront=extraFront+slipV*dt
    local k=math.abs(vx)>.0001 and wz/vx or 0
    -- Steering play scenario: signed yaw-per-distance bias, reverses with velocity.
    k=k+math.rad(p.drift_deg_per_5m)/5*cfg.simulationOnly.driftCurvatureGain
    local lock=math.rad(g.steering_lock_angle_deg)
    local factor=steerMode=='4ws' and 2 or 1
    local maxK=factor*math.tan(lock)/g.wheelbase_m;k=clamp(k,-maxK,maxK)
    local rate=lock/p.steering_center_to_lock_s
    -- J6 measures the equivalent axle angle, not each inner/outer knuckle.
    local desired=math.atan(g.wheelbase_m*k/factor)
    local frontTarget=steerMode=='rear' and 0 or desired
    local rearTarget=steerMode=='front' and 0 or -desired
    if vy~=0 and steerMode=='4ws' and math.abs(vx)>.0001 then
        -- DriveModel.axle_angles: tan(front)=(vy+wz L/2)/v, tan(rear)=(vy-wz L/2)/v, each clamped to the lock.
        local h=k*g.wheelbase_m/2
        frontTarget=clamp(math.atan(vy/vx+h),-lock,lock);rearTarget=clamp(math.atan(vy/vx-h),-lock,lock)
    end
    frontAxleAngle=frontAxleAngle+clamp(frontTarget-frontAxleAngle,-rate*dt,rate*dt)
    rearAxleAngle=rearAxleAngle+clamp(rearTarget-rearAxleAngle,-rate*dt,rate*dt)
    k=(math.tan(frontAxleAngle)-math.tan(rearAxleAngle))/g.wheelbase_m
    local beta=(math.tan(frontAxleAngle)+math.tan(rearAxleAngle))/2
    for _,j in ipairs(joints) do
        local pivotY=sign(j.y)*cfg.simulationOnly.steerPivotY
        local lateral=beta+j.x*k
        local delta=math.atan(lateral/(1-pivotY*k))
        j.angle=delta
        sim.setJointTargetPosition(j.steer,j.angle);sim.setJointTargetForce(j.steer,cfg.simulationOnly.steerJointForceNm)
        -- The force is a magnitude cap. signedValue=true (the API default)
        -- would overwrite a negative velocity target with positive motion.
        sim.setJointTargetVelocity(j.wheel,actualV*(math.sqrt((1-pivotY*k)^2+lateral^2)-k*(j.y-pivotY))/g.wheel_radius_m);sim.setJointTargetForce(j.wheel,cfg.simulationOnly.wheelJointForceNm,false)
    end
    modelSlipV=slipV
end
function sysCall_sensing()
    local t=sim.getSimulationTime();if t-lastFeedback<1/g.telemetry_rate_hz-.001 then return end;lastFeedback=t
    local speed=0;local front=0;local rear=0;local sx=0;local sy=0;local sxx=0;local sxy=0;local legacyK=0;local names={};local positions={};local velocities={}
    for i,j in ipairs(joints) do
        local d=sim.getJointPosition(j.steer);local w=sim.getJointVelocity(j.wheel)
        speed=speed+w*g.wheel_radius_m*math.cos(d)/4
        local pivotY=sign(j.y)*cfg.simulationOnly.steerPivotY
        -- tan(delta) = beta + (axle_x + pivot_y*tan(delta))*curvature.
        -- Fit both curvature and centre side velocity; locked axles stay valid.
        local yy=math.tan(d);local xx=j.x+pivotY*yy
        sx=sx+xx;sy=sy+yy;sxx=sxx+xx*xx;sxy=sxy+xx*yy
        if steerMode=='4ws' then legacyK=legacyK+yy/xx/4 end
        if i<=2 then front=front+d/2 else rear=rear+d/2 end
        names[#names+1]=j.name..'_steer';positions[#positions+1]=d;velocities[#velocities+1]=sim.getJointVelocity(j.steer)
        names[#names+1]=j.name..'_wheel_joint';positions[#positions+1]=sim.getJointPosition(j.wheel);velocities[#velocities+1]=w
    end
    local measuredK=(sxy-sx*sy/4)/(sxx-sx*sx/4)
    local measuredBeta=sy/4-measuredK*sx/4
    -- Preserve the previously calibrated default-mode encoder yaw estimator.
    if steerMode=='4ws' then measuredK=legacyK end
    local pose=sim.getObjectPose(base,-1);local v,w=sim.getObjectVelocity(body)
    -- Measured counts/m is independent of CAD wheel radius; launch slip is a front encoder fault injection.
    local cpm=g.encoder_counts_per_meter
    local rearCounts=-math.floor(encoderTravel*cpm+.5);local frontCounts=-math.floor((encoderTravel+extraFront)*cpm+.5)
    local frontV=speed+modelSlipV
    sim.writeCustomDataBlock(body,'SIM_STATE',sim.packTable({time=t,coastStartTime=coastStart or -1,coastStartPose=coastPose or {},coastStartSpeed=coastV,pose=pose,worldVelocity=v,worldAngularVelocity=w,wheelVx=speed+modelSlipV/2,wheelVy=0,wheelWz=speed*measuredK,modelBodyVy=actualV*measuredBeta,steerMode=steerMode,frontEncoderCounts=frontCounts,rearEncoderCounts=rearCounts,frontEncoderVx=frontV,rearEncoderVx=speed,encoderCountsPerMeter=cpm,modelVx=actualV,modelDistance=travel,modelFrontExtra=extraFront,jointNames=names,jointPositions=positions,jointVelocities=velocities,status=reason,commandVx=vx,commandWz=wz}))
end
