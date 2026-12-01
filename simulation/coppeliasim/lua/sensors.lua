sim=require('sim')
function sysCall_init()
    body=sim.getObject('..');base=sim.getObject('../base_link');cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'));ray=sim.getObject('../base_link/LidarRay');display=sim.getObject('../base_link/LidarScanDisplay')
    front=sim.getObject('../base_link/camera_front');rear=sim.getObject('../base_link/camera_rear');lastScan=-1;nextImage=0
    targets=sim.createCollection(0);local own={};for _,h in ipairs(sim.getObjectsInTree(body,sim.sceneobject_shape,0)) do own[h]=true end
    for _,h in ipairs(sim.getObjectsInTree(sim.handle_scene,sim.sceneobject_shape,0)) do if not own[h] and sim.getObjectInt32Param(h,sim.shapeintparam_respondable)~=0 then sim.addItemToCollection(targets,sim.handle_single,h,0) end end
    points=sim.addDrawingObject(sim.drawing_spherepoints,.025,0,-1,1000,{0,1,.8});rays=sim.addDrawingObject(sim.drawing_lines,1,0,-1,1000,{0,.65,.65})
end
function sysCall_sensing()
    local t=sim.getSimulationTime();local m=cfg.lidar
    if t-lastScan>=.1-.001 then
        lastScan=t;local ranges={};local count=0;local nearest=12;local bm=sim.getObjectMatrix(base,-1);local origin=sim.multiplyVector(bm,{m.x_m,m.y_m,m.z_m})
        sim.addDrawingObjectItem(points,nil);sim.addDrawingObjectItem(rays,nil)
        local pixels={};for i=1,128*128*3 do pixels[i]=8 end
        local function dot(x,y,r,g,b)x=math.floor(x);y=math.floor(y);if x>=0 and x<128 and y>=0 and y<128 then local k=3*(128*y+x)+1;pixels[k]=r;pixels[k+1]=g;pixels[k+2]=b end end
        for _,r in ipairs({20,40,60}) do for j=0,179 do local a=j*math.pi/90;dot(64+r*math.cos(a),64+r*math.sin(a),40,45,45) end end
        -- Raw angles are in upside-down laser frame. Mask by BODY front sector, including yaw calibration.
        for i=0,359 do
            local a=-math.pi+i*2*math.pi/360;local bearing=m.resolved_yaw_rad+(m.upside_down and -a or a)
            local d=12
            if math.cos(bearing)>=-1e-8 then
                local h=sim.buildMatrix({m.x_m,m.y_m,m.z_m},{0,0,bearing});local align={0,0,1,0,-1,0,0,0,0,-1,0,0};h=sim.multiplyMatrices(h,align);sim.setObjectMatrix(ray,base,h)
                local result,distance=sim.checkProximitySensor(ray,targets);if result>0 then d=distance;count=count+1;nearest=math.min(nearest,d)
                    local p=sim.multiplyVector(bm,{m.x_m+d*math.cos(bearing),m.y_m+d*math.sin(bearing),m.z_m});sim.addDrawingObjectItem(points,p)
                    if i%3==0 then sim.addDrawingObjectItem(rays,{origin[1],origin[2],origin[3],p[1],p[2],p[3]}) end
                    dot(64-5*(m.y_m+d*math.sin(bearing)),64+5*(m.x_m+d*math.cos(bearing)),0,255,200)
                end
            end
            ranges[i+1]=d
        end
        for i=-2,2 do dot(64+i,64,255,255,255);dot(64,64+i,255,255,255) end
        local rows={};for y=0,127 do local r={};for i=y*384+1,(y+1)*384 do r[#r+1]=pixels[i] end;rows[#rows+1]=string.char(table.unpack(r)) end;sim.setVisionSensorImg(display,table.concat(rows))
        sim.writeCustomDataBlock(body,'SCAN',sim.packTable({time=t,ranges=ranges,returns=count,nearest=nearest,angleMin=-math.pi,angleIncrement=2*math.pi/360,rangeMax=12,frontOnly=true}))
    end
    if not lastImu or t-lastImu>=1/cfg.geometry.telemetry_rate_hz-.001 then
        lastImu=t
        -- Ideal raw IMU proxy. Hardware compass sign/offset belongs to Claude's bridge/calibration.
        local q=sim.getObjectPose(base,-1);local mm=sim.poseToMatrix(q);local flip=sim.buildMatrix({0,0,0},{math.pi,0,0});local sensor=sim.matrixToPose(sim.multiplyMatrices(mm,flip));local _,w=sim.getObjectVelocity(body)
        local inv=sim.getMatrixInverse(sim.multiplyMatrices(mm,flip));inv[4]=0;inv[8]=0;inv[12]=0
        sim.writeCustomDataBlock(body,'IMU',sim.packTable({time=t,quaternion={sensor[4],sensor[5],sensor[6],sensor[7]},angularVelocity=sim.multiplyVector(inv,w)}))
    end
    local raw=sim.readCustomDataBlock(body,'SENSOR_OPTIONS');local opt=raw and sim.unpackTable(raw) or {}
    if opt.images~=false and t>=nextImage-.001 then
        sim.handleVisionSensor(front);sim.handleVisionSensor(rear);nextImage=nextImage+1/(opt.cameraHz or cfg.cameraHz)
        sim.writeCustomDataBlock(body,'IMAGES',sim.packTable({time=t,encoding='bgr8',width=640,height=360}))
    end
end
