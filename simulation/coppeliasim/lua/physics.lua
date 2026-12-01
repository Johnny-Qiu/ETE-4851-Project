sim=require('sim')
-- Keep the CAD model's stable Newton integrator settings. Callback scheduling
-- is separately benchmarkable; it must not silently override the scene setup.
function sysCall_beforeSimulation()
    local body=sim.getObject('..')
    local cfg=sim.unpackTable(sim.readCustomDataBlock(body,'LYRICAL_CONFIG'))
    local step=cfg.simulationOnly.simulationTimeStep or .01
    assert(step==.01 or step==.02,'Unsupported simulation callback interval')
    sim.setInt32Param(sim.intparam_dynamic_engine,sim.physics_newton)
    sim.setFloatParam(sim.floatparam_simulation_time_step,step)
    sim.setFloatProperty(sim.handle_scene,'dynamicsStepSize',.005)
end
