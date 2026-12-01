taskDir=fileparts(mfilename('fullpath'));
addpath(taskDir);
test_motor_imu;
test_vehicle_protocol;
% Preserve the original model. This editable copy records both requested settings.
base=fullfile(fileparts(taskDir),'vehicle_drive','Vehicle_Drive.slx');
load_system(base);
set_param('Vehicle_Drive/Telemetry 10 Hz','Period','40');
set_param('Vehicle_Drive','SolverType','Fixed-step','FixedStep','0.001');
assert(strcmp(get_param('Vehicle_Drive','FixedStep'),'0.001'));
assert(strcmp(get_param('Vehicle_Drive/Telemetry 10 Hz','Period'),'40'));
set_param('Vehicle_Drive','InitFcn',sprintf('addpath(''%s'');',strrep(taskDir,'''','''''')));
save_system('Vehicle_Drive',fullfile(taskDir,'Vehicle_Drive.slx'));
close_system('Vehicle_Drive',0);
fprintf('FW9 MATLAB validation and 25 Hz model save PASSED.\n');
