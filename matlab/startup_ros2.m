% startup_ros2.m — run once per MATLAB session
here = fileparts(mfilename('fullpath'));
addpath(here);
addpath(fullfile(here, 'algorithms'));
fprintf('GT Lab v2 ready.\n');
fprintf('  plot_trajectories_live(''cooperative_consensus'')\n');
fprintf('  plot_trajectories_live(''pursuit_evasion_nash'')\n');
dom = getenv('ROS_DOMAIN_ID');
if isempty(dom); dom = '0'; end
setenv('ROS_DOMAIN_ID', dom);
fprintf('  ROS_DOMAIN_ID = %s\n', dom);
