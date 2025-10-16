clc;

% Open up a simulated version of Kinova Gen3 arm
gen3 = loadrobot("kinovaGen3");
gen3.DataFormat = 'row';
% q_home = [0 15 180 -130 0 55 90]'*pi/180;
% eeName = 'EndEffector_Link';
% T_home = getTransform(gen3, q_home, eeName);
% T_home(1:4,4) = [0;0;0;1];
% 
% ax = show(gen3,q_home);
% axis auto;
% view([60,10]);
ax = show(gen3);
disp(class(ax));

% env = {collisionBox(0.1, 0.1, 0.1), collisionSphere(0.03)};
% env{1}.Pose(1:3,end) = [0.6 0.0 0.425]
% env{2}.Pose(1:3,end) = [0.1 0.2 0.8];
% hold on
% show(env{1})
% show(env{2})

% Create a path planner for the robot
planner = manipulatorRRT(gen3, {});
planner.SkippedSelfCollisions="parent";

% Defining a goal region

% This will assign the goal region wrt the EndEffector
goalRegion = workspaceGoalRegion(gen3.BodyNames{end});

goalRegion.ReferencePose = trvec2tform([0.5 0.5 0.2]);
goalRegion.Bounds(1, :) = [-0.005 0.005];  % X bounds
goalRegion.Bounds(2, :) = [-0.005 0.005];  % Y bounds
goalRegion.Bounds(4, :) = [-pi/2 pi/2];  % Rotation about the Z-axis

goalRegion.EndEffectorOffsetPose = trvec2tform([0 0 0.05]);
goalRegion.EndEffectorOffsetPose = ...
    goalRegion.EndEffectorOffsetPose*eul2tform([0 pi 0], "ZYX");
hold on
show(goalRegion, 'Parent', ax); % draw the goalRegion on the same axis
disp(goalRegion.EndEffectorOffsetPose);

%rng(0)
path = plan(planner, homeConfiguration(gen3), goalRegion);
%disp(path);
interpConfigurations = interpolate(planner, path, 5);

eePositions = zeros(size(interpConfigurations, 1), 3); % Nx3 matrix

for i = 1:size(interpConfigurations, 1)
    tform = getTransform(gen3, interpConfigurations(i,:), gen3.BodyNames{end});
    eePositions(i,:) = tform2trvec(tform);
end
disp(eePositions);
plot3(eePositions(:,1), eePositions(:,2), eePositions(:,3), 'r.-', 'LineWidth', 2, 'Parent', ax);

%disp(interpConfigurations);
for i = 1:size(interpConfigurations, 1)
    show(gen3, interpConfigurations(i,:), "PreservePlot", false);
    set(ax, 'ZLim', [-0.05 0.75], 'YLim',[-0.05 1], 'XLim', [-0.05 1], ...
        'CameraViewAngle', 5);
    drawnow
end
hold off

function ConnectToRobot()

    Simulink.importExternalCTypes(which('kortex_wrapper_data.h'));
    gen3Kinova = kortex();
    gen3Kinova.ip_address = '192.168.1.10';
    gen3Kinova.user = 'admin';
    gen3Kinova.password = 'admin';

    isOk = gen3Kinova.CreateRobotApisWrapper();
    if isOk
       disp('You are connected to the robot!'); 
    else
       error('Failed to establish a valid connection!'); 
    end

end 
