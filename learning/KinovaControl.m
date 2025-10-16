classdef KinovaControl < handle

    properties(SetAccess=immutable) 

        % Immutable variables not to be changed
        robot % Rigidbodytree for the KinovaGen3
        endEffectorName % End effector for the KinovaGen3
        
    end
    
    properties
        planner % Planner object to be used to path planning
        plannerName % Planner to be used in String type
        interpConfigurations % array of interpolated joint angles
        path % path to be used for interpolation
        collisionObjects = {} % constraints for R3 space
        ax % Main graphical display
    end

    methods
        
        % Constructor 
        function obj = KinovaControl(planner)
            obj.endEffectorName = 'EndEffector_Link';
            
            % Loading the robot
            data = load("kinovaGen3");
            robot = data.robot;
            robot.DataFormat = 'row';
            obj.robot = robot;
            obj.ax = show(obj.robot);

            %%%% Uncomment below to add the gripper to the simulation %%%%%
            %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            % For future purposes it would be better to create a .stl or .urdf 
            % of the Kinova arm with the gripper so that you do not need to
            % create a separate body in matlab for the gripper (may be
            % easier)

            %gripper = loadrobot('robotiq2F85',DataFormat="row");
            %incorporate the gripper to the rigidBodyTree object for the
            %gripper into the rigidBodyTree of the robot
            
            % Define rotation (90° about Z) and optional translation
            %T = trvec2tform([0 0 0.05]) * axang2tform([0 0 1 pi/2]);
            
            % Apply that to the gripper base joint before attaching
            %setFixedTransform(gripper.Base.Joint, T);
            %disp(gripper.Idx);

            %addSubtree(obj.robot, obj.endEffectorName, gripper, ReplaceBase=true);
            % obj.robot = exampleHelperClearCollisions(obj.robot);
            %writeAsFunction(obj.robot, 'kinovawithGripper');
            %disp(obj.robot.FrameNames);
            %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
                
            obj.plannerName = planner;
            obj = obj.DecidePlanner();
        end

        % Method to create the collision objects that reside in the
        % environment (constraints)
        function obj = CreateCollisionObjects(obj)
            obj.collisionObjects = {}; % remains empty for now
        end

        % Method to choose planners
        function obj = DecidePlanner(obj)

            % Required that 

            switch obj.plannerName
                case 'RRT*'
                    try 
                        % Try using existing collision objects
                        obj.planner = manipulatorRRT(obj.robot, ...
                            obj.collisionObjects);
                        obj.planner.SkippedSelfCollisions = "parent";
                        disp('Using RRT* as the path planner');
                    catch ME
                        if isprop(obj, 'collisionObjects')
                            % Property exists but might be empty
                            if isempty(obj.collisionObjects)
                                warning(['No collision objects assigned. Using' ...
                                    ' empty set.']);
                            else
                                rethrow(ME); % something else went wrong
                            end
                        else
                            % Propert not even defined
                            warning(['collisionObjects property not defined.' ...
                                'Using empty set.']);
                        end

                        % Default to no collision objects
                        obj.planner = manipulatorRRT(obj.robot, {});
                        obj.planner.SkippedSelfCollisions = "parent";

                    end
    

                otherwise
                    disp(['Assigning Path planner to RRT* as Default without ' ...
                        'Collision objects'])
                    obj.planner = manipulatorRRT(obj.robot, {});
                    obj.planner.SkippedSelfCollisions = "parent";

            end
        end

        % Method to create the goal region 
        function [goalRegion, obj] = CreateGoalRegion(obj)
            % Switch this because right now it creates a static goalRegion
            % This will assign the goal region wrt the EndEffector
            goalRegion = workspaceGoalRegion(obj.robot.BodyNames{end});
            
            goalRegion.ReferencePose = trvec2tform([0.5 0.5 0.2]);
            goalRegion.Bounds(1, :) = [-0.005 0.005];  % X bounds
            goalRegion.Bounds(2, :) = [-0.005 0.005];  % Y bounds
            goalRegion.Bounds(4, :) = [-pi/2 pi/2];  % Rotation about the Z-axis
            
            goalRegion.EndEffectorOffsetPose = trvec2tform([0 0 0.05]);
            goalRegion.EndEffectorOffsetPose = ...
                goalRegion.EndEffectorOffsetPose*eul2tform([0 pi 0], "ZYX");
            hold on
            show(goalRegion, 'Parent', obj.ax); % draw the goalRegion on the same axis
            % disp(goalRegion.EndEffectorOffsetPose);
            hold off
        end

        % Method to create path
        function obj = CreatePath(obj)
            goalRegion = obj.CreateGoalRegion();
            obj.path = plan(obj.planner, homeConfiguration(obj.robot), goalRegion);
            obj.interpConfigurations = interpolate(obj.planner, obj.path, 5);
            % disp(obj.interpConfigurations);
        end
        
        % Method to plot the points
        function [eePositions, obj] = GraphPath(obj)
            % Initialize the array
            disp(obj.interpConfigurations);
            eePositions = zeros(size(obj.interpConfigurations, 1), 3); % Nx3 matrix


            for i = 1:size(obj.interpConfigurations, 1)
                tform = getTransform(obj.robot, obj.interpConfigurations(i, :), ...
                    obj.robot.BodyNames{end});
                pos = tform2trvec(tform);
                disp(['Step ', num2str(i), ': ', mat2str(pos)]);
                eePositions(i,:) = pos;
            end
            % disp(class(eePositions));
            % disp(class(obj.ax));
            
            hold on;
            plot3(obj.ax, eePositions(:,1), eePositions(:,2), eePositions(:,3), ...
                '-g', 'LineWidth', 4);
            
        end

        % Method to simulate the movement
        function obj = SimulateMovement(obj)

            fps = 30;
            r = robotics.Rate(fps);

            for i = 1:size(obj.interpConfigurations, 1)
                show(obj.robot, obj.interpConfigurations(i,:), "PreservePlot", false);
                set(obj.ax, 'ZLim', [-0.05 1.3], 'YLim',[-0.05 1], 'XLim', [-0.05 1], ...
                    'CameraViewAngle', 7);
                drawnow
                waitfor(r);
            end
            hold off
        end
        
    end

end