function combinedcontroller2()
% This script uses a combination of Dubins path planning and Pure Pursuit
% control.
% Robot position feedback is received via MQTT
% Control commands are sent via TCP/IP.

    % Clear workspace and close all figures for a fresh start
    clearvars; close all;
    
    % SETUP FOR ROUTE AND LIMO
    % Prompt for route selection with validation
    chosenRoute = false;
    while ~chosenRoute
        routeInput = input('Select course 1, 2, or 3: ', 's');
        routeNumber = str2double(routeInput);
        if ismember(routeNumber, [1, 2, 3])
            chosenRoute = true;
        else
            fprintf('Please enter 1, 2, or 3.\n');
        end
    end
    
    fprintf('\n--- LIMO Network Configuration (Hardcoded) ---\n');
    % --- LIMO IP Address Last 3 Digits ---
    limoIpSuffix = '101';
    fprintf('IP last 3 digits: %s\n', limoIpSuffix);
    % --- LIMO Number ---
    limoIdNumber = '777';
    fprintf('LIMO number: %s\n', limoIdNumber);
    
    % Set obstacles, goal, and nominal path based on selected route
    if routeNumber == 1
        % Route 1
        fprintf('Loading Route 1 configuration...\n');
        % Hardcoded Waypoints from Hybrid A* Planner
        xWaypoints = [0.0, .5, .5, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0];
        yWaypoints = [0, 1.0, 2.0, 3.0, 2.5, 1.5, 1.5, 2.5, 3.5, 4.5];
        
        % Obstacles
        obstacleMap = [1.5, 1.5, 1.5, 1.5, 1.5, 1.5, 3.5, 3.5, 3.5, 3.5, 3.5, 3.5;
                       0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 4.5, 4.0, 3.5, 3.0, 2.5, 2.0];
        % Final destination [x; y]
        courseGoal = [5.0; 4.5];

    elseif routeNumber == 2
        % Route 2
        fprintf('Loading Route 2 configuration...\n');
        % Waypoints from Hybrid A*Planner
        xWaypoints = [0, 0.5, 1.5, 2.5, 3.5, 4.5, 5.0];
        yWaypoints = [0, 1.0, 2.0, 3.0, 3.5, 4.0, 4.5];
      
        % Obstacles
        obstacleMap = [1.0, 2.5, 4.0, 0.0, 1.5, 3.0, 1.0, 2.5, 4.0;
                       1.0, 1.0, 1.0, 2.5, 2.5, 2.5, 4.0, 4.0, 4.0];
        % Final destination [x; y]
        courseGoal = [5.0; 4.5];
        
    elseif routeNumber == 3
        % Route 3
        fprintf('Loading Route 3 configuration...\n');
        % Waypoints from Hybrid A*Planner
        xWaypoints = [0, 1.0, 2.0, 3.0, 4.0, 5.0, 4.5, 4.5, 3.5, 2.5, 1.5, 0.5, 0];
        yWaypoints = [0, 0.5, 1.0, 0.5, 0.5, 1.5, 2.5, 3.5, 4.0, 4.0, 3.0, 2.0, 1.5];
        
        % Obstacles
        obstacleMap = [0.0, 0.5, 1.0, 1.0, 1.0, 1.5, 2.0, 2.5, 2.5, 2.5, 2.5, 3.0, 3.5, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 0.0, 0.5, 1.0, 2.5, 2.5;
                       1.0, 1.0, 1.0, 1.5, 2.0, 2.0, 2.0, 2.0, 2.5, 3.0, 3.5, 3.5, 3.5, 3.5, 3.0, 2.5, 2.0, 1.5, 1.0, 3.5, 3.5, 3.5, 0.0, 0.5];
        % Final destination [x; y]
        courseGoal = [0.0; 1.5];
        
    else
        error('Invalid route number selected.'); 
    end
    
    % Display summary
    fprintf('  Obstacles: %d points\n', size(obstacleMap, 2));
    fprintf('  Goal: [%.1f, %.1f]\n', courseGoal(1), courseGoal(2));
    fprintf('  Path waypoints: %d points\n\n', length(xWaypoints));
    
    %% PARAMETERS

    % Configuration structure (use ALL_CFG for clarity)
    ALL_CFG.limoIpPrefix = '192.168.1.';
    ALL_CFG.limoTcpPort = 12345;
    ALL_CFG.mqttBroker = 'mqtt://rasticvm.lan';
    % Motion Capture (MoCap) Origin for Coordinate Transformation
    ALL_CFG.mocapOriginX = -4.5;
    ALL_CFG.mocapOriginY = 2.5;
    
    % Pure Pursuit Controller Parameters
    ALL_CFG.lookaheadDist = 0.35;         % Lookahead distance [m]
    ALL_CFG.targetLinearVel = 0.25;      % Desired constant forward velocity [m/s]
    
    % Dubins Path Planning Parameter
    ALL_CFG.minTurnRadius = 0.2;       % Minimum turning radius [m]
    ALL_CFG.recoveryDuration = 1.0;     % Time to execute recovery maneuver [s]
    
    % Goal Reached Tolerance
    ALL_CFG.posTolerance = 0.2;         % Position tolerance to consider goal reached [m]
    ALL_CFG.headingTolerance = deg2rad(25);% Heading tolerance [rad]
    
    % Safety Limits
    ALL_CFG.maxLinVel = 0.25;             % Maximum linear velocity [m/s]
    ALL_CFG.maxAngVel = deg2rad(60);     % Maximum angular velocity [rad/s]
    ALL_CFG.maxTotalTime = 360;          % Maximum script execution time [s]
    
    % Control Loop Timing
    ALL_CFG.controlRate = 30;            % Control loop frequency [Hz]
    ALL_CFG.dt = 1/ALL_CFG.controlRate;  % Time step [s]
    
    % Initialize communication objects
    tcpConnection = [];
    mqttHandle = [];
    
    try
        %% PREPARE NOMINAL PATH WAYPOINTS
        fprintf('Validating and preparing waypoints...\n');
        % Get total number of waypoints
        numWaypoints = length(xWaypoints);
        % Check for consistent array length
        if length(yWaypoints) ~= numWaypoints
            error('Waypoints and yWaypoints must have the same length');
        end
        
        % Compute desired heading angle for each segment
        % Store as x/y/theta
        pathWaypoints = zeros(numWaypoints, 3);
        for i = 1:numWaypoints-1
            % Calculate displacement vector
            dx = xWaypoints(i+1) - xWaypoints(i);
            dy = yWaypoints(i+1) - yWaypoints(i);
            % Calculate heading angle using atan2
            segmentHeading = atan2(dy, dx);
            % Store waypoint position and heading
            pathWaypoints(i,:) = [xWaypoints(i), yWaypoints(i), segmentHeading];
        end
        % Assign the final waypoint the same heading as the second-to-last segment
        pathWaypoints(numWaypoints,:) = [xWaypoints(numWaypoints), yWaypoints(numWaypoints), pathWaypoints(numWaypoints-1,3)];
        fprintf('Waypoints processed: %d points\n', numWaypoints);
        
        %% LIMO TCP CONNECTION 
        % Construct full IP address
        fullLimoIp = [ALL_CFG.limoIpPrefix limoIpSuffix];
        fprintf('Connecting to LIMO TCP: %s:%d\n', fullLimoIp, ALL_CFG.limoTcpPort);
        % Create TCP client connection to LIMO
        % NOTE: Requires 'tcpclient' which is standard in MATLAB since R2017a
        tcpConnection = tcpclient(fullLimoIp, ALL_CFG.limoTcpPort, 'Timeout', 5);
        % Send initial stop command
        write(tcpConnection, uint8('0.00,0.00'));
        pause(0.5);
        
        %% MQTT CONNECTION 
        fprintf('Connecting to MQTT broker: %s\n', ALL_CFG.mqttBroker);
        % NOTE: Requires 'mqttclient' which is available in MATLAB's Robotics System Toolbox or Instrument Control Toolbox
        mqttHandle = mqttclient(ALL_CFG.mqttBroker);
        % Subscribe to the robot's specific position topic
        subscribe(mqttHandle, sprintf("rb/limo%s", limoIdNumber));
        
        % wait for steady mocap data
        fprintf('\nWaiting for MoCap data to stabilize...\n');
        waitTime = 5; % seconds
        for i = 1:waitTime
            fprintf('  %d/%d seconds... ', i, waitTime);
            % Attempt to read pose data
            [testPose, dataReceived] = fetchRobotPose(mqttHandle, limoIdNumber, ALL_CFG, [], 0);
            if dataReceived
                fprintf('Current data: (%.2f, %.2f, %.1f°)\n', testPose(1), testPose(2), rad2deg(testPose(3)));
            else
                fprintf('No data yet\n');
            end
            pause(1);
        end
        fprintf('Wait complete \n\n');
        
        % Get initial pose with multiple attempts
        fprintf('Reading initial robot position...\n');
        initialPoseFound = false;
        maxAttempts = 5;
        currentPose = [0, 0, 0];
        for attempt = 1:maxAttempts
            [currentPose, initialPoseFound] = fetchRobotPose(mqttHandle, limoIdNumber, ALL_CFG, [], 0);
            if initialPoseFound
                fprintf('Start pose: (%.2f, %.2f, %.1f°)\n', currentPose(1), currentPose(2), rad2deg(currentPose(3)));
                break;
            end
            fprintf('  Attempt %d/%d: No data...\n', attempt, maxAttempts);
            pause(0.5);
        end
        
        % Check if initial pose was successfully obtained
        if ~initialPoseFound
            error('Cannot read MoCap data');
        end
        startPose = currentPose;
        
        %% GENERATE DUBINS PATH
        fprintf('Generating smooth Dubins path between waypoints...\n');
        % Initialize array for the final smooth path
        fullDubinsPath = [];
        % Create Dubins connection object with the specified minimum turning radius
        % NOTE: Requires 'dubinsConnection' from Robotics System Toolbox
        dubinsPlanner = dubinsConnection('MinTurningRadius', ALL_CFG.minTurnRadius);
        
        % Generate path segments between each waypoint pair
        for i = 1:numWaypoints-1
            % Get start and goal waypoints (with required heading)
            startWp = pathWaypoints(i,:);
            goalWp = pathWaypoints(i+1,:);
            
            % Generate Dubins curve segment
            [segmentObject,~] = connect(dubinsPlanner, startWp, goalWp);
            
            % Check for path generation failure
            if isempty(segmentObject)
                error('Dubins path segment between waypoints %d and %d failed', i, i+1);
            end
            
            % Interpolate points along the curve at 0.05m intervals
            segmentPoints = interpolate(segmentObject{1}, 0:0.05:segmentObject{1}.Length);
            if i>1
                % Remove the first point (it's a duplicate of the previous segment's end)
                segmentPoints = segmentPoints(2:end,:);
            end
            % Append segment points to the full path
            fullDubinsPath = [fullDubinsPath; segmentPoints];
        end
        
        % Extract path coordinates and calculate arc length
        plannedPath.x = fullDubinsPath(:,1);  % X coordinates [m]
        plannedPath.y = fullDubinsPath(:,2);  % Y coordinates [m]
        % Calculate cumulative arc length 's'
        pathSegmentDistances = sqrt(diff(plannedPath.x).^2 + diff(plannedPath.y).^2);
        plannedPath.s = [0; cumsum(pathSegmentDistances)];
        fprintf('Dubins path generated: %d points, total length = %.2f m\n', ...
                length(plannedPath.x), plannedPath.s(end));
        
        
    %% VISUALIZATION SETUP
    figure('Name','LIMO Path Following','Position',[100 100 1000 800]);
    % Plot obstacles as black dots
    plot(obstacleMap(1,:), obstacleMap(2,:), 'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'DisplayName', 'Obstacles');
    hold on; grid on; axis equal;
    % Plot initial planned waypoints as dashed blue line with circle markers
    plot(xWaypoints, yWaypoints, 'b--o', 'LineWidth', 2.5, 'MarkerSize', 5, 'DisplayName', 'Waypoints');
    % Plot the final Dubins path as green line
    plot(plannedPath.x, plannedPath.y, 'g-', 'LineWidth', 1.0, 'DisplayName', 'Dubins Path');
    % Plot goal position as blue x
    plot(courseGoal(1), courseGoal(2), 'bx', 'MarkerSize', 25, 'LineWidth', 3, 'DisplayName', 'Goal');
    % Plot start position as a red asterisk
    plot(startPose(1), startPose(2), 'r*', 'MarkerSize', 18, 'MarkerFaceColor', 'r', 'DisplayName', 'Start');
    % Initialize robot trajectory plot 
    actualTrajectoryPlot = plot(NaN, NaN, 'k:', 'LineWidth', 3.0, 'DisplayName', 'Actual Path');
    % Initialize robot position marker as gren circle
    robotMarker = plot(NaN, NaN, 'go', 'MarkerSize', 14, 'MarkerFaceColor', 'g', 'DisplayName', 'Robot');
    % Initialize lookahead point marker asSmaller red circle
    lookaheadMarker = plot(NaN, NaN, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'DisplayName', 'Lookahead Point');
    % Add labels and legend
    xlabel('X Position [m]'); ylabel('Y Position [m]');
    title(sprintf('LIMO %s - Pure Pursuit Control (Course %d) - Custom View', limoIdNumber, routeNumber));
    legend('Location', 'best');
    
    % Pad the axis limits for safety reasons
    xlim([-0.5 5.5]); 
    ylim([-0.5 5.0]);
    
        %% CONTROL LOOP
        fprintf('\nStarting control loop...\n');
        fprintf('Goal: (%.2f, %.2f)\n', courseGoal(1), courseGoal(2));
        % Initialize control variables
        timerStart = tic;                 % Start timer for elapsed time
        currentRobotPose = startPose;     % Current robot pose [x, y, theta]
        robotTrajectory = startPose(1:2); % Store trajectory points
        % Loop detection variables
        errorHistory = [];                   % History of crosstrack errors
        recoveryTimer = [];                  % Timer for recovery maneuver
        
        % Main loop: runs until goal is reached or timeout
        while true
            loopStartTime = tic;  % Time this iteration for rate control
            
            % Get current robot state from MoCap 
            previousPose = currentRobotPose;
            [currentRobotPose, dataValid] = fetchRobotPose(mqttHandle, limoIdNumber, ALL_CFG, previousPose, ALL_CFG.dt);
            if ~dataValid
                fprintf(' Lost MoCap data - keeping previous command\n');
                continue; % Skip this iteration and try again
            end
            
            % Extract current position and heading
            currentX = currentRobotPose(1);
            currentY = currentRobotPose(2);
            currentTheta = currentRobotPose(3);
            
            % Calculate elapsed time
            elapsedTime = toc(timerStart);
            
            % Check if destination is reached 
            distanceToGoal = sqrt((currentX - courseGoal(1))^2 + (currentY - courseGoal(2))^2);
            if distanceToGoal < ALL_CFG.posTolerance
                fprintf('\n Goal reached at %.1f s\n', elapsedTime);
                write(tcpConnection, uint8('0.00,0.00')); % Stop robot
                break;
            end
            
            % Find the Pure Pursuit lookahead point 
            [lookaheadX, lookaheadY, lookaheadIndex, crossTrackError] = findLookahead(currentX, currentY, plannedPath, ALL_CFG.lookaheadDist);
            
            
            % LOOP DETECTION
            errorHistory = [errorHistory, crossTrackError];
            % Keep only the last 30 error samples
            if length(errorHistory) > 30
                errorHistory = errorHistory(end-29:end);
            end
           
            % RECOVERY
            if ~isempty(recoveryTimer)
                recoveryElapsed = toc(recoveryTimer);
                if recoveryElapsed < ALL_CFG.recoveryDuration
                    % Recovery: Stop linear motion and rotate
                    linearVelocityCommand = 0.0;
                    angularVelocityCommand = deg2rad(30); % Rotate right
                    fprintf('  Recovery: reorienting (%.1f/%.1f s)\n', recoveryElapsed, ALL_CFG.recoveryDuration);
                else
                    % Recovery complete
                    fprintf('Recovery complete\n');
                    recoveryTimer = []; % Clear recovery timer
                end
            else
                % Pure Pursuit Control Law
                % Calculate the desired heading towards the lookahead point
                dx = lookaheadX - currentX;
                dy = lookaheadY - currentY;
                desiredHeading = atan2(dy, dx);
                
                % Calculate heading error (wrapped to [-pi, pi])
                headingError = wrapToPi(desiredHeading - currentTheta);
                
                % Calculate distance to lookahead point
                distanceToLookahead = sqrt(dx^2 + dy^2);
                
                % Pure Pursuit formula for angular velocity:
                % w = (2 * V_desired * sin(error)) / lookahead_distance
                angularVelocityCommand = (2 * ALL_CFG.targetLinearVel * sin(headingError)) / distanceToLookahead;
                
                % Linear velocity: reduce speed if heading error is large
                if abs(headingError) < deg2rad(90)
                    % Scale velocity by cos(error) for smooth slowing in turns
                    linearVelocityCommand = ALL_CFG.targetLinearVel * cos(headingError);
                else
                    % Very large error: use minimum forward speed to allow rotation to fix
                    linearVelocityCommand = ALL_CFG.targetLinearVel * 0.3;
                end
            end
            
            % Apply velocity limits
            % make certain linear velocity is only positive
            linearVelocityCommand = max(0, min(linearVelocityCommand, ALL_CFG.maxLinVel));
            angularVelocityCommand = max(-ALL_CFG.maxAngVel, min(angularVelocityCommand, ALL_CFG.maxAngVel));
            
            % Send velocity command to LIMO
            commandString = sprintf('%.2f,%.2f', linearVelocityCommand, angularVelocityCommand);
            write(tcpConnection, uint8(commandString));
            
            % Update visualization 
            robotTrajectory = [robotTrajectory; currentX, currentY]; % Append current position
            set(robotMarker, 'XData', currentX, 'YData', currentY);
            set(actualTrajectoryPlot, 'XData', robotTrajectory(:,1), 'YData', robotTrajectory(:,2));
            set(lookaheadMarker, 'XData', lookaheadX, 'YData', lookaheadY);
            
            % Update plot title with real-time status
            title(sprintf('LIMO %s - Course %d | t=%.1fs | distToGoal=%.2fm |  V=%.2f, W=%.1f°/s', ...
                         limoIdNumber, routeNumber, elapsedTime, distanceToGoal,  linearVelocityCommand, rad2deg(angularVelocityCommand)));
            drawnow limitrate; % Update figure view
            
            %  Safety timeout check 
            if elapsedTime > ALL_CFG.maxTotalTime
                fprintf('✗ Maximum time limit reached, stopping the code\n');
                break;
            end
            
            % Maintain control loop rate 
            loopDuration = toc(loopStartTime);
            if loopDuration < ALL_CFG.dt
                pause(ALL_CFG.dt - loopDuration); % Wait to maintain desired rate
            end
        end
        
    catch exception
        % Error handling: display error message and location
        fprintf('Error: %s\n', exception.message);
        if ~isempty(exception.stack)
            fprintf('  In: %s (line %d)\n', exception.stack(1).name, exception.stack(1).line);
        end
    end
    
    %% CLEANUP AND SHUTDOWN
    % Ensure robot is stopped and connections are closed
    if ~isempty(tcpConnection) && isvalid(tcpConnection)
        write(tcpConnection, uint8('0.00,0.00')); % Send final stop command
        pause(0.5);
        clear tcpConnection; % Close TCP connection
    end
    if ~isempty(mqttHandle)
        clear mqttHandle; % Close MQTT connection
    end
    fprintf('Script execution finished.\n\n');
end

% The helper functions remain unchanged but are included for completeness.

%% HELPER FUNCTION TO GET ROBOT POSE FROM MQTT 
function [pose, dataValid] = fetchRobotPose(mqttHandle, limoNum, ALL_CFG, prevPose, dt)
% FETCHROBOTPOSE - Reads robot position (x, y) and calculates heading 
%
% Heading is calculated from the robot's velocity vector
% for better stability, only using the raw rotation for the initial reading.
%
% INPUTS:
%   mqttHandle - MQTT client object
%   limoNum    - LIMO ID number string 
%   ALL_CFG    - Configuration structure with origin offsets
%   prevPose   - Previous pose [x, y, theta] for velocity calculation
%   dt         - Time step since last reading [s]
%
% OUTPUTS:
%   pose      - [x, y, theta] where theta is the calculated heading [rad]
%   dataValid - Boolean indicating if a valid pose was successfully obtained
    % Initialize output values
    pose = [0, 0, 0];
    dataValid = false;
    try
        % Read Latest Data from MQTT (JSON Format) 
        mqttMessage = peek(mqttHandle);
        % Check if any data was received
        if isempty(mqttMessage)
            return;
        end
        % Check if the topic matches the expected LIMO ID
        expectedTopic = sprintf('rb/limo%s', limoNum);
        if ~strcmp(char(mqttMessage.Topic), expectedTopic)
            return;
        end
        % Parse JSON message content
        jsonString = char(mqttMessage.Data);
        dataJson = jsondecode(jsonString);
        % Validate that essential fields exist in the JSON
        if ~isfield(dataJson, 'pos') || ~isfield(dataJson, 'rot')
            return;
        end
        %  Coordinate Transformation (MoCap to Map Frame) 
        % MoCap uses [X, Z, Y] where Y is vertical. We use [x, y] map coordinates.
        mocapX = dataJson.pos(1); % X coordinate from MoCap
        mocapY = dataJson.pos(3); % Y coordinate is the 3rd element
        % Apply origin offset
        x = mocapX - ALL_CFG.mocapOriginX;
        % Negate Y to match map frame conventions
        y = -(mocapY - ALL_CFG.mocapOriginY);
        
        % Calculate Heading Angle
        if ~isempty(prevPose) && dt > 0
            % Calculate displacement since last reading
            dx = x - prevPose(1);
            dy = y - prevPose(2);
            % Calculate robot's speed
            currentSpeed = sqrt(dx^2 + dy^2) / dt;
            
            % Only update heading if the robot is moving significantly
            speedThreshold = 0.05; % m/s
            if currentSpeed > speedThreshold
                % Heading = direction of motion (velocity vector angle)
                theta = atan2(dy, dx);
            else
                % Robot is stationary - maintain the previous heading
                theta = prevPose(3);
            end
        else
            % First reading: use the raw yaw angle from rotation data
            if length(dataJson.rot) >= 3
                % Negate yaw to account for the Y-axis flip in the coordinate transform
                theta = -dataJson.rot(3);
            else
                theta = 0; % Default to 0 rad (facing East)
            end
        end
        % Package pose as [x, y, theta]
        pose = [x, y, theta];
        dataValid = true;
    catch
        % Error occurred during MQTT read or processing. dataValid remains false.
        % This thing lets main loop keep trying and suppresses error
    end
end

%% HELPER FUNCTION: FIND LOOKAHEAD POINT 
function [lookaheadX, lookaheadY, lookaheadIndex, crossTrackError] = ...
    findLookahead(robotX, robotY, plannedPath, lookaheadDistance)
% FINDLOOKAHEAD - Implements the core lookahead mechanism of Pure Pursuit,
% making the limo able to get back on track from weird spots
%
% 1. Finds the path point closest to the robot.
% 2. Searches forward along the path for a point at 'lookaheadDistance'
%    arc length past the closest point.
%
% INPUTS:
%   robotX, robotY     - Current robot position [m]
%   plannedPath        - Structure with path coordinates (.x, .y) and arc length (.s)
%   lookaheadDistance  - Desired lookahead distance [m]
%
% OUTPUTS:
%   lookaheadX, lookaheadY - Coordinates of the target lookahead point [m]
%   lookaheadIndex         - Array index of the lookahead point
%   crossTrackError        - Perpendicular distance from robot to the path [m]
    % --- Step 1: Find closest path point ---
    % Calculate Euclidean distance from robot to every path point
    allDistances = sqrt((plannedPath.x - robotX).^2 + (plannedPath.y - robotY).^2);
    % Find minimum distance (Cross-Track Error) and its index
    [crossTrackError, closestIndex] = min(allDistances);
    
    % --- Step 2: Determine lookahead point arc length ---
    % Get arc length at the closest point
    sClosest = plannedPath.s(closestIndex);
    % Target arc length is the closest point's arc length + lookahead distance
    sLookaheadTarget = sClosest + lookaheadDistance;
    
    % --- Step 3: Find the point on the path corresponding to the target arc length ---
    if sLookaheadTarget > plannedPath.s(end)
        % If the target is beyond the end of the path, use the final goal point
        lookaheadIndex = length(plannedPath.x);
    else
        % Find the first path point where its arc length >= the target arc length
        lookaheadIndex = find(plannedPath.s >= sLookaheadTarget, 1, 'first');
        % Handle potential edge case where find returns empty
        if isempty(lookaheadIndex)
            lookaheadIndex = length(plannedPath.x);
        end
    end
    
    % Extract the coordinates of the lookahead point
    lookaheadX = plannedPath.x(lookaheadIndex);
    lookaheadY = plannedPath.y(lookaheadIndex);
end