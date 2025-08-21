%---------- Modified src.m for Multi-Rover Simulation -----------------% 
clc; clear all; close all;
tic
%---------------------------%

%% INITIALISATION SEGMENT
constants = getConstants();
step_size = 0.01;
comms_interval = 0.01;
end_time = 30;              % simulation time
sim_end_time = end_time;
i = 1;

%% ENVIRONMENT
surfaceSelect = "2D";
if surfaceSelect == "2D"
    [X,Y] = ndgrid(0:0.1:25,0:0.1:25);
    slope_angle = 0;      
    O = -X * tan(deg2rad(slope_angle));
    Z = real(O);
    surface = griddedInterpolant(X,Y,Z);
else 
    error("Invalid environment selection. Please select '2D'");
end 

%% PLOT ENVIRONMENT
figure(1);
surf(Y,X,Z);
set(gca, 'ZDir','reverse')
pbaspect([1 1 0.1])
shading interp
xlabel('Y-Direction (m)','FontSize',12,'FontWeight','bold','Color','k')
ylabel ('X-Direction (m)','FontSize',12,'FontWeight','bold','Color','k'); 
colormap(copper)
c = colorbar; c.FontSize = 12; c.FontWeight = 'bold'; c.Color = 'k';
c.Label.String = 'Elevation (m)'; 
xlim([0 25]); ylim([0 25]);

%% ROVER SETUP
roverCount = 5;   % five rovers
roverVelocity = 0.25; 

% ====== FIXED PATHS (baseline) ======
paths = cell(5,1);

% Diagonal 1
paths{1} = [0 25; 0 25];
% Diagonal 2
paths{2} = [0 25; 25 0];
% Top edge
paths{3} = [0 25; 25 25];
% Left edge
paths{4} = [0 0; 0 25];
% Parallel diagonal
paths{5} = [5 25; 0 20];

% Create rovers with assigned waypoints
for n = 1:roverCount
    startPt = paths{n}(:,1)';   % first waypoint
    endPt   = paths{n}(:,end)'; % last waypoint
    rover(n) = objRover(n, startPt, endPt, roverVelocity, "Rocker Bogie");

    % Add Z coords
    rover(n).startPoint(3) = surface(rover(n).startPoint(1), rover(n).startPoint(2));
    rover(n).targetPoint(3) = surface(rover(n).targetPoint(1), rover(n).targetPoint(2));
    for m = 1:1:6
        rover(n).wheel_position(m,3) = surface(rover(n).wheel_position(m,1),rover(n).wheel_position(m,2)); 
    end

    % Assign full path as waypoints
    waypoints = paths{n};
    waypoints(3,:) = surface(waypoints(1,:), waypoints(2,:));
    assignWaypoints(rover(n), waypoints);

    % Initialise orientation
    getRoll(rover(n)); getPitch(rover(n)); getYaw(rover(n));
end

%% DATA STORAGE
stepCount = (end_time/step_size)+1;
stateOutput = zeros(24,stepCount,roverCount);
timeOutput = zeros(1,stepCount);
velocityOut = zeros(1,stepCount,roverCount);

%% DYNAMIC SIMULATION
for time = 0:step_size:end_time 
    if rem(step_size,comms_interval) == 0
        for roverNo = 1:roverCount
            if rover(roverNo).pathComplete == 0
                stateOutput(:,i,roverNo) = rover(roverNo).xo;
                velocityOut(1,i,roverNo) = rover(roverNo).velocity;
            else
                stateOutput(:,i,roverNo) = NaN(24,1);
                velocityOut(1,i,roverNo) = NaN(1,1);
            end
        end
        timeOutput(i) = time;
        i = i + 1;
    end
    
    for k = 1:roverCount
        if rover(k).pathComplete == 0
            rover(k).updateVelocity();
            range = distanceToWaypoint(rover(k));
            waypointIncrementer(rover(k), range); 
            if rover(k).waypointCounter > width(rover(k).waypoints)
                rover(k).pathComplete = 1; sim_end_time = time; continue;
            end
            LOSAngle = findLOSAngle(rover(k));
            mapPsi(rover(k), LOSAngle, step_size);

            headingControl(rover(k), constants.pid_heading, step_size);
            velocityControl(rover(k), constants.pid_velocity, step_size);
            u = [rover(k).velCS; rover(k).psiCS];

            DHTables = getDhTransform(rover(k));
            rover(k).xo = euler(rover(k), step_size, u, DHTables);

            z_terrain = surface(rover(k).xo(7),rover(k).xo(8));
            rover(k).xo(9) = z_terrain - 0.07;    
        end
    end 
end 

%% TERMINAL SEGMENT
if end_time ~= sim_end_time 
    filled_steps = (sim_end_time/step_size)+1;
    empty_steps = round(stepCount-filled_steps);
    stateOutput = stateOutput(:,1:end-empty_steps,:);
    timeOutput = timeOutput(1:end-empty_steps);
    velocityOut = velocityOut(:,1:end-empty_steps,:);
end 

%% PLOT ROVER PATHS
figure(2);
surf(Y,X,Z); shading interp; hold on;
set(gca, 'ZDir','reverse'); pbaspect([1 1 0.1])
xlabel('Y (m)'); ylabel('X (m)');
colormap(copper); colorbar;
colors = lines(roverCount);
for n = 1:roverCount
    plot3(stateOutput(8,:,n),stateOutput(7,:,n),stateOutput(9,:,n),'Color',colors(n,:),'LineWidth',2);
    plot3(rover(n).waypoints(2,:),rover(n).waypoints(1,:),rover(n).waypoints(3,:),'k*-');
end
title('Baseline Rover Paths');

toc
