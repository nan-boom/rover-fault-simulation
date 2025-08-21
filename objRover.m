%-------------------------%
% Sarah Swinton (cleaned)
% File Created 07/10/21
% Last Edited 2025-08-17 (cleanup for faults)
%-------------------------%
classdef objRover < handle
    %% Attributes (changeable, visible to user)
    properties 
        %--User Defined Properties--%
        roverId            = 0;             
        startPoint         = [0 0];
        targetPoint        = [0 0];

        % states & derivatives
        xo                 = zeros(24,1);
        xodot              = zeros(24,1);

        flags              = [0 0 0];
        desiredVelocity    = 0;
        modelName          = 0;
        printWaypoints     = 1; 

        %---------------------------%
        % Actuator scaling & fault (compat with old code)
        motorScale         (1,6) double = ones(1,6);          % [fl fr ml mr rl rr]
        fault                        = struct('tag','none','params',struct());  % legacy tag/params for plotting

        % New fault bookkeeping (non-duplicate)
        faultTag                    = "none";   % "none" | "motor_fault" | "heading_sensor_bias" | "left_wheel_friction" | ...
        faultParams        struct   = struct(); % optional params
        faultStartTime     double   = inf;      % seconds; inf => never activates
        faultActive        logical  = false;    % runtime flag

        % Per-fault effect knobs (read by upper layers / model)
        headingBias        double   = 0.0;      % yaw sensor bias [rad]
        leftFricScale      double   = 1.0;      % left side friction scale
        % motorScale already defined above (keep single definition!)

        %---------------------------%
        %--GNC Properties--%
        waypoints          = [];   
        waypointCounter    = 1;
        filteredPsi        = 0;
        dFilteredPsi       = 0;   
        state              = 1;              
        psiLast            = 0;    
        accumulate         = 0;     
        accumulation       = 0;
        eVelPrevious       = 0; 
        eVelIntegral       = 0;
        ePsiPrevious       = 0;
        ePsiIntegral       = 0;
        errorMappedPsi     = 0;
        pathComplete       = 0;  
        psiCS              = 0;
        velCS              = 0;
        velocity           = 0;
        actuatorFriction   = [1,1,1,1,1,1];
        deadMotor          = 0;

        % Sensor output (measured)
        headingSensorOutput = 0;

        %--Model Kinematics Properties--%
        gamma_left         = 0;             
        gamma_right        = 0;
        beta_left          = 0;              
        beta_right         = 0;             
        wheel_position     = zeros(6,3);

        %--Verification properties--%
        phi = 0;  theta = 0;  psi = 0;
        avg_height_difference = 0; 
        avg_height_wheel_pair = 0;
        propulsive_force   = [0,0,0];
        forces_out         = [0,0,0];
        wheelForce         = [0,0,0,0,0,0];
        gravity            = [0,0,0];
        damping            = [0,0,0,0,0,0];
        gamma_z_diff       = [0,0];
        rocker_output_values = [0,0,0];
        voltageOut         = [0,0,0,0,0,0];
        distanceDriven     = 0;
        previousLocation   = [0,0];
        trajectoryError    = 0;
        verifyWheelForce   = [0,0,0,0,0,0];
    end 
    
    % Attributes (unchangable, non-visible to user)
    properties (Constant, Hidden)
        %--System Properties--%
        natFrequency   = 2.9;     
        safetyFactor   = 2;
        obsSafeRadius  = 0.2;
        rovSafetyFactor = 3.5;     % <-- add missing semicolon
        rovSafeRadius  = 0.35; 

        %--Rocker Bogie Rover Specifications--% 
        % Values From Morten Solli MSc (August 2019)
        m = 0.5761;                     
        L_x = 0.27102;                  
        L_y = 0.25146;                  
        L_z = 0.14884;                  
        wheel_radius = 0.0325;          
        rover_area_front = 0.006178;    
        rover_area_side  = 0.0448;      
        J_x = 0.00409;                  
        J_y = 0.00459;                  
        J_z = 0.00656;                  

        %--DH Variable Specifications--% 
        gamma_o = deg2rad(49.7);            % Resting Rocker Angle
        P       = deg2rad(162.25);          % Rocker-Bogie Offset
        distance_rocker_front_wheel = 0.107;
        distance_rocker_mid_bogie   = 0.16;
    end

    %% Methods
    methods
        function obj = objRover(roverId, startPoint, targetPoint, desiredVelocity, roverType)
            % Construct an instance of the rover class
            obj.roverId         = roverId;
            obj.startPoint      = startPoint;
            obj.targetPoint     = targetPoint;
            obj.desiredVelocity = desiredVelocity;

            % initialize pose
            obj.xo(7) = startPoint(1);
            obj.xo(8) = startPoint(2);

            % fault defaults (defensive)
            obj.fault           = struct('tag','none','params',struct());
            obj.faultTag        = "none";
            obj.faultParams     = struct();
            obj.faultStartTime  = inf;
            obj.faultActive     = false;
            obj.headingBias     = 0;
            obj.leftFricScale   = 1.0;
            obj.motorScale      = ones(1,6);

            % Rover type
            if roverType == "Four Wheel" || roverType == "fourWheelModel"
                obj.modelName = "fourWheelModel";
            elseif roverType == "Rocker Bogie" || roverType == "rockerBogieModel"
                obj.modelName = "rockerBogieModel";
            else
                obj.modelName = string(roverType);
            end
        end

        function assignWaypoints(obj,wayPoints)
            obj.waypoints      = [];
            obj.waypoints(:,:) = wayPoints;
        end

        
        function getRoll(obj)
            avg_height_LHS   = (obj.wheel_position(1,3)+obj.wheel_position(3,3)+obj.wheel_position(5,3))/3;
            avg_height_RHS   = (obj.wheel_position(2,3)+obj.wheel_position(4,3)+obj.wheel_position(6,3))/3;
            height_difference = avg_height_LHS-avg_height_RHS;

            if height_difference == 0
                obj.xo(10) = 0;
            elseif abs(height_difference) >= obj.L_y
                obj.xo(10)= -asin(0.99);
            else 
                obj.xo(10)= -asin(height_difference/obj.L_y);
            end
            obj.phi = obj.xo(10);
        end 

        function getPitch(obj)
            avg_height_front  = (obj.wheel_position(1,3)+obj.wheel_position(2,3))/2;
            avg_height_middle = (obj.wheel_position(3,3)+obj.wheel_position(4,3))/2;
            avg_height_rear   = (obj.wheel_position(5,3)+obj.wheel_position(6,3))/2;
            avg_height_bogie  = (avg_height_middle+avg_height_rear)/2;
            height_difference = avg_height_front - avg_height_bogie;

            if height_difference == 0
                obj.xo(11) = 0;
            else 
                obj.xo(11) = -asin(height_difference/obj.distance_rocker_mid_bogie);
            end 
            obj.theta = obj.xo(11);
        end 

        function getYaw(obj)
            % NOTE: keep legacy branch; most cases use obj.xo(12)
            obj.psi = obj.xo(12);
        end 

        function updateDistanceDriven(obj)
            distanceStep = hypot(obj.xo(7)-obj.previousLocation(1), obj.xo(8)-obj.previousLocation(2));
            obj.distanceDriven  = obj.distanceDriven + distanceStep;
            obj.previousLocation = [obj.xo(7),obj.xo(8)];
        end 

        function updateVelocity(obj)
            obj.velocity = sqrt(obj.xo(1)^2 + obj.xo(2)^2 + obj.xo(3)^2);
        end

        function distance = distanceToWaypoint(obj)
            xDelta   = obj.waypoints(1,obj.waypointCounter)-obj.xo(7);
            yDelta   = obj.waypoints(2,obj.waypointCounter)-obj.xo(8);
            distance = hypot(xDelta,yDelta);
        end 

        function waypointIncrementer(obj, distanceToWaypoint)
            acceptanceRadius = 2*0.125;   % Rover Half Width: 0.125
            if (distanceToWaypoint <= acceptanceRadius) && obj.printWaypoints == 1
                obj.waypointCounter = obj.waypointCounter + 1;
            end 
        end

        function psiLOS = findLOSAngle(obj)
            xDelta = obj.waypoints(1,obj.waypointCounter)-obj.xo(7);
            yDelta = obj.waypoints(2,obj.waypointCounter)-obj.xo(8);
            psiLOS = atan2(yDelta, xDelta);
        end 

        function obj = mapPsi(obj,psiLOS,stepSize)
            xDelta = obj.waypoints(1,obj.waypointCounter)-obj.xo(7);
            yDelta = obj.waypoints(2,obj.waypointCounter)-obj.xo(8);

            obj.mapHeadingToInf(psiLOS,obj.psiLast,xDelta,yDelta);
            obj.accumulation = obj.accumulation + obj.accumulate; 
            if obj.accumulation >= 2*pi, obj.accumulation = obj.accumulation - 2*pi; end
            obj.psiLast = psiLOS;

            obj.filterHeading(stepSize);

            
            psiLOS = obj.filteredPsi - (obj.headingSensorOutput + obj.headingBias); 
            obj.mapHeadingToPi(psiLOS);
        end 

        function mapHeadingToInf(obj,psiNow,psiLast,xDelta,yDelta)
            if (xDelta >= 0 && yDelta >= 0)
                if(obj.state==3) 
                    if ((psiNow + abs(psiLast)) <= pi), obj.accumulate = psiNow - psiLast;
                    else,                        obj.accumulate = psiLast - psiNow + 2*pi; end
                else,                             obj.accumulate = psiNow - psiLast; end
                obj.state = 1;

            elseif (xDelta >= 0 && yDelta < 0)
                if(obj.state==4) 
                    if ((abs(psiNow) + psiLast) <= pi), obj.accumulate = psiNow - psiLast;
                    else,                               obj.accumulate = psiNow - psiLast + 2*pi; end
                else,                                   obj.accumulate = psiNow - psiLast; end
                obj.state = 2;

            elseif (xDelta < 0 && yDelta < 0)
                if(obj.state==1) 
                    if ((abs(psiNow) + psiLast) <= pi), obj.accumulate = psiNow - psiLast;
                    else,                               obj.accumulate = psiNow - psiLast + 2*pi; end
                elseif (obj.state==4),                   obj.accumulate = psiNow - psiLast + 2*pi;
                else,                                    obj.accumulate = psiNow - psiLast; end
                obj.state = 3;

            elseif (xDelta < 0 && yDelta >= 0)
                if (obj.state == 2)
                    if (psiNow + abs(psiLast) <= pi), obj.accumulate = psiNow - psiLast;
                    else,                             obj.accumulate = psiLast - psiNow + 2*pi; end
                elseif (obj.state == 3)
                    obj.accumulate = psiNow - psiLast - 2*pi; 
                else 
                    obj.accumulate = psiNow - psiLast;
                end
                obj.state = 4;
            end
        end 
       
        function filterHeading(obj,stepSize)
            zeta = 1; % critical damping
            ddFilteredPsi = (-2*zeta*obj.natFrequency*obj.dFilteredPsi) ...
                            - ((obj.natFrequency^2)*obj.filteredPsi) ...
                            + ((obj.natFrequency^2)*obj.accumulation);
            dpsif_previous = obj.dFilteredPsi;
            obj.dFilteredPsi = obj.dFilteredPsi + stepSize*ddFilteredPsi;
            obj.filteredPsi  = obj.filteredPsi  + stepSize*dpsif_previous;
        end
        
        function mapHeadingToPi(obj,psiLOS)
            if sign(psiLOS)==1,      n = floor(psiLOS/pi);
            elseif sign(psiLOS)==-1, n = ceil(psiLOS/pi);
            else,                    n = 0;
            end
            remainder = rem(n,2);
            if remainder==0
                psiMapped = psiLOS - n*pi;
            else
                if sign(remainder)==1, psiMapped = psiLOS - (n+1)*pi;
                else,                  psiMapped = psiLOS - (n-1)*pi;
                end
            end
            obj.errorMappedPsi = psiMapped;
        end

        function obj = headingControl(obj, headingGains, h)
            Kp = headingGains(1); Ki = headingGains(2); Kd = headingGains(3);
            e  = obj.errorMappedPsi;
            obj.ePsiIntegral = obj.ePsiIntegral + e*h;
            eDerivative      = (e - obj.ePsiPrevious)/h;
            obj.psiCS        = (Kp * e) + (Ki * obj.ePsiIntegral) + (Kd * eDerivative);
            obj.ePsiPrevious = e;
        end 

        function obj = velocityControl(obj, velocityGains, h)
            Kp = velocityGains(1); Ki = velocityGains(2); Kd = velocityGains(3);
            e  = obj.desiredVelocity - obj.velocity;
            obj.eVelIntegral = obj.eVelIntegral + e*h;
            eDerivative      = (e - obj.eVelPrevious)/h;
            obj.velCS        = (Kp * e) + (Ki * obj.eVelIntegral) + (Kd * eDerivative);
            obj.eVelPrevious = e;
        end 

        function DHTables = getDhTransform(obj)
            constants = getConstants();

            dhTable_fl = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.gamma_left, constants.l_ds_z, constants.l_ds_x, deg2rad(-90);
                0, constants.l_sa_z_r, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,1) = obj.getDHTransform(dhTable_fl);

            dhTable_fr = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.gamma_right, -constants.l_ds_z, constants.l_ds_x, deg2rad(-90);
                0, constants.l_sa_z_r, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,2) = obj.getDHTransform(dhTable_fr);

            dhTable_ml = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.P+obj.gamma_left, constants.l_db_z, constants.l_db_x, 0;
                obj.beta_left-obj.P, 0, constants.l_bs_x, deg2rad(-90);
                0, constants.l_sa_z_b, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,3) = obj.getDHTransform(dhTable_ml);

            dhTable_mr = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.P+obj.gamma_right, -constants.l_db_z, constants.l_db_x, 0;
                obj.beta_right-obj.P, 0, constants.l_bs_x, deg2rad(-90);
                0, constants.l_sa_z_b, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,4) = obj.getDHTransform(dhTable_mr);

            dhTable_rl = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.P+obj.gamma_left, constants.l_db_z, constants.l_db_x, 0;
                obj.beta_left-obj.P, 0, -constants.l_bs_x, deg2rad(-90);
                0, constants.l_sa_z_b, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,5) = obj.getDHTransform(dhTable_rl);

            dhTable_rr = [ ...
                0, -constants.l_rd_z, constants.l_rd_x, deg2rad(90);
                obj.P+obj.gamma_right, -constants.l_db_z, constants.l_db_x, 0;
                obj.beta_right-obj.P, 0, -constants.l_bs_x, deg2rad(-90);
                0, constants.l_sa_z_b, 0, 0;
                0, constants.l_ac_z, 0, 0 ];
            DHTables(:,:,6) = obj.getDHTransform(dhTable_rr);
        end 

        function xo = euler(obj,h,u,DHTables)
            runModel = rockerBogieModel(obj.xo, u, obj, DHTables);
            if isequal(runModel,0)
                xo = 0; 
                fprintf("Path Failed as xo = 0 \n");
            else 
                xo = obj.xo + h*runModel;
            end 
        end 

        function xo = rk4int(obj, h, u, DHTables)
            k1 = h*rockerBogieModel(obj.xo, u, obj,DHTables);              
            k2 = h*rockerBogieModel(obj.xo+k1/2, u, obj,DHTables);         
            k3 = h*rockerBogieModel(obj.xo+k2/2, u, obj,DHTables);         
            k4 = h*rockerBogieModel(obj.xo+k3,   u, obj,DHTables);
            xo = obj.xo + (k1 + 2*k2 + 2*k3 + k4)/6;	
        end 
       
        function limitPsi(obj)
            if(obj.xo(12)>=pi)
               obj.xo(12)=obj.xo(12)-(2*pi);
            elseif(obj.xo(12)< -pi)
               obj.xo(12)=obj.xo(12)+(2*pi);
            end
            obj.psi = obj.xo(12);
        end 

        function TOut = getDHTransform(obj,dhTable)
            TOut = [];
            rows = size(dhTable,1);
            for n = 1:rows
                if n == 1
                    TOut = dhTransform(dhTable(1,:));
                else 
                    T  = dhTransform(dhTable(n,:)); 
                    TOut = TOut * T;
                end 
            end 
        end

        function getBogieAngles(obj)
            bogie_wheel_distance = 0.107;
            obj.beta_left  = -asin((obj.wheel_position(3,3)-obj.wheel_position(5,3))/bogie_wheel_distance) - obj.xo(11);
            obj.beta_right = -asin((obj.wheel_position(4,3)-obj.wheel_position(6,3))/bogie_wheel_distance) - obj.xo(11);
        end

        function [height_difference_lhs,height_difference_rhs] = getRockerZDifference(obj,z_lhs_rocker,z_rhs_rocker)
            height_difference_lhs = abs(z_lhs_rocker - (obj.wheel_position(1,3) - 0.035));
            height_difference_rhs = abs(z_rhs_rocker - (obj.wheel_position(2,3) - 0.035));

            l_ds_x_total = 0.118;
            z_theta = l_ds_x_total*sin(obj.xo(11));
            height_difference_lhs = (height_difference_lhs+z_theta)/cos(obj.xo(10));
            height_difference_rhs = (height_difference_rhs+z_theta)/cos(obj.xo(10));

            maxv = 0.1070;
            height_difference_lhs = min(maxv, height_difference_lhs);
            height_difference_rhs = min(maxv, height_difference_rhs);

            height_difference_lhs = height_difference_lhs/obj.distance_rocker_front_wheel;
            height_difference_rhs = height_difference_rhs/obj.distance_rocker_front_wheel;
        end 

        function getRockerAngles(obj,z_diff_lhs,z_diff_rhs)
            z_diff_lhs = max(-1,min(1,z_diff_lhs));
            z_diff_rhs = max(-1,min(1,z_diff_rhs));
            obj.gamma_left  = (pi/2) - obj.gamma_o - asin(z_diff_lhs);
            obj.gamma_right = (pi/2) - obj.gamma_o - asin(z_diff_rhs);
        end 

        function xdot = getLinearTransformation(obj,xdot)
            phi_angle   = obj.xo(10);
            theta_angle = obj.xo(11);
            psi_angle   = obj.xo(12);

            E = zeros(3);            
            E(1,1) = cos(theta_angle)*cos(psi_angle);
            E(1,2) = -sin(psi_angle)*cos(phi_angle) - cos(psi_angle)*sin(theta_angle)*sin(phi_angle);
            E(1,3) =  sin(psi_angle)*sin(phi_angle) - cos(psi_angle)*sin(theta_angle)*cos(phi_angle);
            E(2,1) =  cos(theta_angle)*sin(psi_angle);
            E(2,2) =  cos(phi_angle)*cos(psi_angle) - sin(psi_angle)*sin(theta_angle)*sin(phi_angle);
            E(2,3) = -sin(phi_angle)*cos(psi_angle) - cos(phi_angle)*sin(theta_angle)*sin(psi_angle);
            E(3,1) =  sin(theta_angle);
            E(3,2) =  sin(phi_angle)*cos(theta_angle);
            E(3,3) =  cos(phi_angle)*cos(theta_angle);

            velocities = obj.xo(1:3).';
            xdot(7,1)  = E(1,:)*velocities';
            xdot(8,1)  = E(2,:)*velocities';
            xdot(9,1)  = E(3,:)*velocities';
        end

        function xdot = getRotationalTransformation(obj,xdot)
            phi_angle   = obj.xo(10);
            theta_angle = obj.xo(11);
            R = [ 1, -sin(phi_angle)*tan(theta_angle),  cos(phi_angle)*tan(theta_angle);
                  0,  cos(phi_angle),                  sin(phi_angle);
                  0, -sin(phi_angle)/cos(theta_angle), cos(phi_angle)/cos(theta_angle) ];
            velocities = obj.xo(4:6).';
            xdot(10)   = R(1,:)*velocities';
            xdot(11)   = R(2,:)*velocities';
            xdot(12)   = R(3,:)*velocities';
        end

        function updateXDot(obj,xdot)
            obj.xodot = xdot;
        end 
    end 
end
