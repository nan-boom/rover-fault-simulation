%---------------------------%
% Created: 29/11/21
% By: Sarah Swinton
%---------------------------%

%---------------------------%
% This is a development script for the mathematical model
% of the rocker-bogie runt rover.
%---------------------------%

%--States--%
% xo(1) = u;
% xo(2) = v;
% xo(3) = w;
% xo(4) = p;
% xo(5) = q;
% xo(6) = r;
% xo(7) = x;
% xo(8) = y;
% xo(9) = z;
% xo(10) = phi;
% xo(11) = theta;
% xo(12) = psi;
% xo(13) = i_left_front;
% xo(14) = i_right_front;
% xo(15) = i_left_middle;
% xo(16) = i_right_middle;
% xo(17) = i_left_rear;
% xo(18) = i_right_rear;
% xo(19) = omega_left_front;
% xo(20) = omega_right_front;
% xo(21) = omega_left_middle;
% xo(22) = omega_right_middle;
% xo(23) = omega_left_rear;
% xo(24) = omega_right_rear;
%----------%

function xdot = rockerBogieModel(~,controlSignal,obj,DHTables)

%--Set-Up Values--%
xdot = zeros(24,0);
constants = getConstants();
T_fl = DHTables(:,:,1);
T_fr = DHTables(:,:,2);
T_ml = DHTables(:,:,3);
T_mr = DHTables(:,:,4);
T_rl = DHTables(:,:,5);
T_rr = DHTables(:,:,6);
%-----------------%

%--Update Pose--%
obj.getRoll();
obj.getPitch();
obj.getYaw();
obj.limitPsi();
obj.getBogieAngles();

% For LHS Rocker Joint
% Frames: R->D->LHSR
dhTable_lhs_rocker(1,:) = [0,-constants.l_rd_z,constants.l_rd_x,deg2rad(90)];
dhTable_lhs_rocker(2,:) = [0,-constants.l_ds_z,0,0];
T_lhs_rocker = obj.getDHTransform(dhTable_lhs_rocker);
z_lhs_rocker = (obj.xo(9) + T_lhs_rocker(3,4))*cos(obj.xo(10)); 

% For RHS Rocker Joint
% Frames: R->D->LHSR
dhTable_rhs_rocker(1,:) = [0,-constants.l_rd_z,constants.l_rd_x,deg2rad(90)];
dhTable_rhs_rocker(2,:) = [0,constants.l_ds_z,0,0];
T_rhs_rocker = obj.getDHTransform(dhTable_rhs_rocker);
z_rhs_rocker = (obj.xo(9) + T_rhs_rocker(3,4))*cos(obj.xo(10)); 

[z_diff_lhs,z_diff_rhs] = getRockerZDifference(obj,z_lhs_rocker,z_rhs_rocker);
obj.getRockerAngles(z_diff_lhs,z_diff_rhs);
%---------------%


%--Catch Imaginary Components--%
if ~ isreal(obj.gamma_left)
    fprintf('Gamma has exceeded operating Limits. \n') 
    pause(3)
    xdot = 0;
    return
end 
%------------------------------%


%--Motor Model--%
% Equations From Stuart Shilliday (PGR) (Four Wheel Model)

eta = zeros(6,1);           % Initialise efficiency matrix
torques = zeros(6,1);       % Initialise torque matrix
V = zeros(6,1);             % Initialise voltage matrix

% Calculate Voltage In Each Motor 
% control_signal = [cs_velocity; cs_heading];  
V(1,1) = (controlSignal(1,1) + controlSignal(2,1));  % Front LHS V
V(2,1) = (controlSignal(1,1) - controlSignal(2,1));  % Front RHS V 
V(3,1) = (controlSignal(1,1) + controlSignal(2,1));  % Middle LHS V
V(4,1) = (controlSignal(1,1) - controlSignal(2,1));  % Middle RHS V 
V(5,1) = (controlSignal(1,1) + controlSignal(2,1));  % Rear LHS V
V(6,1) = (controlSignal(1,1) - controlSignal(2,1));  % Rear RHS V 

% Voltage Limiter
for n = 1:1:6 
    if V(n,1) > 12
        V(n,1) = 12;
    elseif V(n,1) < -12
        V(n,1) = -12;
    end
end

obj.voltageOut = V;


% Motor Model
for j = 1:1:6
    xdot(12+j,1) = (V(j) - (constants.R_motor*obj.xo(12+j)) - (constants.Ke*obj.xo(18+j)))/constants.L_motor;
    xdot(18+j,1) = ((constants.Kt*obj.xo(12+j)) - (obj.actuatorFriction(j)*constants.Bs*obj.xo(18+j)) - ((constants.zeta)*obj.xo(18+j)))/constants.J_motor;  
    eta(j) = (constants.alpha*obj.xo(12+j)) + constants.gamma;
    torques(j) = constants.Kt * obj.xo(12+j) * eta(j) * obj.motorScale(j);
    wheel_force(j) = torques(j)/obj.wheel_radius;

end

obj.verifyWheelForce = wheel_force;
total_wheel_force = sum(wheel_force);
%---------------%


%--Propulsive Forces and Moments--%
propulsive_force(1) = total_wheel_force;        % surge force 
propulsive_force(2) = 0; 
propulsive_force(3) = 0; 
obj.propulsive_force = propulsive_force;
yaw_moment = ((wheel_force(1)+wheel_force(3)+wheel_force(5))-(wheel_force(2)+wheel_force(4)+wheel_force(6)))*(obj.L_y/2);
%---------------------------------%


%--Damping Forces--%
% Friction forces
friction(1) = constants.mu_x*obj.m*constants.g*obj.xo(1); 
friction(2) = constants.mu_y*obj.m*constants.g*obj.xo(2); 
friction(3) = constants.mu_z*obj.m*constants.g*obj.xo(3); 
friction(4) = constants.mu_k*obj.m*constants.g*(obj.L_x/2)*obj.xo(4); 
friction(5) = constants.mu_m*obj.m*constants.g*(obj.L_y/2)*obj.xo(5); 
friction(6) = constants.mu_n*obj.m*constants.g*(obj.L_z/2)*obj.xo(6); 

% Air Resistance In X 
% Equation from Stuart Shilliday (PGR) (Four Wheel Model)     
f_air = 0.5*constants.Cd*obj.rover_area_front*constants.rho*obj.xo(1)*abs(obj.xo(1));      

% Total Damping
damping(1) = friction(1) + f_air;
damping(2) = friction(2); 
damping(3) = friction(3);
damping(4) = friction(4);
damping(5) = friction(5);
damping(6) = friction(6);
obj.damping = damping;
%-------------------%


%--Gravity Terms--%
gravity(1) = -obj.m*constants.g*sin(obj.xo(11));
gravity(2) =  obj.m*constants.g*sin(obj.xo(10))*cos(obj.xo(11));   
gravity(3) =  obj.m*constants.g*cos(obj.xo(11))*cos(obj.xo(10));
%-----------------%


%--Total Forces and Torques--%
% Forces
X = propulsive_force(1)-damping(1)+gravity(1);          
Y = propulsive_force(2)-damping(2)+gravity(2);          
Z = 0;
obj.forces_out = [X,Y,Z];

% Torques
K = 0;
M = 0;
N = yaw_moment-damping(6);
%----------------------------%


%--Equations of Motion--%
% Linear Accelerations
xdot(1) = (X/obj.m) + (obj.xo(2)*obj.xo(6)) - (obj.xo(3)*obj.xo(5)) ;   % Surge
xdot(2) = (Y/obj.m) + (obj.xo(3)*obj.xo(4)) - (obj.xo(1)*obj.xo(6)) ;   % Sway 
xdot(3) = (Z/obj.m) + (obj.xo(1)*obj.xo(5)) - (obj.xo(2)*obj.xo(4)) ;   % Heave 

% % Rotational Accelerationss
xdot(4) = (K-((obj.J_z-obj.J_y)*obj.xo(5)*obj.xo(6)))/obj.J_x;     % P_dot
xdot(5) = (M-((obj.J_x-obj.J_z)*obj.xo(6)*obj.xo(4)))/obj.J_y;     % Q_dot
xdot(6) = (N-((obj.J_y-obj.J_x)*obj.xo(4)*obj.xo(5)))/obj.J_z;     % R_dot
%-----------------------%


%--Kinematics--%
% Transforms from body fixed to earth fixed 
% Linear Kinematics using Euler Transform (xdot(7),xdot(8),xdot(9))
xdot = obj.getLinearTransformation(xdot);

% Rotational Kinematics Transform (xdot(10),xdot(11),xdot(12))
xdot = obj.getRotationalTransformation(xdot);
obj.updateXDot(xdot);
%--------------%


%-Wheel Positions--%
% Update X-Y Wheel Positions in Earth-Fixed Frame
% Front Left Wheel 
obj.wheel_position(1,1) = obj.xo(7) + (cos(obj.xo(12))*T_fl(1,4)-sin(obj.xo(12))*T_fl(2,4));
obj.wheel_position(1,2) = obj.xo(8) + (cos(obj.xo(12))*T_fl(2,4)+sin(obj.xo(12))*T_fl(1,4));

% Front Right Wheel 
obj.wheel_position(2,1) = obj.xo(7) + (cos(obj.xo(12))*T_fr(1,4)-sin(obj.xo(12))*T_fr(2,4));
obj.wheel_position(2,2) = obj.xo(8) + (cos(obj.xo(12))*T_fr(2,4)+sin(obj.xo(12))*T_fr(1,4));

% Middle Left Wheel 
obj.wheel_position(3,1) = obj.xo(7) + (cos(obj.xo(12))*T_ml(1,4)-sin(obj.xo(12))*T_ml(2,4));
obj.wheel_position(3,2) = obj.xo(8) + (cos(obj.xo(12))*T_ml(2,4)+sin(obj.xo(12))*T_ml(1,4));

% Middle Right Wheel 
obj.wheel_position(4,1) = obj.xo(7) + (cos(obj.xo(12))*T_mr(1,4)-sin(obj.xo(12))*T_mr(2,4));
obj.wheel_position(4,2) = obj.xo(8) + (cos(obj.xo(12))*T_mr(2,4)+sin(obj.xo(12))*T_mr(1,4));

% Rear Left Wheel 
obj.wheel_position(5,1) = obj.xo(7) + (cos(obj.xo(12))*T_rl(1,4)-sin(obj.xo(12))*T_rl(2,4));
obj.wheel_position(5,2) = obj.xo(8) + (cos(obj.xo(12))*T_rl(2,4)+sin(obj.xo(12))*T_rl(1,4));

% Rear Right Wheel 
obj.wheel_position(6,1) = obj.xo(7) + (cos(obj.xo(12))*T_rr(1,4)-sin(obj.xo(12))*T_rr(2,4));
obj.wheel_position(6,2) = obj.xo(8) + (cos(obj.xo(12))*T_rr(2,4)+sin(obj.xo(12))*T_rr(1,4));
%------------------%

end

