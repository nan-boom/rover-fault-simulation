%---------------------------% 
% Created: 06/06/2022
% By Sarah Swinton 
% This function returns the constants required by the rover simulation. 
% All constants are stored here so they only need to be changed in one
% place. 
%---------------------------%

function constants = getConstants()
    %--Controller Gains--%
    % constants.pid_gains = [Kp,Ki,Kd];
    constants.pid_heading = [1.9,10,0.02];
    constants.pid_velocity = [0.5,2,0];
    %--------------------%

    %--Environment Specifications--%
    % Values From Stuart Shilliday (PGR) (Four Wheel Model)
    % constants.g = 3.71;           % gravity, (m/s^2) (Martian)
    constants.g = 9.81;           % gravity, (m/s^2) (Earth)
    constants.Cd = 0.89;          % drag Coefficent
    constants.rho= 1.29;          % air density (kg/m^3) (Earth)
    %------------------------------%

    %--Friction Coefficients (in X,Y,Z,K,M,N)--%
    % Values From Morten Solli Msc (August 2019)
    constants.mu_x = 0.22;
    constants.mu_y = 2; 
    constants.mu_z = 0.3; 
    constants.mu_k = 0.35; 
    constants.mu_m = 0.44; 
    constants.mu_n = 0.18; 
    %------------------------------------------%

    %--Motor Specifications--% 
    % Values From Morten Solli Msc (August 2019)
    % Working available in Morten's Thesis pg 75-76
    constants.R_motor = 5.8;          % motor Resistance (Ohm)
    constants.L_motor = 0.24;         % motor Inductance (H)
    constants.Kt = 0.31;              % motor Torque Constant 
    constants.Ke = 0.31;              % motor EMF Constant 
    constants.J_motor = 0.002;        % motor MOI (kgm^2)
    constants.wheel_friction = 0.002; % wheel Friction Constant 
    constants.Bs = 0.003;             % viscous torque (Nm)
    
    % Values From Stuart Shilliday (PGR) (Four Wheel Model)
    constants.zeta = 0.002;       % Base friction on wheel
    constants.alpha = -0.133;     % Gradient for efficiency curve [A^-1]
    constants.gamma = 0.6;        % Offset for efficiency curve
    %------------------------% 

    %--DH Variables--%
    % Notation: l_nm_x = distance between n-frame and m-frame along x-axis
    % Values From Morten Solli Msc (August 2019) (rounded to 3 d.p.)
    constants.l_rd_z = 0.0342;
    constants.l_rd_x = 0.005;
    constants.l_ds_z = 0.128;      
    constants.l_ds_x = 0.10;
    constants.l_db_z = 0.128; 
    constants.l_db_x = 0.0535;
    constants.l_sa_z_r = 0.095;  
    constants.l_sa_z_b = 0.0525;      
    constants.l_ac_z = 0.0325; 
    constants.l_bs_x = 0.050;
    %----------------%
end 