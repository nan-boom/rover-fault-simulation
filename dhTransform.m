%---------------------------%
% Created: 25/11/21
% By: Sarah Swinton
%---------------------------%

%---------------------------%
% This is a script for the Denavit-Hartenberg transformations
% of the rocker-bogie runt rover.
%---------------------------%

function T = dhTransform(input)
    theta = input(1);
    d = input(2);
    a = input(3);
    alpha = input(4);
    %---------------------------%
    % General Reference Frame Transformation
    T(1,:) = [cos(theta), -sin(theta)*cos(alpha), sin(theta)*sin(alpha), a*cos(theta)];
    T(2,:) = [sin(theta), cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta)];
    T(3,:) = [0, sin(alpha), cos(alpha), d];
    T(4,:) = [0, 0, 0, 1];
    %---------------------------%
end