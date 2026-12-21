%% Control Barrier Function (CBF) 3D Geofence Safety Filter Demo
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

R_geo = 5.0; z_min = 1.0; alpha = 2.0;
dt = 0.02; t = 0:dt:10.0; N = numel(t);

pos = [0; 0; 2.5];
traj = zeros(3, N);

for k = 1:N
    tk = t(k);
    % Intentionally unsafe command pushing outside R_geo = 5m and below z_min = 1m
    v_nom = [2.0*cos(0.4*tk); 2.0*sin(0.4*tk); -0.5];
    v_safe = cbf_safety_filter(pos, v_nom, R_geo, z_min, alpha);
    traj(:, k) = pos;
    pos = pos + dt * v_safe;
end

figure('Name', 'CBF 3D Geofence Safety Filter', 'Color', 'w');
hold on; grid on; view(35, 25);
th = linspace(0, 2*pi, 60);
plot3(R_geo*cos(th), R_geo*sin(th), z_min*ones(size(th)), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Geofence Boundary');
plot3(traj(1,:), traj(2,:), traj(3,:), 'b-', 'LineWidth', 2.0, 'DisplayName', 'CBF-Filtered UAV Path');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('CBF Geofence & Minimum Altitude Enforcement');
legend('Location', 'best');
