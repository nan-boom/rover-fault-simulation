function plot_paths_baseline_style(Xgrid, Ygrid, Zgrid, planXY, traj, faultInfo, outFile)
% Plot:
%  - Brown ground surface surf(X,Y,Z)
%  - Planned path: black solid line + star nodes (not in legend)
%  - Actual trajectories: Rover1–5 in Blue/Orange/Yellow/Purple/Green (lifted 0.10 m above)
%  - Fault points: solid circle in the same color + label
%  - 3D view, Z axis starts at 0
%
% Parameters:
%  Xgrid,Ygrid,Zgrid : Ground meshgrid (same as surf)
%  planXY            : cell{N}, each is N×2 [x y]
%  traj              : cell{N}, each is M×2 [x y]
%  faultInfo.pos     : N×3 [x y z] (z can be unused)
%  faultInfo.label   : N×1 string/char
%  outFile           : optional, save PNG

    if nargin < 6, faultInfo = struct(); end

    figure('Color','w'); hold on; grid on;

    % —— Ground (brown, same style as given) ——
    groundRGB = [0.65 0.45 0.30];
    surf(Xgrid, Ygrid, Zgrid, ...
        'FaceColor', groundRGB, ...
        'EdgeColor', 'none', ...
        'HandleVisibility', 'off');

    % —— Planned path: black solid line + star nodes (not in legend) ——
    Nrover = numel(traj);
    for n = 1:Nrover
        P = planXY{n};                 % [x y]
        Np = size(P,1);
        plot3(P(:,1), P(:,2), zeros(Np,1), ...
            'k-', 'LineWidth', 1.6, 'HandleVisibility', 'off');
        if Np >= 3
            idx = unique(round(linspace(2, Np-1, max(6, ceil(Np/8)))));
            plot3(P(idx,1), P(idx,2), zeros(numel(idx),1), ...
                'k*', 'MarkerSize', 6, 'HandleVisibility', 'off');
        end
    end

    % —— Colored trajectories (lifted z=0.10 to avoid overlapping with black line) ——
    C = [ 0.9290 0.6940 0.1250;   % Rover1 Blue 0.0000 0.4470 0.7410
          0.4660 0.6740 0.1880;   % Rover2 Orange 0.8500 0.3250 0.0980
          0.4940 0.1840 0.5560;   % Rover3 Yellow 0.9290 0.6940 0.1250
          0.8500 0.3250 0.0980;   % Rover4 Purple 0.4940 0.1840 0.5560
          0.0000 0.4470 0.7410;]; % Rover5 Green 0.4660 0.6740 0.1880 
    zTraj = 0.10;

    hLine = gobjects(Nrover,1);
    for n = 1:Nrover
        T = traj{n};                   % [x y]
        hLine(n) = plot3(T(:,1), T(:,2), zTraj + zeros(size(T,1),1), ...
            'Color', C(n,:), 'LineWidth', 2, ...
            'DisplayName', sprintf('Rover %d', n));
    end

    % —— Fault points (same-color solid circle + label) ——
    if ~isempty(faultInfo) && isfield(faultInfo,'pos') && isfield(faultInfo,'label')
        for n = 1:Nrover
            p = faultInfo.pos(n,:);    % [x y z]
            if ~any(isnan(p))
                zFault = 0.15;        % slightly higher than trajectory
                scatter3(p(1), p(2), zFault, 60, C(n,:), ...
                    'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 0.5, ...
                    'HandleVisibility','off');
                text(p(1), p(2), zFault+0.03, char(faultInfo.label(n)), ...
                    'Color', C(n,:), 'FontWeight','bold', ...
                    'HorizontalAlignment','center', 'VerticalAlignment','bottom', ...
                    'HandleVisibility','off');
            end
        end
    end

    % —— Axes & view (3D tilt, Z starts at 0) ——
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    set(gca,'XDir','normal','YDir','normal','ZDir','normal');
    % Z axis starts at 0, leave space for trajectory and labels
    zlim([0 0.35]);
    xlim([min(Xgrid(:)) max(Xgrid(:))]);
    ylim([min(Ygrid(:)) max(Ygrid(:))]);
    axis equal vis3d;
    % Tilted view
    view(330, 22);

    legend({'Rover 1', ...
        'Rover 2', ...
        'Rover 3', ...
        'Rover 4', ...
        'Rover 5'}, ...
        'Location','northeastoutside');

    title('Rover Paths (with waypoints)');

    if nargin >= 7 && ~isempty(outFile)
        outDirToSave = fileparts(outFile);
        if ~exist(outDirToSave, 'dir'); mkdir(outDirToSave); end
        saveas(gcf, outFile);
        close(gcf);
    end
end
