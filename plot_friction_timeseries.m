function plot_friction_timeseries(telem, det, cfg, stageName, outDir)
% Plot friction fault: left vs right wheel angular velocity + residuals

T   = telem.time(:);
nR  = numel(telem.rover);

for k = 1:nR
    % Left vs right three-wheel average angular velocity
    omega_left  = mean(telem.rover(k).omega(:,[1 3 5]),2);
    omega_right = mean(telem.rover(k).omega(:,[2 4 6]),2);

    % Residual
    r_det = abs(omega_left - omega_right);
    thr   = cfg.TH.dOmega;

    % Detection point
    hitFlag = isfield(det(k),'hit_stuck') && det(k).hit_stuck;
    hitTime = NaN;
    if hitFlag, hitTime = det(k).hit_time; end

    f = figure('Color','w','Position',[90 90 1100 760]);
    tl = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
    title(tl, sprintf('Rover %d - %s (Friction Detection)', k, strrep(char(stageName),'_','\_')));

    % Top panel: left vs right wheel angular velocities
    nexttile; hold on; grid on
    plot(T, omega_left,'b','LineWidth',1.6,'DisplayName','\omega_L');
    plot(T, omega_right,'r','LineWidth',1.6,'DisplayName','\omega_R');
    ylabel('\omega (rad/s)'); legend('Location','best');
    if ~isnan(hitTime), xline(hitTime,':','Color',[0.4 0.4 0.4]); end

    % Bottom panel: residual
    nexttile; hold on; grid on
    plot(T, r_det,'b','LineWidth',1.8,'DisplayName','|\omega_L - \omega_R|');
    yline(thr,'r--','LineWidth',1.4,'DisplayName','threshold');
    xlabel('Time (s)'); ylabel('|\omega_L - \omega_R| (rad/s)');
    legend('Location','best');
    if ~isnan(hitTime)
        yl = ylim;
        plot([hitTime hitTime],[0 yl(2)],'-','Color',[0.6 0 0.8],'LineWidth',1.2);
        text(hitTime,yl(1)+0.85*(yl(2)-yl(1)),sprintf('Detected @ %.2fs',hitTime),...
            'Color',[0.85 0 0.85],'FontWeight','bold');
    end

    fname = sprintf('fric_detect_rover%d.png', k);
    saveas(f, fullfile(outDir,fname));
    close(f);
end
end
