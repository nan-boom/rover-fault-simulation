function [minYLim, maxYLim] = getYLimits(yArray)
    %---------------------------%
    % Created: 07/06/24
    % By: Sarah Swinton
    % This function selects appropriate y axis limis for plots.
    %---------------------------%

    % Find largest and smallest values in array
    minY = min(yArray);
    maxY = max(yArray);

    % Get lower Y lim
    if minY >= 0
        minYLim = 0;
    else 
        minYLim = -(1.1*abs(minY));
    end 

    % Get lower Y lim
    if maxY > 0
        maxYLim = (1.1*abs(maxY));
    else 
        maxYLim = 0;
    end 

    if minYLim == maxYLim
        minYLim = -1;
        maxYLim = 1;
    end 
end

