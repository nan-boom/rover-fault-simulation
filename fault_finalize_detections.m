function [detectedPos, detectedLabel, detectedTime] = fault_finalize_detections(det, telem)
% Based on the first hit position, backtrack to the nearest time step 
% to determine the detection time
R = numel(det);
detectedPos   = nan(R,3);
detectedLabel = strings(R,1);
detectedTime  = nan(R,1);

for k = 1:R
    detectedPos(k,:)   = det(k).pos;
    detectedLabel(k)   = det(k).label;
    if ~any(isnan(det(k).pos))
        dx = telem.rover(k).x - det(k).pos(1);
        dy = telem.rover(k).y - det(k).pos(2);
        [~, idxMin] = min(hypot(dx,dy));
        detectedTime(k) = telem.time(idxMin);
    end
end
end
