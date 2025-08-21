function W = normalize_waypoints(W_in)
% Ensure waypoints are 2xN: first row X, second row Y
    if isempty(W_in), error('Waypoints empty'); end
    W = W_in;
    if size(W,1)==2
        % ok
    elseif size(W,2)==2
        W = W.';                % Nx2 -> 2xN
    elseif numel(W)==2
        W = reshape(W,2,1);     
    else
        error('Waypoints must be 2xN or Nx2 ([x y]).');
    end
    W = double(W);
end
