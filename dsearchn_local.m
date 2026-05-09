function [idx, d] = dsearchn_local(P, XI)
window_size = 150; % Number of points to check ahead and behind
[N, D] = size(P);

persistent last_idx;

% Initialize if first time step
if isempty(last_idx)
    % Perform a FULL search once to find the starting point
    minDistSq = inf;
    start_point = 1;
    for j = 1:N
        currentDistSq = 0;
        for k = 1:D
            diff = XI(k) - P(j, k);
            currentDistSq = currentDistSq + diff * diff;
        end
        if currentDistSq < minDistSq
            minDistSq = currentDistSq;
            start_point = j;
        end
    end
    last_idx = start_point;
end

% Define the search boundaries based on the last known index
search_start = max(1, last_idx - window_size);
search_end   = min(N, last_idx + window_size);

minDistSq = inf;
best_idx = last_idx;

for j = search_start:search_end
    currentDistSq = 0;
    for k = 1:D
        diff = XI(k) - P(j, k);
        currentDistSq = currentDistSq + diff * diff;
    end
   
    if currentDistSq < minDistSq
        minDistSq = currentDistSq;
        best_idx = j;
    end
end

% Update persistent state and outputs
last_idx = best_idx;
idx = best_idx;
d = sqrt(minDistSq);
