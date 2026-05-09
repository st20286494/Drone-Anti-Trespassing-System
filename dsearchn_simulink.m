function [idx, d] = dsearchn_simulink(P, XI) 
[N, D] = size(P); 
[M, ~] = size(XI); 
% Initialize output index array 
idx = zeros(M, 1); 
d = zeros(M, 1);
% Loop through each query point 
for i = 1:M 
    minDistSq = inf; 
    nearestIdx = 1; 
    % Compare against every point in the reference set P 
    for j = 1:N 
        currentDistSq = 0; 
        % Calculate squared Euclidean distance 
        for k = 1:D 
            diff = XI(i, k) - P(j, k); 
            currentDistSq = currentDistSq + diff * diff; 
        end 
        % Update nearest point if current one is closer 
        if currentDistSq < minDistSq 
            minDistSq = currentDistSq; 
            nearestIdx = j; 
        end 
    end 
    idx(i) = nearestIdx; 
    d(i) = sqrt(minDistSq);
end
