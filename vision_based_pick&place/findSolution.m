function [optimalSolution, phi] = findSolution(x, y, z, ideal_phi, arb)
    % Robot model for collision checking
    fullConfig = arb.getpos(); 
    currentConfig = fullConfig(1:4);
    robot = buildPhantomX(); 
    
    
    % --- NEW: Phi-Sweep Configuration ---
    % Search from ideal_phi (e.g. 180) down to slanted (e.g. 110)
    % We use linspace to try 10 different angles in that range
    phi_search_range = linspace(ideal_phi, deg2rad(60), 20);
    
    valid_solutions = [];
    costs = [];
    found_at_phi = NaN;
    
    % Weights for the objective function
    b = [2.0, 1.5, 1.1, 1.0]; 
    
    % --- NEW: Iterate through Phi values ---
    for phi_trial = phi_search_range
        % 1. Get analytical IK solutions for THIS specific phi
        all_solutions = findJointAngles(x, y, z, phi_trial);
        
        if isempty(all_solutions)
            continue; % Try the next phi in the loop
        end
        
        for i = 1:size(all_solutions, 1)
            q_sol = all_solutions(i, :);
            
            % Check 1: Joint Limits
            if ~checkJointLimits(q_sol)
                continue;
            end
            
            % Check 2: Collision-Free Path
            if checkSelfCollision(robot, currentConfig, q_sol)
                continue;
            end
            
            % SOLUTION IS VALID
            valid_solutions = [valid_solutions; q_sol];
            
            % Calculate Cost (Shortest Path)
            q_sol_wrapped = mod(q_sol + pi, 2*pi) - pi;
            current_wrapped = mod(currentConfig + pi, 2*pi) - pi;
            shortest_diff = mod(q_sol_wrapped - current_wrapped + pi, 2*pi) - pi;
            
            current_cost = sum(b .* abs(shortest_diff));
            costs = [costs; current_cost];
        end
        
        % If we found at least one valid solution at this phi, stop searching
        if ~isempty(valid_solutions)
            found_at_phi = rad2deg(phi_trial);
            break; 
        end
    end

    % 3. Determine the optimal solution
    if isempty(valid_solutions)
        error('No realizable or collision-free IK solution found at any phi in the search range.');
    else
        %fprintf('Optimal solution found at phi = %.2f degrees\n', found_at_phi);
        [~, minIdx] = min(costs);
        optimalSolution = valid_solutions(minIdx, :);
        phi = phi_trial;
    end
end
%% Helper Function: Check Joint Limits

function isWithinLimits = checkJointLimits(q)

% Limits in radians: 150 degrees = 150 * pi / 180

limit_rad = 140 * (pi/180);


% Check if all joints are within [-limit, limit]

% Note: If your IK derivation used different zero-offsets than your

% servos, add/subtract the offsets here before checking.

isWithinLimits = all(q >= -limit_rad) && all(q <= limit_rad);

end

function q_current = get_current_servos(arbotix)

% This function mimics what you are asking for

% It reads the current position of the 4 servos (IDs 1-4)

% and converts them to radians for your IK/Collision logic.


% IDs: 1=Base, 2=Shoulder, 3=Elbow, 4=Wrist

ids = [1, 2, 3, 4];

q_current = zeros(1, 4);


for i = 1:4

% arbotix.getPosition returns degrees or raw units;

% ensure you convert to radians (rad = deg * pi / 180)

q_current(i) = arbotix.getPosition(ids(i));

end

end