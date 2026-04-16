function optimalSolution = findSolution(x, y, z, phi, arb)
    % Robot model for collision checking
    fullConfig = arb.getpos(); 
    currentConfig = fullConfig(1:4);
   % persistent robot
    
    robot = buildPhantomX(); % Assumes buildPhantomX is in your path
    

    % 1. Get all possible analytical IK solutions
    % Assumes findJointAngles returns an N x 4 matrix
    all_solutions = findJointAngles(x, y, z, phi)
    
    valid_solutions = [];
    costs = [];
    
    % Weights for the objective function (penalizing base/shoulder more)
    b = [2.0, 1.5, 1.1, 1.0]; 

    for i = 1:size(all_solutions, 1)
        q_sol = all_solutions(i, :);

        
        % Check 1: Joint Limits [-150 deg, 150 deg]
        if ~checkJointLimits(q_sol)
            fprintf('Solution %d rejected: Joint Limits exceeded.\n', i);
            fprintf('Angles (deg): %s\n', num2str(q_sol * 180/pi));
            continue;
        end
        
        % Check 2: Collision-Free Path
        % Uses the function we wrote previously
        if checkSelfCollision(robot, currentConfig, q_sol)
            fprintf('lalala\n');
            fprintf('Solution %d rejected: Collision detected along path.\n', i);
            continue;
        end
        
        % SOLUTION IS VALID - Calculate Cost
        valid_solutions = [valid_solutions; q_sol];
        
        % --- Shortest Path Logic per Task 6.5 ---
        % Manual Step 1: Rewrite angles in [-pi, pi] BEFORE computing difference
        q_sol_wrapped = mod(q_sol + pi, 2*pi) - pi;
        current_wrapped = mod(currentConfig + pi, 2*pi) - pi;
        
        % Manual Step 2: Compute difference
        diff = q_sol_wrapped - current_wrapped;
        
        % NOTE: To ensure we truly take the "shortest" way around the circle 
        % (e.g., from 170 to -170 is 20, not 340), it is best practice to 
        % wrap the final difference as well:
        shortest_diff = mod(diff + pi, 2*pi) - pi;
        
        current_cost = sum(b .* abs(shortest_diff));
        costs = [costs; current_cost];
    end

    % 3. Determine the optimal solution
    if isempty(valid_solutions)
        error('No realizable or collision-free IK solution found for this point.');
    else
        [~, minIdx] = min(costs);
        optimalSolution = valid_solutions(minIdx, :);
    end
end

%% Helper Function: Check Joint Limits
function isWithinLimits = checkJointLimits(q)
    % Limits in radians: 150 degrees = 150 * pi / 180
    limit_rad = 145 * (pi/180);
    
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