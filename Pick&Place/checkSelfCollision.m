function isColliding = checkSelfCollision(robot, q_initial, q_final)
    % checkSelfCollision: Checks for self-collision along a joint-space path
    % robot: The rigidBodyTree object with collision geometries
    % q_initial: 1x4 vector of initial joint angles
    % q_final: 1x4 vector of final joint angles

    isColliding = false; % Default to no collision
    
    % 1. Define sampling density
    % Adjust numSteps based on how "thick" your collision geometries are.
    % More steps = higher accuracy but slower computation.
    numSteps = 50; 
    
    % 2. Generate intermediate configurations
    % linspace generates points spanning the interval from start to finish
    path = zeros(numSteps, length(q_initial));
    for j = 1:length(q_initial)
        path(:, j) = linspace(q_initial(j), q_final(j), numSteps);
    end
    
    % 3. Evaluate checkCollision at each step
    % We skip the first and last indices if you only want the "open interval,"
    % though in practice, checking the endpoints is usually safer.
    for i = 1:(numSteps)
        q_current = path(i, :);
        
        % checkCollision returns a boolean for self-collision
        % and a matrix of witness points (which we ignore here)
                % Inside your checkSelfCollision function:
        if checkCollision(robot, q_current, 'SkippedSelfCollisions', 'Parent')
            fprintf('Self-collision detected at intermediate step %d\n', i);
            isColliding = true;
            return;
        end
    end
end