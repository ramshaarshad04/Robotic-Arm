%% --- Task 4: Stacked Cube Configuration ---
targetColors = {'Yellow', 'Green'}; 

% Color-specific basket positions (Row 1 = Yellow, Row 2 = Green)
basket_positions = [
    -167.9897, -116.5130, 170;   % Basket for Yellow
     -53.7,     185.4,    170    % Basket for Green
];

% Color-specific max cubes
MAX_YELLOW = 6;
MAX_GREEN  = 6;
maxCubes   = [MAX_YELLOW, MAX_GREEN];

cubesPlaced = [0, 0]; % Track per color

% Parameters
s          = 105;
v_offset   = 105;
phi        = deg2rad(180);          
jaw_open   = 34;             
jaw_close  = 26;
TOLERANCE  = 0.08;           
TIMEOUT    = 10.0;

%fprintf('Starting Task 4: Stacked Cube Autonomous Mode\n');

while any(cubesPlaced < maxCubes)
    % 1. PERCEPTION: Move to a high "Home" position to scan the board
    q_scan = findSolution(0, 150, 200, phi, arb); 
    setPosition(q_scan, arb, s, 0);
    waitForReach(q_scan, arb, TOLERANCE, TIMEOUT);
    pause(1.0);
    
    foundAnyThisIter = false;
    
    for c = 1:length(targetColors)
        % Skip this color if its max has been reached
        if cubesPlaced(c) >= maxCubes(c)
            fprintf('%s quota reached (%d/%d). Skipping.\n', targetColors{c}, cubesPlaced(c), maxCubes(c));
            continue;
        end

        color      = targetColors{c};
        basket_pos = basket_positions(c, :); % Color-specific basket

        [pos, angles] = pointCloudHSV_depth(color);
        
        if isempty(pos)
            continue; 
        end
        
        % Sort all cubes of this color by Z descending (highest first)
        [~, sortedIdx] = sort(pos(:, 3), 'descend');
        
        validPickFound = false;
        
        for i = 1:length(sortedIdx)
            idx      = sortedIdx(i);
            pick_pos = pos(idx, :);
            
            inYellowBasket = (pick_pos(1) < 0 && pick_pos(2) < 0);
                inGreenBasket  = (pick_pos(1) < 0 && pick_pos(2) > 0);
                
                if inYellowBasket || inGreenBasket
                    fprintf('Detected %s block #%d at (%.1f, %.1f) is in basket zone. Trying next.\n', ...
                        color, i, pick_pos(1), pick_pos(2));
                    continue;
                end
            
            % Check if the block is aligned
            if angles(idx) > deg2rad(15)
                fprintf('%s block #%d is diagonal. Trying next.\n', color, i);
                continue;
            end
            
            % Valid cube found — use it
            pick_pos(3)    = pick_pos(3) + 80;
            validPickFound = true;
            break;
        end
        
        if ~validPickFound
            fprintf('No valid %s cube found after filtering. Skipping color.\n', color);
            continue;
        end

        % 3. ACTION: Execute Pick and Place into color-specific basket
        success = executePickAndPlace(pick_pos, basket_pos, arb, s, v_offset, phi, jaw_open, jaw_close, TOLERANCE, TIMEOUT);
        
        if success
            cubesPlaced(c) = cubesPlaced(c) + 1;
           % fprintf('Successfully placed %s cube #%d/%d\n', color, cubesPlaced(c), maxCubes(c));
            foundAnyThisIter = true;
            break; % Rescan after each placement
        end
    end
    
    if ~foundAnyThisIter
       % fprintf('No reachable cubes found. Task complete or obstructed.\n');
        break;
    end
end

fprintf('Task 4 Finished. Yellow placed: %d/%d | Green placed: %d/%d\n', ...
    cubesPlaced(1), MAX_YELLOW, cubesPlaced(2), MAX_GREEN);
%% --- State Machine Function ---
function success = executePickAndPlace(pick_pos, place_pos, arb, s, v_offset, phi, jaw_open, jaw_close, TOLERANCE, TIMEOUT)
    currentState = 'PRE_GRASP';
    isTaskComplete = false;
    success = false;
    q_grip = 0;

    while ~isTaskComplete
        switch currentState
            case 'PRE_GRASP'
                q_cmd = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
                setPosition(q_cmd, arb, s, 0);
                if waitForReach(q_cmd, arb, TOLERANCE, TIMEOUT), currentState = 'GRASP_DESCEND'; else, currentState = 'FAIL'; end

            case 'GRASP_DESCEND'
                [q_cmd, phi2] = findSolution(pick_pos(1), pick_pos(2), pick_pos(3), phi, arb);
                setPosition(q_cmd, arb, s, 0);
                if waitForReach(q_cmd, arb, TOLERANCE, TIMEOUT), currentState = 'CLOSE_GRIPPER'; else, currentState = 'FAIL'; end

            case 'CLOSE_GRIPPER'
                q_grip = positionJaw(jaw_close, arb);
                pause(0.8); % Extra pause for stability on stacks
                currentState = 'POST_GRASP_ASCEND';

            case 'POST_GRASP_ASCEND'
                q_cmd = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
                setPosition(q_cmd, arb, s, q_grip);
                if waitForReach(q_cmd, arb, TOLERANCE, TIMEOUT), currentState = 'PRE_PLACE_CRUISE'; else, currentState = 'FAIL'; end

            case 'PRE_PLACE_CRUISE'
                q_cmd = findSolution(place_pos(1), place_pos(2), place_pos(3) + v_offset, phi, arb);
                setPosition(q_cmd, arb, s, q_grip);
                if waitForReach(q_cmd, arb, TOLERANCE, TIMEOUT), currentState = 'PLACE_DESCEND'; else, currentState = 'FAIL'; end

            case 'PLACE_DESCEND'
                q_cmd = findSolution(place_pos(1), place_pos(2), place_pos(3), phi, arb);
                setPosition(q_cmd, arb, s, q_grip);
                if waitForReach(q_cmd, arb, TOLERANCE, TIMEOUT), currentState = 'OPEN_GRIPPER'; else, currentState = 'FAIL'; end

            case 'OPEN_GRIPPER'
                q_grip = positionJaw(jaw_open, arb);
                pause(0.5);
                currentState = 'FINISH';

            case 'FINISH'
                success = true;
                isTaskComplete = true;

            case 'FAIL'
                fprintf('Movement failed. Relaxing arm.\n');
                arb.relax();
                isTaskComplete = true;
                success = false;
        end
    end
end

%% --- Robust waitForReach with Checksum Handling ---
function reached = waitForReach(q_target, arb, tolerance, timeout)
    tic;
    reached = false;
    while toc < timeout
        try
            q_curr_raw = arb.getpos();
            if isempty(q_curr_raw) || length(q_curr_raw) < 4
                pause(0.05);
                continue;
            end
            dist = norm(q_target(1:4) - q_curr_raw(1:4));
            if dist < tolerance
                reached = true;
                return;
            end
        catch ME
            % This catches "checksum fail" and prevents the script from crashing
            if contains(ME.message, 'checksum') || contains(ME.message, 'packet')
                pause(0.05);
                continue; 
            else
                rethrow(ME); % Rethrow if it's a non-comms error
            end
        end
        pause(0.05);
    end
end