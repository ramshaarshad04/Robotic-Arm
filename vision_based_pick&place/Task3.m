%% --- Configuration ---
targetColors = {'Green', 'Yellow'}; % Define your two colors here

% Define placement positions corresponding to the colors above
% Row 1 matches Color 1, Row 2 matches Color 2
place_positions = [
    -157.4, -140.0, 78;  % Place position for Yellow
     -53.7, 185.4,  78 % Place position for Blue (Example coords)
];

% General Parameters
s          = 105;
v_offset   = 105;             
phi        = deg2rad(180);          
jaw_open   = 34;             
jaw_close  = 28;    
TOLERANCE  = 0.08;           
TIMEOUT    = 10.0;
h = 40;
%% --- Main Control Loop ---
for c = 1:length(targetColors)
    color = targetColors{c};
    place_pos = place_positions(c, :); % Select the specific drop-off for this color
    
    fprintf('Searching for color: %s\n', color);
    [pos, angles] = pointCloudHSV_depth(color);
    numObjects = length(angles);
    
    if numObjects == 0
        fprintf('No %s objects found. Skipping...\n', color);
        continue;
    end

    % --- Initial Clearance Move ---
    q_start_pos = arb.getpos(); 
    if isempty(q_start_pos), q_start_pos = zeros(1,5); end % Safety check
    [cur_x, cur_y, cur_z, ~] = pincherFKPOE(q_start_pos(1:4));
    q_start = findSolution(cur_x, cur_y, 73 + v_offset, phi, arb);
    setPosition(q_start, arb, s, 0);
    q_grip = positionJaw(jaw_open, arb); 
    
    if ~waitForReach(q_start, arb, TOLERANCE, TIMEOUT)
        fprintf('Failed to reach start position. Emergency Stop.\n');
        break; 
    end

    % --- Process each object of the current color ---
    for k = 1:numObjects
       % fprintf('Processing %s object %d of %d\n', color, k, numObjects);
    
        pick_pos = pos(k, :);
        pick_pos(3) = pick_pos(3) + 65;
        %pick_pos(1) = pick_pos(1) + 2;

        inYellowBasket = (pick_pos(1) < 0 && pick_pos(2) < 0);
        inGreenBasket  = (pick_pos(1) < 0 && pick_pos(2) > 0);
                
        if inYellowBasket || inGreenBasket
           fprintf('Detected %s block #%d at (%.1f, %.1f) is in basket zone. Trying next.\n', ...
              color, i, pick_pos(1), pick_pos(2));
                    continue;
                end
        
        if angles(k) > deg2rad(15) 
            fprintf('Block is diagonal. 4-DOF arm cannot pick this accurately.\n');
            continue;
        end
        
        currentState = 'PRE_GRASP';
        isTaskComplete = false;
        q_grip = 0; 

        while ~isTaskComplete
            switch currentState
                case 'PRE_GRASP'
                    q_pre_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
                    setPosition(q_pre_grasp, arb, s, 0);
                    if waitForReach(q_pre_grasp, arb, TOLERANCE, TIMEOUT)
                        currentState = 'GRASP_DESCEND';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'GRASP_DESCEND'
                    [q_grasp, phi2] = findSolution(pick_pos(1), pick_pos(2), pick_pos(3), phi, arb);
                    setPosition(q_grasp, arb, s, 0);
                    if waitForReach(q_grasp, arb, TOLERANCE, TIMEOUT)
                        currentState = 'CLOSE_GRIPPER';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'CLOSE_GRIPPER'
                    q_grip = positionJaw(jaw_close, arb);
                    pause(0.5); 
                    currentState = 'POST_GRASP_ASCEND';

                case 'POST_GRASP_ASCEND'
                    q_pre_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
                    setPosition(q_pre_grasp, arb, s, q_grip);
                    if waitForReach(q_pre_grasp, arb, TOLERANCE, TIMEOUT)
                        currentState = 'PRE_PLACE_CRUISE';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'PRE_PLACE_CRUISE'
                    % Moving to the color-specific place_pos
                   if c == 1
                        q_pre_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) + ((k-1) * 40), place_pos(3) + v_offset, phi2, arb);
                    else
                        q_pre_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) - ((k-1) * 40), place_pos(3) + v_offset, phi2, arb);
                    end
                    setPosition(q_pre_place, arb, s, q_grip);
                    if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                        currentState = 'PLACE_DESCEND';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'PLACE_DESCEND'
                    if c == 1
                        q_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) + ((k-1) * 40), place_pos(3) , phi2, arb);
                    else
                        q_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) - ((k-1) * 40), place_pos(3) , phi2, arb);
                    end
                    setPosition(q_place, arb, s, q_grip);
                    if waitForReach(q_place, arb, TOLERANCE, TIMEOUT)
                        currentState = 'OPEN_GRIPPER';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'OPEN_GRIPPER'
                    q_grip = positionJaw(32, arb); 
                    pause(0.5);
                    currentState = 'POST_PLACE_RETREAT';

                case 'POST_PLACE_RETREAT'
                    if c == 1
                        q_pre_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) + ((k-1) * 40), place_pos(3) + v_offset, phi2, arb);
                    else
                        q_pre_place = findSolution(place_pos(1) - ((k-1) * 30), place_pos(2) - ((k-1) * 40), place_pos(3) + v_offset, phi2, arb);
                    end
                    setPosition(q_pre_place, arb, s, q_grip);
                    if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                        currentState = 'FINISH';
                    else
                        currentState = 'EMERGENCY_STOP';
                    end

                case 'FINISH'
                    isTaskComplete = true;

                case 'EMERGENCY_STOP'
                    fprintf('Critical Error: Movement timeout. Relaxing motors.\n');
                    arb.relax();
                    return; % Exit the entire script
                    
                otherwise
                    fprintf('Error: Unknown state. Emergency Stop.\n');
                    arb.relax();
                    return;
            end
        end
        fprintf('Task Completed for this object.\n');
    end
end

%% --- Helper Functions ---
function reached = waitForReach(q_target, arb, tolerance, timeout)
    tic;
    reached = false;
    while toc < timeout
        try
            q_curr_raw = arb.getpos();
            if isempty(q_curr_raw) || length(q_curr_raw) < 4
                pause(0.1);
                continue;
            end
            q_curr = q_curr_raw(1:4);
            dist = norm(q_target(1:4) - q_curr);
            if dist < tolerance
                reached = true;
                return;
            end
            pause(0.05);
        catch
            fprintf('Temporary comms error... retrying.\n');
            pause(0.1);
            continue;
        end
    end
end