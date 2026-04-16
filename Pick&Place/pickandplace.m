%% Task 7.4 - Milestone 3: State-Based Motion Pipeline
% --- Setup Constants ---
s = 80;
place_pos  = [150, 0, 70];
pick_pos   = [2.0059,196.1351, 70];  
v_offset   = 65;             
phi        = deg2rad(180);          
jaw_open   = 34;             
jaw_close  = 30;    
TOLERANCE = 0.08;           
TIMEOUT = 10.0;

% --- State Definitions ---
% Using a string-based state approach for readability
currentState = 'IDLE';
isTaskComplete = false;

% Initialize gripper state variable (to pass to setPosition)
q_grip = 0; 

fprintf('Starting State Machine...\n');

while ~isTaskComplete
    switch currentState
        
        case 'IDLE'
            fprintf('State: IDLE - Initializing Hardware\n');
            % Optional: receive pick/place coords here via global or input
            currentState = 'PRE_MOTION';

        case 'PRE_MOTION'
            fprintf('State: PRE_MOTION - Ascending to Clearance\n');
            q_start = arb.getpos(); 
            [cur_x, cur_y, cur_z, ~] = pincherFKPOE(q_start(1:4));
            
            % Command home/clearance move
            q_grip = positionJaw(jaw_open, arb); 
            setPosition([0, 0, 0, 0], arb, s, 0);
            if waitForReach([0,0,0,0], arb, TOLERANCE, TIMEOUT)
                currentState = 'PRE_MOTION';
            else
                currentState = 'EMERGENCY_STOP';
            end
            
            currentState = 'PRE_GRASP';

        case 'PRE_GRASP'
            fprintf('State: PRE_GRASP - Cruising to Object Location\n');
            q_pre_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
            setPosition(q_pre_grasp, arb, s, 0);
            if waitForReach(q_pre_grasp, arb, TOLERANCE, TIMEOUT)
                currentState = 'PRE_GRASP';
            else
                currentState = 'EMERGENCY_STOP';
            end

            currentState = 'GRASP_DESCEND';

        case 'GRASP_DESCEND'
            fprintf('State: GRASP_DESCEND - Lowering to Pick Object\n');
            q_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3), phi, arb);
            setPosition(q_grasp, arb, s, 0);
            if waitForReach(q_grasp, arb, TOLERANCE, TIMEOUT)
                currentState = 'GRASP_DESCEND';
            else
                currentState = 'EMERGENCY_STOP';
            end
            currentState = 'CLOSE_GRIPPER';

        case 'CLOSE_GRIPPER'
            fprintf('State: CLOSE_GRIPPER - Actuating Jaws\n');
            q_grip = positionJaw(jaw_close, arb);
            pause(0.5); 
            
            currentState = 'POST_GRASP_ASCEND';

        case 'POST_GRASP_ASCEND'
            fprintf('State: POST_GRASP_ASCEND - Lifting Object\n');
            % Use current pick_pos + offset
            q_pre_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb);
            setPosition(q_pre_grasp, arb, s, q_grip);
            if waitForReach(q_pre_grasp, arb, TOLERANCE, TIMEOUT)
                currentState = 'POST_GRASP_ASCEND';
            else
                currentState = 'EMERGENCY_STOP';
            end
            currentState = 'PRE_PLACE_CRUISE';

        case 'PRE_PLACE_CRUISE'
            fprintf('State: PRE_PLACE_CRUISE - Moving to Destination\n');
            q_pre_place = findSolution(place_pos(1), place_pos(2), place_pos(3) + v_offset, phi, arb);
            setPosition(q_pre_place, arb, s, q_grip);
            if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                currentState = 'PRE_PLACE_CRUISE';
            else
                currentState = 'EMERGENCY_STOP';
            end
            currentState = 'PLACE_DESCEND';

        case 'PLACE_DESCEND'
            fprintf('State: PLACE_DESCEND - Lowering to Target\n');
            q_place = findSolution(place_pos(1), place_pos(2), place_pos(3), phi, arb);
            setPosition(q_place, arb, s, q_grip);
            if waitForReach(q_place, arb, TOLERANCE, TIMEOUT)
                currentState = 'PLACE_DESCEND';
            else
                currentState = 'EMERGENCY_STOP';
            end
            currentState = 'OPEN_GRIPPER';

        case 'OPEN_GRIPPER'
            fprintf('State: OPEN_GRIPPER - Releasing Object\n');
            q_grip = positionJaw(32, arb); % Release distance
            pause(0.5);
            currentState = 'POST_PLACE_RETREAT';

        case 'POST_PLACE_RETREAT'
            fprintf('State: POST_PLACE_RETREAT - Clearing Workspace\n');
            q_pre_place = findSolution(place_pos(1), place_pos(2), place_pos(3) + v_offset, phi, arb);
            setPosition(q_pre_place, arb, s, q_grip);
            if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                currentState = 'POST_PLACE_RETREAT';
            else
                currentState = 'EMERGENCY_STOP';
            end
            currentState = 'FINISH';

        case 'FINISH'
            fprintf('State: FINISH - Task Successfully Completed\n');
            isTaskComplete = true;

        otherwise
            fprintf('Error: Unknown state encountered. Emergency Stop.\n');
            arb.relax();
            isTaskComplete = true;
    end
end

function reached = waitForReach(q_target, arb, tolerance, timeout)
    % waitForReach - Blocks execution until joints converge to target
    % Updated with Fault Tolerance to prevent crashes from dropped serial packets
    
    tic;
    reached = false;
    
    while toc < timeout
        try
            % 1. Attempt to read the hardware
            q_curr_raw = arb.getpos();
            
            % 2. FAULT TOLERANCE CHECK: Did the read fail?
            % If it's empty or doesn't have enough joints, don't crash. 
            % Just pause briefly and restart the loop to try again.
            if isempty(q_curr_raw) || length(q_curr_raw) < 4
                pause(0.1); % Give the serial buffer a moment to recover
                continue;   % Skip the rest of the math and try reading again
            end
            
            % 3. Safe to proceed with the math
            q_curr = q_curr_raw(1:4);
            dist = norm(q_target(1:4) - q_curr);
            
            % 4. Check for convergence
            if dist < tolerance
                reached = true;
                return;
            end
            
            pause(0.05); % Standard polling rate
            
        catch ME
            % If a deeper MATLAB error occurs (like the object disconnecting momentarily),
            % catch the error, print a warning to the console, and keep trying.
            fprintf('Temporary comms error... retrying.\n');
            pause(0.1);
            continue;
        end
    end
    
    % If the loop finishes because 'toc' exceeded 'timeout', it will return false,
    % allowing your state machine to safely handle the timeout via your EMERGENCY_STOP state.
end