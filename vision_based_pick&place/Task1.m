
color = 'Green';
[pos, angles] = pointCloudHSV_depth(color);
numObjects= length(angles)
s = 105;
 
place_pos   = [-171.8054, -87.9345, 80];  
v_offset   = 105;             
phi        = deg2rad(180);          
jaw_open   = 34;             
jaw_close  = 28;    
TOLERANCE = 0.08;           
TIMEOUT = 10.0;
 %fprintf('State: PRE_MOTION - Ascending to Clearance\n');
q_start_pos = arb.getpos(); 
[cur_x, cur_y, cur_z, ~] = pincherFKPOE(q_start_pos(1:4));
q_start = findSolution(cur_x, cur_y, 73 + v_offset, phi, arb)
setPosition(q_start, arb, s, 0);

q_grip = positionJaw(jaw_open, arb); 

if waitForReach(q_start, arb, TOLERANCE, TIMEOUT)
    currentState = 'PRE_MOTION';
else
    currentState = 'EMERGENCY_STOP';
end



for k = 1:numObjects
    currentState = 'PRE_GRASP';
    deg2rad(angles(k))
    if angles(k) < deg2rad(15) 
        fprintf('Block is aligned! Ready to pick.\n');
    else
        fprintf('Block is diagonal. 4-DOF arm cannot pick this accurately.\n');
        continue
        
    end
    pick_pos   = pos(k, :);
    pick_pos(3) = pick_pos(3) + 55;
    %pick_pos(2) = pick_pos(2)
     % pick_pos(1) = pick_pos(1) + 3 

    % --- State Definitions ---
    % Using a string-based state approach for readability
    
    isTaskComplete = false;
    
    % Initialize gripper state variable (to pass to setPosition)
    q_grip = 0; 
    
    %fprintf('Starting State Machine...\n');
    
    while ~isTaskComplete
        switch currentState
               
    
            case 'PRE_GRASP'
                %fprintf('State: PRE_GRASP - Cruising to Object Location\n');
                q_pre_grasp = findSolution(pick_pos(1), pick_pos(2), pick_pos(3) + v_offset, phi, arb)
                setPosition(q_pre_grasp, arb, s, 0);
                if waitForReach(q_pre_grasp, arb, TOLERANCE, TIMEOUT)
                    currentState = 'PRE_GRASP';
                else
                    currentState = 'EMERGENCY_STOP';
                end
    
                currentState = 'GRASP_DESCEND';
    
            case 'GRASP_DESCEND'
                %fprintf('State: GRASP_DESCEND - Lowering to Pick Object\n');
                [q_grasp, phi2] = findSolution(pick_pos(1), pick_pos(2), pick_pos(3), phi, arb);
                setPosition(q_grasp, arb, s, 0);
                if waitForReach(q_grasp, arb, TOLERANCE, TIMEOUT)
                    currentState = 'GRASP_DESCEND';
                else
                    currentState = 'EMERGENCY_STOP';
                end
                currentState = 'CLOSE_GRIPPER';
    
            case 'CLOSE_GRIPPER'
                %fprintf('State: CLOSE_GRIPPER - Actuating Jaws\n');
                q_grip = positionJaw(jaw_close, arb);
       
                pause(0.5); 
                
                currentState = 'POST_GRASP_ASCEND';
    
            case 'POST_GRASP_ASCEND'
                %fprintf('State: POST_GRASP_ASCEND - Lifting Object\n');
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
                %fprintf('State: PRE_PLACE_CRUISE - Moving to Destination\n');
                q_pre_place = findSolution(place_pos(1), place_pos(2), place_pos(3) + v_offset, phi2, arb);
                setPosition(q_pre_place, arb, s, q_grip);
                if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                    currentState = 'PRE_PLACE_CRUISE';
                else
                    currentState = 'EMERGENCY_STOP';
                end
                currentState = 'PLACE_DESCEND';
    
            case 'PLACE_DESCEND'
                %fprintf('State: PLACE_DESCEND - Lowering to Target\n');
                q_place = findSolution(place_pos(1), place_pos(2), place_pos(3), phi2, arb);
                setPosition(q_place, arb, s, q_grip);
                if waitForReach(q_place, arb, TOLERANCE, TIMEOUT)
                    currentState = 'PLACE_DESCEND';
                else
                    currentState = 'EMERGENCY_STOP';
                end
                currentState = 'OPEN_GRIPPER';
    
            case 'OPEN_GRIPPER'
                %fprintf('State: OPEN_GRIPPER - Releasing Object\n');
                q_grip = positionJaw(32, arb); % Release distance
                pause(0.5);
                currentState = 'POST_PLACE_RETREAT';
    
            case 'POST_PLACE_RETREAT'
                %fprintf('State: POST_PLACE_RETREAT - Clearing Workspace\n');
                q_pre_place = findSolution(place_pos(1), place_pos(2), place_pos(3) + v_offset, phi, arb);
                setPosition(q_pre_place, arb, s, q_grip);
                if waitForReach(q_pre_place, arb, TOLERANCE, TIMEOUT)
                    currentState = 'POST_PLACE_RETREAT';
                else
                    currentState = 'EMERGENCY_STOP';
                end
                currentState = 'FINISH';
    
            case 'FINISH'
                %fprintf('State: FINISH - Task Successfully Completed\n');
                isTaskComplete = true;
    
            otherwise
                fprintf('Error: Unknown state encountered. Emergency Stop.\n');
                arb.relax();
                isTaskComplete = true;
        end
    end
    fprintf('State: FINISH - Task Successfully Completed\n');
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


    function loadValue = getLoad(id, arb)
    % Dynamixel AX-12 Present Load is at Address 40 (2 bytes)
    % Address 40 is the Low Byte, 41 is the High Byte
    % readdata returns a struct R with field 'params' containing the bytes
    try
        R = arb.readdata(id, 40); 
        
        % Check if we received the expected 2 bytes
        if length(R.params) >= 2
            % Combine the two 8-bit bytes into one 16-bit value
            % Format: [0-1023] where 0-511 is CCW load, 512-1023 is CW load
            raw_load = double(R.params(1)) + double(R.params(2)) * 256;
            
            % Simplify to absolute magnitude (0 to 511)
            if raw_load >= 1024
                 loadValue = 0; % Error/Out of range
            elseif raw_load > 512
                 loadValue = raw_load - 512; % CW Load
            else
                 loadValue = raw_load; % CCW Load
            end
        else
            loadValue = 0;
        end
    catch
        loadValue = 0; % Comms failure fallback
    end
end