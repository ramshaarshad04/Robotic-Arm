function theta_rad = positionJaw(position, arb)
    % positionJaw - Moves the parallel gripper jaws to a specified linear distance.
    %
    % Inputs:
    %   position - Desired linear distance of the jaw from the center (in mm).
    %
    % Outputs:
    %   success  - Boolean (true if successful, false if position is invalid).
    GRIPPER_MOTOR_ID = 5;
    
    % Link lengths based on manual measurements
    L1 = 8.68;  % mm
    L2 = 25.91; % mm
    
    %% 2. Validate the Requested Position
    % The physical limits of the 2R mechanism
    max_x = L1 + L2;      % ~34.59 mm
    min_x = L2 - L1;      % ~17.23 mm
    
    if position > max_x || position < min_x
        fprintf('Error: Requested jaw position (%.2f mm) is out of bounds.\n', position);
        fprintf('Valid range is [%.2f mm, %.2f mm].\n', min_x, max_x);
        success = false;
        return;
    end
    
    %% 3. Calculate the Motor Angle using Law of Cosines
    % theta1 = arccos((L1^2 + x^2 - L2^2) / (2 * L1 * x))
    % numerator = L1^2 + position^2 - L2^2;
    % denominator = 2 * L1 * position;
    
    val = (L1^2 + position^2 - L2^2) / (2 * L1 * position);
    % Force the value into the valid [-1, 1] range for acos
    val = max(min(val, 1), -1); 
    theta_rad = acos(val);
    % theta_rad = acos(numerator / denominator);
    
    %% 4. Apply Offset (If necessary)
    % Depending on how your specific motor was calibrated (Task 4.3/E.3), 
    % 0 radians might not perfectly align with the geometric x-axis. 
    % You may need to add/subtract an offset calibration angle here.
    % theta_rad = theta_rad + calibration_offset;
    
    %% 5. Command the Motor
    try
        % Send the angle to the Arbotix controller
        % (Assuming arb.setpos takes ID and angle in radians)
        arb.setpos(GRIPPER_MOTOR_ID, theta_rad);
        
        % Optionally: Pause briefly to allow the servo to reach the position
        pause(0.5); 
        
        success = true;
    catch ME
        fprintf('Error communicating with the Arbotix controller: %s\n', ME.message);
        success = false;
    end
end