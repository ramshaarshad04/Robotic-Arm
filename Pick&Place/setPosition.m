function errorCode = setPosition(jointAngles, arb, s, q)
    % setPosition - Commands the Phantom X Pincher motors to a set of joint angles.
    % 
    % Inputs:
    %   jointAngles - A 1x4 (or 1x5) vector of joint angles in RADIANS, 
    %                 ordered from base (Motor 1) to wrist (Motor 4/5). [cite: 468]
    %
    % Outputs:
    %   errorCode  - Status code:
    %                0: Success
    %                1: Joint limit violation (outside [-150, 150] degrees) [cite: 470, 472]
    %                2: Communication failure with Arbotix
    
  %  global arb; % Requires the global Arbotix object [cite: 41, 469]

    %% 1. Define Physical Limits
    % AX-12A motors have a range of 300 degrees.
    % In the DH frame or servo frame, this is usually [-150, 150] degrees. 
    limit_deg = 150;
    limit_rad = deg2rad(limit_deg); % approx 2.618 radians
    jointAngles(5) = q;
    %% 2. Validate Joint Limits
    % Check if any commanded angle exceeds the safety bounds.
    if any(abs(jointAngles) > limit_rad)
        fprintf('Error: Command outside safety limits [-150, 150] degrees.\n');
        errorCode = 1;
        return; % Stop execution as per task requirement 
    end
    
    %% 3. Command the Motors
    try
        % The arb.setpos method expects a vector of positions in radians. [cite: 269, 469]
        % It can also take an optional speed vector as a second argument.
        arb.setpos(jointAngles, [s, s, s, s, s]); 
        
        % Brief pause to allow the command to be processed
        pause(0.01); 
        
        errorCode = 0; % Success
    catch ME
        fprintf('Communication Error: %s\n', ME.message);
        errorCode = 2; % Hardware/Communication error
    end
end