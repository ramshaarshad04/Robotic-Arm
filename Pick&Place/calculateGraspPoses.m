function [isPickable, sTg, sTpg, sTpm] = calculateGraspPoses(sTo, sTe)
    % calculateGraspPoses - Determines pre-motion, pre-grasp, and grasp poses
    %
    % Inputs:
    %   sTo - 4x4 Homogeneous Transformation of the Object
    %   sTe - 4x4 Homogeneous Transformation of the End-Effector (Current)
    %
    % Outputs:
    %   isPickable - Boolean indicating if the object can be reached
    %   sTg        - Grasp Pose (4x4 Matrix)
    %   sTpg       - Pre-Grasp Pose (4x4 Matrix)
    %   sTpm       - Pre-Motion Pose (4x4 Matrix)

    %% 1. Parameters
    % Define the maximum reach of the Phantom X Pincher (approx value in mm)
    MAX_REACH = 300; 
    
    % Define a safe clearance height above the table/object (e.g., 100 mm)
    SAFE_Z_OFFSET = 100; 
    
    %% 2. Extract Coordinates
    obj_x = sTo(1,4);
    obj_y = sTo(2,4);
    obj_z = sTo(3,4);
    
    current_x = sTe(1,4);
    current_y = sTe(2,4);
    current_z = sTe(3,4);
    
    %% 3. Check if Pickable (Jaws pointed down & within workspace)
    % Calculate radial distance from the base
    radial_distance = sqrt(obj_x^2 + obj_y^2);
    
    if radial_distance <= MAX_REACH
        isPickable = true;
    else
        isPickable = false;
        disp('Object is outside the reachable workspace.');
        sTg = []; sTpg = []; sTpm = [];
        return;
    end
    
    %% 4. Define the Poses
    
    % We assume the rotation matrix 'R_down' corresponds to the wrist 
    % pointing straight down. You will need to substitute this with your 
    % specific rotation matrix derived from your FK for phi = -90 degrees.
    R_down = [ 0  0 -1; 
               0  1  0; 
               1  0  0 ]; % Example Rotation for jaws down
    
    % --- Grasp Pose (sTg) ---
    % Exactly at the object's position, pointing down.
    sTg = eye(4);
    sTg(1:3, 1:3) = R_down;
    sTg(1:3, 4) = [obj_x; obj_y; obj_z];
    
    % --- Pre-Grasp Pose (sTpg) ---
    % Directly above the object by the SAFE_Z_OFFSET
    sTpg = eye(4);
    sTpg(1:3, 1:3) = R_down;
    sTpg(1:3, 4) = [obj_x; obj_y; obj_z + SAFE_Z_OFFSET];
    
    % --- Pre-Motion Pose (sTpm) ---
    % Directly above the CURRENT end-effector position to avoid dragging
    sTpm = eye(4);
    sTpm(1:3, 1:3) = R_down; 
    sTpm(1:3, 4) = [current_x; current_y; max(current_z + SAFE_Z_OFFSET, obj_z + SAFE_Z_OFFSET)];
    
end