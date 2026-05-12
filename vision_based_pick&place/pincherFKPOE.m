function [x, y, z, R] = pincherFKPOE(jointAngles)
    % pincherFK: Calculates forward kinematics for PincherX 
    % using the Product of Exponentials (PoE) and custom twist expansion.
    
    % 1. Extract angles
    q = jointAngles; 

    % 2. Define Screw Axes S = [omega; v] (Using Space Frame)
    % omega: rotation axis, v = -omega x q (q is a point on the axis)
    S1 = [ 0;  0;  1;  0;      0;      0];  % Yaw axis
    S2 = [-1;  0;  0;  0;    -142;     0];  % Shoulder Pitch
    S3 = [ -1;  0;  0;  0;     -244.55;  0];  % Elbow Pitch
    S4 = [ -1;  0;  0;  0;     -347.1;   0];  % Wrist Pitch
    
    screw_axes = [S1, S2, S3, S4];

    % 3. Home Configuration Matrix (M) 
    % Position of End-Effector when all joint angles are 0
    M = [1, 0, 0, 0;
         0, 1, 0, 0;
         0, 0, 1, 413.69;
         0, 0, 0, 1];

    % 4. Compute the Product of Exponentials
    % T = e^[S1]q1 * e^[S2]q2 * e^[S3]q3 * e^[S4]q4 * M
    T = eye(4);
    for i = 1:4
        T = T * twistExp(screw_axes(:, i), q(i));
    end

    % Final transformation
    T_final = T * M;

    % 5. Assign Outputs
    x = T_final(1, 4);
    y = T_final(2, 4);
    z = T_final(3, 4);
    R = T_final(1:3, 1:3);
end

% --- Helper Function for Matrix Exponential ---
function T = twistExp(S, theta)
    w = S(1:3);
    v = S(4:6);
    
    % Skew-symmetric matrix of omega
    w_hat = [  0    -w(3)  w(2);
              w(3)   0    -w(1);
             -w(2)  w(1)   0  ];
         
    % Rodrigues' Rotation Formula
    R = eye(3) + sin(theta)*w_hat + (1-cos(theta))*(w_hat^2);
    
    % G matrix for translation part
    G = eye(3)*theta + (1-cos(theta))*w_hat + (theta - sin(theta))*(w_hat^2);
    p = G * v;
    
    % Construct the 4x4 Transformation Matrix
    T = [R, p; 0, 0, 0, 1];
end