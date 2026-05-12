function robot = phantom2()
% BUILDPHANTOMX  Construct a rigid-body tree digital twin of the
%                PhantomX Pincher robot arm.
%
%   robot = BUILDPHANTOMX()
%
%   Chain structure:
%     base
%       └── link1  [joint1 - Base Yaw,   rotates about World Z]
%             └── link2  [joint2 - Shoulder Pitch, rotates about -X1]
%                   └── link3  [joint3 - Elbow Pitch, rotates about -Z2]
%                         └── link4  [joint4 - Wrist Pitch, rotates about Z3]
%                               └── end_effector  [fixed TCP]
%
% -------------------------------------------------------------------------
%   PHYSICAL MEASUREMENTS (metres)
% -------------------------------------------------------------------------
%   L_base_pedestal = 0.040   m  — ground to base yaw servo
%   L_shoulder_v    = 0.102   m  — base yaw to shoulder pitch axis
%   d2              = 0.10255 m  — shoulder to elbow length
%   d3              = 0.10255 m  — elbow to wrist length
%   d4              = 0.06669 m  — wrist to TCP length
% -------------------------------------------------------------------------

    % --- Link lengths ---
    L_base_pedestal = 0040.00; 
    L_shoulder_v    = 0102.00; 
    d2              = 0102.55; 
    d3              = 0102.55; 
    d4              = 0066.69;

    % ======================================================================
    % Step 1 — Create the rigid-body tree
    % ======================================================================
    robot = rigidBodyTree('DataFormat', 'row');

    % ======================================================================
    % Step 2 — Link 1: Base Yaw
    %   Rotates about World Z. Positioned at top of pedestal.
    % ======================================================================
    body1 = rigidBody('link1');
    jnt1  = rigidBodyJoint('joint1', 'revolute');
    setFixedTransform(jnt1, trvec2tform([0, 0, L_base_pedestal]));
    body1.Joint = jnt1;
    addBody(robot, body1, 'base');

    % ======================================================================
    % Step 3 — Link 2: Shoulder Pitch 
    %   Translate vertically. Rotate so local Z aligns with Parent -X.
    %   Result: x2 aligns with y1 (Forward direction).
    % ======================================================================
    body2 = rigidBody('link2');
    jnt2  = rigidBodyJoint('joint2', 'revolute');
    
    T_trans2 = trvec2tform([0, 0, L_shoulder_v]);
    
    % R_mat Columns: [Local_X, Local_Y, Local_Z] in parent frame
    R_mat2 = [ 0,  0, -1; ...  % x2 = y1
               1,  0,  0; ...  % y2 = z1
               0,  1,  0 ];    % z2 = -x1 (Rotation Axis)
    T_rot2 = [R_mat2, [0;0;0]; 0 0 0 1];
    
    setFixedTransform(jnt2, T_trans2 * T_rot2);
    body2.Joint = jnt2;
    addBody(robot, body2, 'link1');

    % ======================================================================
    % Step 4 — Link 3: Elbow Pitch
    %   Translate along y2 (Upward). Set z3 along -z2 and x3 along y2.
    % ======================================================================
    body3 = rigidBody('link3');
    jnt3  = rigidBodyJoint('joint3', 'revolute');
    
    % Translate d2 along y2 (Upward direction of Link 2 frame)
    T_trans3 = trvec2tform([0, d2, 0]);
    
    % R_mat Columns: [Local_X, Local_Y, Local_Z] in parent frame
    R_mat3 = [ 0,  1,  0; ...  % x3 = y2
               1,  0,  0; ...  % y3 = x2
               0,  0, -1 ];    % z3 = -z2 (Rotation Axis)
    T_rot3 = [R_mat3, [0;0;0]; 0 0 0 1];
    
    setFixedTransform(jnt3, T_trans3 * T_rot3);
    body3.Joint = jnt3;
    addBody(robot, body3, 'link2');

    % ======================================================================
    % Step 5 — Link 4: Wrist Pitch
    %   Translate d3 along local x3 (Forward).
    % ======================================================================
    body4 = rigidBody('link4');
    jnt4  = rigidBodyJoint('joint4', 'revolute');
    setFixedTransform(jnt4, trvec2tform([d3, 0, 0]));
    body4.Joint = jnt4;
    addBody(robot, body4, 'link3');

    % ======================================================================
    % Step 6 — End-effector (Fixed TCP)
    %   Offset from wrist by d4.
    % ======================================================================
    bodyEEF = rigidBody('end_effector');
    setFixedTransform(bodyEEF.Joint, trvec2tform([d4, 0, 0]));
    addBody(robot, bodyEEF, 'link4');

    % ======================================================================
    % Step 7 — Verify and Visualise
    % ======================================================================
    showdetails(robot);
    figure('Name', 'PhantomX Pincher Digital Twin');
    show(robot);
    title('PhantomX Pincher — Home Configuration');
    axis equal; grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    view(3);
end