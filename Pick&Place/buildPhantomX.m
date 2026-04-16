function robot = buildPhantomX()
% Units: Meters
L_base_pedestal = 0040.00;
L_shoulder_v = 0102.00;
d2 = 0102.55;
d3 = 0102.55;
d4 = 0066.69;
robot = rigidBodyTree('DataFormat', 'row');
% --- Link 1: Base Yaw ---
body1 = rigidBody('link1');
jnt1 = rigidBodyJoint('joint1', 'revolute');
jnt1.JointAxis = [0 0 1]; % S1: Rotates around +Z
setFixedTransform(jnt1, trvec2tform([0, 0, L_base_pedestal]));
body1.Joint = jnt1;
addCollision(body1, 'cylinder', [0.03, L_shoulder_v], ...
trvec2tform([0, 0, L_shoulder_v/2]));
addBody(robot, body1, 'base');
% --- Link 2: Shoulder Pitch ---
body2 = rigidBody('link2');
jnt2 = rigidBodyJoint('joint2', 'revolute');
jnt2.JointAxis = [-1 0 0]; % S2: Rotates around -X
setFixedTransform(jnt2, trvec2tform([0, 0, L_shoulder_v]));
body2.Joint = jnt2;
addCollision(body2, 'cylinder', [0.02, d2], ...
trvec2tform([0, 0, d2/2]));
addBody(robot, body2, 'link1');
% --- Link 3: Elbow Pitch ---
body3 = rigidBody('link3');
jnt3 = rigidBodyJoint('joint3', 'revolute');
jnt3.JointAxis = [-1 0 0]; % <--- UPDATED: S3 now rotates around -X
setFixedTransform(jnt3, trvec2tform([0, 0, d2]));
body3.Joint = jnt3;
addCollision(body3, 'cylinder', [0.02, d3], ...
trvec2tform([0, 0, d3/2]));
addBody(robot, body3, 'link2');
% --- Link 4: Wrist Pitch ---
body4 = rigidBody('link4');
jnt4 = rigidBodyJoint('joint4', 'revolute');
jnt4.JointAxis = [-1 0 0]; % <--- UPDATED: S4 now rotates around -X
setFixedTransform(jnt4, trvec2tform([0, 0, d3]));
body4.Joint = jnt4;
addCollision(body4, 'cylinder', [0.015, d4], ...
trvec2tform([0, 0, d4/2]));
addBody(robot, body4, 'link3');
% --- End-effector ---
bodyEEF = rigidBody('end_effector');
setFixedTransform(bodyEEF.Joint, trvec2tform([0, 0, d4]));
addBody(robot, bodyEEF, 'link4');
% Visualization
% figure('Name', 'PhantomX Pincher with Collision Mesh');
% show(robot, 'Collisions', 'on', 'Visuals', 'off');
% title('PhantomX Pincher — Collision Model');
% axis equal; grid on;
% xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
% view(3);
end