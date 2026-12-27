% Inverse dynamics of one leg (hip, knee, ankle) with a recursive
% Newton-Euler formulation. Script from the appendix of the project book.
% Needs: Symbolic Math Toolbox

% Define lengths of the links
L1 = 0.54; L2 = 0.46; L3 = 0.25;

% Define symbolic variables
syms theta d alpha a real;
A = [cos(theta) -sin(theta)*cos(alpha)  sin(theta)*sin(alpha) a*cos(theta)
     sin(theta)  cos(theta)*cos(alpha) -cos(theta)*sin(alpha) a*sin(theta)
     0           sin(alpha)             cos(alpha)            d
     0           0                      0                     1];

% Define joint variables
syms theta1 theta2 theta3 real;
T1 = subs(A,{theta, d, a, alpha}, {theta1, 0, L1, 0});
T2 = subs(A,{theta, d, a, alpha}, {theta2, 0, L2, 0});
T3 = subs(A,{theta, d, a, alpha}, {theta3, 0, L3, 0});
theta1_value = deg2rad(45);
theta2_value = deg2rad(0);
theta3_value = deg2rad(0);
T1 = subs(T1, theta1, theta1_value);
T2 = subs(T2, theta2, theta2_value);
T3 = subs(T3, theta3, theta3_value);
T = simplify(T1 * T2 * T3);
R12 = T2(1:3, 1:3);
R23 = T3(1:3, 1:3);

% End-effector positions
X = T(1,4);
Y = T(2,4);
Z = T(3,4);
disp('X:'); disp(X);
disp('Y:'); disp(Y);
disp('Z:'); disp(Z);

% Forward kinematics
x = L1*cos(theta1) + L2*cos(theta1 + theta2) + L3*cos(theta1 + theta2 + theta3);
y = L1*sin(theta1) + L2*sin(theta1 + theta2) + L3*sin(theta1 + theta2 + theta3);
theta = [theta1; theta2; theta3];

% Jacobian matrix
J = jacobian([x; y], theta);
disp('Jacobian Matrix:'); disp(J);

theta1_dot = 0.1; theta2_dot = 0.2; theta3_dot = 0.3;
theta1_double_dot = 0.01; theta2_double_dot = 0.02; theta3_double_dot = 0.03;

% Robot physical parameters
m1 = 7.875; m2 = 3.562; m3 = 1.072;     % Masses: thigh, shank, foot (kg)
I1 = eye(3); I2 = eye(3); I3 = eye(3);  % Inertia matrices (placeholders)
g = [0; 0; -9.81];                      % Gravity

% Forward recursion
a0 = [0; 0; 0];      % Linear acceleration of the base
alpha0 = [0; 0; 0];  % Angular acceleration of the base
omega1 = [0; 0; theta1_dot];
alpha1 = [0; 0; theta1_double_dot];
a1 = R23' * (a0 + cross(alpha0, T1(1:3, 4)) + cross(omega1, cross(omega1, T1(1:3, 4))));
omega2 = R12' * omega1 + [0; 0; theta2_dot];
alpha2 = R12' * (alpha1 + [0; 0; theta2_double_dot]);
a2 = R12' * (a1 + cross(alpha1, T2(1:3, 4)) + cross(omega2, cross(omega2, T2(1:3, 4))));
omega3 = R23' * omega2 + [0; 0; theta3_dot];
alpha3 = R23' * (alpha2 + [0; 0; theta3_double_dot]);
a3 = R23' * (a2 + cross(alpha2, T3(1:3, 4)) + cross(omega3, cross(omega3, T3(1:3, 4))));

% Backward recursion
f3 = m3 * (a3 + g);
f2 = R23 * f3 + m2 * (a2 + g);
n2 = I2 * alpha2 + cross(omega2, I2 * omega2) + cross(T3(1:3, 4), f3);
n1 = I1 * alpha1 + cross(omega1, I1 * omega1) + cross(T2(1:3, 4), f2);

% Display results
resultant_torque_1 = norm(double(subs(n1)));
resultant_torque_2 = norm(double(subs(n2)));
disp('1st Joint torque:'); disp(resultant_torque_1);
disp('2nd Joint torque:'); disp(resultant_torque_2);
