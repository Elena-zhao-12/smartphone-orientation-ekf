function [x, P] = mu_g(x, P, yacc, Ra, g0)
% MU_G  EKF update using accelerometer measurement
%   x   - current state vector (assumes quaternion is x(1:4))
%   P   - current state covariance
%   yacc - accelerometer measurement (3x1), ya_k
%   Ra  - accelerometer noise covariance (3x3)
%   g0  - gravity vector in world frame (3x1)

% Extract quaternion from state
q = x(1:4);
% Compute predicted measurement: g0 rotated into sensor frame
Q = Qq(q);        % Q(q): 3x3 rotation matrix
y_pred = Q' * g0; % Expected acceleration in sensor frame
% Compute Jacobian H: 3x4 matrix
[Q0, Q1, Q2, Q3] = dQqdq(q);
H = [Q0'*g0, Q1'*g0, Q2'*g0, Q3'*g0];  
% Compute innovation
r = yacc - y_pred;
% Innovation covariance
S = H * P(1:4,1:4) * H' + Ra;
% Kalman gain
K = P(1:4,1:4) * H' / S;
% Update quaternion part of the state
x(1:4) = x(1:4) + K * r;
% Update covariance
P(1:4,1:4) = P(1:4,1:4) - K * S * K';
% Normalize quaternion and adjust covariance
[x, P] = mu_normalizeQ(x, P);
end
