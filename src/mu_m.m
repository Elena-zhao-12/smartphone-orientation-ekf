function [x, P] = mu_m(x, P, mag, m0, Rm)
% MU_M  EKF update using full 3D magnetometer measurement
%   x   - state vector (assumes quaternion is x(1:4))
%   P   - state covariance matrix
%   mag - magnetometer measurement (3x1), in sensor frame
%   m0  - nominal magnetic field in world frame (3x1)
%   Rm  - measurement noise covariance matrix (3x3)

% Extract quaternion
q = x(1:4);
% Rotation matrix from world to sensor frame
Q = Qq(q); 
% Predicted measurement: m0 rotated into sensor frame
y_pred = Q' * m0;
% Innovation (residual)
r = mag - y_pred;
% Compute Jacobian H
[Q0, Q1, Q2, Q3] = dQqdq(q); 
H = [Q0' * m0, Q1' * m0, Q2' * m0, Q3' * m0]; 
% EKF update
S = H * P(1:4,1:4) * H' + Rm;        % Innovation covariance
K = P(1:4,1:4) * H' / S;             % Kalman gain
% Update quaternion part of the state
x(1:4) = x(1:4) + K * r;
% Update covariance
P(1:4,1:4) = P(1:4,1:4) - K * S * K';
% Normalize quaternion and adjust covariance
[x, P] = mu_normalizeQ(x, P);
end
