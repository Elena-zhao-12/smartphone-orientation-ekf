function [x, P] = tu_qw(x, P, omega, T, Rw)
% TU_QW Time update step with angular rate input
%   x  - state vector [q; ...]
%   P  - state covariance matrix
%   omega - measured angular rate (3x1)
%   T  - time step
%   Rw - process noise covariance matrix (3x3)

% Extract quaternion from state
q = x(1:4);
% Compute F = I + (T/2) * S(omega)
F = eye(4) + 0.5 * T * Somega([omega(:); 0]);  % Convert omega to 4x1
% Compute G = (T/2) * S̄(q)
G = 0.5 * T * Sq(q);  % 4x3 matrix
% Predict quaternion state
q_pred = F * q;
% Update quaternion in state vector
x(1:4) = q_pred;
% Update covariance for quaternion block
P(1:4,1:4) = F * P(1:4,1:4) * F' + G * Rw * G';
% Normalize quaternion (unit norm enforced)
[x, P] = mu_normalizeQ(x, P);
end
