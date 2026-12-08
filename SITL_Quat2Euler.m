function [phi,theta,psi] = SITL_Quat2Euler(q0,q1,q2,q3)
% Standard program for Quaternion to Euler Angles
qNorm = sqrt(q0^2 + q1^2 + q2^2 + q3^2);
q0 = q0/qNorm; q1 = q1/qNorm; q2 = q2/qNorm; q3 = q3/qNorm;
phi = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2));
theta = asin(max(-1, min(1, 2*(q0*q2 - q3*q1))));
psi = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2));
end