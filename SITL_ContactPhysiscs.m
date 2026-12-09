function [F_cont,M_cont,hw_b,ht_bt] = SITL_ContactPhysiscs(X,params)
% This is a function that adds a basic spring damper for every significant
% part of the aircraft. This helps defines the geometry of single part of
% the aircraft, and takes care of cases such as clipping into the ground.
% This is also important for obstacle avoidance, if decided in the future.
% It also gives us the chance to read the position of the wing and tail and
% use ground effect models on the same
% Extract the necessary states
% V1: No friction, forces only. Coded by me only. So I didn't make it too
% complicated for now. I sleep

z_ac = X(3); % NED so -ve is above ground
V= X(4:6);
AngRate= X(11:13);
q0 = X(7);
q1 = X(8);
q2 = X(9);
q3 = X(10);
F_cont = [0;0;0];
M_cont = [0;0;0];
h_ref_wing = 0;
h_ref_tail = 0;
% Hello once more!
q_Body2NED = [1-2*(q2^2+q3^2), 2*(q1*q2-q0*q3), 2*(q1*q3+q0*q2);
    2*(q1*q2+q0*q3), 1-2*(q1^2+q3^2), 2*(q2*q3-q0*q1);
    2*(q1*q3-q0*q2), 2*(q2*q3+q0*q1), 1-2*(q1^2+q2^2)];
% The goal: get everyone in NED to see height
for i = 1:params.CONTACT_COUNT
    cpoint = params.CONTACT_POINTS(i,:)';
    cpointNED = q_Body2NED*cpoint;
    z_point = z_ac + cpointNED(3);
    % Check if it is a crucial point
    if i == 1
        h_ref_wing = -z_point;
    end
    if i==2
        h_ref_tail = -z_point;
    end
    if z_point > 0 % This is again cause NED

        contactVelocity = q_Body2NED*(V + cross(AngRate, cpoint));
        dampingForce = params.CONTACT_DAMPING * max(contactVelocity(3), 0);
        F_contact = [0; 0; -params.CONTACT_STIFFNESS * z_point - dampingForce];
        F_contact = q_Body2NED'*F_contact;
        F_cont = F_cont + F_contact;
        M_cont = M_cont + cross(cpoint, F_contact);
    end
end
% Height over span for the ground effect blocks, measured from the virtual
% ground at params.GE_H_GROUND so that ground effect happens up at altitude.
% Negative = below the virtual ground. The ground effect blocks then give
% plain free air (factor 1), same as far above it
hw_b = (h_ref_wing - params.GE_H_GROUND)/params.b;
ht_bt = (h_ref_tail - params.GE_H_GROUND)/params.HT_B;
end