params = INDI_DATCOM_RascalParams();
params.P_PROP_ON = 1;
params.GE_H_GROUND = 1499;

[x0, u0, A, B] = SITL_Trimmer(20, 1500, params);    % airspeed (m/s), CG height (m)
A
B
eig(A)