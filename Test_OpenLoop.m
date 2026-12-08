clc
close all
params = INDI_DATCOM_RascalParams();
params.P_PROP_ON = 1;
params.GE_H_GROUND = 1499;


dh = 0:0.01:10;      % CG height above the virtual ground (m)
E = zeros(6, numel(dh));
for k = 1:numel(dh)
    [x0, u0, A, B] = SITL_Trimmer(20, params.GE_H_GROUND + dh(k), params);
    E(:,k) = eig(A);
end
plot(real(E), imag(E), 'x'); grid on; xlabel('Real'); ylabel('Imaginary');