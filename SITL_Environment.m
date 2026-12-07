function [rho, a] = SITL_Environment(X, params)
% Air density and speed of sound from the International Standard Atmosphere
% (troposphere, valid up to 11 km). This is what the Environment block in
% the model calls: [rho, a] = SITL_Environment(X, params)
h = params.H_HOME - X(3);          % height above sea level (m), NED so -z is up
if h < 0
    h = 0;
end
T = 288.15 - 0.0065*h;             % temperature (K)
p = 101325*(T/288.15)^5.25588;     % pressure (Pa)
rho = p/(287.05287*T);             % density (kg/m^3)
a = sqrt(1.4*287.05287*T);         % speed of sound (m/s)
end