function C_GE = DATCOM_GroundEffect_Scaler(sigma, C, surface, params)
% Scales the lift of one surface for ground effect and adds its induced
% drag. Same block for both surfaces: surface = 1 wing, surface = 2 tail
% sigma = height of that surface over its own span (hw/b or ht/bt)
% C = [CD; CY; CL; Cl; Cm; Cn] in free air, with CD = minimum drag only
%   CL_GE = kL*CL
%   CD_GE = CDmin + kD*K*CL_GE^2
% For the tail, C must already have the elevator added
% 1 or 2 to differentiate between the tail and wings
if surface == 1
    RA = params.W_AR;
    RT = params.W_TAPER;
    K  = params.W_K;
else
    RA = params.HT_AR;
    RT = params.HT_TAPER;
    K  = params.HT_K;
end
kL = 1;
kD = 1;
% sigma < 0 means below the virtual ground: no ground effect there
if params.GE_ON == 1 && sigma >= 0
    s = sigma;
    if s < params.GE_SIGMA_MIN   % the formulas are not used closer than this
        s = params.GE_SIGMA_MIN;
    end
    dL = 1 - 2.25*(RT^0.00273 - 0.997)*(RA^0.717 + 13.6);
    kL = 1 + dL*288*s^0.787*exp(-9.14*s^0.327)/RA^0.882;
    dD = 1 - 0.157*(RT^0.775 - 0.373)*(RA^0.417 - 1.27);
    kD = 1 - dD*exp(-4.74*s^0.814) - s^2*exp(-3.88*s^0.758);
end
C_GE = C;
C_GE(3) = kL*C(3);
C_GE(1) = C(1) + kD*K*C_GE(3)^2;
end