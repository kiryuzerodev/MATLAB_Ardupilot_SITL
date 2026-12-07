function dC_R = DATCOM_Rudder(delta, params)
% Rudder: extra side force coefficient of the fin (Jodeh thesis, Appendix
% H). Add this to the VertiTail vector. C = [CD; CY; CL; Cl; Cm; Cn]
% Roll due to rudder (ROLL_CLDR) is not used for now
deltaR = delta(3);
dC_R = zeros(6,1);
dC_R(2) = params.VT_CLA*params.RUD_TAU*deltaR;
end