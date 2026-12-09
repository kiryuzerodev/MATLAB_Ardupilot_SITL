function dC_E = DATCOM_Elevator(delta, params)
% Elevator: extra tail lift coefficient. Add this to the HoriTail vector
% BEFORE the tail GroundEffect_Scaler. The scaler then squares the total
% tail CL for the induced drag, so the deltaE^2 drag is in the plant fully
% nonlinear. C = [CD; CY; CL; Cl; Cm; Cn]
deltaE = delta(2);
dC_E = zeros(6,1);
dC_E(3) = params.HT_CLA*params.ELEV_TAU*deltaE;
end