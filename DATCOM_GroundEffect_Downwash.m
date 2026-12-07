function k_eps = DATCOM_GroundEffect_Downwash(hw_b, ht_bt, params)
% The ground cuts down the wing downwash at the tail: eps = (1 - k_eps)*eps_free_air
% Needs both heights, so it cannot sit inside the Scaler. Goes into HoriTail
k_eps = 0;
% Wing below the virtual ground (hw_b < 0): no ground effect there
if params.GE_ON == 1 && hw_b >= 0
    sw = hw_b;
    if sw < params.GE_SIGMA_MIN
        sw = params.GE_SIGMA_MIN;
    end
    st = ht_bt;
    if st < params.GE_SIGMA_MIN
        st = params.GE_SIGMA_MIN;
    end
    hw = sw*params.b;
    ht = st*params.HT_B;
    k_eps = (params.GE_BEFF^2 + 4*(ht - hw)^2)/(params.GE_BEFF^2 + 4*(ht + hw)^2);
end
end