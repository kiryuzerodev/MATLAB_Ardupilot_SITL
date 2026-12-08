clc
close all
params = INDI_DATCOM_RascalParams();
params.P_PROP_ON = 1;
params.GE_H_GROUND = 1499;
V = 20;                 % trim airspeed (m/s)
dh = 0.8:0.1:5;       % CG height above the virtual ground (m). Ground effect only exists from 0 to about 3 m


% Get the number of eigenvalues
[x0, u0, A, B, z] = SITL_Trimmer(V, params.GE_H_GROUND + dh(1), params);
n = size(A,1);
E = zeros(n, numel(dh));
for k = 1:numel(dh)
    [x0, u0, A, B, z] = SITL_Trimmer(V, params.GE_H_GROUND + dh(k), params, z);   % z = start from the last trim
    e = eig(A);
    if k == 1
        E(:,k) = e;
    else
        % Match eigenvalues to their previous positions
        remaining = 1:n;
        for i = 1:n
            [~, idx] = min(abs(e(remaining) - E(i,k-1)));
            E(i,k) = e(remaining(idx));
            remaining(idx) = [];
        end
    end
end
% Plot each eigenvalue branch with a fixed color and marker
colors = lines(n);
markers = {'x', 'o', 's', '^', 'd', '+'};
figure
hold on
grid on
for i = 1:n
    plot(real(E(i,:)), imag(E(i,:)), ...
        'Color', colors(i,:), ...
        'Marker', markers{i}, ...
        'LineStyle', 'none', ...
        'MarkerSize', 6, ...
        'DisplayName', sprintf('Eigenvalue %d', i));
end
xlabel('Real')
ylabel('Imaginary')
title('Eigenvalue Locus with Varying Ground Height')
legend('Location', 'best')
axis equal