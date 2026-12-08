close all
runs  = {Mine, Dat};
names = ["My model", "Datcom model"];
labels = ["Pitch angle (deg)", "Altitude (m)", "Airspeed (m/s)"];
T = cell(1,2);  Y = cell(3,2);
for k = 1:2
    X = squeeze(runs{k}.SITL_Log);
    T{k}   = runs{k}.tout;
    Y{1,k} = rad2deg(asin(2*(X(7,:).*X(9,:) - X(10,:).*X(8,:))));
    Y{2,k} = -X(3,:);
    Y{3,k} = sqrt(X(4,:).^2 + X(5,:).^2 + X(6,:).^2);
end
for j = 1:3
    figure('WindowStyle', 'docked');  hold on
    for k = 1:2
        plot(T{k}, Y{j,k}, 'LineWidth', 2);
    end
    hold off;  grid on
    xlabel('Time (s)');  ylabel(labels(j));  title(labels(j));
    legend(names, 'Location', 'best');
end