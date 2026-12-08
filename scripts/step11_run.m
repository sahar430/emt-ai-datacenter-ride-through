mdl = 'step11_sweep';
Rf = 3.8;
Tf = 0.1;
load_system(mdl);

Rf_list  = [2 3.8 6 8 10 12 15 20];   % ohms
cyc_list = [0.5 1 2 3 4 6 9];          % cycles at 60 Hz
duration_ms = 1000 * cyc_list / 60;
faultStart = 0.15;

nR = numel(Rf_list);
nT = numel(cyc_list);
trip  = false(nR, nT);
ttrip = nan(nR, nT);                   % ms after fault starts
Vret  = nan(nR, 1);                    % reference voltage for each row

for a = 1:nR
    for b = 1:nT
        faultDuration = cyc_list(b) / 60;
        faultEnd = faultStart + faultDuration;

        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('Rf', Rf_list(a));
        in = in.setVariable('Tf', faultDuration);
        in = in.setModelParameter('StopTime', num2str(faultEnd + 0.10, '%.12g'));
        out = sim(in);

        k = find(out.trip_ts.Data > 0.5, 1, 'first');
        if ~isempty(k)
            trip(a,b) = true;
            ttrip(a,b) = 1000 * (out.trip_ts.Time(k) - faultStart);
        end

        if b == nT
            t = out.vhv.Time;
            va = out.vhv.Data(:,1);
            before = t >= 0.10 & t < faultStart;
            lastCycle = t >= faultEnd - 1/60 & t < faultEnd;
            Vret(a) = 100 * max(abs(va(lastCycle))) / max(abs(va(before)));
        end

        fprintf('%2d/56   Rf=%4.1f ohm   %3.1f cycles   trip=%d\n', ...
            (a-1)*nT+b, Rf_list(a), cyc_list(b), trip(a,b));
    end
end

save('step11_results.mat', 'trip', 'ttrip', 'Vret', 'Rf_list', 'cyc_list');

tripTable = array2table(ttrip, ...
    'RowNames', compose('Rf_%g', Rf_list), ...
    'VariableNames', {'cyc_0p5','cyc_1','cyc_2','cyc_3','cyc_4','cyc_6','cyc_9'});
disp('Trip delay in ms from fault start. NaN = rode through.')
disp(tripTable)

[X,Y] = meshgrid(duration_ms, Vret);
figure('Color','w');
hold on; grid on;
hTrip = scatter(X(trip), Y(trip), 75, [0.82 0.15 0.12], 'filled');
hRide = scatter(X(~trip), Y(~trip), 75, [0.10 0.55 0.25], 'filled');
text(repmat(duration_ms(end)+3,nR,1), Vret, compose('%g Ω', Rf_list));
xlim([0 duration_ms(end)+23]);
xlabel('Commanded sag duration (ms)');
ylabel('Retained phase-A peak voltage (% of pre-fault)');
title({'Ride-through map: 4.5 MW IT load', ...
       'Voltage reference: final cycle of the 9-cycle sag at each fault resistance'});
legend([hTrip hRide], {'Trips','Rides through'}, 'Location','southeast');
exportgraphics(gcf, 'step11_ride_through.png', 'Resolution', 200);