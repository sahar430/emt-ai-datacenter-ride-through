mdl = 'step11_sweep';

Rf = 3.8;
Tf = 0.1;
Cdc = 0.7;
load_system(mdl);

Rf_list  = [2 3.8 6 8 10 12 15 20];
cyc_list = [0.5 1 2 3 4 6 9];
Cdc_list = [0.7 1.4];

f = 60;
faultStart = 0.15;
nR = numel(Rf_list);
nT = numel(cyc_list);
nC = numel(Cdc_list);

trip  = false(nR, nT, nC);
ttrip = nan(nR, nT, nC);
Vret  = nan(nR, 1);
runNumber = 0;

for c = 1:nC
    for a = 1:nR
        for b = 1:nT
            duration = cyc_list(b) / f;
            stopTime = faultStart + duration + 0.10;

            in = Simulink.SimulationInput(mdl);
            in = in.setVariable('Rf', Rf_list(a));
            in = in.setVariable('Tf', duration);
            in = in.setVariable('Cdc', Cdc_list(c));
            in = in.setModelParameter('StopTime', num2str(stopTime, '%.12g'));
            out = sim(in);

            k = find(out.trip_ts.Data > 0.5, 1, 'first');
            if ~isempty(k)
                trip(a,b,c) = true;
                ttrip(a,b,c) = 1000 * (out.trip_ts.Time(k) - faultStart);
            end

            % Shared voltage reference: baseline C, longest fault.
            if c == 1 && b == nT
                t = out.vhv.Time;
                V = out.vhv.Data;
                before = t >= faultStart - 1/f & t < faultStart;
                during = t >= faultStart & t < faultStart + 1/f;

                rmsBefore = sqrt(mean(V(before,:).^2, 1));
                rmsDuring = sqrt(mean(V(during,:).^2, 1));
                Vret(a) = 100 * mean(rmsDuring) / mean(rmsBefore);
            end

            runNumber = runNumber + 1;
            fprintf('%3d/%d   C=%.1f F   Rf=%4.1f ohm   %3.1f cycles   trip=%d\n', ...
                runNumber, nR*nT*nC, Cdc_list(c), Rf_list(a), ...
                cyc_list(b), trip(a,b,c));
        end
    end
end

save('step12a_results.mat', 'trip', 'ttrip', 'Vret', ...
    'Rf_list', 'cyc_list', 'Cdc_list');

% Print both trip-delay tables. NaN means the load rode through.
colNames = {'cyc_0p5','cyc_1','cyc_2','cyc_3','cyc_4','cyc_6','cyc_9'};
rowNames = compose('Rf_%g', Rf_list);

for c = 1:nC
    fprintf('\nCdc = %.1f F | Trip delay from fault start (ms)\n', Cdc_list(c));
    disp(array2table(ttrip(:,:,c), 'RowNames', rowNames, ...
        'VariableNames', colNames));
end

% Same axes and voltage reference in both panels.
[X,Y] = meshgrid(1000 * cyc_list / f, Vret);
fig = figure('Color','w','Position',[100 100 1100 460]);
tiledlayout(1,2,'TileSpacing','compact');

for c = 1:nC
    nexttile;
    hold on;
    grid on;
    tr = trip(:,:,c);

    hTrip = scatter(X(tr), Y(tr), 64, [0.82 0.15 0.12], 'o', 'filled');
    hRide = scatter(X(~tr), Y(~tr), 64, [0.10 0.55 0.25], 's', 'filled');

    xlim([0 160]);
    ylim([floor(min(Vret)/5)*5-2, ceil(max(Vret)/5)*5+2]);
    xlabel('Commanded sag duration (ms)');
    ylabel('Reference retained voltage (% of pre-fault RMS)');
    title(sprintf('C_{dc} = %.1f F', Cdc_list(c)));
    legend([hTrip hRide], {'Trips','Rides through'}, 'Location','southeast');
end

sgtitle({'Ride-through of the 4.5 MW IT load', ...
    'Shared voltage reference: first sag cycle, 0.7 F, 9-cycle test'});
exportgraphics(fig, 'step12a_ride_through.png', 'Resolution', 200);