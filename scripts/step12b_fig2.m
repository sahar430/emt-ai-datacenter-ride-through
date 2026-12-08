% Run beside step11_sweep.slx or from the repository's scripts folder.
scriptDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(scriptDir);
mdl = 'step11_sweep';
modelPath = fullfile(repoDir,'models',[mdl '.slx']);
if isfile(modelPath)
    load_system(modelPath);
    figureDir = fullfile(repoDir,'figures');
else
    load_system(mdl);
    figureDir = scriptDir;
end
if ~isfolder(figureDir)
    mkdir(figureDir);
end

rf = [3.8 20];
titles = ["Deep sag (49%), 6 cycles: trips", ...
          "Shallow sag (88%), 6 cycles: rides through"];
fig = figure('Color','white','Position',[100 100 1050 680]);
layout = tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
ax = gobjects(3,2);
for c = 1:2
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('Rf',rf(c));
    in = in.setVariable('Tf',6/60);
    in = in.setVariable('Cdc',0.7);
    in = in.setModelParameter('StopTime','0.40');
    out = sim(in);
    assert(any(out.trip_ts.Data(:)>0.5) == (c==1), ...
        'Trip result differs from the case title. Check the model.');
    ax(1,c) = nexttile(layout,c);
    plot(out.vdc_ts.Time*1e3,out.vdc_ts.Data,'LineWidth',1.2);
    yline(460,'--','460 V');
    ylabel('DC voltage (V)');
    title(titles(c));
    ax(2,c) = nexttile(layout,c+2);
    plot(out.ilv.Time*1e3,out.ilv.Data/1e3);
    ylabel('480 V phase currents (kA)');
    ax(3,c) = nexttile(layout,c+4);
    stairs(out.trip_ts.Time*1e3,out.trip_ts.Data,'LineWidth',1.2);
    xlabel('Time (ms)');
    ylabel('Trip');
    ylim([-0.1 1.1]);
    yticks([0 1]);
end
for row = 1:3
    limits = vertcat(ax(row,:).YLim);
    for col = 1:2
        a = ax(row,col);
        ylim(a,[min(limits(:,1)) max(limits(:,2))]);
        xlim(a,[120 350]);
        grid(a,'on');
        xline(a,150,':');
        xline(a,250,':');
    end
end
exportgraphics(fig,fullfile(figureDir,'fig2_waveforms.png'),'Resolution',300);
