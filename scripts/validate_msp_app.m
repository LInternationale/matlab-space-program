function report=validate_msp_app()
%VALIDATE_MSP_APP Exercise the actual .mlapp callbacks and timer lifecycle.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
timersBefore=numel(timerfindall('Name','MSP native flight loop'));
app=msp.start(fullfile(root,'worlds','test-system','world.json'));
cleanup=onCleanup(@()delete(app));
assert(strcmp(app.UIFigure.Resize,'off') && isequal(app.UIFigure.Position(3:4),[1280 850]), ...
    'The flight window must open at its fixed design size.');
expectedTitles=["火箭","任务","机动","转移","日志","飞行管理","装配","天体"];
assert(isequal(string({app.SideTabs.Children.Title}),expectedTitles), ...
    'The sidebar tabs must match the flight deck navigation order.');
panel=app.Session.PlannerPanel;
assert(isequal(panel.Tab.Parent,app.SideTabs) && isequal(app.Session.TransferPanel.Tab.Parent,app.SideTabs));
for name=["StatusLabel","BurnDurationLabel","BurnModeLabel","DetailsArea","WarningLabel"]
    control=panel.(name);
    assert(isequal(findall(app.UIFigure,'Tag',control.Tag),control), ...
        'The existing panel API lost its %s control.',name);
end
values=[app.ForecastTimeValue app.ForecastBurnValue app.ForecastRemainingValue ...
    app.ForecastAlignmentValue app.ForecastApoapsisValue app.ForecastPeriapsisValue ...
    app.ForecastInclinationValue app.ForecastApoapsisBeforeValue ...
    app.ForecastPeriapsisBeforeValue app.ForecastInclinationBeforeValue];
assert(all(string({values.Text})=="—") && contains(app.ForecastPhaseLabel.Text,'暂无执行节点'));
assert(strcmp(app.ForecastFooterLabel.Text,'按 N 打开机动页'));
assert(app.SpeedValue.Text=="0.0" && ~isempty(findobj(app.SpeedValue.Parent,'Text','m/s')), ...
    'Pad speed must be relative to ground and displayed in m/s.');
press(app.LaunchButton);
assert(app.Session.Screen=="launchpad",'Preparation did not reach the launchpad.');
press(app.LaunchButton);
wall=tic;
while toc(wall)<1.5
    drawnow limitrate; pause(.05);
end
assert(app.Session.Model.State.t>0,'Timer did not advance simulation.');
assert(app.Session.LastError=="",'Timer reported an error.');
app.Session.key(struct('Key','p'),true);
assert(~app.Session.Running,'P did not pause.');
app.Session.key(struct('Key','p'),true);
assert(~app.Session.Running,'Held P toggled pause twice.');
app.Session.key(struct('Key','p'),false);
flightTime=app.Session.Model.State.t;
press(app.StageButton);
assert(app.Session.Model.State.stage==2,'Stage button did not separate booster.');
before=app.SceneAxes.CameraPosition;
app.Session.action('left');
assert(norm(before-app.SceneAxes.CameraPosition)>1,'Camera control did not rotate.');
app.Session.action('reset');
app.Session.action('hangar');
press(app.OrbitPracticeButton);
assert(strcmp(app.ViewDropDown.Value,'orbit'),'Orbit practice did not show map.');
assert(~app.Session.Running,'Practice load must start paused.');
assert(contains(app.MissionLabel.Text,'练习初态'),'Preset is not identified as practice.');
exportapp(app.UIFigure,fullfile(root,'docs','msp','orbit-map-native.png'));
press(app.OpenPlannerButton);
assert(isequal(app.SideTabs.SelectedTab,panel.Tab));
panel.DelayField.Value=60; panel.TangentialField.Value=20;
press(panel.BuildButton);
guidance=app.Session.Maneuver.describe(app.Session.Model.snapshot());
assert(guidance.HasPlan && isfinite(guidance.BurnSeconds));
assert(contains(panel.BurnDurationLabel.Text,sprintf('%.1f s',guidance.BurnSeconds)));
verifyForecastLayout(app,values);
assert(strcmp(app.ForecastTimeCaption.Text,'距节点') && ...
    strcmp(app.ForecastTimeValue.Text,sprintf('%.1f s',guidance.TimeToNode)) && ...
    contains(app.ForecastTimeValue.Tooltip,sprintf('T−%.1f s',guidance.TimeToNode)));
assert(strcmp(app.ForecastBurnValue.Text,sprintf('%.1f s',guidance.BurnSeconds)));
assert(strcmp(app.ForecastRemainingValue.Text,sprintf('%.1f m/s',guidance.RemainingDV)));
assert(strcmp(app.ForecastAlignmentValue.Text,sprintf('%.1f°',guidance.AlignmentDeg)));
assert(contains(app.ForecastDistanceUnit.Text,'km'));
assert(strcmp(app.ForecastApoapsisValue.Text,sprintf('%.1f',guidance.AfterApoapsis/1000)));
assert(strcmp(app.ForecastPeriapsisValue.Text,sprintf('%.1f',guidance.AfterPeriapsis/1000)));
assert(strcmp(app.ForecastApoapsisBeforeValue.Text,sprintf('%.1f',guidance.BeforeApoapsis/1000)));
assert(strcmp(app.ForecastPeriapsisBeforeValue.Text,sprintf('%.1f',guidance.BeforePeriapsis/1000)));
assert(strcmp(app.ForecastInclinationBeforeValue.Text,sprintf('%.2f°',guidance.BeforeInclinationDeg)));
assert(strcmp(app.ForecastInclinationValue.Text,sprintf('%.2f°',guidance.InclinationDeg)));
assert(contains(app.ForecastReferenceLabel.Text,'瞬时轨道') && ...
    contains(app.ForecastReferenceLabel.Tooltip,guidance.ReferenceName));
assert(contains(app.ForecastPhaseLabel.Text,'执行节点 1'));
app.SideTabs.SelectedTab=app.LogTab;
app.SideTabs.SelectionChangedFcn(app.SideTabs,[]);
oldCountdown=string(app.ForecastTimeValue.Text);
oldDetails=string(panel.DetailsArea.Value);
app.Session.Model.step(2,struct('throttle',0,'sas','hold'));
app.Session.refresh(false);
guidance=app.Session.Maneuver.describe(app.Session.Model.snapshot());
assert(isequal(app.SideTabs.SelectedTab,app.LogTab) && strcmp(app.ManeuverGuideGrid.Visible,'on'));
assert(oldCountdown~=string(app.ForecastTimeValue.Text) && ...
    strcmp(app.ForecastTimeValue.Text,sprintf('%.1f s',guidance.TimeToNode)) && ...
    ~isequal(string(panel.DetailsArea.Value),oldDetails) && ...
    any(contains(string(panel.DetailsArea.Value),sprintf('距节点  %.1f s',guidance.TimeToNode))), ...
    'Forecast time stopped updating while the log tab was selected.');
press(app.OpenPlannerButton);
assert(isequal(app.SideTabs.SelectedTab,panel.Tab) && app.Session.Maneuver.SelectedIndex==1);
% A retrograde burn from the practice orbit puts periapsis inside the atmosphere.
panel.TangentialField.Value=-300;
press(panel.BuildButton);
guidance=app.Session.Maneuver.describe(app.Session.Model.snapshot());
assert(guidance.Warning~="" && contains(string(app.ForecastFooterLabel.Tooltip),guidance.Warning));
visibleWarning=string(app.ForecastFooterLabel.Text);
assert(strlength(strip(visibleWarning))>0 && ~endsWith(visibleWarning,'。') && ...
    startsWith(guidance.Warning,visibleWarning), ...
    'The visible forecast footer must lead with the active warning.');
press(app.ResetButton);
assert(strcmp(app.ViewDropDown.Value,'flight'),'Reset did not return to launch view.');
app.Session.action('hangar');
app.PayloadField.Value=700;
press(app.ApplyCraftButton);
assert(app.Session.Model.Craft.PayloadMass==700,'Craft configuration failed.');
worldBefore=app.Session.Model.World;
assert(strcmp(app.WorldGrid.Visible,'off') && strcmp(app.ApplyWorldButton.Enable,'off'));
app.RadiusField.Value=300;
press(app.ApplyWorldButton);
assert(isequal(app.Session.Model.World,worldBefore),'Hidden legacy world controls changed the loaded world.');
press(app.ReturnPracticeButton);
assert(app.Session.Model.State.stage==3,'Return preset must be a capsule.');
app.Session.Model.step(50,struct('throttle',0,'sas','hold'));
app.Session.refresh();
press(app.ChuteButton);
assert(app.Session.Model.State.chute,'Parachute command failed in deployment envelope.');
exportapp(app.UIFigure,fullfile(root,'docs','msp','return-flight-native.png'));
assert(app.Session.LastError=="",'A UI operation produced a runtime error.');
report=struct('TimerAdvancedSeconds',flightTime,'CallbacksPassed',true, ...
    'PauseRepeatGuard',true,'ConfigurationPassed',true,'NativeRenderingPassed',true);
clear cleanup;
timers=timerfindall('Name','MSP native flight loop');
assert(numel(timers)==timersBefore,'Closing the app left an orphaned simulation timer.');
report.TimerCleanupPassed=true;
disp(report);
end

function verifyForecastLayout(app,values)
drawnow;
grid=app.ManeuverGuideGrid;
bounds=getpixelposition(grid,true);
labels=[values app.ForecastPhaseLabel app.ForecastReferenceLabel app.ForecastFooterLabel];
positions=zeros(numel(labels),4);
for k=1:numel(labels)
    h=labels(k);
    positions(k,:)=getpixelposition(h,true);
    while ~isequal(h,grid)
        assert(~isempty(h) && strcmp(h.Visible,'on'),'Forecast readout is outside the visible orbit deck.');
        if isprop(h,'Scrollable'), assert(strcmp(h.Scrollable,'off')); end
        h=h.Parent;
    end
end
assert(strcmp(grid.Visible,'on') && strcmp(grid.Scrollable,'off'));
assert(all(positions(:,3:4)>0,'all') && all(positions(:,1:2)>=bounds(1:2)-1,'all') && ...
    all(positions(:,1:2)+positions(:,3:4)<=bounds(1:2)+bounds(3:4)+1,'all'), ...
    'A forecast row is clipped by the orbit deck.');
for first=[1 3]
    pair=positions(first:first+1,:);
    assert(abs(pair(1,2)-pair(2,2))<=1 && pair(1,1)+pair(1,3)<=pair(2,1)+1, ...
        'The two readouts must be visible side by side.');
end
for k=5:7
    after=positions(k,:); before=positions(k+3,:);
    assert(abs(before(2)-after(2))<=1 && before(1)+before(3)<=after(1)+1, ...
        'An orbit row must show the original and predicted values side by side.');
end
rows=positions([1 3 5 6 7],:);
assert(all(rows(2:end,2)+rows(2:end,4)<=rows(1:end-1,2)+1), ...
    'Forecast rows must be visible together without overlap.');
end

function press(button)
callback=button.ButtonPushedFcn;
callback(button,struct('Source',button));
end
