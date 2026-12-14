function report=validate_msp_blueghost_app(fullFlight)
% Exercise the packaged vehicle and ordinary mission selector/autopilot.
if nargin<1, fullFlight=false; end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
app=msp.start();
cleanup=onCleanup(@()delete(app));
% A player can interact with the assembly screen before selecting a mission.
% Flush its native canvases once to exercise the application's first frame.
drawnow;
viewport=getpixelposition(app.SceneAxes,true);
assert(all(viewport(3:4)>0),'The flight viewport did not acquire a drawable size.');
session=app.Session;
assert(isfield(session.Model.Craft,'StackStages') && numel(session.Model.Craft.StackStages)==3);
panel=session.MissionPanel; app.SideTabs.SelectedTab=panel.Tab;
panel.Selector.Value='blue-ghost-1';
panel.Selector.ValueChangedFcn(panel.Selector,[]);
assert(panel.TargetSelector.Value=="moon");
assert(session.Missions.describe().Strategy=="land_body");
panel.AutoButton.ButtonPushedFcn(panel.AutoButton,[]);
assert(session.Autopilot.Active && session.Running);
clock=tic;
while ~session.Model.State.launched && toc(clock)<12
    drawnow; pause(.02);
end
assert(session.Model.State.launched && session.LastError=="");
session.action('pause');
assert(~session.Running && session.Autopilot.Active);
saved=session.checkpoint();
[restored,~,tracker]=msp.FlightCheckpoint.restore(saved);
assert(restored.World.System.Id=="solar-system" && tracker.SelectedId=="blue-ghost-1");
report=struct('World',restored.World.System.Id,'Mission',tracker.SelectedId, ...
    'Launched',restored.State.launched,'StageCount',numel(restored.Craft.StackStages));
if fullFlight
    app.WarpDropDown.Value='100'; session.action('pause');
    while session.Autopilot.Active && session.LastError=="" && toc(clock)<1800
        drawnow limitrate; pause(.05);
    end
    mission=session.Missions.describe();
    assert(session.Autopilot.Completed && mission.Completed && session.Model.State.contactBodyId=="moon", ...
        'Flight ended at %.1f s: %s %s',session.Model.State.t,session.Autopilot.Status,session.LastError);
    report.CompletedSteps=nnz(string({mission.Steps.State})=="complete");
    report.ImpactSpeed=session.Model.State.impactSpeed;
else
    session.action('mission-takeover');
    assert(~session.Autopilot.Active);
end
disp(report);
end
