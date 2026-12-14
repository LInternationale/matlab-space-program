function report=validate_msp_transfer()
%VALIDATE_MSP_TRANSFER Native transfer callbacks and a physical flyby fixture.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
beforeTimers=numel(timerfindall('Name','MSP native flight loop'));
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()closeApp(app));
app.Session.loadScenario('orbit'); app.Session.refresh();
panel=app.Session.TransferPanel;
panel.TargetSelector.Value='lith'; panel.PeriapsisField.Value=20;
original=app.Session.Model.exportState();
clock=tic; press(panel.SearchButton); searchSeconds=toc(clock);
result=app.Session.Transfer.Result;
assert(~isempty(result) && result.Success,'Default inclined LITH transfer failed.');
assert(~app.Session.Running && isequal(app.Session.Model.exportState(),original));
assert(isempty(app.Session.Maneuver.Plan),'Searching must not create a node.');
assert(strcmp(panel.DepartButton.Enable,'on') && strcmp(panel.CaptureButton.Enable,'off'));
assert(abs(result.Encounter.Closest.Altitude-20000)<100);
target=findall(app.UIFigure,'Tag','msp-encounter-target');
closest=findall(app.UIFigure,'Tag','msp-encounter-closest');
radius=app.Session.Model.World.Radius;
assert(norm(radius*[target.XData;target.YData;target.ZData]-result.Encounter.Closest.TargetPosition)<1e-6);
assert(norm(radius*[closest.XData;closest.YData;closest.ZData]-result.Encounter.Closest.Position)<1e-6);
assert(strcmp(target.HitTest,'off'),'Future-target marker must not steal map clicks.');
local=findall(app.UIFigure,'Tag','msp-encounter-local-path');
assert(strcmp(local.LineStyle,'--') && numel(local.XData)>20);
geometry=msp.EncounterGeometry.build(app.Session.Model.World,result.Encounter);
frame=msp.ReferenceFrame.describe(app.Session.Model.World,original.State.t, ...
    original.State.r,original.State.v,'lith');
assert(max(vecnorm(radius*[local.XData;local.YData;local.ZData]-frame.Center-geometry.RelativePositions))<1e-6);
press(panel.DepartButton);
assert(~isempty(app.Session.Maneuver.Plan));
assert(isequal(app.Session.Model.exportState(),original),'Applying a node changed the spacecraft.');
assert(norm(app.Session.Maneuver.Plan.DeltaVelocity-result.Plan.DeltaVelocity)<1e-6);
assert(app.Session.Transfer.Kind=="node" && app.Session.Transfer.Encounter.PlanApplied);
assert(strcmp(panel.CaptureButton.Enable,'off'),'Automatic capture estimates require the actual incoming coast.');
app.Session.Model.step(.1,struct('throttle',0,'sas','hold')); app.Session.refresh();
assert(strcmp(panel.DepartButton.Enable,'off') && strcmp(panel.CaptureButton.Enable,'off'));
overlay=findall(app.UIFigure,'Tag','msp-encounter-preview');
assert(strcmp(overlay.Visible,'off'),'Outdated geometry must disappear after flight advances.');

% Explicit near-moon fixture, propagated by the actual finite-step simulator.
% This validates capture UI; it is not presented as a launched mission.
app.Session.loadScenario('orbit');
model=app.Session.Model; flight=model.exportState();
frame=msp.ReferenceFrame.describe(model.World,0,model.State.r,model.State.v,'lith');
flight.State.r=frame.Center+[-150000;70000;30000];
flight.State.v=frame.CenterVelocity+[300;0;0];
flight.State.throttle=0; flight.State.sas="manual";
model.importState(flight); model.step(180,struct('throttle',0,'sas','manual'));
assert(model.State.referenceBodyId=="lith");
app.Session.refresh(); original=model.exportState();
press(panel.AnalyzeButton);
encounter=app.Session.Transfer.Encounter;
assert(app.Session.Transfer.Kind=="coast" && encounter.Capture.Usable);
assert(encounter.StartsInsideSOI && encounter.Closest.IsPeriapsis);
assert(strcmp(panel.CaptureButton.Enable,'on'));
assert(isequal(model.exportState(),original));
press(panel.CaptureButton);
plan=app.Session.Maneuver.Plan;
assert(abs(plan.Epoch-encounter.Closest.Time)<1e-6);
assert(norm(plan.DeltaVelocity-encounter.Capture.DeltaVelocity)<1e-6);
assert(plan.After.Eccentricity<1e-3 && plan.After.Periapsis>0);
assert(isequal(model.exportState(),original),'Capture planning must not execute the burn.');
assert(app.Session.LastError=="");
report=struct('SearchSeconds',searchSeconds,'DepartureDeltaV',result.DepartureDV, ...
    'TransferPeriapsisMeters',result.Encounter.Closest.Altitude, ...
    'CaptureDeltaV',plan.DeltaVRequired,'CaptureEccentricity',plan.After.Eccentricity, ...
    'SearchAndApplyReadOnlyPassed',true,'FutureTargetGeometryPassed',true, ...
    'StaleResultGuardPassed',true,'HypotheticalCaptureButtonGuardPassed',true,'ActualCoastCapturePassed',true, ...
    'LocalSOIArcPassed',true);
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==beforeTimers);
report.TimerCleanupPassed=true;
disp(report);
end

function press(button)
button.ButtonPushedFcn(button,struct('Source',button));
end

function closeApp(app)
if isvalid(app), app.Session.shutdown(); delete(app); end
end
