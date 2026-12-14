function report=validate_msp_controls(captureImages) %#ok<INUSD>
%VALIDATE_MSP_CONTROLS Native callbacks for staging, throttle and maneuvers.
% Retain the legacy optional image flag; this check does not export figures.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
beforeTimers=numel(timerfindall('Name','MSP native flight loop'));
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()closeApp(app));
press(app.LaunchButton); press(app.LaunchButton);
app.Session.action('pause');
app.Session.Model.step(1,struct('throttle',1,'sas','hold'));
app.Session.refresh();
key(app,'space',true); key(app,'space',true);
assert(app.Session.Model.State.stage==2 && ~app.Session.Model.State.engineIgnited(2), ...
    'First separation must not ignite the second engine, including key repeats.');
key(app,'space',false); key(app,'space',true); key(app,'space',true);
assert(app.Session.Model.State.stage==2 && app.Session.Model.State.engineIgnited(2));
key(app,'space',false);

app.ThrottleSlider.Value=40;
key(app,'shift',true); pump(.35); key(app,'shift',false);
assert(app.ThrottleSlider.Value>42,'Holding Shift must increase commanded throttle.');
raised=app.ThrottleSlider.Value;
key(app,'control',true); pump(.35); key(app,'control',false);
assert(app.ThrottleSlider.Value<raised-2 && app.ThrottleSlider.Value>0, ...
    'Holding Control must decrease throttle gradually.');
unchanged=app.ThrottleSlider.Value;
key(app,'tab',true); pump(.1); key(app,'tab',false);
assert(app.ThrottleSlider.Value==unchanged,'Tab must not operate the throttle.');
app.Session.action('sas-ascent');
key(app,'z',true); key(app,'z',false);
assert(app.ThrottleSlider.Value==100 && strcmp(app.Session.SASMode,'hold'));
key(app,'x',true); key(app,'x',false);
assert(app.ThrottleSlider.Value==0 && strcmp(app.Session.SASMode,'hold'), ...
    'Emergency cutoff must also leave the automatic throttle program.');

app.Session.action('reset'); app.Session.action('hangar');
press(app.OrbitPracticeButton);
assert(strcmp(app.CameraDropDown.Value,'planet'));
key(app,'m',true); app.Session.refresh(); key(app,'m',true);
assert(strcmp(app.ViewDropDown.Value,'flight'),'Held M toggled the view twice.');
key(app,'m',false); key(app,'m',true); key(app,'m',false); app.Session.refresh();
assert(strcmp(app.ViewDropDown.Value,'orbit'));
wait_msp_map(app);
selectCamera(app,'maneuver');
assert(strcmp(app.CameraDropDown.Value,'planet'),'Missing node must fall back to the planet.');
focusInitial=app.Session.Model.exportState();
selectCamera(app,'craft');
assert(norm(app.SceneAxes.CameraTarget(:)-app.Session.Model.State.r/app.Session.Model.World.Radius)<1e-10);
assert(isequal(app.Session.Model.exportState(),focusInitial),'Changing focus changed flight state.');
app.Session.Model.step(.2,struct('throttle',0,'sas','hold')); app.Session.refresh();
assert(norm(app.SceneAxes.CameraTarget(:)-app.Session.Model.State.r/app.Session.Model.World.Radius)<1e-10, ...
    'Craft focus did not follow its physical motion.');
app.ViewDropDown.Value='flight'; app.Session.change();
selectCamera(app,'orbit');
app.ViewDropDown.Value='orbit'; app.Session.change();
assert(strcmp(app.CameraDropDown.Value,'craft'),'Map focus was lost across flight view.');
app.ViewDropDown.Value='flight'; app.Session.change();
assert(strcmp(app.CameraDropDown.Value,'orbit'),'Flight camera mode was overwritten by map focus.');
app.ViewDropDown.Value='orbit'; app.Session.change();
selectCamera(app,'planet');
app.Session.action('plan-open');
panel=app.Session.PlannerPanel;
panel.DelayField.Value=60; panel.TangentialField.Value=20;
panel.RadialField.Value=0; panel.NormalField.Value=10;
initial=app.Session.Model.exportState();
press(panel.BuildButton); wait_msp_map(app);
guidance=app.Session.Maneuver.describe(app.Session.Model.snapshot());
assert(~isfield(guidance,'IgnitionIn'));
assert(contains(app.ManeuverGuidanceLabel.Text,'预计燃烧'));
assert(strcmp(app.ForecastBurnValue.Text,sprintf('%.1f s',guidance.BurnSeconds)));
assert(strcmp(app.ForecastAlignmentValue.Text,sprintf('%.1f°',guidance.AlignmentDeg)));
assert(abs(guidance.TimeToNode-panel.DelayField.Value)<1e-8);
assert(isequal(app.Session.Model.exportState(),initial),'Planning changed actual flight state.');
assert(~app.Session.Running && ~isempty(app.Session.Maneuver.Plan));
node=findall(app.UIFigure,'Tag','msp-maneuver-node');
assert(~isempty(node) && all(isfinite(node.XData)),'Node was not drawn on the map.');
selectCamera(app,'maneuver');
% Queue previews re-integrate from the current snapshot. Focus must match
% the actual rendered node exactly; its stored planning point agrees within
% the numerical preview's relative tolerance, not an arbitrary micrometre.
node=findall(app.UIFigure,'Tag','msp-maneuver-node');
nodePosition=[node.XData;node.YData;node.ZData];
assert(norm(app.SceneAxes.CameraTarget(:)-nodePosition(:))<1e-10,'Camera missed the rendered node.');
cameraError=norm(nodePosition(:)*app.Session.Model.World.Radius-app.Session.Maneuver.Plan.Position);
assert(cameraError<1e-7*norm(app.Session.Maneuver.Plan.Position), ...
    'Node prediction differs from its stored plan by %.9g m.',cameraError);
press(panel.AlignButton);
assert(strcmp(app.Session.SASMode,'maneuver'));
assert(isequal(app.Session.Model.exportState(),initial),'Selecting SAS teleported the attitude.');
app.Session.action('pause'); pump(1.1); app.Session.action('pause');
assert(norm(app.Session.Model.State.q-initial.State.q)>1e-4,'Finite SAS did not turn the craft.');
assert(isequal(app.Session.Model.State.fuel,initial.State.fuel),'Node alignment fired the main engine.');
assert(norm(app.Session.Model.State.engineDeltaV-initial.State.engineDeltaV)<1e-10);
panel.NormalField.Value=15;
panel.NormalField.ValueChangedFcn(panel.NormalField,[]);
assert(~app.Session.Maneuver.describe(app.Session.Model.snapshot()).CanAlign, ...
    'Unapplied draft must not use the old node direction.');
press(panel.BuildButton); press(panel.ClearButton); wait_msp_map(app);
assert(isempty(app.Session.Maneuver.Plan));
assert(strcmp(app.CameraDropDown.Value,'planet'),'Clearing a focused node did not restore planet focus.');

app.Session.action('reset'); app.Session.action('hangar');
press(app.ReturnPracticeButton);
for k=1:200
    t=app.Session.Model.telemetry();
    if t.altitude<7000 && t.surfaceSpeed<400 && t.dynamicPressure<19000, break; end
    app.Session.Model.step(1,struct('throttle',0,'sas','manual'));
end
app.Session.refresh();
key(app,'space',true); key(app,'space',true);
assert(app.Session.Model.State.chute && ~app.Session.Model.State.chuteCut, ...
    'Held staging key must not open and cut the parachute in one press.');
key(app,'space',false); key(app,'space',true); key(app,'space',false);
assert(~app.Session.Model.State.chute && app.Session.Model.State.chuteCut);
press(app.ChuteButton);
assert(~app.Session.Model.State.chute,'Cut parachute must not be reusable.');
assert(app.Session.LastError=="");
report=struct('SeparateIgnitionPassed',true,'StagingRepeatGuardPassed',true, ...
    'ThrottleKeysPassed',true,'EmergencyCutoffPassed',true,'ReadOnlyPlanningPassed',true, ...
    'FiniteNodeAlignmentPassed',true,'DraftGuardPassed',true,'CutChutePassed',true, ...
    'MapFocusPassed',true,'IndependentCameraModesPassed',true,'NodePredictionDifferenceMeters',cameraError);
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==beforeTimers);
report.TimerCleanupPassed=true;
disp(report);
end

function press(button)
button.ButtonPushedFcn(button,struct('Source',button));
end

function key(app,name,isDown)
app.Session.key(struct('Key',name),isDown);
end

function selectCamera(app,mode)
app.CameraDropDown.Value=mode;
app.CameraDropDown.ValueChangedFcn(app.CameraDropDown,struct('Source',app.CameraDropDown));
end

function pump(seconds)
clock=tic;
while toc(clock)<seconds, drawnow limitrate; pause(.03); end
end

function closeApp(app)
if isvalid(app)
    app.Session.shutdown(); delete(app);
end
end
