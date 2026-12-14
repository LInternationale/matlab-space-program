function report=validate_msp_map_performance(captureImages)
%VALIDATE_MSP_MAP_PERFORMANCE Native callbacks, async workers and draft timing.
% Callback timings include graphics submission, not display refresh latency.
if nargin<1, captureImages=true; end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
before=timerfindall('Name','MSP native flight loop');
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()closeApp(app));
after=timerfindall('Name','MSP native flight loop');
owned=after(~arrayfun(@(x)any(arrayfun(@(y)isequal(x,y),before)),after));
assert(isscalar(owned)); stop(owned);
s=app.Session; s.loadScenario('orbit'); s.action('plan-open');
s.PlannerPanel.DelayField.Value=60; s.PlannerPanel.TangentialField.Value=100;
s.action('plan-build'); waitReady(app);
physical=s.Model.exportState(); queue=s.Maneuver.exportState();
cameraTimes=zeros(1,20);
for k=1:numel(cameraTimes)
    clock=tic; s.action('left'); cameraTimes(k)=toc(clock);
end
assert(isequaln(physical,s.Model.exportState()) && isequaln(queue,s.Maneuver.exportState()));
s.focusWorld('maneuver'); waitReady(app);
handles=findall(app.SceneAxes,'-regexp','Tag','^msp-maneuver-handle');
node=findall(app.SceneAxes,'Tag','msp-maneuver-node');
craft=findall(app.SceneAxes,'Tag','msp-map-spacecraft');
nodePixel=project(app,[node.XData;node.YData;node.ZData]);
craftPixel=project(app,[craft.XData;craft.YData;craft.ZData]);
points=zeros(numel(handles),2); scores=zeros(1,numel(handles));
for k=1:numel(handles)
    points(k,:)=project(app,[handles(k).XData(end);handles(k).YData(end);handles(k).ZData(end)]);
    scores(k)=min(norm(points(k,:)-nodePixel),norm(points(k,:)-craftPixel));
end
[~,index]=max(scores); handle=handles(index); point=points(index,:); width=handle.LineWidth;
s.mouseDown(handle,point,'normal');
assert(handle.LineWidth>width,'The pointer fixture did not capture a delta-v handle.');
original=s.Maneuver.Plan; draftTimes=zeros(1,20);
for k=1:numel(draftTimes)
    clock=tic; s.mouseMove(point+[k k/2]); draftTimes(k)=toc(clock);
end
assert(isequaln(original,s.Maneuver.Plan),'Pointer samples rebuilt the numerical queue.');
assert(isequaln(physical,s.Model.exportState()),'Dragging advanced the spacecraft.');
clock=tic; s.mouseUp(point+[20 10]); commitSeconds=toc(clock); waitReady(app);
assert(norm(s.Maneuver.Plan.Components-original.Components)>1e-3,'The drag did not commit its delta-v.');
assert(isequaln(physical,s.Model.exportState()));
fprintf('CAMERA_MEDIAN_MS %.3f DRAG_MEDIAN_MS %.3f COMMIT_SECONDS %.3f\n', ...
    1000*median(cameraTimes),1000*median(draftTimes),commitSeconds);

% A held gesture also publishes its orange curve before mouse release.
committed=s.Maneuver.exportState();
path=findall(app.SceneAxes,'Tag','msp-maneuver-path'); oldCurve=path.XData;
point=project(app,[handle.XData(end);handle.YData(end);handle.ZData(end)]);
s.mouseDown(handle,point,'normal'); s.mouseMove(point+[25 15]);
clock=tic;
while isequaln(path.XData,oldCurve) && toc(clock)<15
    s.refresh(); drawnow limitrate; pause(.03);
end
assert(~isequaln(path.XData,oldCurve),'The orange draft curve did not update during a held gesture.');
assert(isequaln(committed,s.Maneuver.exportState()),'A draft forecast committed the player queue.');
if isprop(app.UIFigure,'WindowFocusLostFcn') && ~isempty(app.UIFigure.WindowFocusLostFcn)
    app.UIFigure.WindowFocusLostFcn(app.UIFigure,[]);
    s.refresh(); waitReady(app);
    assert(isequaln(committed,s.Maneuver.exportState()),'Losing focus committed a draft.');
    assert(s.PlannerPanel.TangentialField.Value==s.Maneuver.Plan.Components(1));
else
    s.mouseUp(point+[25 15]); s.refresh(); waitReady(app);
end

% Actual MissionTask worker produces a read-only map plan. No synthetic
% autopilot result or maneuver is injected into the session.
s.MissionPanel.Selector.Value='body-orbit'; s.MissionPanel.TargetSelector.Value='lith';
s.action('mission-select');
manual=s.Maneuver.exportState(); s.action('mission-auto');
s.tick(); if s.Running, s.action('pause'); end
planningState=s.Model.exportState();
clock=tic;
while isempty(s.Autopilot.Plan) && toc(clock)<60
    drawnow limitrate; pause(.03);
end
assert(s.Autopilot.Active && ~isempty(s.Autopilot.Plan),char(s.Autopilot.Status));
assert(isequaln(planningState,s.Model.exportState()),'Background planning advanced the flight.');
s.refresh(); waitReady(app);
node=findall(app.SceneAxes,'Tag','msp-maneuver-node');
path=findall(app.SceneAxes,'Tag','msp-maneuver-path');
assert(strcmp(node.Visible,'on') && numel(path.XData)>2 && any(isfinite(path.XData)));
assert(all(string({handles.Visible})=="off"),'Automatic node exposed editable handles.');
assert(isequaln(manual,s.Maneuver.exportState()),'Automatic preview changed the player queue.');
s.focusWorld('maneuver');
assert(strcmp(app.CameraDropDown.Value,'maneuver'));
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','automatic-maneuver-v11.png')); end
s.action('mission-takeover'); s.refresh(); waitReady(app);
assert(~s.Autopilot.Active && isequaln(manual,s.Maneuver.exportState()));

% Both guidance modes share a slider beside the planner button.
assert(~isprop(app,'CameraLeftButton') && isempty(findall(app.SideTabs,'Title','着陆')));
modeSwitch=s.FlightDeck.ModeSwitch;
assert(modeSwitch.Parent==app.OpenPlannerButton.Parent);
modeSwitch.Value='landing';
modeSwitch.ValueChangedFcn(modeSwitch,[]);
assert(s.LandingMode && strcmp(app.ManeuverGuideGrid.Visible,'off'));
assert(strcmp(s.FlightDeck.LandingGrid.Visible,'on'));
assert(s.FlightDeck.getMode()=="landing");
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','landing-deck-v11.png')); end
modeSwitch.Value='orbit';
modeSwitch.ValueChangedFcn(modeSwitch,[]);
assert(~s.LandingMode && strcmp(app.ManeuverGuideGrid.Visible,'on'));
assert(s.LastError=="");
report=struct('CameraCallbackSeconds',cameraTimes,'DragCallbackSeconds',draftTimes, ...
    'CameraMedianMs',1000*median(cameraTimes),'DragMedianMs',1000*median(draftTimes), ...
    'CommitSeconds',commitSeconds,'AutomaticWorkerAndPreview',true, ...
    'PlayerQueuePreserved',true,'LiveDraftCurveDuringDrag',true, ...
    'ModeToggleAndCompactLanding',true);
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==numel(before));
disp(report);
end

function waitReady(app)
clock=tic;
while toc(clock)<45
    app.Session.refresh(); drawnow limitrate;
    status=app.Session.mapForecastStatus();
    if status.Ready, return; end
    if strlength(status.LastError)>0, error('msp:ForecastFailed','%s',status.LastError); end
    pause(.03);
end
error('msp:ForecastTimeout','Map forecast timed out: %s',jsonencode(status));
end

function point=project(app,position)
ax=app.SceneAxes;
camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
    'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
pixel=msp.OrbitPicking.project(position,camera,getpixelposition(ax,true));
point=pixel'; assert(all(isfinite(point)));
end

function closeApp(app)
if isvalid(app), app.Session.shutdown(); delete(app); end
end
