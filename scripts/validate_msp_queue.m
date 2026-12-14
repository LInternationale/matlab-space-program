function report=validate_msp_queue(captureImages)
%VALIDATE_MSP_QUEUE Exercise the native multi-node App callbacks and picking.
% Explicit pointer arguments enter the same GameSession handlers as the UI;
% this checks native controls and geometry, not OS mouse-event delivery.
% The final section uses an identified near-LITH initial fixture. No section
% injects a completed burn or modifies the spacecraft while planning nodes.
if nargin<1, captureImages=true; end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
beforeTimers=timerfindall('Name','MSP native flight loop');
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()closeApp(app));
afterTimers=timerfindall('Name','MSP native flight loop');
ownedTimers=afterTimers(~arrayfun(@(item)any(arrayfun(@(prior)isequal(item,prior),beforeTimers)),afterTimers));
assert(isscalar(ownedTimers),'The App did not create exactly one flight timer.');
session=app.Session; session.loadScenario('orbit'); session.action('plan-open');
awaitMapReady(app);
original=session.Model.exportState(); initialSAS=session.SASMode; panel=session.PlannerPanel;
menu=findall(app.UIFigure,'Tag','msp-map-action');
actual=findall(app.SceneAxes,'Tag','msp-current-orbit');

% The first node is created by the actual map menu, never by calling the
% queue model directly. Clicking a trajectory only opens the menu.
[point,firstEpoch]=linePoint(app,actual,70);
click(session,actual,point);
assert(strcmp(menu.Visible,'on') && strcmp(menu.Text,'添加机动节点'));
assert(isempty(session.Maneuver.Plans),'A line click created a node before the add action.');
press(menu); awaitMapReady(app);
assert(isscalar(session.Maneuver.Plans) && session.Maneuver.ExecutionIndex==1);
assert(abs(session.Maneuver.Plan.Epoch-firstEpoch)<.05);
editComponents(panel,[35;0;10]); press(panel.BuildButton); awaitMapReady(app);
assert(norm(session.Maneuver.Plan.Components-[35;0;10])<1e-10);

% The cyan path is still the actual unburned flight, but its tail after the
% first planned burn is not a valid insertion branch of this queue.
actual=findall(app.SceneAxes,'Tag','msp-current-orbit');
[point,tailEpoch]=linePoint(app,actual,500);
assert(tailEpoch>firstEpoch+100);
click(session,actual,point);
assert(strcmp(menu.Visible,'off'),'The post-first-node actual tail offered a conflicting queue insertion.');
assert(isscalar(session.Maneuver.Plans));

% Add a second node on the orange, post-first-impulse trajectory.
route=currentRoute(session); firstSegment=route.Segments(1).Trace;
[point,secondEpoch]=tracePoint(app,firstSegment,300);
orange=findall(app.SceneAxes,'Tag','msp-maneuver-path');
click(session,orange,point);
assert(strcmp(menu.Visible,'on') && strcmp(menu.Text,'添加机动节点'));
assert(isscalar(session.Maneuver.Plans));
press(menu); awaitMapReady(app);
assert(numel(session.Maneuver.Plans)==2 && session.Maneuver.SelectedIndex==2);
assert(abs(session.Maneuver.Plan.Epoch-secondEpoch)<.05);
editComponents(panel,[0;12;4]); press(panel.BuildButton); awaitMapReady(app);

% Selection changes the editor, while HUD, SAS and impulse accounting keep
% following the first execution node. All controls remain paused/read-only.
assert(session.Maneuver.ExecutionIndex==1);
assert(contains(panel.QueueStatusLabel.Text,'编辑节点 2 · 执行节点 1'));
guidance=session.Maneuver.describe(session.Model.snapshot());
selected=session.Maneuver.describeSelected(session.Model.snapshot());
assert(strcmp(app.ManeuverRemainingLabel.Text,sprintf('余 %.1f m/s',guidance.RemainingDV)));
assert(strcmp(app.ManeuverCountdownLabel.Text,sprintf('T%+.1f s',-guidance.TimeToNode)));
assert(abs(guidance.RemainingDV-norm([35;0;10]))<1e-8);
assert(abs(selected.RemainingDV-norm([0;12;4]))<1e-8 && selected.DeliveredDV==0);
assert(contains(app.ForecastPhaseLabel.Text,'执行节点 1') && ...
    strcmp(app.ForecastTimeCaption.Text,'距节点') && ...
    contains(app.ForecastTimeValue.Tooltip,sprintf('T−%.1f s',guidance.TimeToNode)) && ...
    ~startsWith(string(app.ForecastTimeValue.Text),"T") && ...
    strcmp(app.ForecastBurnValue.Text,sprintf('%.1f s',guidance.BurnSeconds)) && ...
    strcmp(app.ForecastRemainingValue.Text,sprintf('%.1f m/s',guidance.RemainingDV)));
assert(contains(panel.BurnDurationLabel.Text,sprintf('%.1f s',guidance.BurnSeconds)) && ...
    any(contains(string(panel.DetailsArea.Value),sprintf('剩余 Δv  %.1f m/s',guidance.RemainingDV))), ...
    'The orbit instruments must forecast the execution node while node two is selected.');
assert(strcmp(panel.NextButton.Enable,'off'),'An unfinished first burn allowed execution handoff.');
assert(strcmp(panel.AlignButton.Enable,'on'),'Editing a future node disabled alignment to the active node.');
assert(strcmp(session.SASMode,initialSAS) && ~session.Running);

% Editing an earlier impulse rebuilds the later node's source state without
% changing its scheduled time or its local maneuver components.
later=session.Maneuver.Plans{2};
selectNode(panel,1); editComponents(panel,[60;0;20]); press(panel.BuildButton); awaitMapReady(app);
rebuilt=session.Maneuver.Plans{2};
assert(abs(rebuilt.Epoch-later.Epoch)<1e-8 && isequal(rebuilt.Components,later.Components));
assert(norm(rebuilt.Position-later.Position)>100,'The downstream node kept its old trajectory position.');
assert(norm(rebuilt.PreVelocity-later.PreVelocity)>1,'The downstream node kept its old pre-burn velocity.');

% Retiming node two must follow the incoming post-node-one path, not the
% spacecraft's unchanged cyan coast. A frozen camera survives the drag.
selectNode(panel,2); awaitMapReady(app);
route=currentRoute(session); incoming=route.Segments(1).Trace;
[target,targetEpoch,targetPhysical]=tracePoint(app,incoming,220);
node=findall(app.SceneAxes,'Tag','msp-maneuver-node');
nodePoint=project(app,[node.XData;node.YData;node.ZData]);
assert(norm(target-nodePoint)>5,'The retiming fixture is too short to start a drag.');
components=session.Maneuver.Plan.Components;
session.mouseDown(node,nodePoint,'normal'); session.mouseMove(target);
camera=[app.SceneAxes.CameraPosition app.SceneAxes.CameraTarget app.SceneAxes.CameraUpVector];
session.refresh();
assert(norm([app.SceneAxes.CameraPosition app.SceneAxes.CameraTarget app.SceneAxes.CameraUpVector]-camera)<1e-10);
session.mouseUp(target); awaitMapReady(app);
retimed=session.Maneuver.Plan;
assert(abs(retimed.Epoch-targetEpoch)<.05,'Node two did not follow its preceding planned trajectory.');
assert(norm(retimed.Position-targetPhysical)<30,'Retimed node two was placed on the wrong physical branch.');
assert(isequal(retimed.Components,components));
assert(session.Maneuver.SelectedIndex==2 && session.Maneuver.ExecutionIndex==1);
assert(isequal(session.Model.exportState(),original),'Queue planning changed the physical spacecraft.');

% Delete selected and clear-all are separate controls. Keep the first node
% and its burn unchanged when deleting only node two.
first=session.Maneuver.Plans{1}; press(panel.DeleteButton); awaitMapReady(app);
assert(isscalar(session.Maneuver.Plans));
assert(abs(session.Maneuver.Plans{1}.Epoch-first.Epoch)<1e-8);
assert(norm(session.Maneuver.Plans{1}.DeltaVelocity-first.DeltaVelocity)<1e-8);
press(panel.ClearButton); awaitMapReady(app);
assert(isempty(session.Maneuver.Plans) && session.Maneuver.SelectedIndex==0);
assert(strcmp(app.ManeuverCountdownLabel.Text,'无机动节点'));
assert(contains(app.ForecastPhaseLabel.Text,'暂无执行节点') && ...
    strcmp(app.ForecastTimeValue.Text,'—') && strcmp(app.ForecastBurnValue.Text,'—'));
assert(isequal(session.Model.exportState(),original));

% A local dashed encounter arc is drawn beside the target's CURRENT centre.
% Picking it must recover the real future epoch/position for the queue.
session.loadScenario('orbit'); session.action('plan-open');
fixture=session.Model.exportState();
frame=msp.ReferenceFrame.describe(fixture.World,0,fixture.State.r,fixture.State.v,'lith');
fixture.State.r=frame.Center+[-150000;70000;30000];
fixture.State.v=frame.CenterVelocity+[300;0;0];
fixture.State.throttle=0; fixture.State.sas="manual";
session.Model.importState(fixture);
session.focusWorld('body:lith');
session.scroll(struct('VerticalScrollCount',10)); awaitMapReady(app);
nearMoon=session.Model.exportState();
local=waitForLocal(app,'msp-live-actual-lith-local-path');
[point,localEpoch,physical,displayed]=localPoint(app,local,300);
assert(norm(physical-displayed)>10000,'The local-arc fixture does not distinguish visual and physical coordinates.');
% Dashed gaps/near-line clicks can deliver the axes as the native hit
% object. The screen-space fallback must still recover this local branch.
click(session,app.SceneAxes,point);
assert(strcmp(menu.Visible,'on') && strcmp(menu.Text,'添加机动节点'));
press(menu); awaitMapReady(app);
assert(isscalar(session.Maneuver.Plans) && abs(session.Maneuver.Plan.Epoch-localEpoch)<.05);
assert(norm(session.Maneuver.Plan.Position-physical)<30,'Local arc insertion used displayed target-relative coordinates.');
editComponents(panel,[0;5;0]); press(panel.BuildButton); awaitMapReady(app);
localOrange=waitForLocal(app,'msp-live-maneuver-r1-lith-local-path');
[point,localSecondEpoch,physical]=localPoint(app,localOrange,localEpoch+100);
assert(localSecondEpoch>localEpoch+1);
background=findall(app.UIFigure,'Tag','msp-scene-background');
assert(isscalar(background),'The scene background is not unique.');
click(session,background,point);
assert(strcmp(menu.Visible,'on') && strcmp(menu.Text,'添加机动节点'));
press(menu); awaitMapReady(app);
assert(numel(session.Maneuver.Plans)==2 && abs(session.Maneuver.Plan.Epoch-localSecondEpoch)<.05);
assert(norm(session.Maneuver.Plan.Position-physical)<30,'Local planned arc insertion lost the preceding maneuver.');
assert(session.Maneuver.ExecutionIndex==1 && session.Maneuver.SelectedIndex==2);
assert(isequal(session.Model.exportState(),nearMoon));
assert(~session.Running && session.LastError=="");
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','queue-native.png')); end

report=struct('FirstNodeViaMapMenu',true,'SecondNodeViaPlannedPath',true, ...
    'UnburnedTailInsertionBlocked',true,'EditingAndExecutionIndependent',true, ...
    'EarlierEditRebuildsLaterNode',true,'SecondNodeRetimingOnIncomingPath',true, ...
    'FrozenDragCamera',true,'DeleteSelectedOnly',true,'ClearWholeQueue',true, ...
    'ActualLocalEncounterInsertion',true,'PlannedLocalEncounterInsertion',true, ...
    'DashedArcBackgroundPicking',true, ...
    'LocalCoordinatesMappedToPhysicalRoute',true,'PhysicsUnchangedWhilePlanning',true, ...
    'FirstEpoch',firstEpoch,'SecondEpochBeforeDrag',secondEpoch, ...
    'SecondEpochAfterDrag',retimed.Epoch,'LocalNodeEpochs',[localEpoch localSecondEpoch]);
clear cleanup;
assert(~isvalid(ownedTimers),'The validation App left its flight timer running.');
report.TimerCleanup=true;
disp(report);
end

function route=currentRoute(session)
snapshot=session.Model.snapshot();
route=msp.ManeuverRoute.build(snapshot,session.Maneuver.snapshotPlans(snapshot));
assert(~route.Blocked && ~isempty(route.Segments),'The validation fixture has no planned route.');
end

function [point,epoch]=linePoint(app,line,wanted)
data=line.UserData;
assert(isstruct(data) && isfield(data,'Times'));
index=closestIndex(data.Times,wanted,app.Session.Model.State.t+.1,Inf);
epoch=data.Times(index);
point=project(app,[line.XData(index);line.YData(index);line.ZData(index)]);
end

function [point,epoch,physical]=tracePoint(app,trace,wanted)
minimum=trace.Times(1)+.1; maximum=trace.Times(end)-.1;
index=closestIndex(trace.Times,wanted,minimum,maximum);
epoch=trace.Times(index); physical=trace.Positions(:,index);
point=project(app,physical/app.Session.Model.World.Radius);
end

function [point,epoch,physical,displayed]=localPoint(app,line,wanted)
data=line.UserData;
assert(isstruct(data) && data.Kind=="encounter-route" && isfield(data,'PhysicalPositions'));
index=closestIndex(data.Times,wanted,max(data.MinEpoch,app.Session.Model.State.t)+.1,data.MaxEpoch-.1);
epoch=data.Times(index); physical=data.PhysicalPositions(:,index);
displayed=app.Session.Model.World.Radius*[line.XData(index);line.YData(index);line.ZData(index)];
point=project(app,displayed/app.Session.Model.World.Radius);
end

function index=closestIndex(times,wanted,minimum,maximum)
eligible=find(isfinite(times) & times>minimum & times<maximum);
assert(~isempty(eligible),'No interior future point is available on the selected route.');
[~,nearest]=min(abs(times(eligible)-wanted)); index=eligible(nearest);
end

function line=waitForLocal(app,tag)
awaitMapReady(app);
line=findall(app.SceneAxes,'Tag',tag);
assert(isscalar(line) && strcmp(line.Visible,'on') && strcmp(line.HitTest,'on'), ...
    'A current, pickable local encounter arc was not produced.');
data=line.UserData;
assert(isstruct(data) && isfield(data,'Times') && numel(data.Times)>2 && data.MaxEpoch>data.MinEpoch, ...
    'The local encounter arc has no current insertion range.');
end

function awaitMapReady(app)
% Forecast completion is asynchronous; do not click stale retained geometry.
% Refresh both submits pending work and publishes a completed map to graphics.
clock=tic; status=[];
while toc(clock)<30
    app.Session.refresh(); drawnow limitrate;
    status=app.Session.mapForecastStatus();
    if status.Ready
        app.Session.refresh(); drawnow limitrate;
        status=app.Session.mapForecastStatus();
        if status.Ready, return; end
    end
    pause(.03);
end
error('msp:ValidationMapForecastTimeout', ...
    'The map forecast did not become ready within 30 s: %s',jsonencode(status));
end

function editComponents(panel,components)
fields=[panel.TangentialField panel.RadialField panel.NormalField];
for k=1:numel(fields)
    fields(k).Value=components(k);
    fields(k).ValueChangedFcn(fields(k),struct('Source',fields(k)));
end
end

function selectNode(panel,index)
panel.QueueList.Value=index;
panel.QueueList.ValueChangedFcn(panel.QueueList,struct('Source',panel.QueueList));
end

function click(session,object,point)
session.mouseDown(object,point,'normal'); session.mouseUp(point);
end

function point=project(app,position)
ax=app.SceneAxes;
camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
    'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
viewport=getpixelposition(ax,true);
[pixel,depth]=msp.OrbitPicking.project(position,camera,viewport); point=pixel';
assert(all(isfinite(point)) && depth>0,'The selected map point is not projectable.');
assert(all(point>=viewport(1:2)) && all(point<=viewport(1:2)+viewport(3:4)), ...
    'The pointer fixture lies outside the visible map viewport.');
end

function press(button)
button.ButtonPushedFcn(button,struct('Source',button));
end

function closeApp(app)
if isvalid(app), app.Session.shutdown(); delete(app); end
end
