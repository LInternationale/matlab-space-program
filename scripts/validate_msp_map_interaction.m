function report=validate_msp_map_interaction(captureImages)
%VALIDATE_MSP_MAP_INTERACTION Exercise the live App's real pointer handlers.
% Explicit pointer values are delivered through the same handlers as the UI;
% this verifies callbacks/graphics, not operating-system mouse event delivery.
if nargin<1, captureImages=true; end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
before=numel(timerfindall('Name','MSP native flight loop'));
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()closeApp(app));
session=app.Session; session.action('orbit'); wait_msp_map(app);
original=session.Model.exportState();
monitor=findall(app.UIFigure,'Tag','msp-flight-monitor');
toggle=findall(app.UIFigure,'Tag','msp-camera-toggle');
camera=findall(monitor,'Tag','msp-flight-monitor-axes');
assert(strcmp(monitor.Visible,'on') && isscalar(camera));
press(toggle);
assert(strcmp(monitor.Visible,'off') && strcmp(toggle.Parent.Visible,'on'));
app.ViewDropDown.Value='flight'; session.change(app.ViewDropDown);
assert(strcmp(toggle.Parent.Visible,'off'));
app.ViewDropDown.Value='orbit'; session.change(app.ViewDropDown);
assert(strcmp(toggle.Parent.Visible,'on') && strcmp(monitor.Visible,'off'));
press(toggle);
assert(strcmp(monitor.Visible,'on') && isvalid(camera));
assert(isequal(original,session.Model.exportState()));
wait_msp_map(app);
path=findall(app.SceneAxes,'Tag','msp-current-orbit');
button=findall(app.UIFigure,'Tag','msp-map-action');
craft=findall(app.SceneAxes,'Tag','msp-map-spacecraft');
% The first click in a double-click must not open a menu on the orbit
% underneath the vessel, even if native depth picking returns that line.
for hit=[craft path]
    craftPoint=project(app,[craft.XData;craft.YData;craft.ZData]);
    session.mouseDown(hit,craftPoint,'normal'); session.mouseUp(craftPoint);
    assert(strcmp(button.Visible,'off') && isempty(session.Maneuver.Plan));
    session.mouseDown(hit,craftPoint,'open'); session.mouseUp(craftPoint);
    assert(strcmp(app.CameraDropDown.Value,'craft'),'Vessel double-click did not focus the camera.');
    assert(strcmp(button.Visible,'off') && isempty(session.Maneuver.Plan));
    assert(isequal(session.Model.exportState(),original));
    session.focusWorld('planet'); session.refresh();
end
[point,epoch]=orbitPoint(app,path,70);
session.mouseDown(path,point,'normal'); session.mouseUp(point);
assert(strcmp(button.Visible,'on') && strcmp(button.Text,'添加机动节点'));
assert(isempty(session.Maneuver.Plan),'Clicking the orbit created a node before the add action.');
press(button); wait_msp_map(app);
assert(abs(session.Maneuver.Plan.Epoch-epoch)<1e-5);
node=findall(app.SceneAxes,'Tag','msp-maneuver-node');
handles=findall(app.SceneAxes,'-regexp','Tag','^msp-maneuver-handle');
assert(~isempty(handles) && all(string({handles.Visible})=="off"));
point=project(app,[node.XData;node.YData;node.ZData]);
session.mouseDown(node,point,'normal'); session.mouseUp(point);
assert(all(string({handles.Visible})=="on"),'Click did not expand six handles.');
session.mouseDown(handles(1),point,'open'); session.mouseUp(point);
assert(strcmp(button.Visible,'on') && strcmp(button.Text,'删除机动节点'));
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','map-node-menu-native.png')); end

% A nonzero maneuver keeps local intent while its absolute time changes.
session.PlannerPanel.TangentialField.Value=35;
session.PlannerPanel.NormalField.Value=10;
session.action('plan-build'); wait_msp_map(app);
components=session.Maneuver.Plan.Components;
nodePoint=project(app,[node.XData;node.YData;node.ZData]);
[target,targetEpoch]=orbitPoint(app,path,220);
session.mouseDown(node,nodePoint,'normal');
session.mouseMove(target);
dragCamera=[app.SceneAxes.CameraPosition app.SceneAxes.CameraTarget];
session.refresh();
assert(norm([app.SceneAxes.CameraPosition app.SceneAxes.CameraTarget]-dragCamera)<1e-10, ...
    'Node preview moved the captured camera during the drag.');
session.mouseUp(target); wait_msp_map(app);
assert(abs(session.Maneuver.Plan.Epoch-targetEpoch)<1e-5,'Dragging did not change node time.');
assert(isequal(session.Maneuver.Plan.Components,components));
% Even if a motion event is coalesced, release commits the final position.
nodePoint=project(app,[node.XData;node.YData;node.ZData]);
[shortTarget,shortEpoch]=orbitPoint(app,path,340);
session.mouseDown(node,nodePoint,'normal'); session.mouseUp(shortTarget); wait_msp_map(app);
assert(abs(session.Maneuver.Plan.Epoch-shortEpoch)<1e-5,'A fast drag was lost without a motion event.');
assert(isequal(session.Model.exportState(),original),'Editing the node modified the physical flight.');
assert(~session.Running,'Editing a node resumed flight.');

% A body double-click changes only the camera, never the navigation origin.
body=findBody(app,'lith');
session.mouseDown(body,[400 400],'open'); session.mouseUp([400 400]);
assert(strcmp(app.CameraDropDown.Value,'body:lith'));
assert(isequal(session.Model.exportState(),original));
session.focusWorld('planet'); session.refresh();
point=project(app,[node.XData;node.YData;node.ZData]);
session.mouseDown(node,point,'normal'); session.mouseUp(point); press(button); wait_msp_map(app);
assert(isempty(session.Maneuver.Plan),'Delete action left a planned node.');
assert(strcmp(button.Visible,'off'));
assert(session.LastError=="");
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==before);
report=struct('OrbitAddMenu',true,'NodeClickHandles',true,'NodeDeleteMenu',true, ...
    'NodeEpochDragging',true,'ShortDragRelease',true,'FrozenDragCamera',true,'PreservedDeltaVComponents',true, ...
    'BodyDoubleClickFocus',true,'CraftDoubleClickPriority',true, ...
    'CraftOrbitOverlap',true,'PhysicsUnchanged',true,'TimerCleanup',true);
disp(report);
end

function [point,epoch]=orbitPoint(app,path,wanted)
times=path.UserData.Times;
[~,index]=min(abs(times-wanted)); index=max(2,index);
epoch=times(index);
point=project(app,[path.XData(index);path.YData(index);path.ZData(index)]);
end

function point=project(app,position)
ax=app.SceneAxes;
camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
    'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
point=msp.OrbitPicking.project(position,camera,getpixelposition(ax,true))';
end

function body=findBody(app,id)
objects=findall(app.SceneAxes); body=[];
for k=1:numel(objects)
    if ~isprop(objects(k),'UserData'), continue; end
    data=objects(k).UserData;
    if isstruct(data) && isscalar(data) && isfield(data,'Kind') && ...
            string(data.Kind)=="celestial-body" && string(data.BodyId)==id
        body=objects(k); return;
    end
end
assert(~isempty(body),'Celestial body does not have picking metadata.');
end

function press(button)
button.ButtonPushedFcn(button,struct('Source',button));
end

function closeApp(app)
if isvalid(app), app.Session.shutdown(); delete(app); end
end
