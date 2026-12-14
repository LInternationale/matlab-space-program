function report=validate_msp_worlds()
%VALIDATE_MSP_WORLDS Startup packages, read-only atlas and native body focus.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
before=numel(timerfindall('Name','MSP native flight loop'));
system=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json'));
system.Name="启动文件验收";
home=find(string({system.Bodies.Id})==system.HomeBodyId,1);
system.Bodies(home).Radius=300000;
system.Bodies(home).Mu=9.81*300000^2;
file=string(tempname)+".json";
writelines(jsonencode(system),file);
fileCleanup=onCleanup(@()delete(file));
app=msp.start(file); cleanup=onCleanup(@()closeApp(app));
assert(app.Session.Model.World.Radius==300000,'Explicit startup world was ignored.');
assert(strcmp(app.WorldGrid.Visible,'off') && strcmp(app.ApplyWorldButton.Enable,'off'));
assert(isempty(findall(app.Session.WorldInfo.Grid,'-isa','matlab.ui.control.NumericEditField')));
initial=app.Session.Model.exportState();
app.RadiusField.Value=900;
app.ApplyWorldButton.ButtonPushedFcn(app.ApplyWorldButton,struct('Source',app.ApplyWorldButton));
assert(isequal(initial,app.Session.Model.exportState()),'Legacy world editing remained active.');
app.Session.action('launch');
assert(app.Session.Screen=="launchpad",'Hidden world draft blocked launch.');

atlas=app.Session.WorldInfo;
atlas.BodySelector.Value='vela'; atlas.BodySelector.ValueChangedFcn(atlas.BodySelector,[]);
assert(isempty(findall(atlas.Grid,'Type','uibutton')));
app.Session.focusWorld("body:vela");
assert(strcmp(app.ViewDropDown.Value,'orbit') && strcmp(app.CameraDropDown.Value,'body:vela'));
snapshot=app.Session.Model.snapshot();
ids=string({snapshot.Celestial.Id});
expected=(snapshot.Celestial(ids=="vela").Position-snapshot.Celestial(ids==system.HomeBodyId).Position)/app.Session.Model.World.Radius;
assert(norm(app.SceneAxes.CameraTarget(:)-expected)<1e-10);
app.CameraDropDown.Value='system'; app.CameraDropDown.ValueChangedFcn(app.CameraDropDown,[]);
assert(strcmp(app.CameraDropDown.Value,'system'));

system.Bodies(home).Radius=350000;
writelines(jsonencode(system),file);
app.Session.refresh();
assert(app.Session.Model.World.Radius==300000,'Disk edits changed an existing game.');
assert(app.Session.LastError=="");
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==before);
% A subsequent launch reads the new package; its predecessor was not changed.
app=msp.start(file); cleanup=onCleanup(@()closeApp(app));
assert(app.Session.Model.World.Radius==350000);
assert(app.Session.LastError=="");
clear cleanup fileCleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==before);

% Use the normal external package entry point and the original atlas.
app=msp.start(fullfile(root,'worlds','solar-system','world.json'));
cleanup=onCleanup(@()closeApp(app));
atlas=app.Session.WorldInfo;
assert(app.Session.Model.World.System.Id=="solar-system");
assert(isequal(sort(string(atlas.BodySelector.ItemsData)), ...
    sort(["sun","mercury","venus","earth","moon","mars","jupiter","saturn","uranus","neptune"])));
atlas.BodySelector.Value='moon'; atlas.BodySelector.ValueChangedFcn(atlas.BodySelector,[]);
assert(any(contains(string(atlas.Details.Value),"JPL Horizons")));
app.Session.focusWorld('body:moon');
assert(strcmp(app.CameraDropDown.Value,'body:moon'));
assert(app.Session.LastError=="");
clear cleanup
assert(numel(timerfindall('Name','MSP native flight loop'))==before);
report=struct('StartupWorldPassed',true,'ReadOnlyAtlasPassed',true, ...
    'SolarWorldPackagePassed',true,'BodyFocusPassed',true,'SystemFocusPassed',true,'FrozenRunningDefinitionPassed',true, ...
    'NewLaunchReloadPassed',true,'TimerCleanupPassed',true);
disp(report);
end
function closeApp(app)
if isvalid(app), app.Session.shutdown(); delete(app); end
end
