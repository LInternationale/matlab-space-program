function report=validate_msp_landing_app(captureImages)
%VALIDATE_MSP_LANDING_APP Real App Designer task/landing controls and worker.
if nargin<1, captureImages=true; end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
quick=fullfile(root,'saves','msp-quicksave.mat'); backup="";
if isfile(quick), backup=string(tempname)+".mat"; copyfile(quick,backup); end
saveCleanup=onCleanup(@()restoreQuick(quick,backup));
before=numel(timerfindall('Name','MSP native flight loop'));
app=msp.start(fullfile(root,'worlds','test-system','world.json')); cleanup=onCleanup(@()delete(app));
s=app.Session;
assert(isempty(s.Missions.describe().SelectedId) || s.Missions.describe().SelectedId=="");
assert(strcmp(app.ProgressGrid.Visible,'off') && app.RootGrid.RowHeight{2}==0);
assert(strcmp(app.SASGroundButton.Visible,'off'));
assert(isempty(findall(app.SideTabs,'Title','着陆')),'The obsolete landing tab is still present.');
s.FlightDeck.setMode(true); s.action('deck-mode');
press(app.SASGroundButton);
assert(s.LandingMode && string(s.SASMode)=="surface-retrograde");
s.FlightDeck.setMode(false); s.action('deck-mode');
assert(~s.LandingMode && string(s.SASMode)=="hold" && strcmp(app.SASGroundButton.Visible,'off'));
s.action('install-lander');
assert(isfield(s.Model.Craft,'Lander') && s.LandingMode);
assert(~isempty(findall(app.SceneAxes,'Tag','msp-lander-body')));
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','lander-fairing-native.png')); end
s.MissionPanel.Selector.Value='body-land'; s.MissionPanel.TargetSelector.Value='lith';
s.action('mission-select');
assert(s.Missions.describe().TargetId=="lith");
s.action('mission-auto');
assert(s.Autopilot.Active,char(s.Autopilot.Status));
s.action('pause');
assert(~s.Running && s.Autopilot.Active && strcmp(app.PauseButton.Enable,'on'), ...
    'Automatic flight must pause even before its first launch command.');
pausedFlight=s.Model.exportState(); s.tick();
assert(isequaln(s.Model.exportState(),pausedFlight));
s.action('pause'); assert(s.Running && s.Autopilot.Active);
clock=tic;
while toc(clock)<5 && ~(s.Model.State.t>0 && s.Model.State.launched)
    drawnow limitrate; pause(.03);
end
assert(s.Model.State.t>0 && s.Model.State.launched && s.LastError=="", ...
    'Automatic launch: t=%g launched=%d error=%s',s.Model.State.t,s.Model.State.launched,s.LastError);
s.refresh();
assert(~isempty(s.Autopilot.Log) && contains(string(s.MissionPanel.LogTitle.Text),'执行日志'));
assert(any(contains(string(s.MissionPanel.ExecutionLog.Value),'自动执行接管')));
assert(numel(s.Missions.describe().Steps)>=6 && contains(string(s.MissionPanel.StepDetail.Text),'当前阶段'));
s.MissionPanel.Selector.Value='orbit-return'; s.action('mission-select');
assert(s.Autopilot.Active && s.Missions.SelectedId=="body-land",'Mission changed while automatic flight was active.');
app.ViewDropDown.Value='orbit';
changed=app.ViewDropDown.ValueChangedFcn; changed(app.ViewDropDown,struct('Source',app.ViewDropDown));
assert(s.Autopilot.Active,'Changing the view cancelled automatic flight.');
app.ThrottleSlider.Value=37;
changed=app.ThrottleSlider.ValueChangedFcn; changed(app.ThrottleSlider,struct('Source',app.ThrottleSlider,'Value',37));
assert(~s.Autopilot.Active && app.ThrottleSlider.Value==37, ...
    'Throttle takeover active=%d slider=%g status=%s',s.Autopilot.Active,app.ThrottleSlider.Value,s.Autopilot.Status);
assert(any(contains(string({s.Autopilot.Log.Message}),'手动接管')));
s.action('mission-auto');
s.key(struct('Key','x'),true); s.key(struct('Key','x'),false);
assert(~s.Autopilot.Active && app.ThrottleSlider.Value==0);
s.action('pause');
mass=s.Model.telemetry().mass; position=s.Model.State.r;
s.key(struct('Key','j'),true); s.key(struct('Key','j'),false);
assert(s.Model.State.fairingJettisoned && abs(mass-s.Model.telemetry().mass-s.Model.Craft.Fairing.Mass)<1e-9);
assert(isequal(s.Model.State.r,position),'Jettison moved the spacecraft.');

% Preserve queue bookkeeping and mission progress through the public restore
% path; the checkpoint round-trip suite checks detailed numerical credit.
s.loadScenario('orbit'); s.refresh();
s.Maneuver.build(s.Model.snapshot(),60,[20;0;0]);
s.Maneuver.append(s.Model.snapshot(),200,[5;2;1]);
s.FlightDeck.setMode(true); s.action('deck-mode'); s.action('sas-surface-retrograde');
saved=s.checkpoint();
s.key(struct('Key','f5'),true); s.key(struct('Key','f5'),false);
assert(isfile(quick));
s.Model.step(.2,struct('sas','hold','throttle',0));
s.key(struct('Key','f9'),true); s.key(struct('Key','f9'),false);
assert(isequaln(s.Model.exportState(),saved.Flight));
assert(isequaln(s.Maneuver.exportState(),saved.Maneuvers));
assert(isequaln(s.Missions.exportState(),saved.Missions));
assert(~s.Running && s.LandingMode && string(s.SASMode)=="surface-retrograde");
assert(isempty(s.Autopilot.Log),'Restoring a flight must clear the previous execution journal.');
broken=saved; broken.UI.View=["flight","orbit"]; rejected=false;
try
    s.restoreCheckpoint(broken);
catch ex
    rejected=strcmp(ex.identifier,'msp:Checkpoint');
end
assert(rejected && isequaln(s.Model.exportState(),saved.Flight),'Invalid UI data partially restored the flight.');
target=s.Maneuver.ExecutionPlan.Epoch-10;
s.action('warp-node'); clock=tic;
while s.Running && toc(clock)<15, drawnow limitrate; pause(.03); end
assert(~s.Running && strcmp(app.WarpDropDown.Value,'1') && abs(s.Model.State.t-target)<1e-6, ...
    'Event stop: running=%d warp=%s t=%.3f target=%.3f message=%s', ...
    s.Running,string(app.WarpDropDown.Value),s.Model.State.t,target,string(app.StatusLabel.Text));
s.restoreCheckpoint(saved);

% Exercise the generated App Designer background task, with the real physical
% simulation paused while an orbital departure is calculated.
s.MissionPanel.Selector.Value='body-orbit'; s.MissionPanel.TargetSelector.Value='lith';
s.action('mission-select'); s.action('mission-auto');
s.tick(); s.action('pause');
physical=s.Model.exportState(); clock=tic;
while ~isempty(s.Autopilot.Request) && s.Autopilot.Active && toc(clock)<45
    drawnow limitrate; pause(.05);
end
assert(isempty(s.Autopilot.Request),'Background planning did not finish.');
assert(s.Autopilot.Active && s.Autopilot.Phase=="burn",char(s.Autopilot.Status));
s.refresh();
assert(any(contains(string(s.MissionPanel.ExecutionLog.Value),'节点就绪')));
assert(isequaln(s.Model.exportState(),physical),'Background planning advanced the flight.');
assert(s.LastError=="");
s.action('mission-takeover');
assert(~s.Autopilot.Active);
report=struct('OptionalMissionUI',true,'SurfaceRetrogradeToggle',true,'LanderPreset',true, ...
    'AutomaticTakeover',true,'ViewPreservesAutopilot',true,'FairingCommand',true, ...
    'QuickSaveRestoreKeys',true,'CheckpointRestore',true,'InvalidUIRestoreAtomic',true, ...
    'EventWarp',true,'NativeBackgroundPlanning',true,'DetailedMissionSteps',true, ...
    'NativeExecutionLog',true,'TakeoverRetainsLog',true,'RestoreClearsLog',true, ...
    'AutomaticPrelaunchPause',true);
if captureImages, exportapp(app.UIFigure,fullfile(root,'docs','msp','landing-missions-native.png')); end
s.action('mission-auto'); s.tick();
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop'))==before,'App close leaked a timer.');
report.TimerCleanup=true; disp(report);
end

function press(button)
callback=button.ButtonPushedFcn; callback(button,struct('Source',button));
end

function restoreQuick(file,backup)
if strlength(backup)>0
    copyfile(backup,file); delete(backup);
elseif isfile(file)
    delete(file);
end
end
