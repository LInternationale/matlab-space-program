function report = validate_msp_gameplay()
%VALIDATE_MSP_GAMEPLAY Exercise preparation, command guards and debrief flow.
% Calls real .mlapp callbacks. Terminal states below are explicit UI fixtures;
% complete physical mission validation lives in validate_msp_mission instead.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
timersBefore = numel(timerfindall('Name','MSP native flight loop'));
app = msp.start(fullfile(root,'worlds','test-system','world.json'));
cleanup = onCleanup(@()closeOwnedApp(app));

assert(app.Session.Screen == "assembly",'Game must open in assembly.');
assert(~app.Session.Running,'Assembly must not advance the simulation.');
initial = app.Session.Model.exportState();
app.PayloadField.Value = initial.Craft.PayloadMass+100;
app.Session.change();
press(app.LaunchButton);
assert(app.Session.Screen == "assembly", ...
    'An unapplied configuration must not silently launch the old design.');
assert(~app.Session.Model.State.launched,'Draft edits unexpectedly ignited the engine.');
assert(app.Session.Model.Craft.PayloadMass == initial.Craft.PayloadMass, ...
    'Editing a field must not apply the configuration implicitly.');
press(app.ApplyCraftButton);
assert(app.Session.Model.Craft.PayloadMass == initial.Craft.PayloadMass+100, ...
    'Applying the craft draft did not update its payload.');

configured = app.Session.Model.exportState();
press(app.LaunchButton);
assert(app.Session.Screen == "launchpad",'First primary action must enter the launchpad.');
assert(~app.Session.Running && ~app.Session.Model.State.launched, ...
    'Entering the launchpad must not ignite the engine.');
assert(app.Session.Model.State.t == 0,'Preparation advanced simulation time.');
assert(isequal(app.Session.Model.State.fuel,configured.State.fuel), ...
    'Preparation consumed fuel.');
press(app.LaunchButton);
assert(app.Session.Screen == "flight" && app.Session.Running, ...
    'Second launch action must start the flight.');
wall = tic;
while app.Session.Model.State.phase == "pad" && toc(wall) < 5
    drawnow limitrate;
    pause(.05);
end
assert(app.Session.Model.State.phase == "flight",'The configured rocket did not leave the pad.');
press(app.PauseButton);
assert(~app.Session.Running,'Pause did not stop gameplay advancement.');

% R toggles the actual actuator, with key-repeat protection while paused.
rcsBefore=app.Session.Model.State.rcsEnabled;
rcsFuelBefore=app.Session.Model.State.rcsFuel;
app.Session.key(struct('Key','r'),true);
assert(app.Session.Model.State.rcsEnabled~=rcsBefore,'R did not toggle RCS.');
app.Session.key(struct('Key','r'),true);
assert(app.Session.Model.State.rcsEnabled~=rcsBefore,'Key repeat toggled RCS twice.');
app.Session.key(struct('Key','r'),false);
app.Session.key(struct('Key','r'),true);
app.Session.key(struct('Key','r'),false);
assert(app.Session.Model.State.rcsEnabled==rcsBefore,'Second press did not restore RCS.');
assert(app.Session.Model.State.rcsFuel==rcsFuelBefore,'Paused toggling consumed propellant.');

% Repeated launch and programmatic invocation of disabled controls must obey
% the same command guards as normal mouse/keyboard input.
app.ThrottleSlider.Value = 37;
app.Session.change();
paused = app.Session.Model.exportState();
app.Session.action('launch');
assert(~app.Session.Running,'Repeated launch unexpectedly resumed a paused flight.');
assert(app.ThrottleSlider.Value == 37,'Repeated launch overwrote the pilot throttle.');
verifyPhysicalState(app.Session.Model.exportState(),paused);
assert(strcmp(app.ApplyCraftButton.Enable,'off') && strcmp(app.ApplyWorldButton.Enable,'off'), ...
    'Configuration actions must be locked during flight.');
app.PayloadField.Value = configured.Craft.PayloadMass+200;
app.RadiusField.Value = configured.World.Radius/1000+10;
press(app.ApplyCraftButton);
press(app.ApplyWorldButton);
press(app.OrbitPracticeButton);
press(app.ReturnPracticeButton);
guarded = app.Session.Model.exportState();
verifyPhysicalState(guarded,paused);
assert(isequal(guarded.Craft,paused.Craft) && isequal(guarded.World,paused.World), ...
    'A locked configuration or training action replaced the active mission.');

% Terminal UI fixtures are intentionally injected only in this integration
% test. They make both result branches deterministic without pretending that
% the UI test itself flew a complete orbital mission.
app.Session.Model.restore(terminalFixture(paused,"crashed"));
app.Session.refresh();
verifyDebrief(app);
terminal = app.Session.Model.exportState();
press(app.StageButton);
press(app.ChuteButton);
app.Session.action('launch');
verifyPhysicalState(app.Session.Model.exportState(),terminal);
press(app.RetryButton);
assert(app.Session.Screen == "launchpad",'Retry must return to the launchpad.');
assert(app.Session.Model.State.phase == "pad" && ~app.Session.Model.State.launched, ...
    'Retry did not create a fresh unlaunched mission.');
assert(app.Session.Model.State.t == 0 && ~app.Session.Running, ...
    'Retry must start paused at T+0.');
assert(isequal(app.Session.Model.Craft,configured.Craft) && ...
    isequal(app.Session.Model.World,configured.World), ...
    'Retry must preserve the applied rocket and world configuration.');

app.Session.Model.restore(terminalFixture(app.Session.Model.exportState(),"landed"));
app.Session.refresh();
verifyDebrief(app);
assert(app.Session.Model.State.orbitAchieved,'Landing fixture lost its completed orbit flag.');
press(app.EditCraftButton);
assert(app.Session.Screen == "assembly",'Edit craft must return to assembly.');
assert(app.Session.Model.State.phase == "pad" && app.Session.Model.State.t == 0, ...
    'Returning to assembly must reset the ended flight.');
assert(strcmp(app.ApplyCraftButton.Enable,'on'), ...
    'Craft controls remained locked after returning to assembly.');

press(app.OrbitPracticeButton);
assert(app.Session.Screen == "flight" && ~app.Session.Running, ...
    'A training scenario must open as a paused flight.');
assert(app.Session.Model.State.scenario == "orbit",'Orbit practice did not load.');
assert(contains(app.MissionLabel.Text,'练习'), ...
    'Training must be visibly distinguished from the complete launch mission.');
app.Session.action('hangar');
assert(app.Session.Screen == "flight",'Hangar action must not discard an active practice flight.');
app.Session.action('reset');
app.Session.action('hangar');
assert(app.Session.Screen == "assembly",'Returning from the launchpad to assembly failed.');
press(app.ReturnPracticeButton);
assert(strcmp(app.ChuteButton.Enable,'off'), ...
    'Parachute must be unavailable above its deployment envelope.');
app.Session.Model.step(50,struct('throttle',0,'sas','hold'));
app.Session.refresh();
assert(strcmp(app.ChuteButton.Enable,'on'), ...
    'Parachute did not become available within its deployment envelope.');
press(app.ChuteButton);
assert(app.Session.Model.State.chute,'Available parachute action did not deploy.');

% Preflight is advisory: a deliberately underpowered design may still be
% ignited. Physical lift-off, rather than a mission gate, determines progress.
app.Session.action('reset');
app.Session.action('hangar');
app.PayloadField.Value = 10000;
app.Session.change();
press(app.ApplyCraftButton);
underpowered = msp.FlightDirector.describe(app.Session.Model.snapshot());
assert(underpowered.Preflight.TWR < 1, ...
    'The low-TWR trial fixture must be too heavy to leave the pad.');
press(app.LaunchButton);
assert(app.Session.Screen == "launchpad", ...
    'A low-TWR warning must not prevent entering the launchpad.');
press(app.LaunchButton);
assert(app.Session.Screen == "flight" && app.Session.Running && ...
    app.Session.Model.State.launched, ...
    'A low-TWR warning must not prevent ignition and a trial flight.');
assert(strcmp(app.PauseButton.Enable,'on'), ...
    'A burning rocket still on the pad must be pausable.');
press(app.PauseButton);
assert(~app.Session.Running,'Pause did not stop the pad-bound trial.');
fuelBefore = app.Session.Model.State.fuel(1);
app.Session.Model.step(.25,struct('throttle',1,'sas','hold'));
app.Session.refresh();
assert(app.Session.Model.State.phase == "pad" && app.Session.Screen == "flight", ...
    'An underpowered trial must remain physically on the pad, inside the flight UI.');
assert(app.Session.Model.State.fuel(1) < fuelBefore, ...
    'The allowed low-TWR trial did not actually burn fuel.');
assert(strcmp(app.PauseButton.Enable,'on'), ...
    'Pad-bound flight lost its pause/resume control after propagation.');
press(app.PauseButton);
assert(app.Session.Running,'A paused pad-bound trial could not resume.');
press(app.PauseButton);
app.Session.action('reset');
app.Session.action('hangar');
app.PayloadField.Value = configured.Craft.PayloadMass;
app.Session.change();
press(app.ApplyCraftButton);
assert(app.Session.Screen == "assembly" && ...
    isequal(app.Session.Model.Craft,configured.Craft), ...
    'Returning from a low-TWR trial did not restore the original applied design.');
assert(app.Session.LastError == "",'Gameplay produced a runtime error.');

report = struct('PreparationPassed',true,'DraftGuardPassed',true, ...
    'FlightCommandGuardsPassed',true,'DebriefBranchesPassed',true, ...
    'RetryPreservesDesignPassed',true,'TrainingFlowPassed',true, ...
    'ContextualChutePassed',true,'LowTWRTrialPassed',true,'RCSTogglePassed',true, ...
    'Scope',"Actual callbacks; crash and landing are explicit UI fixtures, not mission propagation.");
clear cleanup;
assert(numel(timerfindall('Name','MSP native flight loop')) == timersBefore, ...
    'Gameplay validation left a simulation timer behind.');
report.TimerCleanupPassed = true;
disp(report);
end

function press(button)
callback = button.ButtonPushedFcn;
callback(button,struct('Source',button));
end

function verifyPhysicalState(actual,expected)
for name = ["t","r","v","q","omega","fuel","stage","phase", ...
        "launched","chute","chuteFraction","orbitAchieved","scenario"]
    assert(isequal(actual.State.(name),expected.State.(name)), ...
        'A blocked command changed the physical field %s.',name);
end
end

function verifyDebrief(app)
assert(app.Session.Screen == "debrief",'Terminal flight did not enter debrief.');
assert(strcmp(app.DebriefPanel.Visible,'on'),'Debrief is not visible.');
assert(~app.Session.Running,'Terminal flight kept advancing.');
assert(strcmp(app.StageButton.Enable,'off') && strcmp(app.ChuteButton.Enable,'off'), ...
    'Terminal flight still exposes staging or parachute actions.');
assert(strcmp(app.ThrottleSlider.Enable,'off'),'Terminal flight still exposes throttle control.');
end

function data = terminalFixture(data,phase)
s = data.State;
s.phase = phase;
s.launched = true;
s.r = [data.World.Radius;0;0];
s.v = data.World.RotationRate*[0;data.World.Radius;0];
s.omega = zeros(3,1);
s.t = 600;
s.throttle = 0;
s.maxAltitude = data.World.TargetAltitude;
s.scenario = "pad";
if phase == "landed"
    s.stage = 3;
    s.fuel = [0;0];
    s.chute = true;
    s.chuteFraction = 1;
    s.orbitAchieved = true;
    s.impactSpeed = 5;
else
    s.stage = 2;
    s.fuel(1) = 0;
    s.chute = false;
    s.chuteFraction = 0;
    s.orbitAchieved = false;
    s.impactSpeed = 120;
end
s.message = "UI integration terminal fixture";
data.State = s;
end

function closeOwnedApp(app)
if isvalid(app)
    app.Session.shutdown();
    delete(app);
end
end
