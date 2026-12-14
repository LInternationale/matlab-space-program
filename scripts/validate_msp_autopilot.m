function [report,flight,history]=validate_msp_autopilot(strategy,targetId,options)
%VALIDATE_MSP_AUTOPILOT Fly a task using only the pilot's public commands.
% InitialFlight/Scenario identify an initial fixture, never a mid-flight
% insertion. The loop cannot grant a task result or overwrite r/v/time.
if nargin<1, strategy="orbit_return"; end
if nargin<2, targetId="home"; end
if nargin<3, options=struct(); end
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
world=msp.WorldDefinition.flightWorld(msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json')));
if isfield(options,'World'), world=options.World; end
craft=struct();
if string(strategy)=="land_body", craft=msp.LandingModule.install(); end
if isfield(options,'Craft'), craft=options.Craft; end
sim=msp.Simulation(world,craft); fixture="launch pad";
if isfield(options,'Scenario')
    sim.loadScenario(options.Scenario); fixture="scenario: "+string(options.Scenario);
end
if isfield(options,'InitialFlight')
    sim.importState(options.InitialFlight); fixture="explicit initial flight fixture";
end
if targetId=="home", targetId=msp.ReferenceFrame.homeId(sim.World); end
switch string(strategy)
    case "orbit_return", missionId="orbit-return";
    case "flyby", missionId="body-flyby";
    case "orbit_body", missionId="body-orbit";
    case "land_body", missionId="body-land";
    otherwise, error('msp:Validation','Unknown automatic mission strategy.');
end
pack=msp.MissionDefinition.load(fullfile(root,'missions','default.json'),sim.World);
if isfield(options,'MissionId')
    pack=msp.MissionDefinition.loadStartup(sim.World); missionId=options.MissionId;
end
tracker=msp.MissionTracker(pack); tracker.select(missionId,targetId,sim.snapshot());
mission=tracker.describe(sim.snapshot());
if isfield(options,'PeriapsisAltitude'), mission.TargetPeriapsisAltitude=options.PeriapsisAltitude; end
pilot=msp.MissionAutopilot(); original=sim.exportState(); pilot.start(sim.snapshot(),mission);
assert(isequal(sim.exportState(),original),'Enabling autopilot changed physical state.');
maximumTime=43200;
if isfield(options,'MaximumTime'), maximumTime=options.MaximumTime; end
throw=true; if isfield(options,'ThrowOnFailure'), throw=options.ThrowOnFailure; end
stopAt=""; if isfield(options,'StopAtPhase'), stopAt=string(options.StopAtPhase); end
template=struct('Time',0,'Phase',"",'Reference',"",'Altitude',0,'Speed',0, ...
    'Vertical',0,'Periapsis',0,'Apoapsis',0,'Fuel',zeros(2,1),'RemainingDV',NaN,'Status',"");
history=repmat(template,1,0); previous=""; recorded=-Inf; planningSeconds=0;
wall=tic; steps=0; stopped=false;
while pilot.Active && sim.State.t-original.State.t<maximumTime && steps<250000
    snapshot=sim.snapshot(); output=pilot.update(snapshot,.1);
    if output.Phase~=previous || snapshot.State.t-recorded>=30
        t=snapshot.Telemetry;
        history(end+1)=struct('Time',snapshot.State.t,'Phase',output.Phase, ...
            'Reference',string(snapshot.State.referenceBodyId),'Altitude',t.altitude, ...
            'Speed',t.speed,'Vertical',t.verticalSpeed,'Periapsis',t.periapsis, ...
            'Apoapsis',t.apoapsis,'Fuel',snapshot.State.fuel, ...
            'RemainingDV',output.RemainingDV,'Status',output.Status); %#ok<AGROW>
        if output.Phase~=previous
            fprintf('T+ %.2f | %s | %s | h %.1f km | fuel %.1f/%.1f kg\n', ...
                snapshot.State.t,output.Phase,output.Status,t.altitude/1000,snapshot.State.fuel);
        end
        previous=output.Phase; recorded=snapshot.State.t;
    end
    if stopAt~="" && output.Phase==stopAt, stopped=true; break; end
    if output.NeedsPlan
        before=sim.exportState(); clock=tic; pilot.solvePlan(snapshot); planningSeconds=planningSeconds+toc(clock);
        assert(isequal(sim.exportState(),before),'Planning changed physical flight.');
        continue;
    end
    if ~output.Active, break; end
    for action=output.Actions(:)'
        switch action
            case "launch", sim.launch();
            case "separate", sim.separateStage();
            case "ignite", sim.igniteEngine();
            case "chute", sim.deployChute();
            case "fairing", sim.jettisonFairing();
            otherwise, error('msp:Validation','Unknown autopilot hardware action.');
        end
    end
    dt=min(output.MaxStepSeconds,maximumTime-(sim.State.t-original.State.t));
    assert(isfinite(dt) && dt>0,'Active pilot returned no usable simulation step.');
    if output.Coast && dt>5
        boundary=sim.coast(dt);
        if boundary.Kind=="atmosphere"
            pilot.stop("已到达"+boundary.BodyName+"的大气边界。自动滑行结束，可继续手动飞行。");
        end
    else
        sim.step(dt,output.Controls);
    end
    steps=steps+1;
    tracker.update(sim.snapshot());
end
output=pilot.update(sim.snapshot(),0); flight=sim.exportState();
tracker.update(sim.snapshot()); missionState=tracker.describe(sim.snapshot());
report=struct('Strategy',string(strategy),'TargetId',string(targetId),'InitialFixture',fixture, ...
    'Completed',pilot.Completed,'Failed',pilot.Failed,'StoppedAtRequestedPhase',stopped, ...
    'MissionCompleted',missionState.Completed,'MissionStatus',missionState.Status, ...
    'MissionSteps',missionState.Steps,'ExecutionLog',pilot.Log, ...
    'PilotPhase',pilot.Phase,'Status',pilot.Status,'FlightPhase',sim.State.phase, ...
    'Time',sim.State.t,'Steps',steps,'Fuel',sim.State.fuel,'RCSFuel',sim.State.rcsFuel, ...
    'ContactBodyId',sim.State.contactBodyId,'ImpactSpeed',sim.State.impactSpeed, ...
    'OrbitAchieved',sim.State.orbitAchieved,'WallSeconds',toc(wall), ...
    'PlanningSeconds',planningSeconds,'PhysicalStateOnly',true,'LastOutput',output);
disp(rmfield(report,'LastOutput'));
if throw && ~stopped
    assert(pilot.Completed,'Automatic mission did not complete: %s',pilot.Status);
    assert(missionState.Completed,'Observed mission dependencies did not complete: %s',missionState.Reason);
end
end
