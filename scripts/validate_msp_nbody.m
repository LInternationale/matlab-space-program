function [report,initialFlight,trajectory]=validate_msp_nbody()
%VALIDATE_MSP_NBODY Measure cached gravity and a real unpowered moon flyby.
% The spacecraft is explicitly placed near LITH once at the start. This is
% not a launch-to-moon transfer. There is no state injection after that setup.
% Wall times below measure these workloads; they are not rendering FPS.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
system=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json'));
world=msp.WorldDefinition.flightWorld(system);
assert(msp.GravityModel.isNBody(world),'This validation needs the default N-body world.');
ids=string({system.Bodies.Id}); home=find(ids==system.HomeBodyId,1);
moon=find(ids=="lith",1);
assert(~isempty(moon),'The default LITH moon is required by this fixture.');

% Explicitly clear prior ephemeris caches to measure a cold six-hour table.
precomputeSeconds=21600;
msp.NBodyEphemeris.clearCache(); wall=tic;
precompute=msp.NBodyEphemeris.precompute(system,precomputeSeconds);
precomputeWall=toc(wall);
queryCount=1000; queryTimes=linspace(0,precomputeSeconds,queryCount);
queryPosition=[world.Radius+65000;0;0]; lastAcceleration=zeros(3,1);
wall=tic;
for k=1:queryCount
    lastAcceleration=msp.GravityModel.acceleration(world,queryTimes(k),queryPosition);
end
queryWall=toc(wall);
assert(all(isfinite(lastAcceleration)),'A cached gravity query returned invalid acceleration.');

sim=msp.Simulation(world); sim.loadScenario('orbit');
initialFlight=sim.exportState();
[positions,velocities]=msp.NBodyEphemeris.stateAt(system,0);
moonPosition=positions(:,moon)-positions(:,home);
moonVelocity=velocities(:,moon)-velocities(:,home);
initialFlight.State.r=moonPosition+[-150000;70000;30000];
initialFlight.State.v=moonVelocity+[300;0;0];
initialFlight.State.t=0;
initialFlight.State.sas="manual";
initialFlight.State.throttle=0;
initialFlight.State.omega=zeros(3,1);
initialFlight.State.engineDeltaV=zeros(3,1);
initialFlight.State.orbitAchieved=false;
initialFlight.State.maxAltitude=max(0,norm(initialFlight.State.r)-world.Radius);
initialFlight.State.message="砾月飞越验证初态：无推力滑行。";
sim.importState(initialFlight);
initialFlight=sim.exportState();

requestedDuration=600;
wall=tic;
forecast=msp.TrajectoryPredictor.propagate(world,0,sim.State.r,sim.State.v,requestedDuration, ...
    struct('Boundary',"atmosphere"));
predictionWall=toc(wall);
duration=requestedDuration;
if forecast.Event.Kind~="none"
    % Keep the numerical comparison in vacuum. At a surface the actual game
    % changes velocity for landing/crash, while a coast predictor does not.
    duration=max(0,forecast.EndTime-min(.1,.01*forecast.EndTime));
end
assert(duration>0,'The flyby fixture begins inside an atmosphere or body.');
planned=forecast;
if duration<requestedDuration
    planned=msp.TrajectoryPredictor.propagate(world,0,sim.State.r,sim.State.v,duration, ...
        struct('Boundary',"atmosphere"));
end

sampleTimes=unique([0:10:duration duration]);
actualPositions=zeros(3,numel(sampleTimes)); actualVelocities=actualPositions;
moonPositions=actualPositions; altitudes=zeros(1,numel(sampleTimes));
actualPositions(:,1)=sim.State.r; actualVelocities(:,1)=sim.State.v;
moonPositions(:,1)=moonPosition;
altitudes(1)=norm(sim.State.r-moonPosition)-system.Bodies(moon).Radius;
referenceIds=strings(1,numel(sampleTimes)); referenceIds(1)=sim.State.referenceBodyId;
encounterFlight=[];
controls=struct('throttle',0,'sas','manual'); wall=tic;
for k=2:numel(sampleTimes)
    sim.step(sampleTimes(k)-sim.State.t,controls);
    assert(sim.State.phase=="flight",'The actual flyby unexpectedly reached a terminal contact.');
    actualPositions(:,k)=sim.State.r; actualVelocities(:,k)=sim.State.v;
    bodies=msp.NBodyEphemeris.stateAt(system,sim.State.t);
    moonPositions(:,k)=bodies(:,moon)-bodies(:,home);
    altitudes(k)=norm(sim.State.r-moonPositions(:,k))-system.Bodies(moon).Radius;
    referenceIds(k)=sim.State.referenceBodyId;
    if referenceIds(k)==system.Bodies(moon).Id && isempty(encounterFlight)
        encounterFlight=sim.exportState();
        local=sim.snapshot();
        assert(abs(local.Telemetry.altitude-altitudes(k))<1e-6);
        assert(norm(local.Reference.Position-(sim.State.r-moonPositions(:,k)))<1e-6);
    end
end
flightWall=toc(wall);
positionError=norm(sim.State.r-planned.EndPosition);
velocityError=norm(sim.State.v-planned.EndVelocity);
assert(positionError<2,'Actual flight and the numerical coast disagree by more than 2 m.');
assert(velocityError<.05,'Actual flight and the numerical coast disagree by more than 0.05 m/s.');
assert(norm(sim.State.engineDeltaV-initialFlight.State.engineDeltaV)<1e-12, ...
    'The unpowered fixture unexpectedly accumulated engine delta-v.');
assert(isequal(sim.State.fuel,initialFlight.State.fuel),'The unpowered fixture consumed main-engine fuel.');

[minimumAltitude,closest]=min(altitudes);
assert(~isempty(encounterFlight),'Flyby failed to automatically select the moon reference.');
changes=[1 find(referenceIds(2:end)~=referenceIds(1:end-1))+1];
closestR=actualPositions(:,closest); closestTime=sampleTimes(closest);
nbodyAcceleration=msp.GravityModel.acceleration(world,closestTime,closestR);
centralAcceleration=-world.Mu*closestR/norm(closestR)^3;
[centralPosition,centralVelocity]=msp.ManeuverPlanner.propagate( ...
    initialFlight.State.r,initialFlight.State.v,world.Mu,duration);
report=struct('Scope', ...
    "Explicit near-LITH initial fixture; no state injection thereafter; not a launched transfer or FPS benchmark.", ...
    'WorldId',system.Id,'MoonId',system.Bodies(moon).Id, ...
    'PrecomputeSeconds',precomputeSeconds,'PrecomputeGridSamples',precompute.GridSamples, ...
    'PrecomputeWallSeconds',precomputeWall,'CachedGravityQueries',queryCount, ...
    'CachedGravityWallSeconds',queryWall,'CachedGravityMicrosecondsPerQuery',queryWall/queryCount*1e6, ...
    'RequestedFlightSeconds',requestedDuration,'FlightSeconds',sim.State.t, ...
    'FullRequestedDuration',duration==requestedDuration,'ForecastEvent',forecast.Event, ...
    'PredictionWallSeconds',predictionWall,'FlightWallSeconds',flightWall, ...
    'PositionErrorMeters',positionError,'VelocityErrorMetersPerSecond',velocityError, ...
    'SampleIntervalSeconds',10,'MinimumSampledMoonAltitudeMeters',minimumAltitude, ...
    'ClosestSampleTime',closestTime, ...
    'PerturbingAccelerationAtClosestSample',norm(nbodyAcceleration-centralAcceleration), ...
    'ActualVsHomeCentralPositionMeters',norm(sim.State.r-centralPosition), ...
    'ActualVsHomeCentralVelocityMetersPerSecond',norm(sim.State.v-centralVelocity), ...
    'FinalPhase',sim.State.phase,'NoEngineBurn',true, ...
    'ReferenceTransitions',referenceIds(changes),'ReferenceTransitionTimes',sampleTimes(changes));
trajectory=struct('Frame',"Home-centred nonrotating SI; moon relative coordinates supplied separately.", ...
    'Times',sampleTimes,'ActualPositions',actualPositions,'ActualVelocities',actualVelocities, ...
    'MoonPositions',moonPositions,'MoonRelativePositions',actualPositions-moonPositions, ...
    'MoonAltitudes',altitudes,'MoonRadius',system.Bodies(moon).Radius, ...
    'Prediction',planned,'FinalFlight',sim.exportState(),'EncounterFlight',encounterFlight, ...
    'ReferenceIds',referenceIds, ...
    'CentralEndpointPosition',centralPosition,'CentralEndpointVelocity',centralVelocity);
disp(report);
end
