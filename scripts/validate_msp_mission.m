function [report,finalFlight,recoveryFlight] = validate_msp_mission(world)
%VALIDATE_MSP_MISSION Fly the complete mission without injecting any states.
% This verifies the implemented model, not high-fidelity reentry heating.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
if nargin<1, world=msp.defaultWorld(); end
sim=msp.Simulation(world);
sim.launch();
wall=tic;
recoveryFlight=[];
for k=1:800
    sim.step(1,struct('sas','ascent','throttle',1));
    if sim.State.orbitAchieved, break; end
end
assert(sim.State.orbitAchieved,'MSP ascent failed to reach orbit.');
orbit=sim.telemetry();
for k=1:100
    sim.step(.1,struct('sas','retrograde','throttle',0));
end
for k=1:1000
    sim.step(.1,struct('sas','retrograde','throttle',.3));
    tel=sim.telemetry();
    if tel.periapsis<5000, break; end
end
assert(tel.periapsis<5000,'MSP retrograde burn did not lower periapsis.');
deorbit=sim.telemetry();
while sim.State.stage<3, sim.separateStage(); end
for k=1:4000
    sim.step(1,struct('sas','retrograde','throttle',0));
    tel=sim.telemetry();
    if ~sim.State.chute && tel.altitude<2000 && tel.surfaceSpeed<400 && tel.dynamicPressure<19000
        sim.deployChute();
    end
    if isempty(recoveryFlight) && sim.State.chuteFraction==1 && tel.altitude<500 && tel.altitude>50
        recoveryFlight=sim.exportState();
    end
    if sim.State.phase~="flight", break; end
end
assert(sim.State.phase=="landed",'MSP return failed to land safely.');
assert(sim.State.orbitAchieved,'Orbit achievement was lost during return.');
report=struct('OrbitTime',orbit.t,'OrbitApoapsis',orbit.apoapsis, ...
    'OrbitPeriapsis',orbit.periapsis,'DeorbitPeriapsis',deorbit.periapsis, ...
    'LandingTime',sim.State.t,'ImpactSpeed',sim.State.impactSpeed, ...
    'RCSRemaining',sim.State.rcsFuel,'WallSeconds',toc(wall),'State',sim.State.phase);
finalFlight=sim.exportState();
disp(report);
end
