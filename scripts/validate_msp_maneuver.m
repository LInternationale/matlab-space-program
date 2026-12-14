function report=validate_msp_maneuver()
%VALIDATE_MSP_MANEUVER Fly a planned burn using real finite torque and fuel.
% Starts in the explicitly identified orbit practice, then never injects state.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
sim=msp.Simulation(); sim.loadScenario('orbit');
guide=msp.ManeuverGuidance(); guide.build(sim.snapshot(),60,[25;0;10]);
plan=guide.Plan; initial=sim.exportState();
for k=1:1200
    g=guide.describe(sim.snapshot());
    % This test pilot chooses a centred burn; gameplay prescribes no timing.
    if g.TimeToNode<=g.BurnSeconds/2, break; end
    sim.step(.1,struct('sas','maneuver','targetDirection',g.TargetDirection,'throttle',0));
end
g=guide.describe(sim.snapshot());
assert(g.AlignmentDeg<3,'The finite actuators did not align before the burn.');
burnStart=sim.State.t;
for k=1:4000
    g=guide.describe(sim.snapshot());
    if g.RemainingDV<=.5, break; end
    a=sim.Craft.Thrust2/sim.telemetry().mass;
    throttle=min(1,g.RemainingDV/(a*.05)*.8);
    sim.step(.05,struct('sas','maneuver','targetDirection',g.TargetDirection,'throttle',throttle));
end
sim.step(.01,struct('sas','hold','throttle',0));
g=guide.describe(sim.snapshot()); final=sim.telemetry();
assert(g.RemainingDV<=.5,'Actual engine delta-v did not complete the maneuver.');
assert(sim.State.fuel(2)<initial.State.fuel(2),'Burn did not spend real engine fuel.');
assert(final.apoapsis>initial.World.TargetAltitude+1000,'Prograde burn failed to raise the orbit.');
assert(abs(final.apoapsis-plan.After.Apoapsis)<2500, ...
    'Finite burn differs excessively from its short-impulse preview.');
normal=cross(sim.State.r,sim.State.v);
inclination=acosd(normal(3)/norm(normal));
assert(abs(inclination-plan.After.InclinationDeg)<.2, ...
    'Normal burn failed to reach the predicted orbital plane.');
report=struct('Scenario','orbit practice','NodeEpoch',plan.Epoch, ...
    'BurnStart',burnStart,'BurnEnd',sim.State.t,'ResidualDeltaV',g.RemainingDV, ...
    'FuelUsed',initial.State.fuel(2)-sim.State.fuel(2), ...
    'PredictedApoapsis',plan.After.Apoapsis,'ActualApoapsis',final.apoapsis, ...
    'PredictedInclination',plan.After.InclinationDeg,'ActualInclination',inclination);
disp(report);
end
