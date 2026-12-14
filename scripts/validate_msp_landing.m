function [reports,flights,traces]=validate_msp_landing(bodyId,options)
%VALIDATE_MSP_LANDING Fly a declared landing fixture with real controls only.
% Default: home atmospheric descent, and 20 km circular moon orbits.
% Outputs retain failed trajectories for diagnosis; inspect reports.Success.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
if nargin<1, bodyId="all"; end
if nargin<2, options=struct(); end
settings=struct('Scenario',"auto",'Altitude',NaN,'Step',.2,'MaxTime',2400);
for name=string(fieldnames(options))'
    if ~isfield(settings,name), error('msp:LandingValidation','Unknown validation option.'); end
    settings.(name)=options.(name);
end
definition=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json')); world=msp.WorldDefinition.flightWorld(definition);
ids=string({world.System.Bodies.Id});
if string(bodyId)~="all", ids=ids(ids==string(bodyId)); end
if isempty(ids), error('msp:LandingValidation','Unknown body ID.'); end
reports=struct([]); flights=cell(1,numel(ids)); traces=flights;
for bodyIndex=1:numel(ids)
    id=ids(bodyIndex); sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
    initial=sim.exportState();
    reference=msp.ReferenceFrame.describe(world,0,initial.State.r,initial.State.v,id);
    mode=string(settings.Scenario);
    if mode=="auto"
        mode="orbit";
        if reference.World.AtmosphereHeight>0, mode="descent"; end
    end
    altitude=20000;
    if mode=="descent", altitude=3000; end
    if isfinite(settings.Altitude), altitude=settings.Altitude; end
    initial.State.r=reference.Center+[reference.World.Radius+altitude;0;0];
    reference=msp.ReferenceFrame.describe(world,0,initial.State.r,initial.State.v,id);
    if mode=="orbit"
        initial.State.v=reference.CenterVelocity+[0;sqrt(reference.World.Mu/(reference.World.Radius+altitude));0];
    elseif mode=="descent"
        initial.State.v=reference.AirVelocity+[-35;12;0];
    else
        error('msp:LandingValidation','Scenario must be auto, orbit or descent.');
    end
    initial.State.q=[sqrt(.5);0;sqrt(.5);0]; initial.State.holdQ=initial.State.q;
    initial.State.omega=zeros(3,1); initial.State.referenceBodyId=id;
    initial.State.sas="manual"; initial.State.throttle=0;
    sim.importState(initial); fuelBefore=sum(sim.State.fuel); start=tic;
    history=zeros(0,10); problem="";
    try
        while sim.State.phase=="flight" && sim.State.t<settings.MaxTime
            snapshot=sim.snapshot();
            [command,info]=msp.LandingGuidance.controls(snapshot,id);
            history(end+1,:)=[sim.State.t,info.Altitude,info.VerticalSpeed,info.HorizontalSpeed, ...
                command.throttle,info.TiltDeg,sum(sim.State.fuel),info.BrakeMargin,info.MaxTWR,info.SurfaceSpeed]; %#ok<AGROW>
            step=settings.Step;
            if info.Altitude<100, step=min(step,.05); end
            sim.step(step,command);
        end
    catch ex
        problem=string(getReport(ex,'basic','hyperlinks','off'));
    end
    final=msp.LandingGuidance.describe(sim.snapshot(),id);
    report=struct('BodyId',id,'InitialFixture',mode,'InitialAltitude',altitude, ...
        'Success',sim.State.phase=="landed" && sim.State.contactBodyId==id, ...
        'State',sim.State.phase,'Time',sim.State.t,'ImpactSpeed',sim.State.impactSpeed, ...
        'Altitude',final.Altitude,'VerticalSpeed',final.VerticalSpeed, ...
        'HorizontalSpeed',final.HorizontalSpeed,'TiltDeg',final.TiltDeg, ...
        'FuelUsed',fuelBefore-sum(sim.State.fuel),'FuelRemaining',sum(sim.State.fuel), ...
        'RCSRemaining',sim.State.rcsFuel,'WallSeconds',toc(start),'Error',problem);
    if isempty(reports), reports=report; else, reports(bodyIndex)=report; end
    flights{bodyIndex}=sim.exportState(); traces{bodyIndex}=history;
    disp(report);
end
end
