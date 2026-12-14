classdef TestPassiveCoast < matlab.unittest.TestCase
    properties
        World
    end
    methods (TestClassSetup)
        function setupWorld(tc)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            system=msp.WorldDefinition.load(fullfile(root,'worlds','solar-system','world.json'));
            tc.World=msp.WorldDefinition.flightWorld(system);
        end
    end
    methods (Test)
        function shortCoastMatchesUnpoweredRigidBodyFlight(tc)
            slow=msp.Simulation(tc.World); slow.loadScenario('orbit');
            data=slow.exportState(); data.State.omega=[.03;-.17;.25];
            slow.importState(data); fast=msp.Simulation(tc.World); fast.importState(data);
            slow.step(4,struct('sas','manual','throttle',0));
            event=fast.coast(4);
            tc.verifyEqual(event.Kind,"none");
            tc.verifyEqual(fast.State.r,slow.State.r,'AbsTol',1e-5);
            tc.verifyEqual(fast.State.v,slow.State.v,'AbsTol',1e-7);
            tc.verifyEqual(abs(dot(fast.State.q,slow.State.q)),1,'AbsTol',1e-10);
            tc.verifyEqual(fast.State.omega,slow.State.omega,'AbsTol',1e-9);
            tc.verifyEqual(fast.State.rcsFuel,data.State.rcsFuel);
            tc.verifyEqual(fast.State.fuel,data.State.fuel);
            tc.verifyEqual(fast.State.engineDeltaV,data.State.engineDeltaV);
        end
        function sameStateContinuesAcrossTwoDays(tc)
            model=msp.Simulation(tc.World); model.loadScenario('orbit');
            data=model.exportState(); data.State.r=[42000000;0;0];
            data.State.v=[0;4000;0]; model.importState(data);
            split=msp.Simulation(tc.World); split.importState(data);
            event=model.coast(2*86400);
            for hour=1:8, split.coast(6*3600); end
            tc.verifyEqual(event.Kind,"none");
            tc.verifyEqual(model.State.t,2*86400);
            tc.verifyLessThan(norm(model.State.r-split.State.r),1);
            tc.verifyLessThan(norm(model.State.v-split.State.v),1e-4);
            tc.verifyEqual(model.State.referenceBodyId,split.State.referenceBodyId);
        end
        function returnsControlAtAtmosphereEntry(tc)
            model=msp.Simulation(tc.World); model.loadScenario('orbit');
            data=model.exportState(); data.State.v=[-300;0;0]; model.importState(data);
            event=model.coast(3600);
            tc.verifyEqual(event.Kind,"atmosphere"); tc.verifyEqual(event.BodyId,"earth");
            tc.verifyEqual(model.State.phase,"flight"); tc.verifyEqual(model.State.t,event.Time);
            tc.verifyEqual(norm(model.State.r),tc.World.Radius+tc.World.AtmosphereHeight,'AbsTol',.01);
        end
        function flyIntoMoonTriggersRealImpact(tc)
            model=msp.Simulation(tc.World); model.loadScenario('orbit');
            data=model.exportState(); bodies=tc.World.System.Bodies;
            earth=bodies(string({bodies.Id})=="earth"); moon=bodies(string({bodies.Id})=="moon");
            center=moon.InitialPosition-earth.InitialPosition;
            up=center/norm(center);
            data.State.r=center-up*80000000;
            data.State.v=moon.InitialVelocity-earth.InitialVelocity+up*1800;
            model.importState(data);
            tc.verifyEqual(model.State.referenceBodyId,"earth");
            event=model.coast(54000);
            tc.verifyEqual(event.Kind,"surface"); tc.verifyEqual(event.BodyId,"moon");
            tc.verifyEqual(model.State.phase,"crashed"); tc.verifyEqual(model.State.contactBodyId,"moon");
            tc.verifyEqual(model.State.referenceBodyId,"moon"); tc.verifyEqual(model.State.t,event.Time);
            tc.verifyGreaterThan(model.State.impactSpeed,1800);
            tc.verifyEqual(norm(model.snapshot().Reference.Position),moon.Radius,'AbsTol',1e-4);
            restored=msp.Simulation(); restored.importState(model.exportState());
            tc.verifyEqual(restored.State,model.State);
        end
    end
end
