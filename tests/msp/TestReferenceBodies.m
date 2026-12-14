classdef TestReferenceBodies < matlab.unittest.TestCase
    % Navigation SOIs never partition or alter the all-body gravity model.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function laplaceRadiusUsesInitialSemimajorAxis(testCase)
            world=testCase.twoBodyWorld(); regions=msp.ReferenceFrame.regions(world,100);
            expected=1350000*(world.System.Bodies(2).Mu/world.Mu)^.4;
            testCase.verifyEqual(regions(2).Radius,expected,'RelTol',1e-12);
            testCase.verifyEqual(regions(2).Depth,1);
            testCase.verifyEqual(regions(2).ParentId,"home");
            testCase.verifyEqual(regions(1).Radius,Inf);
        end

        function entryExitAndBoundaryOscillationUseHysteresis(testCase)
            world=testCase.twoBodyWorld(); regions=msp.ReferenceFrame.regions(world,0);
            center=regions(2).Center; radius=regions(2).Radius;
            id="home";
            for distance=[1.03 1 .99]
                id=msp.ReferenceFrame.select(world,0,center+[distance*radius;0;0],id);
                testCase.verifyEqual(id,"home");
            end
            id=msp.ReferenceFrame.select(world,0,center+[.97*radius;0;0],id);
            testCase.verifyEqual(id,"lith");
            for distance=[.99 1.01 .99 1.01]
                id=msp.ReferenceFrame.select(world,0,center+[distance*radius;0;0],id);
                testCase.verifyEqual(id,"lith");
            end
            id=msp.ReferenceFrame.select(world,0,center+[1.03*radius;0;0],id);
            testCase.verifyEqual(id,"home");
        end

        function nestedSoiSelectsInnermostAndReturnsToParent(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(2).Metadata.Navigation=struct('SphereOfInfluenceRadius',2e5);
            pebble=system.Bodies(2); pebble.Id="pebble"; pebble.Name="Pebble";
            pebble.ParentId="lith"; pebble.Mu=1e5; pebble.Radius=500;
            pebble.InitialPosition=pebble.InitialPosition+[7e4;0;0];
            pebble.InitialVelocity=pebble.InitialVelocity+[0;sqrt(1.6e9/7e4);0];
            pebble.Metadata.Navigation.SphereOfInfluenceRadius=1e4;
            system.Bodies(3)=pebble; world=msp.WorldDefinition.flightWorld(system);
            regions=msp.ReferenceFrame.regions(world,0); center=regions(3).Center;
            testCase.verifyEqual(regions(3).Depth,2);
            testCase.verifyEqual(msp.ReferenceFrame.select(world,0,center+[8000;0;0],"home"),"pebble");
            testCase.verifyEqual(msp.ReferenceFrame.select(world,0,center+[10300;0;0],"pebble"),"lith");
        end

        function overlappingSiblingsAreDeterministicAndRetainCurrent(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(2).Metadata.Navigation=struct('SphereOfInfluenceRadius',2e5);
            sibling=system.Bodies(2); sibling.Id="sibling"; sibling.Name="Sibling";
            sibling.InitialPosition=sibling.InitialPosition+[0;1e5;0];
            system.Bodies(3)=sibling; world=msp.WorldDefinition.flightWorld(system);
            point=system.Bodies(2).InitialPosition+[0;5e4;0];
            testCase.verifyEqual(msp.ReferenceFrame.select(world,0,point,"home"),"lith");
            testCase.verifyEqual(msp.ReferenceFrame.select(world,0,point,"sibling"),"sibling");
            system.Bodies=system.Bodies([1 3 2]); reordered=msp.WorldDefinition.flightWorld(system);
            testCase.verifyEqual(msp.ReferenceFrame.select(reordered,0,point,"home"),"lith");
        end

        function movingOriginSubtractsPositionAndVelocity(testCase)
            world=testCase.twoBodyWorld(); time=1234;
            [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
            center=positions(:,2)-positions(:,1); drift=velocities(:,2)-velocities(:,1);
            relative=[60000;2000;-4000]; relativeVelocity=[-30;120;20];
            reference=msp.ReferenceFrame.describe(world,time,center+relative,drift+relativeVelocity,"lith");
            testCase.verifyEqual(reference.Position,relative,'AbsTol',1e-9);
            testCase.verifyEqual(reference.Velocity,relativeVelocity,'AbsTol',1e-9);
            testCase.verifyEqual(reference.Center,center);
            testCase.verifyEqual(reference.CenterVelocity,drift);
            testCase.verifyEqual(reference.World.BodyId,"lith");
            testCase.verifyEqual(reference.World.Radius,world.System.Bodies(2).Radius);
        end

        function explicitCelestialSamplesAreAuthoritativeAndMatchedById(testCase)
            world=testCase.twoBodyWorld(); states=msp.CelestialEphemeris.stateAt(world.System,0);
            states(2).Position=states(2).Position+[1000;-2000;3000];
            states(2).Velocity=states(2).Velocity+[5;6;7];
            world.System.Dynamics.Ephemeris="unavailable-provider";
            world.System.Dynamics.SpacecraftGravity="unavailable-provider";
            regions=msp.ReferenceFrame.regions(world,999,states([2 1]));
            testCase.verifyEqual(regions(2).Center,states(2).Position-states(1).Position);
            testCase.verifyEqual(regions(2).Velocity,states(2).Velocity-states(1).Velocity);
        end

        function restoringHysteresisStatePreservesPhysicalVectors(testCase)
            world=testCase.twoBodyWorld(); model=msp.Simulation(world); model.loadScenario('orbit');
            saved=model.exportState(); region=msp.ReferenceFrame.regions(world,0);
            saved.State.r=region(2).Center+[1.01*region(2).Radius;0;0];
            saved.State.v=region(2).Velocity+[0;100;0]; saved.State.referenceBodyId="lith";
            model.restore(saved);
            testCase.verifyEqual(model.State.referenceBodyId,"lith");
            testCase.verifyEqual(model.State.r,saved.State.r);
            testCase.verifyEqual(model.State.v,saved.State.v);
            testCase.verifyEqual(model.State.q,saved.State.q);
            before=model.exportState(); snapshot=model.snapshot();
            testCase.verifyEqual(snapshot.Reference.Id,"lith");
            testCase.verifyEqual(model.exportState(),before);
            legacy=saved; legacy.State=rmfield(legacy.State,'referenceBodyId');
            model.restore(legacy); testCase.verifyEqual(model.State.referenceBodyId,"home");
            legacy.State.r=region(2).Center+[.9*region(2).Radius;0;0];
            model.restore(legacy); testCase.verifyEqual(model.State.referenceBodyId,"lith");
        end

        function alternativeReferencesProduceIdenticalManualPhysics(testCase)
            world=testCase.twoBodyWorld(); first=msp.Simulation(world); first.loadScenario('orbit');
            saved=first.exportState(); regions=msp.ReferenceFrame.regions(world,0);
            saved.State.r=regions(2).Center+[.99*regions(2).Radius;0;0];
            saved.State.v=regions(2).Velocity+[0;100;0];
            saved.State.referenceBodyId="home"; first.restore(saved);
            saved.State.referenceBodyId="lith"; second=msp.Simulation(world); second.restore(saved);
            testCase.verifyNotEqual(first.State.referenceBodyId,second.State.referenceBodyId);
            first.step(.1,struct('sas','manual','throttle',0));
            second.step(.1,struct('sas','manual','throttle',0));
            testCase.verifyEqual(first.State.r,second.State.r);
            testCase.verifyEqual(first.State.v,second.State.v);
            testCase.verifyEqual(first.State.q,second.State.q);
            testCase.verifyEqual(first.State.omega,second.State.omega);
        end

        function moonNavigationUsesLocalAltitudeSpeedOrbitAndHorizon(testCase)
            [model,world]=testCase.moonOrbit(); snapshot=model.snapshot();
            radius=world.System.Bodies(2).Radius+20000;
            speed=sqrt(world.System.Bodies(2).Mu/radius);
            testCase.verifyEqual(snapshot.State.referenceBodyId,"lith");
            testCase.verifyEqual(snapshot.Telemetry.altitude,20000,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot.Telemetry.speed,speed,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot.Telemetry.verticalSpeed,0,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot.Telemetry.apoapsis,20000,'AbsTol',1e-7);
            testCase.verifyEqual(snapshot.Telemetry.periapsis,20000,'AbsTol',1e-7);
            testCase.verifyEqual(snapshot.Telemetry.pitchDeg,90,'AbsTol',1e-8);
            testCase.verifyGreaterThan(snapshot.Telemetry.homeAltitude,1e6);
            [frame,valid]=msp.NavigationFrame.directions(snapshot);
            testCase.verifyEqual(frame,[0 0 -1;1 0 0;0 1 0],'AbsTol',1e-10);
            testCase.verifyTrue(all(valid));
            brief=msp.FlightDirector.describe(snapshot);
            testCase.verifyEqual(brief.Phase,"encounter");
            testCase.verifyTrue(contains(brief.Title,snapshot.Reference.Name));
            model.step(.05,struct('sas','manual','throttle',0));
            testCase.verifyFalse(model.State.orbitAchieved);
        end

        function moonAtmosphereNavigationSubtractsSpinAndTranslation(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(2).Rotation.AngularVelocity=[0;0;.002];
            system.Bodies(2).Atmosphere=struct('Height',10000,'SeaLevelDensity',.2,'ScaleHeight',3000);
            world=msp.WorldDefinition.flightWorld(system); regions=msp.ReferenceFrame.regions(world,0);
            r=regions(2).Center+[system.Bodies(2).Radius+1000;0;0];
            reference=msp.ReferenceFrame.describe(world,0,r,zeros(3,1),"lith");
            snapshot=struct('World',world,'State',struct('t',0,'r',r, ...
                'v',reference.AirVelocity+[0;0;100],'referenceBodyId',"lith"));
            frame=msp.NavigationFrame.directions(snapshot);
            testCase.verifyEqual(frame(:,1),[0;0;1],'AbsTol',1e-12);
        end

        function moonAtmosphereNavballCaptionMatchesItsSurfaceDirections(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(2).Atmosphere=struct('Height',10000,'SeaLevelDensity',.2,'ScaleHeight',3000);
            world=msp.WorldDefinition.flightWorld(system); regions=msp.ReferenceFrame.regions(world,0);
            model=msp.Simulation(world); model.loadScenario('orbit'); saved=model.exportState();
            saved.State.r=regions(2).Center+[system.Bodies(2).Radius+1000;0;0];
            saved.State.v=regions(2).Velocity+[0;100;0]; model.restore(saved);
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            instruments=msp.FlightInstruments(uiaxes(fig)); instruments.update(model.snapshot());
            labels=findall(fig,'Type','text'); captions=string({labels.String});
            testCase.verifyTrue(any(contains(captions,"地表 · HDG")));
        end

        function terminalContactPinsReferenceAndBadRestoreIsAtomic(testCase)
            [model,world]=testCase.moonOrbit(); saved=model.exportState();
            regions=msp.ReferenceFrame.regions(world,saved.State.t);
            saved.State.r=regions(2).Center+[world.System.Bodies(2).Radius;0;0];
            saved.State.v=regions(2).Velocity; saved.State.phase="landed";
            saved.State.contactBodyId="lith"; saved.State.referenceBodyId="home";
            model.restore(saved); testCase.verifyEqual(model.State.referenceBodyId,"lith");
            brief=msp.FlightDirector.describe(model.snapshot());
            testCase.verifyEqual(brief.Result.Outcome,"exploration");
            testCase.verifyNotEqual(brief.ProgressStates(4),"done");
            before=model.exportState(); bad=before; bad.State.referenceBodyId="missing";
            testCase.verifyError(@()model.restore(bad),'msp:InvalidSnapshot');
            testCase.verifyEqual(model.exportState(),before);
        end

        function legacySingleBodyAndVisualOnlyMoonsKeepHome(testCase)
            model=msp.Simulation(); model.loadScenario('orbit'); saved=model.exportState();
            saved.State=rmfield(saved.State,'referenceBodyId'); model.restore(saved);
            snapshot=model.snapshot();
            testCase.verifyEqual(snapshot.Reference.Id,"home");
            testCase.verifyEqual(snapshot.Reference.Position,snapshot.State.r);
            testCase.verifyEqual(snapshot.Reference.Velocity,snapshot.State.v);
            testCase.verifyEqual(snapshot.Telemetry.altitude,snapshot.Telemetry.homeAltitude);
            world=testCase.twoBodyWorld(); world.System.Dynamics.SpacecraftGravity="home-central";
            regions=msp.ReferenceFrame.regions(world,0);
            testCase.verifyEqual(msp.ReferenceFrame.select(world,0,regions(2).Center+[50000;0;0],"home"),"home");
        end

        function invalidExplicitSoiIsRejected(testCase)
            world=testCase.twoBodyWorld(); world.System.Bodies(2).Metadata.Navigation= ...
                struct('SphereOfInfluenceRadius',-1);
            testCase.verifyError(@()msp.ReferenceFrame.regions(world,0),'msp:InvalidNavigation');
        end
    end

    methods (Static,Access=private)
        function world=twoBodyWorld()
            system=loadTestSystem(); system.Bodies=system.Bodies(1:2);
            system.Dynamics.Ephemeris="nbody"; system.Dynamics.SpacecraftGravity="nbody";
            system.Numerics.PrecomputeSeconds=0;
            system.Bodies(1).InitialPosition=zeros(3,1); system.Bodies(1).InitialVelocity=zeros(3,1);
            system.Bodies(2).InitialPosition=[1350000;0;0];
            system.Bodies(2).InitialVelocity=[0;sqrt(sum([system.Bodies.Mu])/1350000);0];
            system.Bodies(2).Rotation.AngularVelocity=zeros(3,1);
            world=msp.WorldDefinition.flightWorld(system);
        end

        function [model,world]=moonOrbit()
            world=TestReferenceBodies.twoBodyWorld(); model=msp.Simulation(world); model.loadScenario('orbit');
            saved=model.exportState(); saved.State.t=100;
            regions=msp.ReferenceFrame.regions(world,saved.State.t);
            radius=world.System.Bodies(2).Radius+20000;
            saved.State.r=regions(2).Center+[0;0;radius];
            saved.State.v=regions(2).Velocity+[0;sqrt(world.System.Bodies(2).Mu/radius);0];
            saved.State.q=[1;0;0;0]; saved.State.holdQ=saved.State.q;
            model.restore(saved);
        end
    end
end
