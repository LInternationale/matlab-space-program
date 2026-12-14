classdef TestNBodySimulation < matlab.unittest.TestCase
    %TESTNBODYSIMULATION Shared forces, moving environments and real contacts.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function ambientAtmosphereDoesNotHideBuriedCraftOnRestore(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(1).Atmosphere.Height=2e6;
            system.Bodies(1).Atmosphere.ScaleHeight=1e6;
            system.Launch.TargetAltitude=2.1e6;
            model=msp.Simulation(msp.WorldDefinition.flightWorld(system)); model.loadScenario('orbit');
            saved=model.exportState();
            saved.State.r=system.Bodies(2).InitialPosition+[system.Bodies(2).Radius-100;0;0];
            environment=msp.GravityModel.environment(model.World,0,saved.State.r);
            testCase.verifyEqual(environment.BodyId,"home");
            testCase.verifyGreaterThan(environment.Density,0);
            before=model.exportState();
            testCase.verifyError(@()model.importState(saved),'msp:InvalidSnapshot');
            testCase.verifyEqual(model.exportState(),before);
        end

        function compactSecondaryCoastResolvesShortGravityTimescale(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Bodies(2).Radius=1; system.Bodies(2).Mu=1e8;
            world=msp.WorldDefinition.flightWorld(system);
            model=msp.Simulation(world); model.loadScenario('orbit'); saved=model.exportState();
            saved.State.r=system.Bodies(2).InitialPosition+[100;0;0];
            saved.State.v=system.Bodies(2).InitialVelocity+[0;1000;0];
            model.importState(saved);
            prediction=msp.TrajectoryPredictor.propagate(world,0,saved.State.r,saved.State.v,.2, ...
                struct('Boundary','none','Samples',2,'RelTol',1e-10,'MaxStep',.001));
            model.step(.2,struct('sas','manual','throttle',0));
            testCase.verifyEqual(model.State.phase,"flight");
            testCase.verifyEqual(model.State.r,prediction.EndPosition,'AbsTol',.001);
            testCase.verifyEqual(model.State.v,prediction.EndVelocity,'AbsTol',.01);
        end

        function canonicalTargetJustAboveAtmosphereRoundTrips(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            system.Launch.TargetAltitude=system.Bodies(1).Atmosphere.Height+1;
            model=msp.Simulation(msp.WorldDefinition.flightWorld(system));
            testCase.verifyEqual(model.World.TargetAltitude,system.Launch.TargetAltitude);
            restored=msp.Simulation(); restored.importState(model.exportState());
            testCase.verifyEqual(restored.World.TargetAltitude,model.World.TargetAltitude);
        end

        function allPointMassesIncludeAcceleratingHomeOrigin(testCase)
            system=loadTestSystem();
            system.Dynamics.Ephemeris="nbody"; system.Dynamics.SpacecraftGravity="nbody";
            world=msp.WorldDefinition.flightWorld(system); bodies=world.System.Bodies;
            ids=string({bodies.Id}); home=find(ids==world.BodyId,1);
            origin=bodies(home).InitialPosition;
            r=[world.Radius+70000;20000;-10000];
            direct=zeros(3,1); homeAcceleration=zeros(3,1);
            for k=1:numel(bodies)
                center=bodies(k).InitialPosition-origin;
                toward=center-r;
                direct=direct+bodies(k).Mu*toward/norm(toward)^3;
                if k~=home
                    homeAcceleration=homeAcceleration+bodies(k).Mu*center/norm(center)^3;
                end
            end
            actual=msp.GravityModel.acceleration(world,0,r);
            testCase.verifyEqual(actual,direct-homeAcceleration,'AbsTol',1e-12);
            testCase.verifyGreaterThan(norm(actual-direct),1e-5);
        end

        function distantCompanionProducesTideRatherThanUniformPull(testCase)
            world=testCase.twoBodyWorld(); moon=world.System.Bodies(2);
            radius=world.Radius+65000; distance=moon.InitialPosition(1);
            expectedTide=moon.Mu*(1/(distance-radius)^2-1/distance^2);
            actual=msp.GravityModel.acceleration(world,0,[radius;0;0]);
            central=-world.Mu/radius^2;
            testCase.verifyEqual(actual,[central+expectedTide;0;0],'AbsTol',1e-12);
            testCase.verifyGreaterThan(actual(1)-central,0);
            testCase.verifyLessThan(actual(1)-central,moon.Mu/(distance-radius)^2);
        end

        function globalTranslationAndVelocityBoostLeaveRelativeFlightUnchanged(testCase)
            world=testCase.twoBodyWorld(); shifted=world.System;
            translation=[3e8;-2e8;7e8]; boost=[1000;-2000;500];
            for k=1:numel(shifted.Bodies)
                shifted.Bodies(k).InitialPosition=shifted.Bodies(k).InitialPosition+translation;
                shifted.Bodies(k).InitialVelocity=shifted.Bodies(k).InitialVelocity+boost;
            end
            shifted=msp.WorldDefinition.flightWorld(shifted);
            r=[world.Radius+65000;9000;-7000];
            testCase.verifyEqual(msp.GravityModel.acceleration(shifted,57,r), ...
                msp.GravityModel.acceleration(world,57,r),'AbsTol',1e-10);
            base=msp.Simulation(world); base.loadScenario('orbit');
            moved=msp.Simulation(shifted); moved.loadScenario('orbit');
            controls=struct('throttle',0,'sas','manual');
            base.step(3,controls); moved.step(3,controls);
            testCase.verifyEqual(moved.State.r,base.State.r,'AbsTol',3e-5);
            testCase.verifyEqual(moved.State.v,base.State.v,'AbsTol',2e-6);
            testCase.verifyEqual(moved.State.engineDeltaV,zeros(3,1));
        end

        function actualCoastMatchesPredictionAtNonzeroEpoch(testCase)
            world=testCase.twoBodyWorld(); model=msp.Simulation(world); model.loadScenario('orbit');
            saved=model.exportState(); saved.State.t=123; model.importState(saved);
            initial=model.State;
            testCase.verifyGreaterThan(norm(msp.GravityModel.acceleration(world,123,initial.r)- ...
                msp.GravityModel.acceleration(world,0,initial.r)),1e-7);
            prediction=msp.TrajectoryPredictor.propagate(world,initial.t,initial.r,initial.v,20, ...
                struct('Boundary','none','Samples',2,'MaxStep',1,'RelTol',1e-10));
            model.step(20,struct('throttle',0,'sas','manual'));
            testCase.verifyEqual(model.State.phase,"flight");
            testCase.verifyEqual(model.State.r,prediction.EndPosition,'AbsTol',.01);
            testCase.verifyEqual(model.State.v,prediction.EndVelocity,'AbsTol',1e-4);
            testCase.verifyEqual(model.State.t,prediction.EndTime,'AbsTol',1e-9);
            testCase.verifyEqual(model.State.engineDeltaV,zeros(3,1));
        end

        function savedWorldReproducesNumericalContinuation(testCase)
            world=testCase.twoBodyWorld(); model=msp.Simulation(world); model.loadScenario('orbit');
            controls=struct('throttle',0,'sas','manual'); model.step(2,controls);
            saved=model.exportState();
            saved.World.System.SourceFile=fullfile(tempdir,'msp-missing-nbody-world.json');
            restored=msp.Simulation(); restored.importState(saved);
            model.step(3,controls); restored.step(3,controls);
            testCase.verifyEqual(restored.State.r,model.State.r,'AbsTol',1e-10);
            testCase.verifyEqual(restored.State.v,model.State.v,'AbsTol',1e-10);
            testCase.verifyEqual(restored.snapshot().Celestial,model.snapshot().Celestial);
            testCase.verifyEqual(restored.World.System.Dynamics.SpacecraftGravity,"nbody");
        end

        function sweptMoonContactIsDetectedWithBothEndpointsOutside(testCase)
            world=testCase.twoBodyWorld(); radius=world.System.Bodies(2).Radius;
            start=msp.NBodyEphemeris.stateAt(world.System,10);
            finish=msp.NBodyEphemeris.stateAt(world.System,10.05);
            firstCenter=start(:,2)-start(:,1); finalCenter=finish(:,2)-finish(:,1);
            r0=firstCenter+[-2*radius;0;0]; r1=finalCenter+[2*radius;0;0];
            testCase.verifyGreaterThan(norm(r0-firstCenter),radius);
            testCase.verifyGreaterThan(norm(r1-finalCenter),radius);
            hit=msp.GravityModel.firstContact(world,10,r0,10.05,r1);
            testCase.verifyEqual(hit.BodyId,"lith");
            testCase.verifyEqual(hit.Fraction,.25,'AbsTol',1e-12);
        end

        function actualMoonImpactRecordsMovingBodyAndRestoresTerminalState(testCase)
            world=testCase.twoBodyWorld(); model=msp.Simulation(world); model.loadScenario('orbit');
            saved=model.exportState(); saved.State.t=37;
            positions=msp.NBodyEphemeris.stateAt(world.System,37);
            center=positions(:,2)-positions(:,1); radius=world.System.Bodies(2).Radius;
            saved.State.r=center+[radius+50;0;0];
            environment=msp.GravityModel.environment(world,37,saved.State.r,'lith');
            saved.State.v=environment.AirVelocity+[-300;0;0];
            saved.State.stage=3; saved.State.fuel=zeros(2,1); saved.State.engineIgnited=false(2,1);
            model.importState(saved); model.step(.5,struct('throttle',0,'sas','manual'));
            testCase.verifyEqual(model.State.phase,"crashed");
            testCase.verifyEqual(model.State.contactBodyId,"lith");
            testCase.verifyGreaterThan(model.State.t,37);
            testCase.verifyLessThan(model.State.t,37.5);
            testCase.verifyGreaterThan(norm(model.State.r),world.Radius+1e5);
            landed=msp.GravityModel.environment(world,model.State.t,model.State.r,'lith');
            testCase.verifyEqual(norm(landed.RelativePosition),radius,'AbsTol',1e-6);
            testCase.verifyEqual(model.State.v,landed.AirVelocity,'AbsTol',1e-8);
            restored=msp.Simulation(); restored.importState(model.exportState());
            testCase.verifyEqual(restored.State.phase,model.State.phase);
            testCase.verifyEqual(restored.State.contactBodyId,model.State.contactBodyId);
            testCase.verifyEqual(restored.State.r,model.State.r);
            testCase.verifyEqual(restored.State.v,model.State.v);
        end

        function moonAtmosphereCombinesOrbitalTranslationAndTiltedSpin(testCase)
            world=testCase.twoBodyWorld(); system=world.System;
            angle=.6;
            system.Bodies(2).Rotation.Quaternion=[cos(angle/2);sin(angle/2);0;0];
            system.Bodies(2).Rotation.AngularVelocity=[0;0;.004];
            system.Bodies(2).Atmosphere=struct('Height',10000,'SeaLevelDensity',.2,'ScaleHeight',3000);
            world=msp.WorldDefinition.flightWorld(system); time=456;
            [positions,velocities]=msp.NBodyEphemeris.stateAt(world.System,time);
            relative=[system.Bodies(2).Radius+1500;400;300];
            r=positions(:,2)-positions(:,1)+relative;
            environment=msp.GravityModel.environment(world,time,r);
            omega=[0;-.004*sin(angle);.004*cos(angle)];
            orbitalVelocity=velocities(:,2)-velocities(:,1);
            expected=orbitalVelocity+cross(omega,relative);
            testCase.verifyEqual(environment.BodyId,"lith");
            testCase.verifyEqual(environment.AirVelocity,expected,'AbsTol',1e-9);
            testCase.verifyGreaterThan(norm(expected-cross(omega,relative)),100);
            altitude=norm(relative)-system.Bodies(2).Radius;
            testCase.verifyEqual(environment.Density,.2*exp(-altitude/3000),'AbsTol',1e-12);
            model=msp.Simulation(world); model.loadScenario('orbit'); saved=model.exportState();
            saved.State.t=time; saved.State.r=r; saved.State.v=expected; model.importState(saved);
            telemetry=model.telemetry();
            testCase.verifyEqual(telemetry.environmentBodyId,"lith");
            testCase.verifyEqual(telemetry.surfaceSpeed,0,'AbsTol',1e-9);
            testCase.verifyEqual(telemetry.dynamicPressure,0,'AbsTol',1e-12);
        end
    end
    methods (Static,Access=private)
        function world=twoBodyWorld()
            system=loadTestSystem(); system.Bodies=system.Bodies(1:2);
            system.Dynamics.Ephemeris="nbody"; system.Dynamics.SpacecraftGravity="nbody";
            system.Bodies(1).InitialPosition=zeros(3,1); system.Bodies(1).InitialVelocity=zeros(3,1);
            distance=1350000;
            system.Bodies(2).InitialPosition=[distance;0;0];
            system.Bodies(2).InitialVelocity=[0;sqrt(sum([system.Bodies.Mu])/distance);0];
            system.Bodies(2).Rotation.AngularVelocity=zeros(3,1);
            world=msp.WorldDefinition.flightWorld(system);
        end
    end
end
