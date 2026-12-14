classdef TestLandingGuidance < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function surfaceVelocityIncludesTargetTranslationAndTiltedSpin(testCase)
            definition=loadTestSystem();
            definition.Bodies(2).Rotation.AngularVelocity=[.001;.002;.003];
            world=msp.WorldDefinition.flightWorld(definition);
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); target=world.System.Bodies(2).Id;
            frame=msp.ReferenceFrame.describe(world,123,snapshot.State.r,snapshot.State.v,target);
            snapshot.State.t=123; snapshot.State.r=frame.Center+[frame.World.Radius+5000;2000;3000];
            frame=msp.ReferenceFrame.describe(world,123,snapshot.State.r,snapshot.State.v,target);
            expected=[-30;15;8]; snapshot.State.v=frame.AirVelocity+expected;
            snapshot.State.referenceBodyId=target;
            original=snapshot;
            result=msp.LandingGuidance.describe(snapshot);
            testCase.verifyEqual(result.SurfaceVelocity,expected,'AbsTol',1e-9);
            testCase.verifyEqual(result.RetrogradeDirection,-expected/norm(expected),'AbsTol',1e-12);
            testCase.verifyEqual(result.VerticalSpeed,dot(expected,result.Up),'AbsTol',1e-9);
            testCase.verifyEqual(snapshot,original);
        end

        function surfaceRetrogradeRemainsDifferentFromOrbitalRetrogradeInVacuum(testCase)
            world=msp.defaultWorld(); world.AtmosphereHeight=0; world.SeaLevelDensity=0;
            world.RotationRate=.003;
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            flight=sim.exportState(); flight.State.r=[world.Radius+5000;0;0];
            flight.State.v=cross(msp.WorldSurface.angularVelocity(world),flight.State.r)+[-30;10;0];
            flight.State.q=[sqrt(.5);0;sqrt(.5);0]; flight.State.holdQ=flight.State.q;
            sim.importState(flight); before=sim.snapshot();
            target=msp.LandingGuidance.describe(before).RetrogradeDirection;
            orbital=-before.State.v/norm(before.State.v);
            testCase.verifyLessThan(dot(target,orbital),.5);
            sim.step(5,struct('sas','surface-retrograde','throttle',0));
            after=msp.LandingGuidance.describe(sim.snapshot());
            testCase.verifyGreaterThan(dot(after.NoseDirection,after.RetrogradeDirection),.98);
            testCase.verifyEqual(sim.State.engineDeltaV,before.State.engineDeltaV);
        end

        function brakingDistanceAndFuelExhaustionAreVisible(testCase)
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install()); sim.loadScenario('orbit');
            snapshot=sim.snapshot();
            snapshot.State.v=cross(msp.WorldSurface.angularVelocity(snapshot.World),snapshot.State.r)+[-80;0;0];
            result=msp.LandingGuidance.describe(snapshot);
            expected=80^2/(2*(result.MaxAcceleration-result.Gravity));
            testCase.verifyEqual(result.BrakeDistance,expected,'RelTol',1e-12);
            testCase.verifyEqual(result.BrakeMargin,result.Altitude-expected,'RelTol',1e-12);
            snapshot.State.fuel(2)=0;
            [command,empty]=msp.LandingGuidance.controls(snapshot);
            testCase.verifyFalse(empty.CanLand); testCase.verifyEqual(command.throttle,0);
            testCase.verifyEqual(empty.BrakeDistance,Inf);
        end

        function highThrustLanderCanDescendFromANearSurfaceHover(testCase)
            world=msp.defaultWorld(); world.AtmosphereHeight=0; world.SeaLevelDensity=0;
            sim=msp.Simulation(world,msp.blueGhostCraft()); sim.loadScenario('orbit');
            s=sim.snapshot(); s.State.fuel(2)=1500;
            s.State.r=[world.Radius+6;0;0];
            ref=msp.ReferenceFrame.describe(world,s.State.t,s.State.r,s.State.v,"home");
            s.State.v=ref.AirVelocity;
            [~,details]=msp.LandingGuidance.controls(s);
            testCase.verifyLessThan(dot(details.CommandAcceleration,details.Up),details.Gravity);
            testCase.verifyLessThan(details.DesiredVerticalSpeed,0);
        end

        function orbitalDescentCommandsRemoveHorizontalSpeedWithoutStateEdits(testCase)
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install()); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); before=snapshot;
            [command,details]=msp.LandingGuidance.controls(snapshot);
            testCase.verifyLessThan(dot(details.CommandAcceleration,details.HorizontalVelocity),0);
            testCase.verifyLessThan(details.DesiredVerticalSpeed,0);
            testCase.verifyEqual(command.sas,"maneuver");
            testCase.verifyGreaterThanOrEqual(command.throttle,0);
            testCase.verifyLessThanOrEqual(command.throttle,1);
            testCase.verifyEqual(norm(command.targetDirection),1,'AbsTol',1e-12);
            testCase.verifyEqual(snapshot,before);
        end
    end
end
