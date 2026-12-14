classdef TestWorldIntegration < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function definitionIsTheOnlyHomeParameterSource(testCase)
            system=loadTestSystem();
            world=msp.WorldDefinition.flightWorld(system);
            model=msp.Simulation(world);
            snapshot=model.snapshot();
            testCase.verifyNumElements(snapshot.Celestial,numel(system.Bodies));
            testCase.verifyEqual(snapshot.World.Mu,system.Bodies(1).Mu);
            world.Mu=world.Mu*2;
            testCase.verifyError(@()msp.Simulation(world),'msp:InvalidWorld');
        end

        function tiltedRetrogradeLaunchTracksSurfaceAndAtmosphere(testCase)
            system=loadTestSystem();
            system.Bodies(1).Rotation.Quaternion=[cos(.4);0;sin(.4);0];
            system.Bodies(1).Rotation.AngularVelocity=[0;0;-.002];
            system.Launch.LatitudeDeg=25; system.Launch.LongitudeDeg=73;
            system.Launch.Altitude=20;
            world=msp.WorldDefinition.flightWorld(system);
            model=msp.Simulation(world);
            model.step(3,struct('throttle',0));
            expected=msp.WorldSurface.launchPosition(world,3);
            testCase.verifyEqual(model.State.r,expected,'AbsTol',1e-6);
            testCase.verifyEqual(model.State.v,cross(msp.WorldSurface.angularVelocity(world),expected),'AbsTol',1e-9);
            testCase.verifyEqual(model.telemetry().surfaceSpeed,0,'AbsTol',1e-9);
            restored=msp.Simulation(); restored.importState(model.exportState());
            testCase.verifyEqual(restored.State.r,model.State.r);
            testCase.verifyEqual(restored.World.System,model.World.System);
        end

        function saveRestoresEmbeddedDefinitionWithoutSourceFile(testCase)
            system=loadTestSystem();
            system.SourceFile=fullfile(tempdir,'msp-world-not-present.json');
            model=msp.Simulation(msp.WorldDefinition.flightWorld(system));
            model.loadScenario('orbit'); model.step(2,struct('throttle',0,'sas','manual'));
            saved=model.exportState();
            restored=msp.Simulation(); restored.importState(saved);
            testCase.verifyEqual(restored.World.System,saved.World.System);
            model.step(1,struct('throttle',0,'sas','manual'));
            restored.step(1,struct('throttle',0,'sas','manual'));
            testCase.verifyEqual(restored.State.r,model.State.r,'AbsTol',1e-10);
            testCase.verifyEqual(restored.snapshot().Celestial,model.snapshot().Celestial);
        end

        function oldSingleBodySavesRemainSingleBody(testCase)
            model=msp.Simulation(); model.loadScenario('orbit');
            saved=model.exportState();
            system=loadTestSystem();
            restored=msp.Simulation(msp.WorldDefinition.flightWorld(system));
            restored.importState(saved);
            testCase.verifyFalse(isfield(restored.World,'System'));
            testCase.verifyEqual(restored.State,model.State);
        end
    end
end
