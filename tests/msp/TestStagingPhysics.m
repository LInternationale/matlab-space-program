classdef TestStagingPhysics < matlab.unittest.TestCase
    %TESTSTAGINGPHYSICS Separate ignition, separation and single-use parachute.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function separationDoesNotIgniteTheNextEngine(testCase)
            sim = TestStagingPhysics.launched();
            testCase.verifyEqual(sim.State.engineIgnited,[true;false]);
            sim.separateStage();
            testCase.verifyEqual(sim.State.stage,2);
            testCase.verifyEqual(sim.State.engineIgnited,false(2,1));
            fuel = sim.State.fuel(2);
            sim.step(.2,struct('sas','manual','throttle',1));
            testCase.verifyEqual(sim.State.fuel(2),fuel);
            tel = sim.telemetry(); testCase.verifyEqual(tel.thrust,0);
            sim.igniteEngine();
            testCase.verifyEqual(sim.State.engineIgnited,[false;true]);
            sim.step(.2,struct('sas','manual','throttle',.5));
            testCase.verifyLessThan(sim.State.fuel(2),fuel);
            tel = sim.telemetry(); testCase.verifyGreaterThan(tel.thrust,0);
        end

        function ignitionPreservesZeroThrottleAndDoesNotSpendFuel(testCase)
            sim = TestStagingPhysics.launched(); sim.separateStage();
            sim.step(.05,struct('sas','manual','throttle',0));
            fuel = sim.State.fuel;
            sim.igniteEngine();
            testCase.verifyEqual(sim.State.throttle,0);
            sim.step(.2,struct('sas','manual'));
            testCase.verifyEqual(sim.State.fuel,fuel);
            testCase.verifyTrue(sim.State.engineIgnited(2));
        end

        function playerCanDiscardAnUnignitedUpperStage(testCase)
            sim = TestStagingPhysics.launched();
            sim.separateStage(); sim.separateStage();
            testCase.verifyEqual(sim.State.stage,3);
            testCase.verifyEqual(sim.State.fuel,zeros(2,1));
            testCase.verifyEqual(sim.State.engineIgnited,false(2,1));
            sim.igniteEngine();
            testCase.verifyEqual(sim.State.engineIgnited,false(2,1));
        end

        function cuttingDeployedChuteIsImmediateAndIrreversibleInFlight(testCase)
            sim = TestStagingPhysics.returning();
            sim.deployChute(); sim.step(.2,struct('sas','manual','throttle',0));
            testCase.verifyTrue(sim.State.chute);
            testCase.verifyGreaterThan(sim.State.chuteFraction,0);
            sim.cutChute();
            testCase.verifyFalse(sim.State.chute);
            testCase.verifyEqual(sim.State.chuteFraction,0);
            testCase.verifyTrue(sim.State.chuteCut);
            sim.deployChute();
            testCase.verifyFalse(sim.State.chute);
            testCase.verifyTrue(contains(sim.State.message,"已切离"));
            sim.reset(); testCase.verifyFalse(sim.State.chuteCut);
        end

        function chuteCutRequiresDeploymentAndFlight(testCase)
            sim = TestStagingPhysics.returning();
            sim.cutChute(); testCase.verifyFalse(sim.State.chuteCut);
            sim.deployChute();
            saved = sim.exportState();
            saved.State.r = sim.World.Radius*saved.State.r/norm(saved.State.r);
            saved.State.phase = "landed";
            sim.restore(saved);
            sim.cutChute();
            testCase.verifyTrue(sim.State.chute);
            testCase.verifyFalse(sim.State.chuteCut);
        end

        function legacyIgnitionIsInferredButExplicitFalseIsPreserved(testCase)
            sim = msp.Simulation(); sim.loadScenario('orbit');
            saved = sim.exportState();
            legacy = saved;
            legacy.State = rmfield(legacy.State,{'engineIgnited','chuteCut'});
            sim.restore(legacy);
            testCase.verifyEqual(sim.State.engineIgnited,[false;true]);
            testCase.verifyFalse(sim.State.chuteCut);
            saved.State.engineIgnited(:) = false;
            sim.restore(saved);
            testCase.verifyEqual(sim.State.engineIgnited,false(2,1));
            invalid = saved; invalid.State.engineIgnited = [0;1];
            testCase.verifyError(@()sim.restore(invalid),'msp:InvalidSnapshot');
            testCase.verifyEqual(sim.exportState(),saved);
        end

        function emptyEngineCanBeIgnitedButCannotCreateThrust(testCase)
            sim = msp.Simulation(); sim.loadScenario('orbit');
            saved = sim.exportState();
            saved.State.engineIgnited(:) = false; saved.State.fuel(2) = 0;
            sim.restore(saved); sim.igniteEngine();
            testCase.verifyTrue(sim.State.engineIgnited(2));
            sim.step(.1,struct('sas','manual','throttle',1));
            tel = sim.telemetry();
            testCase.verifyEqual(tel.thrust,0);
            testCase.verifyEqual(sim.State.fuel,zeros(2,1));
            testCase.verifyEqual(sim.State.engineDeltaV,zeros(3,1));
        end

        function ascentAssistExplicitlyIgnitesAfterItsSeparation(testCase)
            sim = TestStagingPhysics.launched();
            saved = sim.exportState(); saved.State.fuel(1) = 0;
            sim.restore(saved);
            upperFuel = sim.State.fuel(2);
            sim.step(.2,struct('sas','ascent','throttle',1));
            testCase.verifyEqual(sim.State.stage,2);
            testCase.verifyEqual(sim.State.engineIgnited,[false;true]);
            testCase.verifyLessThan(sim.State.fuel(2),upperFuel);
        end
    end

    methods (Static,Access=private)
        function sim = launched()
            sim = msp.Simulation(); sim.launch();
            sim.step(1,struct('sas','hold','throttle',1));
        end

        function sim = returning()
            sim = msp.Simulation(); sim.loadScenario('return');
            saved = sim.exportState();
            saved.State.r = [sim.World.Radius+500;0;0];
            saved.State.v = cross([0;0;sim.World.RotationRate],saved.State.r)+[-10;0;0];
            sim.restore(saved);
        end
    end
end
