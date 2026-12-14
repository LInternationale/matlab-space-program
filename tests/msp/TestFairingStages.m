classdef TestFairingStages < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function ordinaryCapsuleRetainsItsSixStageQueue(testCase)
            sim=msp.Simulation(); sequence=msp.StagingSequence.describe(sim.snapshot());
            testCase.verifyNumElements(sequence.Rows,6);
            testCase.verifyFalse(any([sequence.Rows.Action]=="fairing"));
        end

        function fairingFollowsUpperStageIgnitionAndCanBeShedManually(testCase)
            snapshot=testCase.landerOrbit(); snapshot.State.fairingJettisoned=false;
            snapshot.State.engineIgnited(2)=false;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual([sequence.Rows.Action], ...
                ["ignite1","separate1","ignite2","fairing","separate2","chute","cutchute"]);
            testCase.verifyEqual(sequence.NextAction,"ignite2");
            snapshot.State.engineIgnited(2)=true;
            snapshot.Telemetry.environmentAltitude=1000; snapshot.Telemetry.dynamicPressure=50000;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"fairing");
            testCase.verifyTrue(sequence.CanAdvance,'Manual jettison remains a player decision.');
            snapshot.State.fairingJettisoned=true;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"separate2");
            testCase.verifyEqual(sequence.Rows(4).State,"done");
        end

        function earlyAutomaticJettisonDoesNotSkipBoosterSeparation(testCase)
            snapshot=testCase.landerOrbit(); snapshot.State.stage=1;
            snapshot.State.engineIgnited(2)=false; snapshot.State.fairingJettisoned=true;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"separate1");
            testCase.verifyEqual(sequence.Rows(4).State,"done");
            testCase.verifyEqual(sum([sequence.Rows.State]=="current"),1);
        end

        function automaticJettisonRetainsAscentCommandsAndWaitsForThinAir(testCase)
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install()); sim.launch();
            sim.step(.1,struct('sas',"ascent",'throttle',1)); snapshot=sim.snapshot();
            pilot=msp.MissionAutopilot();
            pilot.start(snapshot,testCase.mission('orbit_return','home'));
            snapshot.Telemetry.environmentAltitude=snapshot.Telemetry.environmentAtmosphereHeight+1;
            snapshot.Telemetry.dynamicPressure=101;
            output=pilot.update(snapshot,.1); testCase.verifyFalse(any(output.Actions=="fairing"));
            snapshot.Telemetry.dynamicPressure=0; before=snapshot;
            output=pilot.update(snapshot,.1);
            testCase.verifyTrue(any(output.Actions=="fairing"));
            testCase.verifyEqual(output.Controls.sas,"ascent");
            testCase.verifyEqual(output.Controls.throttle,1);
            testCase.verifyEqual(snapshot,before);
        end

        function pendingPredictionWaitsForActualJettison(testCase)
            snapshot=testCase.landerOrbit(); snapshot.State.fairingJettisoned=false;
            pilot=msp.MissionAutopilot(); pilot.start(snapshot,testCase.mission('land_body','lith'));
            output=pilot.update(snapshot,.1);
            testCase.verifyEqual(output.Actions,"fairing");
            testCase.verifyFalse(output.NeedsPlan);
            testCase.verifyGreaterThan(output.MaxStepSeconds,0);
            snapshot.State.fairingJettisoned=true;
            output=pilot.update(snapshot,.1);
            testCase.verifyTrue(output.NeedsPlan);
            testCase.verifyEqual(output.Request.Kind,"departure");
            testCase.verifyEmpty(output.Actions);
        end
    end

    methods (Static,Access=private)
        function snapshot=landerOrbit()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            snapshot=sim.snapshot();
        end
        function value=mission(strategy,target)
            value=struct('Strategy',string(strategy),'TargetId',string(target), ...
                'TargetPeriapsisAltitude',NaN);
        end
    end
end
