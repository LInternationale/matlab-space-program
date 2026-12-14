classdef TestStagingSequence < matlab.unittest.TestCase
    %TESTSTAGINGSEQUENCE Hardware queue follows state, not mission milestones.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function queueFollowsIgnitionSeparationAndChuteStates(testCase)
            sim=msp.Simulation(); snapshot=sim.snapshot();
            snapshot.State.engineIgnited=false(2,1); snapshot.State.chuteCut=false;
            expected=["ignite1","separate1","ignite2","separate2","chute","cutchute"];
            for index=1:6
                switch index
                    case 2
                        snapshot.State.launched=true; snapshot.State.engineIgnited(1)=true;
                        snapshot.State.phase="flight";
                    case 3
                        snapshot.State.stage=2; snapshot.State.fuel(1)=0;
                    case 4
                        snapshot.State.engineIgnited(2)=true;
                    case 5
                        snapshot.State.stage=3; snapshot.State.fuel(:)=0;
                        snapshot.Telemetry.altitude=1000; snapshot.Telemetry.surfaceSpeed=60;
                        snapshot.Telemetry.dynamicPressure=2000;
                    case 6
                        snapshot.State.chute=true; snapshot.State.chuteFraction=.5;
                end
                before=snapshot;
                sequence=msp.StagingSequence.describe(snapshot);
                testCase.verifyEqual(sequence.NextAction,expected(index));
                testCase.verifyEqual(sequence.NextIndex,index);
                testCase.verifyTrue(sequence.CanAdvance);
                testCase.verifyEqual(sum([sequence.Rows.State]=="current"),1);
                testCase.verifyEqual(sum([sequence.Rows.Available]),1);
                testCase.verifyEqual(sum([sequence.Rows.State]=="done"),index-1);
                testCase.verifyEqual(snapshot,before,'Description must not mutate physical state.');
            end
        end

        function separationWaitsForActualLiftoff(testCase)
            sim=msp.Simulation(); snapshot=sim.snapshot();
            snapshot.State.launched=true; snapshot.State.engineIgnited=[true;false];
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"separate1");
            testCase.verifyFalse(sequence.CanAdvance);
            testCase.verifyTrue(contains(sequence.Reason,"离开发射台"));
            snapshot.State.phase="flight";
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyTrue(sequence.CanAdvance);
            testCase.verifyFalse(snapshot.State.orbitAchieved);
        end

        function unignitedSecondStageIsNotAutomaticallySkipped(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            snapshot.State.engineIgnited=[true;false];
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"ignite2");
            testCase.verifyTrue(sequence.CanAdvance);
            snapshot.State.engineIgnited(2)=true;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"separate2");
        end

        function emptyFuelIgnitionRemainsAnAdvisoryTrial(testCase)
            sim=msp.Simulation(); snapshot=sim.snapshot(); snapshot.State.fuel(:)=0;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"ignite1");
            testCase.verifyTrue(sequence.CanAdvance);
            testCase.verifyTrue(contains(sequence.Reason,"燃料为空"));
            snapshot.State.phase="flight"; snapshot.State.launched=true;
            snapshot.State.stage=2; snapshot.State.engineIgnited=[true;false];
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"ignite2");
            testCase.verifyTrue(sequence.CanAdvance);
            testCase.verifyTrue(contains(sequence.Reason,"燃料为空"));
        end

        function parachuteEnvelopeMatchesExistingPhysicalLimits(testCase)
            sim=msp.Simulation(); sim.loadScenario('return'); snapshot=sim.snapshot();
            snapshot.State.chuteCut=false; snapshot.State.chute=false;
            cases=[8000 450 20000 1;8000.1 450 20000 0;8000 450.1 20000 0;8000 450 20000.1 0];
            for k=1:size(cases,1)
                snapshot.Telemetry.altitude=cases(k,1);
                snapshot.Telemetry.surfaceSpeed=cases(k,2);
                snapshot.Telemetry.dynamicPressure=cases(k,3);
                sequence=msp.StagingSequence.describe(snapshot);
                testCase.verifyEqual(sequence.NextAction,"chute");
                testCase.verifyEqual(sequence.CanAdvance,logical(cases(k,4)));
            end
            snapshot.World.AtmosphereHeight=0;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyFalse(sequence.CanAdvance);
            testCase.verifyTrue(contains(sequence.Reason,"没有大气"));
        end

        function cutParachuteNeverOffersRedeployment(testCase)
            sim=msp.Simulation(); sim.loadScenario('return'); snapshot=sim.snapshot();
            snapshot.State.chute=true; snapshot.State.chuteCut=false;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"cutchute");
            testCase.verifyTrue(sequence.CanAdvance);
            testCase.verifyTrue(contains(sequence.Reason,"不可撤销"));
            snapshot.State.chute=false; snapshot.State.chuteFraction=0; snapshot.State.chuteCut=true;
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"none");
            testCase.verifyFalse(sequence.CanAdvance);
            testCase.verifyTrue(all([sequence.Rows.State]=="done"));
        end

        function terminalFlightDisablesEveryAction(testCase)
            sim=msp.Simulation(); sim.loadScenario('return'); snapshot=sim.snapshot();
            snapshot.State.chute=true;
            for phase=["landed","crashed"]
                snapshot.State.phase=phase;
                sequence=msp.StagingSequence.describe(snapshot);
                testCase.verifyEqual(sequence.NextAction,"none");
                testCase.verifyFalse(sequence.CanAdvance);
                testCase.verifyFalse(any([sequence.Rows.Available]));
                testCase.verifyFalse(any([sequence.Rows.State]=="current"));
            end
        end

        function legacySnapshotInfersOnlyItsCurrentHardwareState(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            if isfield(snapshot.State,'engineIgnited')
                snapshot.State=rmfield(snapshot.State,'engineIgnited');
            end
            if isfield(snapshot.State,'chuteCut')
                snapshot.State=rmfield(snapshot.State,'chuteCut');
            end
            sequence=msp.StagingSequence.describe(snapshot);
            testCase.verifyEqual(sequence.NextAction,"separate2");
            testCase.verifyFalse(snapshot.State.orbitAchieved);
        end
    end
end
