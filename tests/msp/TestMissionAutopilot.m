classdef TestMissionAutopilot < matlab.unittest.TestCase
    methods (TestClassSetup)
        function path(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function startAndControlsDoNotMoveTheVehicle(testCase)
            sim=msp.Simulation(); pilot=msp.MissionAutopilot(); before=sim.exportState();
            pilot.start(sim.snapshot(),testCase.mission('orbit_return','home'));
            output=pilot.update(sim.snapshot(),.05);
            testCase.verifyEqual(sim.exportState(),before);
            testCase.verifyEqual(output.Actions,"launch");
            testCase.verifyEqual(output.Controls.sas,"ascent");
            testCase.verifyEqual(output.Controls.throttle,1);
            testCase.verifyTrue(output.Active); testCase.verifyFalse(output.Completed);
        end

        function manualTakeoverCancelsCommandsAndPendingPlan(testCase)
            sim=testCase.defaultOrbit(); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission('land_body','lith'));
            pending=pilot.update(sim.snapshot(),.1);
            testCase.verifyTrue(pending.NeedsPlan); testCase.verifyEqual(pending.Warp,0);
            pilot.stop(); output=pilot.update(sim.snapshot(),.1);
            testCase.verifyFalse(output.Active); testCase.verifyFalse(output.NeedsPlan);
            testCase.verifyEqual(output.Controls.throttle,0); testCase.verifyEmpty(output.Actions);
        end

        function returnUsesAttitudeThenPhysicalDeorbitCommands(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission('orbit_return','home'));
            before=sim.exportState(); output=pilot.update(sim.snapshot(),.1);
            testCase.verifyEqual(output.Controls.sas,"retrograde");
            testCase.verifyEqual(output.Controls.throttle,0);
            testCase.verifyEqual(sim.exportState(),before);
            for k=1:150
                output=pilot.update(sim.snapshot(),.1); sim.step(.1,output.Controls);
                if output.Controls.throttle>0, break; end
            end
            testCase.verifyGreaterThan(output.Controls.throttle,0);
            testCase.verifyGreaterThan(norm(sim.State.engineDeltaV),0);
            testCase.verifyLessThan(sim.State.fuel(2),before.State.fuel(2));
        end

        function staleAndCancelledPlannerResultsCannotTakeControl(testCase)
            sim=testCase.defaultOrbit(); pilot=msp.MissionAutopilot(); snapshot=sim.snapshot();
            pilot.start(snapshot,testCase.mission('land_body','lith')); request=pilot.describe().Request;
            result=msp.MissionAutopilot.computePlan(snapshot,request);
            testCase.verifyTrue(result.Success);
            physical=sim.exportState(); moved=snapshot; moved.State.t=moved.State.t+.01;
            testCase.verifyFalse(pilot.acceptPlan(moved,result));
            changedFairing=snapshot; changedFairing.State.fairingJettisoned=~snapshot.State.fairingJettisoned;
            testCase.verifyFalse(pilot.acceptPlan(changedFairing,result));
            testCase.verifyTrue(pilot.describe().NeedsPlan);
            testCase.verifyTrue(pilot.acceptPlan(snapshot,result));
            testCase.verifyEqual(pilot.Phase,"burn");
            testCase.verifyEqual(sim.exportState(),physical);
            pilot.stop(); testCase.verifyFalse(pilot.acceptPlan(snapshot,result));
        end

        function wrongTargetLandingCannotCompleteTheMission(testCase)
            sim=testCase.defaultOrbit(); pilot=msp.MissionAutopilot(); snapshot=sim.snapshot();
            pilot.start(snapshot,testCase.mission('land_body','lith'));
            snapshot.State.phase="landed"; snapshot.State.contactBodyId="home";
            output=pilot.update(snapshot,.1);
            testCase.verifyTrue(output.Failed); testCase.verifyFalse(output.Completed);
            testCase.verifyEqual(output.Controls.throttle,0);
        end

        function correctTargetLandingAndStableOrbitAreObserved(testCase)
            sim=testCase.defaultOrbit(); pilot=msp.MissionAutopilot(); snapshot=sim.snapshot();
            pilot.start(snapshot,testCase.mission('orbit_body','home'));
            testCase.verifyTrue(pilot.Completed);
            pilot.start(snapshot,testCase.mission('land_body','lith'));
            snapshot.State.phase="landed"; snapshot.State.contactBodyId="lith";
            output=pilot.update(snapshot,0);
            testCase.verifyTrue(output.Completed); testCase.verifyFalse(output.Active);
            testCase.verifyEmpty(output.Actions);
        end

        function rewindAndUnsupportedStrategiesReleaseTheControls(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); sim.step(1); pilot=msp.MissionAutopilot();
            snapshot=sim.snapshot(); pilot.start(snapshot,testCase.mission('orbit_return','home'));
            earlier=snapshot; earlier.State.t=0;
            output=pilot.update(earlier,.1);
            testCase.verifyTrue(output.Failed); testCase.verifyEqual(output.Controls.throttle,0);
            testCase.verifyError(@()pilot.start(snapshot,testCase.mission('manual','home')), ...
                'msp:AutopilotUnavailable');
        end

        function separatedCapsuleInOrbitCannotPretendToReturn(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            snapshot.State.stage=3; snapshot.State.fuel(:)=0;
            pilot=msp.MissionAutopilot(); output=pilot.start(snapshot,testCase.mission('orbit_return','home'));
            testCase.verifyTrue(output.Failed); testCase.verifyFalse(output.Active);
            testCase.verifyEqual(output.Controls.throttle,0);
        end

        function transferTakeoverRequestsARealEncounterInsteadOfAscent(testCase)
            sim=testCase.defaultOrbit(); snapshot=sim.snapshot();
            snapshot.State.v=1.5*snapshot.State.v; snapshot.State.orbitAchieved=true;
            pilot=msp.MissionAutopilot(); output=pilot.start(snapshot,testCase.mission('land_body','lith'));
            testCase.verifyTrue(output.NeedsPlan);
            testCase.verifyEqual(output.Request.Kind,"approach");
            testCase.verifyEqual(output.Controls.throttle,0);
        end

        function transferSeparatesAnUnusedBoosterBeforePlanning(testCase)
            sim=testCase.defaultOrbit(); flight=sim.exportState();
            flight.State.stage=1; flight.State.fuel=[100;sim.Craft.Fuel2];
            flight.State.engineIgnited=[true;false];
            sim.importState(flight); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission('land_body','lith'));
            output=pilot.update(sim.snapshot(),.1);
            testCase.verifyEqual(output.Phase,"prepare-upper");
            testCase.verifyEqual(output.Actions,"separate");
            testCase.verifyFalse(output.NeedsPlan);
            sim.separateStage(); output=pilot.update(sim.snapshot(),.1);
            testCase.verifyEqual(sim.State.stage,2);
            testCase.verifyTrue(output.NeedsPlan);
            testCase.verifyEqual(output.Request.Kind,"departure");
        end
    end
    methods (Static,Access=private)
        function spec=mission(strategy,target)
            spec=struct('Strategy',string(strategy),'TargetId',string(target),'TargetPeriapsisAltitude',NaN);
        end
        function sim=defaultOrbit()
            sim=msp.Simulation(msp.WorldDefinition.flightWorld(loadTestSystem()));
            sim.loadScenario('orbit');
        end
    end
end
