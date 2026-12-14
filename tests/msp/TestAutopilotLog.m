classdef TestAutopilotLog < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function commandsDoNotPretendHardwareEventsAlreadyHappened(testCase)
            sim=msp.Simulation(); pilot=msp.MissionAutopilot();
            before=sim.exportState(); pilot.start(sim.snapshot(),testCase.mission());
            for k=1:20, pilot.update(sim.snapshot(),.1); end
            testCase.verifyNumElements(pilot.Log,1);
            testCase.verifyEqual(sim.exportState(),before);
            sim.launch(); sim.step(.1,struct('sas','ascent','throttle',1));
            pilot.update(sim.snapshot(),.1); log=pilot.Log;
            testCase.verifyTrue(any(contains(string({log.Message}),'离开发射台')));
            for k=1:20, pilot.update(sim.snapshot(),.1); end
            testCase.verifyEqual(pilot.Log,log,'Repeated frames must not flood the journal.');
            testCase.verifyTrue(all([pilot.Log.Time]>=0));
        end

        function actualTurnAndSeparationAreObserved(testCase)
            sim=msp.Simulation(); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission()); sim.launch();
            for k=1:100
                sim.step(.5,struct('sas','ascent','throttle',1));
                pilot.update(sim.snapshot(),.1);
                if any(contains(string({pilot.Log.Message}),'程序转弯')), break; end
            end
            testCase.verifyTrue(any(contains(string({pilot.Log.Message}),'程序转弯')));
            sim.separateStage(); sim.igniteEngine(); pilot.update(sim.snapshot(),.1);
            messages=string({pilot.Log.Message});
            testCase.verifyTrue(any(contains(messages,'一级分离确认')));
            testCase.verifyTrue(any(contains(messages,'第 2 级发动机点火确认')));
        end

        function ignitionDoesNotImplyLiftoffOrUpperStageThrust(testCase)
            sim=msp.Simulation(msp.defaultWorld(),struct('Thrust1',1));
            pilot=msp.MissionAutopilot(); pilot.start(sim.snapshot(),testCase.mission());
            sim.launch(); pilot.update(sim.snapshot(),0);
            sim.step(1,struct('sas','ascent','throttle',1)); pilot.update(sim.snapshot(),.1);
            testCase.verifyEqual(sim.State.phase,"pad");
            messages=string({pilot.Log.Message});
            testCase.verifyTrue(any(contains(messages,'点火确认')));
            testCase.verifyFalse(any(contains(messages,'离架确认')));
            sim=msp.Simulation(); pilot.start(sim.snapshot(),testCase.mission());
            sim.launch(); sim.step(1,struct('sas','hold','throttle',1));
            pilot.update(sim.snapshot(),.1); sim.separateStage(); pilot.update(sim.snapshot(),.1);
            messages=string({pilot.Log.Message});
            testCase.verifyFalse(sim.State.engineIgnited(2));
            testCase.verifyTrue(any(contains(messages,'一级分离确认')));
            testCase.verifyFalse(any(contains(messages,'第 2 级发动机点火确认')));
            testCase.verifyFalse(any(contains(messages,'上面级接管推进')));
        end

        function takeoverRetainsJournalAndNewExecutionStartsFresh(testCase)
            sim=msp.Simulation(); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission()); pilot.stop('已手动接管。');
            log=pilot.Log; testCase.verifyNumElements(log,2);
            testCase.verifyEqual(log(end).Message,"已手动接管。");
            pilot.stop(); pilot.update(sim.snapshot(),0);
            testCase.verifyEqual(pilot.Log,log);
            testCase.verifyEqual(pilot.describe().Log,log);
            pilot.start(sim.snapshot(),testCase.mission());
            testCase.verifyNumElements(pilot.Log,1);
            pilot.clearLog(); testCase.verifyEmpty(pilot.describe().Log);
        end

        function touchdownUsesContactSpeedAndDoesNotInventSuccess(testCase)
            sim=msp.Simulation(); pilot=msp.MissionAutopilot();
            pilot.start(sim.snapshot(),testCase.mission());
            snapshot=sim.snapshot(); snapshot.State.t=500;
            snapshot.State.phase="landed"; snapshot.State.contactBodyId="home";
            snapshot.State.impactSpeed=4.25; snapshot.Telemetry.surfaceSpeed=0;
            pilot.update(snapshot,0);
            messages=string({pilot.Log.Message});
            testCase.verifyTrue(any(contains(messages,'4.25 m/s')));
            testCase.verifyTrue(pilot.Completed);
            testCase.verifyEqual(pilot.Log(end).Time,500);
            pilot.start(sim.snapshot(),testCase.mission());
            snapshot.State.phase="crashed"; pilot.update(snapshot,0);
            testCase.verifyEqual(pilot.Log(end).Kind,"warning");
            testCase.verifyFalse(any(string({pilot.Log.Kind})=="complete"));
        end

        function stalePlanningCannotPublishALoggedNode(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world); sim.loadScenario('orbit');
            pilot=msp.MissionAutopilot(); snapshot=sim.snapshot(); mission=testCase.mission();
            mission.Strategy="orbit_body"; mission.TargetId="lith";
            pilot.start(snapshot,mission);
            result=msp.MissionAutopilot.computePlan(snapshot,pilot.Request);
            testCase.assertTrue(result.Success,result.Status); before=pilot.Log;
            stale=result; stale.Token=result.Token-1;
            testCase.verifyFalse(pilot.acceptPlan(snapshot,stale));
            testCase.verifyEqual(pilot.Log,before);
            testCase.verifyTrue(pilot.acceptPlan(snapshot,result));
            testCase.verifyTrue(contains(pilot.Log(end).Message,'转移注入节点就绪'));
            testCase.verifyTrue(contains(pilot.Log(end).Message,'Δv'));
            log=pilot.Log;
            pilot.preview(snapshot); pilot.describe();
            testCase.verifyEqual(pilot.Log,log,'Read-only UI queries must not add log events.');
        end
    end
    methods (Static,Access=private)
        function mission=mission()
            mission=struct('Strategy',"orbit_return",'TargetId',"home",'TargetPeriapsisAltitude',NaN);
        end
    end
end
