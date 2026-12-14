classdef TestAutopilotPreview < matlab.unittest.TestCase
    properties (Access=private)
        InitialFlight
        PlanningResult
        Mission
    end
    methods (TestClassSetup)
        function prepareFlight(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world); sim.loadScenario('orbit');
            % A nonzero historical engine counter must not be subtracted
            % from a newly accepted automatic maneuver.
            sim.step(.4,struct('sas',"hold",'throttle',.2));
            testCase.assertGreaterThan(norm(sim.State.engineDeltaV),0);
            testCase.Mission=struct('Strategy',"land_body",'TargetId',"lith", ...
                'TargetPeriapsisAltitude',NaN);
            pilot=msp.MissionAutopilot(); snapshot=sim.snapshot();
            pilot.start(snapshot,testCase.Mission);
            result=msp.MissionAutopilot.computePlan(snapshot,pilot.Request);
            testCase.assertTrue(result.Success,result.Status);
            testCase.InitialFlight=sim.exportState();
            testCase.PlanningResult=result;
        end
    end
    methods (Test)
        function futureNodeKeepsItsOriginalMarkerAndDoesNotChangeExecution(testCase)
            [sim,pilot]=testCase.readyPilot(60);
            physical=sim.exportState(); before=pilot.describe(); snapshot=sim.snapshot();
            [plan,forecast]=pilot.preview(snapshot);
            testCase.verifyEqual(plan,before.Plan);
            testCase.verifyGreaterThan(plan.Epoch,snapshot.State.t);
            testCase.verifyEqual(forecast.EffectiveEpoch,plan.Epoch);
            testCase.verifyEqual(forecast.OriginalEpoch,plan.Epoch);
            testCase.verifyEqual(forecast.Position,plan.Position);
            testCase.verifyEqual(forecast.PreVelocity,plan.PreVelocity);
            testCase.verifyEqual(forecast.DeltaVelocity,plan.DeltaVelocity);
            testCase.verifyEqual(forecast.Components,plan.Components,'AbsTol',1e-10);
            testCase.verifyEqual(forecast.QueueIndex,1);
            testCase.verifyEqual(pilot.describe(),before);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function partialBurnForecastStartsNowAndUsesOnlyTheRemainingImpulse(testCase)
            [sim,pilot]=testCase.readyPilot(.1);
            original=pilot.Plan; baseline=sim.State.engineDeltaV;
            sim.step(.5,struct('sas',"hold",'throttle',.3));
            snapshot=sim.snapshot(); physical=sim.exportState(); before=pilot.describe();
            delivered=snapshot.State.engineDeltaV-baseline;
            testCase.assertGreaterThan(norm(delivered),0);
            testCase.assertGreaterThan(snapshot.State.t,original.Epoch);
            [plan,forecast]=pilot.preview(snapshot);
            remaining=original.DeltaVelocity-delivered;
            testCase.verifyEqual(plan,original);
            testCase.verifyEqual(forecast.DeltaVelocity,remaining,'AbsTol',1e-12);
            testCase.verifyEqual(forecast.DeltaVRequired,norm(remaining),'AbsTol',1e-12);
            testCase.verifyEqual(forecast.Components,original.Basis'*remaining,'AbsTol',1e-12);
            testCase.verifyEqual(forecast.EffectiveEpoch,snapshot.State.t);
            testCase.verifyEqual(forecast.OriginalEpoch,original.Epoch);
            testCase.verifyEqual(forecast.Position,snapshot.State.r);
            testCase.verifyEqual(forecast.PreVelocity,snapshot.State.v);
            route=msp.ManeuverRoute.build(snapshot,forecast,[],struct('Horizon',120,'MaxSamples',129));
            testCase.verifyEqual(route.Nodes.Epoch,snapshot.State.t);
            testCase.verifyEqual(route.Nodes.OriginalEpoch,original.Epoch);
            testCase.verifyEqual(route.Nodes.Position,snapshot.State.r);
            testCase.verifyEqual(route.Nodes.PostVelocity,snapshot.State.v+remaining);
            testCase.verifyEqual(pilot.describe(),before);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function pendingAndCancelledPlansHaveNoMapPreview(testCase)
            sim=testCase.makeSimulation(); pilot=msp.MissionAutopilot(); snapshot=sim.snapshot();
            pilot.start(snapshot,testCase.Mission);
            testCase.verifyTrue(pilot.describe().NeedsPlan);
            [plan,forecast]=pilot.preview(snapshot);
            testCase.verifyEmpty(plan); testCase.verifyEmpty(forecast);
            testCase.assertTrue(pilot.acceptPlan(snapshot,testCase.resultWithNode(snapshot,60)));
            [plan,forecast]=pilot.preview(snapshot);
            testCase.verifyNotEmpty(plan); testCase.verifyNotEmpty(forecast);
            pilot.stop();
            [plan,forecast]=pilot.preview(snapshot);
            testCase.verifyEmpty(plan); testCase.verifyEmpty(forecast);
            testCase.verifyEmpty(pilot.Plan);
        end

        function completedAndFailedFlightsClearTheNode(testCase)
            for phase=["landed","crashed"]
                [sim,pilot]=testCase.readyPilot(60); snapshot=sim.snapshot();
                snapshot.State.phase=phase; snapshot.State.contactBodyId="lith";
                pilot.update(snapshot,0);
                testCase.verifyFalse(pilot.Active);
                testCase.verifyEqual(pilot.Completed,phase=="landed");
                testCase.verifyEqual(pilot.Failed,phase=="crashed");
                [plan,forecast]=pilot.preview(snapshot);
                testCase.verifyEmpty(plan); testCase.verifyEmpty(forecast);
                testCase.verifyEmpty(pilot.Plan);
            end
        end
    end
    methods (Access=private)
        function sim=makeSimulation(testCase)
            flight=testCase.InitialFlight;
            sim=msp.Simulation(flight.World,flight.Craft); sim.importState(flight);
        end

        function [sim,pilot]=readyPilot(testCase,delay)
            sim=testCase.makeSimulation(); snapshot=sim.snapshot();
            pilot=msp.MissionAutopilot(); pilot.start(snapshot,testCase.Mission);
            testCase.assertTrue(pilot.acceptPlan(snapshot,testCase.resultWithNode(snapshot,delay)));
            testCase.assertEqual(pilot.Phase,"burn");
        end

        function result=resultWithNode(testCase,snapshot,delay)
            % Retain the real planner's request token and state signature;
            % a short deterministic burn makes timing checks inexpensive.
            result=testCase.PlanningResult;
            result.Plan=msp.ManeuverPlanner.create(snapshot,delay,[80;5;2]);
        end
    end
end
