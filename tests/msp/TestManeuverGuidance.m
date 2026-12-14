classdef TestManeuverGuidance < matlab.unittest.TestCase
    %TESTMANEUVERGUIDANCE Guidance observes engine impulse, never flies a burn.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function buildingAndDescribingDoNotModifyTheFlight(testCase)
            sim=TestManeuverGuidance.orbit();
            original=sim.exportState();
            guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),30,[20;5;2]);
            vm=guide.describe(sim.snapshot());
            testCase.verifyEqual(sim.exportState(),original);
            testCase.verifyTrue(vm.HasPlan);
            testCase.verifyEqual(vm.RemainingDV,norm([20;5;2]),'AbsTol',1e-10);
            testCase.verifyEqual(vm.TimeToNode,30);
            previous=guide.Plan;
            guide.markDraft();
            testCase.verifyError(@()guide.build(sim.snapshot(),30,[2001;0;0]),'msp:InvalidManeuver');
            testCase.verifyEqual(guide.Plan,previous);
            testCase.verifyTrue(guide.Dirty);
        end

        function gravityChangesVelocityWithoutDeliveringManeuverDeltaV(testCase)
            sim=TestManeuverGuidance.orbit();
            guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),30,[20;0;0]);
            originalVelocity=sim.State.v;
            sim.step(5,struct('sas','manual','throttle',0));
            vm=guide.describe(sim.snapshot());
            testCase.verifyGreaterThan(norm(sim.State.v-originalVelocity),1);
            testCase.verifyEqual(vm.DeliveredDV,0,'AbsTol',1e-12);
            testCase.verifyEqual(vm.RemainingDV,20,'AbsTol',1e-10);
            testCase.verifyEqual(vm.TimeToNode,25,'AbsTol',1e-9);
        end

        function actualEngineCounterProvidesSignedDeliveredImpulse(testCase)
            sim=TestManeuverGuidance.orbit();
            guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),0,[20;0;0]);
            sim.step(.2,struct('sas','manual','throttle',.2));
            snapshot=sim.snapshot();
            vm=guide.describe(snapshot);
            delivered=snapshot.State.engineDeltaV-guide.Baseline;
            expected=dot(delivered,guide.Plan.DeltaVelocity/guide.Plan.DeltaVRequired);
            testCase.verifyGreaterThan(vm.DeliveredDV,0);
            testCase.verifyEqual(vm.DeliveredDV,expected,'AbsTol',1e-12);
            testCase.verifyEqual(vm.RemainingVector,guide.Plan.DeltaVelocity-delivered,'AbsTol',1e-12);
            testCase.verifyLessThan(vm.RemainingDV,20);
            testCase.verifyEqual(vm.Phase,"burn");
        end

        function wrongDirectionBurnIncreasesTheResidual(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),0,[20;0;0]);
            snapshot=sim.snapshot();
            snapshot.State.engineDeltaV=guide.Baseline-3*guide.Plan.DeltaVelocity/20;
            vm=guide.describe(snapshot);
            testCase.verifyEqual(vm.DeliveredDV,-3,'AbsTol',1e-10);
            testCase.verifyEqual(vm.RemainingDV,23,'AbsTol',1e-10);
            testCase.verifyTrue(contains(vm.Warning,"增加"));
        end

        function draftStageChangeAtmosphereAndExpirationStopAlignment(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),10,[20;0;0]);
            guide.markDraft();
            draft=guide.describe(sim.snapshot());
            testCase.verifyEqual(draft.Phase,"draft");
            testCase.verifyFalse(draft.CanAlign);
            testCase.verifyEmpty(draft.TargetDirection);
            guide.build(sim.snapshot(),10,[20;0;0]);
            snapshot=sim.snapshot(); snapshot.State.stage=3;
            changed=guide.describe(snapshot);
            testCase.verifyEqual(changed.Phase,"invalid");
            testCase.verifyTrue(contains(changed.Status,"分级"));
            testCase.verifyTrue(changed.HasPlan);
            testCase.verifyEmpty(changed.TargetDirection);
            snapshot=sim.snapshot();
            snapshot.State.r=[snapshot.World.Radius+snapshot.World.AtmosphereHeight-1;0;0];
            atmospheric=guide.describe(snapshot);
            testCase.verifyEqual(atmospheric.Phase,"invalid");
            testCase.verifyFalse(atmospheric.CanAlign);
            snapshot=sim.snapshot();
            snapshot.State.t=guide.Plan.Epoch+max(60,3*guide.Plan.BurnSecondsEstimate)+1;
            expired=guide.describe(snapshot);
            testCase.verifyEqual(expired.Phase,"invalid");
            testCase.verifyTrue(contains(expired.Status,"错过"));
        end

        function completionAndZeroPlansNeverChangeThrottleOrIgnition(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),10,[20;0;0]);
            snapshot=sim.snapshot();
            snapshot.State.engineDeltaV=guide.Baseline+guide.Plan.DeltaVelocity;
            snapshot.State.throttle=.6; snapshot.Telemetry.thrust=15000;
            before=snapshot;
            vm=guide.describe(snapshot);
            testCase.verifyEqual(vm.Phase,"complete");
            testCase.verifyEmpty(vm.TargetDirection);
            testCase.verifyFalse(vm.CanAlign);
            testCase.verifyEqual(vm.BurnSeconds,0);
            testCase.verifyEqual(snapshot,before);
            testCase.verifyTrue(contains(vm.Status,"自行关闭"));
            guide.build(sim.snapshot(),10,[0;0;0]);
            zero=guide.describe(sim.snapshot());
            testCase.verifyEqual(zero.Phase,"complete");
            testCase.verifyEmpty(zero.TargetDirection);
            testCase.verifyFalse(zero.CanAlign);
        end

        function capsuleMayPointAtANodeButCannotSupplyABurn(testCase)
            sim=TestManeuverGuidance.orbit();
            sim.separateStage();
            guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),30,[-20;0;0]);
            vm=guide.describe(sim.snapshot());
            testCase.verifyTrue(vm.CanAlign);
            testCase.verifyFalse(vm.EngineAvailable);
            testCase.verifyFalse(vm.EnoughFuel);
            testCase.verifyEqual(vm.BurnSeconds,Inf);
            testCase.verifyTrue(contains(vm.Warning,"主发动机"));
            testCase.verifyEqual(norm(vm.TargetDirection),1,'AbsTol',1e-12);
        end

        function smallManeuverNeedsActualCompletion(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),10,[.2;0;0]);
            snapshot=sim.snapshot();
            initial=guide.describe(snapshot);
            testCase.verifyNotEqual(initial.Phase,"complete");
            snapshot.State.engineDeltaV=guide.Baseline+.5*guide.Plan.DeltaVelocity;
            half=guide.describe(snapshot);
            testCase.verifyNotEqual(half.Phase,"complete");
            testCase.verifyEqual(half.RemainingDV,.1,'AbsTol',1e-10);
            snapshot.State.engineDeltaV=guide.Baseline+guide.Plan.DeltaVelocity;
            snapshot.State.t=guide.Plan.Epoch+100;
            done=guide.describe(snapshot);
            testCase.verifyEqual(done.Phase,"complete");
        end

        function editingAfterPartialBurnKeepsOnlyRemainingImpulse(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),60,[100;0;0]);
            snapshot=sim.snapshot(); epoch=guide.Plan.Epoch;
            snapshot.State.engineDeltaV=guide.Baseline+.4*guide.Plan.DeltaVelocity;
            before=guide.describe(snapshot); physical=snapshot;
            guide.rebaseRemaining(snapshot);
            after=guide.describe(snapshot);
            testCase.verifyEqual(after.RemainingVector,before.RemainingVector,'AbsTol',1e-9);
            testCase.verifyEqual(guide.Plan.DeltaVRequired,60,'AbsTol',1e-9);
            testCase.verifyEqual(guide.Plan.Epoch,epoch);
            testCase.verifyEqual(snapshot,physical);
            snapshot.State.t=epoch+1;
            testCase.verifyError(@()guide.rebaseRemaining(snapshot),'msp:PlanUnavailable');
        end

        function clearingRemovesPlanAndDraftWithoutResettingFlight(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),10,[20;0;0]); guide.markDraft();
            original=sim.exportState(); guide.clear();
            vm=guide.describe(sim.snapshot());
            testCase.verifyFalse(vm.HasPlan);
            testCase.verifyFalse(guide.Dirty);
            testCase.verifyEmpty(vm.TargetDirection);
            testCase.verifyEqual(sim.exportState(),original);
        end

        function thrustChangesBurnEstimateWithoutChangingNodeCountdown(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            guide.build(sim.snapshot(),60,[100;0;0]);
            snapshot=sim.snapshot();
            coasting=guide.describe(snapshot);
            snapshot.Telemetry.thrust=snapshot.Craft.Thrust2;
            full=guide.describe(snapshot);
            snapshot.Telemetry.thrust=snapshot.Craft.Thrust2/2;
            half=guide.describe(snapshot);
            testCase.verifyEqual(coasting.BurnEstimateMode,"full");
            testCase.verifyEqual(full.BurnEstimateMode,"current");
            testCase.verifyEqual(half.BurnEstimateMode,"current");
            testCase.verifyEqual(half.BurnSeconds,2*full.BurnSeconds,'AbsTol',1e-10);
            testCase.verifyEqual(coasting.BurnSeconds,full.BurnSeconds,'AbsTol',1e-10);
            testCase.verifyEqual([coasting.TimeToNode full.TimeToNode half.TimeToNode],[60 60 60]);
            testCase.verifyEqual([coasting.RemainingDV full.RemainingDV half.RemainingDV],[100 100 100], ...
                'AbsTol',1e-10);
        end

        function actualPartialBurnReducesMassImpulseAndRemainingDuration(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            % The practice craft initially points along the zero-delay node.
            % Manual attitude leaves this direction fixed during the burn.
            guide.build(sim.snapshot(),0,[100;0;0]);
            initial=sim.snapshot();
            initial.Telemetry.thrust=initial.Craft.Thrust2/2;
            before=guide.describe(initial);
            elapsed=1.25;
            sim.step(elapsed,struct('sas','manual','throttle',.5));
            burned=sim.snapshot(); after=guide.describe(burned);
            testCase.verifyLessThan(burned.Telemetry.mass,initial.Telemetry.mass);
            testCase.verifyLessThan(burned.State.fuel(2),initial.State.fuel(2));
            testCase.verifyGreaterThan(after.DeliveredDV,0);
            testCase.verifyLessThan(after.RemainingDV,before.RemainingDV);
            testCase.verifyEqual(after.BurnEstimateMode,"current");
            % At constant aligned thrust, elapsed burn time plus the updated
            % remaining time must recover the original physical duration.
            testCase.verifyEqual(after.BurnSeconds+elapsed,before.BurnSeconds,'AbsTol',1e-7);
            testCase.verifyEqual(after.TimeToNode,-elapsed,'AbsTol',1e-10);
            sim.step(.1,struct('sas','manual','throttle',0));
            coast=guide.describe(sim.snapshot());
            testCase.verifyEqual(coast.BurnEstimateMode,"full");
            testCase.verifyEqual(coast.RemainingDV,after.RemainingDV,'AbsTol',1e-10);
            testCase.verifyEqual(coast.BurnSeconds,after.BurnSeconds/2,'AbsTol',1e-7);
            testCase.verifyEqual(coast.TimeToNode,-elapsed-.1,'AbsTol',1e-10);
        end

        function nodeCountdownDoesNotOfferIgnitionTimingAdvice(testCase)
            sim=TestManeuverGuidance.orbit(); guide=msp.ManeuverGuidance();
            empty=guide.describe(sim.snapshot());
            testCase.verifyFalse(isfield(empty,'IgnitionIn'));
            guide.build(sim.snapshot(),10,[20;0;0]);
            for amount=[15 20]
                snapshot=sim.snapshot();
                snapshot.State.engineDeltaV=guide.Baseline+amount*guide.Plan.DeltaVelocity/20;
                for offset=[0 max(60,3*guide.Plan.BurnSecondsEstimate)+10]
                    snapshot.State.t=guide.Plan.Epoch+offset;
                    for thrust=[0 1000]
                        snapshot.Telemetry.thrust=thrust;
                        vm=guide.describe(snapshot);
                        testCase.verifyEqual(vm.TimeToNode,-offset,'AbsTol',1e-10);
                        testCase.verifyFalse(isfield(vm,'IgnitionIn'));
                        testCase.verifyFalse(any(contains(vm.Warning+" "+vm.Status, ...
                            ["时机偏离","居中点火","点火倒计时"])));
                    end
                end
            end
        end
    end

    methods (Static,Access=private)
        function sim=orbit()
            sim=msp.Simulation(); sim.loadScenario('orbit');
        end
    end
end
