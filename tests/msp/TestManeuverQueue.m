classdef TestManeuverQueue < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function downstreamNodeStartsAfterEarlierImpulse(testCase)
            sim=TestManeuverQueue.orbit(); before=sim.exportState(); snapshot=sim.snapshot();
            queue=msp.ManeuverQueue(); queue.build(snapshot,60,[100;10;20]);
            queue.append(snapshot,180,[-20;5;-5]);
            first=queue.Plans{1}; second=queue.Plans{2};
            [position,velocity]=msp.ManeuverPlanner.propagate(first.Position, ...
                first.PreVelocity+first.DeltaVelocity,snapshot.World.Mu,120);
            testCase.verifyEqual(second.Position,position,'AbsTol',1e-6);
            testCase.verifyEqual(second.PreVelocity,velocity,'AbsTol',1e-8);
            testCase.verifyEqual(second.SourceEpoch,first.Epoch);
            testCase.verifyLessThan(second.FuelAvailable,snapshot.State.fuel(2));
            testCase.verifyEqual(queue.SelectedIndex,2);
            testCase.verifyEqual(queue.ExecutionIndex,1);
            testCase.verifyEqual(queue.Plan,second);
            testCase.verifyEqual(queue.ExecutionPlan,first);
            testCase.verifyEqual(sim.exportState(),before);
            selected=queue.describeSelected(snapshot); execution=queue.describe(snapshot);
            testCase.verifyEqual(selected.Phase,"queued");
            testCase.verifyEqual(selected.TimeToNode,180);
            testCase.verifyFalse(selected.CanAlign);
            testCase.verifyEqual(execution.TimeToNode,60);
        end

        function editingEarlierNodePreservesLaterEpochAndLocalComponents(testCase)
            sim=TestManeuverQueue.orbit(); snapshot=sim.snapshot(); queue=msp.ManeuverQueue();
            queue.build(snapshot,60,[80;0;0]); queue.append(snapshot,180,[10;20;5]);
            old=queue.Plans{2}; queue.select(1);
            queue.build(snapshot,60,[150;15;10]);
            changed=queue.Plans{2};
            testCase.verifyEqual(changed.Epoch,old.Epoch);
            testCase.verifyEqual(changed.Components,old.Components);
            testCase.verifyGreaterThan(norm(changed.Position-old.Position),100);
            testCase.verifyGreaterThan(norm(changed.Basis-old.Basis),1e-4);
            testCase.verifyEqual(queue.Baseline,snapshot.State.engineDeltaV);
        end

        function failedBoundaryOrOrderingEditIsAtomic(testCase)
            sim=TestManeuverQueue.orbit(); snapshot=sim.snapshot(); queue=msp.ManeuverQueue();
            queue.build(snapshot,60,[50;0;0]); queue.append(snapshot,180,[10;0;0]);
            queue.select(1); queue.markDraft(); before=queue.Plans; baseline=queue.Baseline;
            testCase.verifyError(@()queue.build(snapshot,60,[-1200;0;0]),'msp:PlanUnavailable');
            testCase.verifyEqual(queue.Plans,before); testCase.verifyTrue(queue.Dirty);
            testCase.verifyEqual(queue.Baseline,baseline);
            testCase.verifyError(@()queue.retime(snapshot,190),'msp:InvalidManeuver');
            testCase.verifyError(@()queue.append(snapshot,180,[0;0;0]),'msp:InvalidManeuver');
            testCase.verifyEqual(queue.Plans,before);
            testCase.verifyEqual(queue.SelectedIndex,1);
        end

        function chronologicalInsertionAndDeletionRebuildTheFollowingNodes(testCase)
            sim=TestManeuverQueue.orbit(); snapshot=sim.snapshot(); queue=msp.ManeuverQueue();
            queue.build(snapshot,100,[40;0;0]); queue.append(snapshot,300,[10;0;0]);
            queue.append(snapshot,200,[20;5;0]);
            testCase.verifyEqual(cellfun(@(p)p.Epoch,queue.Plans),[100 200 300]);
            testCase.verifyEqual(queue.SelectedIndex,2);
            last=queue.Plans{3};
            queue.remove(snapshot,2);
            testCase.verifyEqual(cellfun(@(p)p.Epoch,queue.Plans),[100 300]);
            testCase.verifyEqual(queue.Plans{2}.Components,last.Components);
            testCase.verifyGreaterThan(norm(queue.Plans{2}.Position-last.Position),100);
            queue.append(snapshot,50,[5;0;1]);
            testCase.verifyEqual(cellfun(@(p)p.Epoch,queue.Plans),[50 100 300]);
            testCase.verifyEqual(queue.ExecutionIndex,1);
            testCase.verifyEqual(queue.SelectedIndex,1);
            testCase.verifyEqual(queue.ExecutionPlan.Epoch,50);
        end

        function actualCompletionRequiresExplicitAdvanceAndResetsBaseline(testCase)
            sim=TestManeuverQueue.orbit(); queue=msp.ManeuverQueue();
            queue.build(sim.snapshot(),0,[20;0;0]); queue.append(sim.snapshot(),200,[10;0;0]);
            testCase.verifyError(@()queue.advance(sim.snapshot()),'msp:PlanUnavailable');
            burn=queue.ExecutionPlan.BurnSecondsEstimate;
            sim.step(burn,struct('sas','manual','throttle',1)); snapshot=sim.snapshot();
            complete=queue.describe(snapshot);
            testCase.verifyEqual(complete.Phase,"complete");
            testCase.verifyEqual(queue.ExecutionIndex,1);
            view=queue.queueView(snapshot); testCase.verifyTrue(view.CanAdvance);
            before=sim.exportState(); queue.advance(snapshot); next=queue.describe(snapshot);
            testCase.verifyEqual(queue.ExecutionIndex,2);
            testCase.verifyEqual(queue.SelectedIndex,2);
            testCase.verifyEqual(queue.Baseline,snapshot.State.engineDeltaV);
            testCase.verifyEqual(next.DeliveredDV,0,'AbsTol',1e-10);
            testCase.verifyEqual(next.RemainingDV,10,'AbsTol',1e-8);
            testCase.verifyNotEqual(next.Phase,"invalid");
            testCase.verifyEqual(queue.ExecutionPlan.SourceEpoch,snapshot.State.t);
            testCase.verifyEqual(sim.exportState(),before);
            testCase.verifyEqual(sim.State.throttle,1);
            queue.select(1); prior=queue.describeSelected(snapshot);
            testCase.verifyEqual(prior.Phase,"complete");
            testCase.verifyError(@()queue.markDraft(),'msp:PlanUnavailable');
            testCase.verifyError(@()queue.remove(snapshot,1),'msp:PlanUnavailable');
        end

        function futureEditingDuringBurnKeepsOnlyTheActiveRemainingImpulse(testCase)
            sim=TestManeuverQueue.orbit(); queue=msp.ManeuverQueue();
            queue.build(sim.snapshot(),0,[100;0;0]); queue.append(sim.snapshot(),200,[10;0;0]);
            sim.step(.4,struct('sas','manual','throttle',.5)); snapshot=sim.snapshot();
            before=queue.describe(snapshot); baseline=queue.Baseline; physical=sim.exportState();
            queue.select(2); queue.build(snapshot,200-snapshot.State.t,[30;5;0]);
            after=queue.describe(snapshot);
            testCase.verifyEqual(queue.Baseline,baseline);
            testCase.verifyEqual(after.RemainingVector,before.RemainingVector,'AbsTol',1e-10);
            [position,velocity]=msp.ManeuverPlanner.propagate(snapshot.State.r, ...
                snapshot.State.v+before.RemainingVector,snapshot.World.Mu,200-snapshot.State.t);
            testCase.verifyEqual(queue.Plans{2}.Position,position,'AbsTol',1e-6);
            testCase.verifyEqual(queue.Plans{2}.PreVelocity,velocity,'AbsTol',1e-8);
            route=queue.snapshotPlans(snapshot);
            testCase.verifyEqual(route{1}.DeltaVelocity,before.RemainingVector,'AbsTol',1e-10);
            testCase.verifyEqual(route{1}.OriginalEpoch,0);
            testCase.verifyEqual(route{1}.EffectiveEpoch,snapshot.State.t);
            testCase.verifyEqual(route{2}.DeltaVelocity,queue.Plans{2}.DeltaVelocity);
            testCase.verifyEqual([route{1}.QueueIndex route{2}.QueueIndex],[1 2]);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function partialBurnRetimePreservesResidualAndRejectsEarlierInsertion(testCase)
            sim=TestManeuverQueue.orbit(); queue=msp.ManeuverQueue();
            queue.build(sim.snapshot(),60,[100;10;0]); queue.append(sim.snapshot(),200,[20;0;0]);
            sim.step(.2,struct('sas','manual','throttle',.2)); snapshot=sim.snapshot();
            before=queue.Plans; testCase.verifyError(@()queue.append(snapshot,30,[2;0;0]),'msp:PlanUnavailable');
            testCase.verifyEqual(queue.Plans,before);
            initial=queue.describe(snapshot); queue.select(1); queue.retime(snapshot,90);
            after=queue.describe(snapshot);
            testCase.verifyEqual(after.RemainingVector,initial.RemainingVector,'AbsTol',1e-8);
            testCase.verifyEqual(queue.Plans{2}.Epoch,200);
            testCase.verifyEqual(queue.Plans{2}.Components,[20;0;0]);
            queue.retime(snapshot,100); again=queue.describe(snapshot);
            testCase.verifyEqual(again.RemainingVector,initial.RemainingVector,'AbsTol',1e-8);
        end

        function expiredOrDraftExecutionDoesNotReplayAnOldImpulse(testCase)
            sim=TestManeuverQueue.orbit(); queue=msp.ManeuverQueue(); snapshot=sim.snapshot();
            queue.build(snapshot,10,[20;0;0]); queue.append(snapshot,300,[5;0;0]);
            late=snapshot; late.State.t=100;
            testCase.verifyEmpty(queue.snapshotPlans(late));
            queue.select(1); queue.markDraft();
            testCase.verifyEmpty(queue.snapshotPlans(snapshot));
            physical=sim.exportState(); queue.clear(); empty=queue.describe(snapshot);
            testCase.verifyFalse(empty.HasPlan);
            testCase.verifyEmpty(queue.Plans);
            testCase.verifyEqual(queue.SelectedIndex,0);
            testCase.verifyEqual(queue.ExecutionIndex,0);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function moonEncounterNodeUsesTheHypotheticalArrivalReference(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); physical=sim.exportState();
            transfer=msp.TransferPlanner.generate(snapshot,'lith',20000);
            testCase.assertTrue(transfer.Success,transfer.Status+" "+transfer.Search.LastFailure);
            queue=msp.ManeuverQueue();
            queue.build(snapshot,transfer.DepartureEpoch-snapshot.State.t,transfer.Components);
            queue.append(snapshot,transfer.Encounter.Closest.Time,[-30;0;0]);
            lunar=queue.Plans{2};
            reference=msp.ReferenceFrame.describe(world,lunar.Epoch,lunar.Position,lunar.PreVelocity,'lith');
            [basis,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
            testCase.verifyTrue(all(valid));
            testCase.verifyEqual(lunar.ReferenceBodyId,"lith");
            testCase.verifyEqual(lunar.SourceEpoch,queue.Plans{1}.Epoch);
            testCase.verifyEqual(lunar.Basis,basis,'AbsTol',1e-10);
            testCase.verifyEqual(lunar.DeltaVelocity,-30*basis(:,1),'AbsTol',1e-8);
            testCase.verifyLessThan(norm(reference.Position),reference.SOIRadius);
            [homeBasis,~]=msp.NavigationFrame.basis(lunar.Position,lunar.PreVelocity);
            testCase.verifyGreaterThan(norm(lunar.Basis-homeBasis),.01);
            selected=queue.describeSelected(snapshot);
            testCase.verifyEqual(selected.Phase,"queued");
            testCase.verifyEqual(selected.ReferenceName,reference.Name);
            testCase.verifyEqual(selected.TimeToNode,lunar.Epoch-snapshot.State.t);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function legacyMigrationPreservesExactPlanCreditAndDraft(testCase)
            sim=TestManeuverQueue.orbit(); legacy=msp.ManeuverGuidance();
            legacy.build(sim.snapshot(),60,[100;10;0]);
            sim.step(.3,struct('sas','manual','throttle',.4)); snapshot=sim.snapshot();
            before=legacy.describe(snapshot); legacy.markDraft(); physical=sim.exportState();
            queue=msp.ManeuverQueue.fromGuidance(legacy,snapshot);
            testCase.verifyEqual(queue.Plan,legacy.Plan);
            testCase.verifyEqual(queue.Baseline,legacy.Baseline);
            testCase.verifyTrue(queue.Dirty);
            after=queue.describe(snapshot);
            testCase.verifyEqual(after.Phase,"draft");
            testCase.verifyEqual(after.RemainingVector,before.RemainingVector);
            testCase.verifyEqual(after.DeliveredDV,before.DeliveredDV);
            testCase.verifyEqual(sim.exportState(),physical);
            testCase.verifyEqual(msp.ManeuverQueue.fromGuidance(queue,snapshot),queue);
            empty=msp.ManeuverGuidance(); empty.markDraft();
            migrated=msp.ManeuverQueue.fromGuidance(empty,snapshot);
            testCase.verifyEmpty(migrated.Plan); testCase.verifyTrue(migrated.Dirty);
        end

        function migratedRebasedGuideRetainsItsInertialRetimeRule(testCase)
            sim=TestManeuverQueue.orbit(); legacy=msp.ManeuverGuidance();
            legacy.build(sim.snapshot(),60,[100;10;0]);
            sim.step(.3,struct('sas','manual','throttle',.4)); snapshot=sim.snapshot();
            legacy.rebaseRemaining(snapshot);
            testCase.verifyTrue(legacy.usesRemainingImpulse());
            before=legacy.describe(snapshot);
            queue=msp.ManeuverQueue.fromGuidance(legacy,snapshot);
            queue.retime(snapshot,100); after=queue.describe(snapshot);
            testCase.verifyEqual(after.RemainingVector,before.RemainingVector,'AbsTol',1e-8);
            testCase.verifyEqual(queue.Baseline,snapshot.State.engineDeltaV);
        end

        function completedBurnLeavesForecastButFutureZeroAnchorRemains(testCase)
            sim=TestManeuverQueue.orbit(); queue=msp.ManeuverQueue();
            queue.build(sim.snapshot(),0,[20;0;0]); queue.append(sim.snapshot(),200,[10;0;0]);
            sim.step(queue.ExecutionPlan.BurnSecondsEstimate,struct('sas','manual','throttle',1));
            snapshot=sim.snapshot(); route=queue.snapshotPlans(snapshot);
            testCase.assertNumElements(route,1);
            testCase.verifyEqual(route{1}.QueueIndex,2);
            testCase.verifyEqual(route{1}.DeltaVelocity,queue.Plans{2}.DeltaVelocity);
            testCase.verifyEqual(queue.ExecutionIndex,1);
            active=queue.describe(snapshot); testCase.verifyEqual(active.Phase,"complete");
            queue.remove(snapshot,2);
            testCase.verifyEmpty(queue.snapshotPlans(snapshot));
            testCase.verifyNotEmpty(queue.Plan);
            zero=msp.ManeuverQueue(); zero.build(snapshot,60,[0;0;0]);
            pending=zero.snapshotPlans(snapshot);
            testCase.assertNumElements(pending,1);
            testCase.verifyEqual(pending{1}.Epoch,snapshot.State.t+60);
            atNode=snapshot; atNode.State.t=pending{1}.Epoch;
            testCase.verifyEmpty(zero.snapshotPlans(atNode));
        end
    end
    methods (Static,Access=private)
        function sim=orbit()
            sim=msp.Simulation(); sim.loadScenario('orbit');
        end
    end
end
