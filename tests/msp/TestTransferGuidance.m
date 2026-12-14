classdef TestTransferGuidance < matlab.unittest.TestCase
    %TESTTRANSFERGUIDANCE Predictions cannot silently become flight actions.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function availabilityFollowsFlightAndTheSelectedWorld(testCase)
            model=msp.Simulation(); guide=msp.TransferGuidance();
            settings=TestTransferGuidance.settings("home");
            vm=guide.describe(model.snapshot(),settings);
            testCase.verifyFalse(vm.CanAnalyze);
            testCase.verifyFalse(vm.CanSearch);
            testCase.verifyError(@()guide.search(model.snapshot(),settings),'msp:TransferUnavailable');
            model.loadScenario('orbit');
            vm=guide.describe(model.snapshot(),settings);
            testCase.verifyTrue(vm.CanAnalyze);
            testCase.verifyFalse(vm.CanSearch);
            vm=guide.describe(model.snapshot(),TestTransferGuidance.settings("missing"));
            testCase.verifyFalse(vm.CanAnalyze);
            testCase.verifyFalse(vm.CanCapture);
            testCase.verifyEmpty(guide.Result);
            testCase.verifyError(@()guide.departure(model.snapshot(),settings),'msp:TransferUnavailable');

            model=msp.Simulation(msp.WorldDefinition.flightWorld(loadTestSystem()));
            model.loadScenario('orbit'); snapshot=model.snapshot();
            vm=guide.describe(snapshot,TestTransferGuidance.settings("lith"));
            testCase.verifyTrue(vm.CanSearch);
            testCase.verifyTrue(vm.CanAnalyze);
            vm=guide.describe(snapshot,TestTransferGuidance.settings("home"));
            testCase.verifyFalse(vm.CanSearch);
            testCase.verifyTrue(vm.CanAnalyze);
        end

        function coastCaptureIsAReadOnlyPeriapsisNode(testCase)
            snapshot=TestTransferGuidance.elliptical(); original=snapshot;
            settings=TestTransferGuidance.settings("home"); guide=msp.TransferGuidance();
            encounter=guide.analyze(snapshot,settings);
            vm=guide.describe(snapshot,settings);
            testCase.verifyEqual(guide.Kind,"coast");
            testCase.verifyEqual(vm.EncounterSource,"当前飞行");
            testCase.verifyEqual(vm.EncounterStatus,"目标相对轨道：椭圆");
            testCase.verifyEqual(vm.ClosestLabel,"近点高度");
            testCase.verifyEqual(vm.CaptureDV,0);
            testCase.verifyTrue(encounter.StartsInsideSOI);
            testCase.verifyTrue(encounter.Closest.IsPeriapsis);
            testCase.verifyTrue(vm.CanCapture);
            testCase.verifyFalse(vm.CanDepart);
            testCase.verifyEqual(vm.CircularizationDV,encounter.Capture.CircularDeltaV);
            plan=guide.capture(snapshot,settings);
            testCase.verifyEqual(plan.Epoch,encounter.Closest.Time,'AbsTol',1e-10);
            testCase.verifyEqual(plan.DeltaVelocity,encounter.Capture.DeltaVelocity,'AbsTol',1e-9);
            testCase.verifyLessThan(plan.Components(1),0);
            testCase.verifyLessThan(plan.After.Eccentricity,1e-5);
            testCase.verifyEqual(snapshot,original);
            testCase.verifyEqual(guide.Encounter,encounter);
            testCase.verifyTrue(guide.describe(snapshot,settings).CanCapture);
        end

        function everyTrajectoryOrPropulsionChangeInvalidatesApplication(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            guide=msp.TransferGuidance(); guide.analyze(snapshot,settings);
            baseline=guide.describe(snapshot,settings);
            testCase.verifyTrue(baseline.CanCapture);
            variants=cell(1,11);
            for k=1:numel(variants), variants{k}=snapshot; end
            variants{1}.State.t=snapshot.State.t+eps(max(1,snapshot.State.t));
            variants{2}.State.r(1)=snapshot.State.r(1)+eps(snapshot.State.r(1));
            variants{3}.State.v(2)=snapshot.State.v(2)+eps(snapshot.State.v(2));
            variants{4}.State.stage=3;
            variants{5}.State.fuel(2)=snapshot.State.fuel(2)-1;
            variants{6}.State.engineDeltaV(1)=1e-9;
            variants{7}.World.Mu=snapshot.World.Mu+1;
            variants{8}.Craft.SignatureTest=true;
            variants{9}.State.rcsFuel=snapshot.State.rcsFuel-1;
            variants{10}.State.engineIgnited(2)=~snapshot.State.engineIgnited(2);
            variants{11}.State.phase="landed";
            for k=1:numel(variants)
                changed=variants{k}; vm=guide.describe(changed,settings);
                testCase.verifyTrue(vm.Stale,sprintf('Variant %d stayed fresh.',k));
                testCase.verifyFalse(vm.CanCapture);
                testCase.verifyEqual(vm.ClosestAltitude,baseline.ClosestAltitude);
                testCase.verifyEqual(vm.Status,"飞行或节点已变化，请更新预测");
                testCase.verifyError(@()guide.capture(changed,settings),'msp:TransferUnavailable');
            end
            edited=settings; edited.PeriapsisAltitude=edited.PeriapsisAltitude+1;
            testCase.verifyTrue(guide.describe(snapshot,edited).Stale);
            newPlan=struct('Epoch',snapshot.State.t+10,'DeltaVelocity',zeros(3,1));
            testCase.verifyTrue(guide.describe(snapshot,settings,newPlan).Stale);
            cosmetic=snapshot; cosmetic.State.q=[1;0;0;0]; cosmetic.State.sas="manual";
            testCase.verifyFalse(guide.describe(cosmetic,settings).Stale);
            testCase.verifyTrue(guide.describe(snapshot,settings).CanCapture);
        end

        function zeroDeltaVNodeIsPredictedButCannotBecomeCurrentCoastCapture(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            plan=msp.ManeuverPlanner.create(snapshot,10,zeros(3,1));
            guide=msp.TransferGuidance(); encounter=guide.analyze(snapshot,settings,plan);
            vm=guide.describe(snapshot,settings,plan);
            testCase.verifyTrue(encounter.PlanApplied);
            testCase.verifyEqual(guide.Kind,"node");
            testCase.verifyEqual(vm.EncounterSource,"当前机动节点");
            testCase.verifyFalse(vm.CanCapture);
            testCase.verifyTrue(vm.HasNode);
            testCase.verifyFalse(vm.Stale);
            moved=plan; moved.Epoch=plan.Epoch+1;
            testCase.verifyTrue(guide.describe(snapshot,settings,moved).Stale);
            testCase.verifyError(@()guide.capture(snapshot,settings,plan),'msp:TransferUnavailable');
        end

        function pastNodeDoesNotPreventPlanningFromTheActualFlight(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            plan=msp.ManeuverPlanner.create(snapshot,10,[20;0;0]);
            snapshot.State.t=11;
            guide=msp.TransferGuidance(); encounter=guide.analyze(snapshot,settings,plan);
            vm=guide.describe(snapshot,settings,plan);
            testCase.verifyFalse(encounter.PlanApplied);
            testCase.verifyEqual(guide.Kind,"coast");
            testCase.verifyTrue(vm.CanCapture);
            testCase.verifyTrue(vm.HasNode);
            candidate=guide.capture(snapshot,settings,plan);
            testCase.verifyGreaterThan(candidate.Epoch,snapshot.State.t);
            testCase.verifyEqual(candidate.SourceEpoch,snapshot.State.t);
        end

        function departingCoastDoesNotInventAFutureCaptureNode(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            snapshot.State.v=[400;2500;0];
            guide=msp.TransferGuidance(); encounter=guide.analyze(snapshot,settings);
            vm=guide.describe(snapshot,settings);
            testCase.verifyEqual(guide.Kind,"coast");
            testCase.verifyTrue(encounter.StartsInsideSOI);
            testCase.verifyFalse(encounter.Closest.IsPeriapsis);
            testCase.verifyEqual(vm.ClosestLabel,"最近接近高度");
            testCase.verifyFalse(vm.CanCapture);
            testCase.verifyFalse(vm.Stale);
            testCase.verifyError(@()guide.capture(snapshot,settings),'msp:TransferUnavailable');
        end

        function incompatibleNodeIsRejectedWithoutLosingTheLastPrediction(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            guide=msp.TransferGuidance(); encounter=guide.analyze(snapshot,settings);
            plan=msp.ManeuverPlanner.create(snapshot,10,[10;0;0]);
            changed=plan; changed.SourceStage=3;
            testCase.verifyError(@()guide.analyze(snapshot,settings,changed),'msp:TransferUnavailable');
            changed=plan; changed.SourceEpoch=snapshot.State.t+1;
            testCase.verifyError(@()guide.analyze(snapshot,settings,changed),'msp:TransferUnavailable');
            testCase.verifyEqual(guide.Encounter,encounter);
            testCase.verifyEqual(guide.Kind,"coast");
            testCase.verifyTrue(guide.describe(snapshot,settings).CanCapture);
            guide.reset();
            vm=guide.describe(snapshot,settings);
            testCase.verifyFalse(vm.CanCapture);
            testCase.verifyFalse(vm.Stale);
            testCase.verifyEmpty(guide.Encounter);
            testCase.verifyEmpty(guide.Result);
            testCase.verifyEmpty(guide.Inputs);
            testCase.verifyEqual(guide.Kind,"");
        end

        function queuedPredictionIncludesEveryImpulseAndRemainsReadOnly(testCase)
            snapshot=TestTransferGuidance.elliptical(); before=snapshot;
            settings=TestTransferGuidance.settings("home"); guide=msp.TransferGuidance();
            first=msp.ManeuverPlanner.create(snapshot,100,[20;0;0]);
            future=snapshot; future.State.t=100; future.State.r=first.Position;
            future.State.v=first.PreVelocity+first.DeltaVelocity;
            second=msp.ManeuverPlanner.create(future,300,[-15;0;0]);
            plans={first,second};
            encounter=guide.analyze(snapshot,settings,plans);
            route=msp.ManeuverRoute.build(snapshot,plans,[],struct('Horizon',21600));
            testCase.verifyEqual(encounter.Trace.EndPosition,route.CombinedTrace.EndPosition);
            testCase.verifyEqual(encounter.Trace.EndVelocity,route.CombinedTrace.EndVelocity);
            testCase.verifyEqual(encounter.PlannedNodeCount,2);
            vm=guide.describe(snapshot,settings,plans);
            testCase.verifyEqual(guide.Kind,"queue");
            testCase.verifyEqual(vm.EncounterSource,"机动队列");
            testCase.verifyFalse(vm.Stale); testCase.verifyFalse(vm.CanCapture);
            testCase.verifyError(@()guide.capture(snapshot,settings,plans),'msp:TransferUnavailable');
            testCase.verifyTrue(guide.describe(snapshot,settings,{first}).Stale);
            changed=second; changed.DeltaVelocity(1)=changed.DeltaVelocity(1)+1;
            testCase.verifyTrue(guide.describe(snapshot,settings,{first,changed}).Stale);
            testCase.verifyEqual(snapshot,before);
        end

        function invalidQueuePreservesThePreviouslyAnalyzedResult(testCase)
            snapshot=TestTransferGuidance.elliptical(); settings=TestTransferGuidance.settings("home");
            guide=msp.TransferGuidance(); previous=guide.analyze(snapshot,settings);
            first=msp.ManeuverPlanner.create(snapshot,100,[10;0;0]);
            second=first; second.Epoch=50;
            testCase.verifyError(@()guide.analyze(snapshot,settings,{first,second}),'msp:TransferUnavailable');
            second=first; second.Epoch=200; second.SourceStage=3;
            testCase.verifyError(@()guide.analyze(snapshot,settings,{first,second}),'msp:TransferUnavailable');
            testCase.verifyEqual(guide.Encounter,previous);
            testCase.verifyEqual(guide.Kind,"coast");
        end

        function partiallyBurnedActiveNodeUsesOnlyItsRemainingImpulseNow(testCase)
            initial=TestTransferGuidance.elliptical();
            first=msp.ManeuverPlanner.create(initial,100,[50;0;0]);
            hypothetical=initial; hypothetical.State.t=100; hypothetical.State.r=first.Position;
            hypothetical.State.v=first.PreVelocity+first.DeltaVelocity;
            second=msp.ManeuverPlanner.create(hypothetical,300,[-10;0;0]);
            snapshot=initial; snapshot.State.t=110;
            [snapshot.State.r,snapshot.State.v]=msp.ManeuverPlanner.propagate(first.Position, ...
                first.PreVelocity+.4*first.DeltaVelocity,snapshot.World.Mu,10);
            snapshot.State.engineDeltaV=.4*first.DeltaVelocity;
            active=first; active.OriginalEpoch=100; active.EffectiveEpoch=110;
            active.DeltaVelocity=.6*first.DeltaVelocity;
            plans={active,second}; before=snapshot;
            guide=msp.TransferGuidance(); settings=TestTransferGuidance.settings("home");
            result=guide.analyze(snapshot,settings,plans);
            testCase.verifyTrue(result.PlanApplied);
            testCase.verifyEqual(result.NodeEpoch,110);
            testCase.verifyEqual(result.Velocities(:,1),snapshot.State.v+active.DeltaVelocity,'AbsTol',1e-9);
            testCase.verifyEqual(result.PlannedNodeCount,2);
            testCase.verifyFalse(guide.describe(snapshot,settings,plans).Stale);
            testCase.verifyEqual(snapshot,before);
        end
    end

    methods (Static,Access=private)
        function snapshot=elliptical()
            model=msp.Simulation(); model.loadScenario('orbit'); snapshot=model.snapshot();
            apo=snapshot.World.Radius+90000; peri=snapshot.World.Radius+50000;
            axis=(apo+peri)/2;
            snapshot.State.r=[apo;0;0];
            snapshot.State.v=[0;sqrt(snapshot.World.Mu*(2/apo-1/axis));0];
        end

        function settings=settings(target)
            settings=struct('TargetId',target,'PeriapsisAltitude',20000);
        end
    end
end
