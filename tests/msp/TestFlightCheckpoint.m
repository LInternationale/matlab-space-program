classdef TestFlightCheckpoint < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function diskRoundTripPreservesActualPartialBurnAndQueuedEditing(testCase)
            [sim,queue,missions]=TestFlightCheckpoint.partialBurn();
            snapshot=sim.snapshot(); before=queue.describe(snapshot);
            testCase.verifyGreaterThan(norm(queue.Baseline),0);
            testCase.verifyGreaterThan(before.DeliveredDV,0);
            testCase.verifyLessThan(before.RemainingDV,queue.ExecutionPlan.DeltaVRequired);
            ui=struct('LandingMode',false,'View',"map",'TargetBodyId',"home",'SAS',"maneuver");
            checkpoint=msp.FlightCheckpoint.capture(sim,queue,missions,ui);
            folder=tempname; mkdir(folder); cleanup=onCleanup(@()rmdir(folder,'s'));
            path=fullfile(folder,'quick-flight.mat'); save(path,'checkpoint');
            disk=load(path,'checkpoint');
            [restored,plans,progress,settings]=msp.FlightCheckpoint.restore(disk.checkpoint);

            testCase.verifyEqual(restored.exportState(),sim.exportState(),'AbsTol',1e-12);
            testCase.verifyEqual(plans.exportState(),queue.exportState());
            testCase.verifyEqual(progress.exportState(),missions.exportState());
            testCase.verifyEqual(settings,ui);
            after=plans.describe(restored.snapshot());
            testCase.verifyEqual(after.RemainingVector,before.RemainingVector,'AbsTol',1e-12);
            testCase.verifyEqual(after.DeliveredDV,before.DeliveredDV,'AbsTol',1e-12);
            testCase.verifyEqual(plans.describeSelected(restored.snapshot()).Phase,"queued");

            % Editing a later node must not credit the active burn a second
            % time or reset the engine counter captured before that burn.
            baseline=plans.Baseline;
            plans.build(restored.snapshot(),200-restored.State.t,[30;4;5]);
            testCase.verifyEqual(plans.Baseline,baseline);
            testCase.verifyEqual(plans.describe(restored.snapshot()).RemainingVector, ...
                before.RemainingVector,'AbsTol',1e-10);
            controls=struct('sas','manual','throttle',.4);
            sim.step(.5,controls); restored.step(.5,controls);
            testCase.verifyEqual(restored.State.r,sim.State.r,'AbsTol',1e-8);
            testCase.verifyEqual(restored.State.v,sim.State.v,'AbsTol',1e-10);
            testCase.verifyEqual(restored.State.fuel,sim.State.fuel,'AbsTol',1e-10);
            testCase.verifyEqual(plans.describe(restored.snapshot()).RemainingVector, ...
                queue.describe(sim.snapshot()).RemainingVector,'AbsTol',1e-10);
        end

        function retimedResidualSurvivesAnotherRetimeAfterRestoring(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            queue=msp.ManeuverQueue(); queue.build(sim.snapshot(),60,[100;10;0]);
            queue.append(sim.snapshot(),200,[20;0;0]);
            sim.step(.5,struct('sas','manual','throttle',.3));
            original=queue.describe(sim.snapshot()).RemainingVector;
            queue.select(1); queue.retime(sim.snapshot(),90);
            missions=TestFlightCheckpoint.tracker(sim);
            data=msp.FlightCheckpoint.capture(sim,queue,missions);
            [restored,plans]=msp.FlightCheckpoint.restore(data);
            testCase.verifyEqual(plans.describe(restored.snapshot()).RemainingVector,original,'AbsTol',1e-8);
            plans.retime(restored.snapshot(),100);
            testCase.verifyEqual(plans.describe(restored.snapshot()).RemainingVector,original,'AbsTol',1e-8);
            testCase.verifyEqual(plans.Plans{2}.Epoch,200);
            testCase.verifyEqual(restored.State.engineDeltaV,sim.State.engineDeltaV);
        end

        function completedNodeDoesNotReplayImpulseAfterRestoringAndAdvancing(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            queue=msp.ManeuverQueue(); queue.build(sim.snapshot(),0,[20;0;0]);
            queue.append(sim.snapshot(),200,[10;0;0]);
            sim.step(queue.ExecutionPlan.BurnSecondsEstimate,struct('sas','manual','throttle',1));
            testCase.assertEqual(queue.describe(sim.snapshot()).Phase,"complete");
            saved=msp.FlightCheckpoint.capture(sim,queue,TestFlightCheckpoint.tracker(sim));
            [restored,plans]=msp.FlightCheckpoint.restore(saved);
            route=plans.snapshotPlans(restored.snapshot());
            testCase.assertNumElements(route,1);
            testCase.verifyEqual(route{1}.QueueIndex,2);
            physical=restored.exportState(); plans.advance(restored.snapshot());
            testCase.verifyEqual(plans.ExecutionIndex,2);
            testCase.verifyEqual(plans.Baseline,restored.State.engineDeltaV);
            testCase.verifyEqual(plans.describe(restored.snapshot()).DeliveredDV,0,'AbsTol',1e-12);
            testCase.verifyEqual(restored.exportState(),physical);
        end

        function missionProgressAndPartiallySatisfiedDwellContinueAcrossReadback(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            launch=struct('Id','launch','Name','离架','Requires',{{}}, ...
                'Conditions',struct('Kind','launched'));
            hold=struct('Id','hold','Name','保持轨道','Requires',{{'launch'}}, ...
                'Conditions',struct('Kind','orbit','HoldSeconds',3));
            high=struct('Id','high','Name','升高轨道','Requires',{{'hold'}}, ...
                'Conditions',struct('Kind','altitude','Op','ge','Value',1e6));
            mission=struct('Id','dwell','Name','持续条件','Target','home','Steps',{{launch,hold,high}});
            pack=msp.MissionDefinition.validate(struct('SchemaVersion',1,'Missions',mission),sim.World);
            tracker=msp.MissionTracker(pack); tracker.select('dwell','home',sim.snapshot());
            sim.step(1.25,struct('sas','manual','throttle',0)); tracker.update(sim.snapshot());
            saved=msp.FlightCheckpoint.capture(sim,msp.ManeuverQueue(),tracker);
            [restored,~,progress]=msp.FlightCheckpoint.restore(saved);
            testCase.verifyEqual(progress.exportState(),tracker.exportState());
            testCase.verifyEqual(progress.describe().ActiveStep.Id,"hold");
            restored.step(1.5,struct('sas','manual','throttle',0)); progress.update(restored.snapshot());
            testCase.verifyEqual(progress.describe().ActiveStep.Id,"hold");
            restored.step(.25,struct('sas','manual','throttle',0)); progress.update(restored.snapshot());
            testCase.verifyEqual(progress.describe().ActiveStep.Id,"high");
            testCase.verifyEqual(progress.describe().Steps(2).CompletedAt,3,'AbsTol',1e-8);
            testCase.verifyFalse(progress.Completed);
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"hold");
        end

        function configuredWorldLanderAndSurfaceReferenceRoundTrip(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            body=string(world.System.Bodies(2).Id); state=sim.exportState();
            reference=msp.ReferenceFrame.describe(world,state.State.t,state.State.r,state.State.v,body);
            state.State.r=reference.Center+[reference.World.Radius+1000;0;0];
            reference=msp.ReferenceFrame.describe(world,state.State.t,state.State.r,state.State.v,body);
            state.State.v=reference.AirVelocity+[-5;2;1]; state.State.referenceBodyId=body;
            sim.importState(state); sim.step(.25,struct('sas','surface-retrograde','throttle',.15));
            missions=TestFlightCheckpoint.tracker(sim);
            missions.select('body-land',body,sim.snapshot());
            ui=struct('LandingMode',true,'View',"flight",'TargetBodyId',body,'SAS',"surface-retrograde");
            queue=msp.ManeuverQueue(); queue.build(sim.snapshot(),0,[0;1;0]);
            saved=msp.FlightCheckpoint.capture(sim,queue,missions,ui);
            [restored,plans,progress,settings]=msp.FlightCheckpoint.restore(saved);
            testCase.verifyEqual(restored.World,world);
            testCase.verifyEqual(restored.Craft,sim.Craft);
            testCase.verifyEqual(restored.Craft.Lander,msp.LandingModule.definition());
            testCase.verifyEqual(restored.State,sim.State,'AbsTol',1e-12);
            testCase.verifyEqual(restored.State.referenceBodyId,body);
            testCase.verifyEqual(restored.State.sas,"surface-retrograde");
            testCase.verifyEqual(progress.describe().TargetId,body);
            testCase.verifyEqual(settings,ui); testCase.verifyEqual(plans.exportState(),queue.exportState());
            testCase.verifyEqual(plans.Plan.PredictionModel,"nbody");
            testCase.verifyEqual(msp.LandingGuidance.describe(restored.snapshot()).SurfaceVelocity, ...
                msp.LandingGuidance.describe(sim.snapshot()).SurfaceVelocity,'AbsTol',1e-10);
        end

        function damagedCheckpointCannotMutateTheLiveFlightOrProgress(testCase)
            [sim,queue,missions]=TestFlightCheckpoint.partialBurn();
            original=msp.FlightCheckpoint.capture(sim,queue,missions);
            broken=cell(1,8);
            broken{1}=original; broken{1}.Maneuvers.Guide.Baseline(1)=NaN;
            broken{2}=original; broken{2}.Maneuvers.Plans{1}=rmfield(broken{2}.Maneuvers.Plans{1},'Before');
            broken{3}=original; broken{3}.Maneuvers.Sources{2}.State.r(1)=NaN;
            broken{4}=original; broken{4}.Maneuvers.ExecutionIndex="one";
            broken{5}=original; broken{5}.Missions=rmfield(broken{5}.Missions,'Pack');
            broken{6}=original; broken{6}.Missions.CompletedAt(1)=NaN;
            broken{7}=original; broken{7}.UI=repmat(struct('View','map'),1,2);
            broken{8}=original; broken{8}.Flight.State.fuel(2)=-1;
            for k=1:numel(broken)
                testCase.verifyError(@()msp.FlightCheckpoint.restore(broken{k}),'msp:Checkpoint');
                testCase.verifyEqual(msp.FlightCheckpoint.capture(sim,queue,missions),original);
            end
        end

        function directQueueAndGuidanceImportsRejectIncompleteDataAtomically(testCase)
            [sim,queue]=TestFlightCheckpoint.partialBurn(); original=queue.exportState();
            broken=original; broken.ActiveSource=[];
            testCase.verifyError(@()queue.importState(broken),'msp:Checkpoint');
            testCase.verifyEqual(queue.exportState(),original);
            broken=original; broken.Sources{2}.World.Mu=0;
            testCase.verifyError(@()queue.importState(broken),'msp:Checkpoint');
            testCase.verifyEqual(queue.exportState(),original);
            guide=msp.ManeuverGuidance(); guide.build(sim.snapshot(),30,[10;0;0]);
            saved=guide.exportState(); broken=saved; broken.Plan.Basis=zeros(3);
            testCase.verifyError(@()guide.importState(broken),'msp:Checkpoint');
            testCase.verifyEqual(guide.exportState(),saved);
            broken=saved; broken.Plan.After.Periapsis=NaN;
            testCase.verifyError(@()guide.importState(broken),'msp:Checkpoint');
            testCase.verifyEqual(guide.exportState(),saved);
        end

        function emptyQueueCannotSmuggleAnExecutingGuide(testCase)
            [~,queue]=TestFlightCheckpoint.partialBurn(); populated=queue.exportState();
            empty=msp.ManeuverQueue(); before=empty.exportState();
            broken=before; broken.Guide=populated.Guide;
            testCase.verifyError(@()empty.importState(broken),'msp:Checkpoint');
            testCase.verifyEqual(empty.exportState(),before);
        end
    end

    methods (Static,Access=private)
        function tracker=tracker(sim)
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            tracker.select('orbit-return','home',sim.snapshot());
        end

        function [sim,queue,missions]=partialBurn()
            sim=msp.Simulation(); sim.loadScenario('orbit');
            sim.step(.35,struct('sas','manual','throttle',.3));
            queue=msp.ManeuverQueue(); queue.build(sim.snapshot(),0,[100;0;0]);
            queue.append(sim.snapshot(),200,[10;0;0]);
            sim.step(1.25,struct('sas','manual','throttle',.5));
            missions=TestFlightCheckpoint.tracker(sim);
        end
    end
end
