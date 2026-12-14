classdef TestMissionTracker < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function optionalMissionAndSelectionNeverChangeFlight(testCase)
            sim=msp.Simulation(); original=sim.exportState(); pack=msp.MissionDefinition.loadStartup(sim.World);
            tracker=msp.MissionTracker(pack); tracker.update(sim.snapshot());
            testCase.verifyEqual(tracker.describe().Status,"idle");
            tracker.select('orbit-return','',sim.snapshot()); vm=tracker.describe(sim.snapshot());
            testCase.verifyEqual(vm.ActiveStep.Id,"launch");
            testCase.verifyEqual(vm.TargetId,"home"); testCase.verifyEqual(vm.Progress,0);
            sim.launch(); tracker.update(sim.snapshot());
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"space");
            current=sim.exportState(); tracker.select('body-land','home',sim.snapshot());
            tracker.select('','',sim.snapshot());
            testCase.verifyEqual(tracker.describe().Status,"idle");
            testCase.verifyEqual(sim.exportState(),current);
            testCase.verifyEqual(original.State.phase,"pad");
        end

        function conditionsRespondToActualStateRatherThanElapsedTime(testCase)
            sim=msp.Simulation(); pack=msp.MissionDefinition.loadStartup(sim.World);
            tracker=msp.MissionTracker(pack); tracker.select('orbit-return','home',sim.snapshot());
            snapshot=sim.snapshot(); snapshot.State.t=100000;
            tracker.update(snapshot); testCase.verifyEqual(tracker.describe().Progress,0);
            tracker.select('orbit-return','home',sim.snapshot());
            sim.loadScenario('orbit'); tracker.update(sim.snapshot());
            vm=tracker.describe();
            testCase.verifyEqual(string({vm.Steps.State}),["complete","complete","complete","active","locked","locked","locked"]);
            snapshot=sim.snapshot(); r=norm(snapshot.State.r);
            snapshot.State.v=[-100;sqrt(snapshot.World.Mu/r)*.75;0];
            snapshot.State.t=1; tracker.update(snapshot);
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"slowdown");
            snapshot.State.t=2; snapshot.State.phase="landed"; snapshot.State.contactBodyId="home";
            snapshot.State.r=[snapshot.World.Radius;0;0];
            frame=msp.ReferenceFrame.describe(snapshot.World,2,snapshot.State.r,snapshot.State.v,'home');
            snapshot.State.v=frame.AirVelocity;
            tracker.update(snapshot); testCase.verifyTrue(tracker.Completed);
            snapshot.State.t=3; snapshot.State.phase="crashed"; tracker.update(snapshot);
            testCase.verifyTrue(tracker.Completed); testCase.verifyFalse(tracker.Failed);
        end

        function bodyOrbitUsesTargetCoordinatesAndRequiresBoundSafeOrbit(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            pack=msp.MissionDefinition.loadStartup(world); tracker=msp.MissionTracker(pack);
            moon=TestMissionTracker.around(sim.snapshot(),'lith',20000,1);
            moon.State.referenceBodyId="home";
            tracker.select('body-orbit','lith',moon);
            testCase.verifyTrue(tracker.Completed);
            testCase.verifyEqual(tracker.describe().TargetId,"lith");
            escaped=TestMissionTracker.around(sim.snapshot(),'lith',20000,1.6);
            tracker.select('body-orbit','lith',escaped);
            testCase.verifyFalse(tracker.Completed);
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"capture");
            home=sim.snapshot(); home.State.phase="flight"; home.State.launched=true;
            tracker.select('body-orbit','lith',home);
            testCase.verifyEqual(tracker.describe().Progress,0);
        end

        function flybyRequiresObservedEntryThenExit(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(world));
            tracker.select('body-flyby','lith',sim.snapshot());
            testCase.verifyFalse(tracker.Completed);
            close=TestMissionTracker.around(sim.snapshot(),'lith',20000,1.5);
            tracker.update(close); testCase.verifyEqual(tracker.describe().ActiveStep.Id,"outbound");
            gone=sim.snapshot(); gone.State.t=1; gone.State.phase="flight"; gone.State.launched=true;
            gone.Celestial=msp.CelestialEphemeris.stateAt(world.System,1);
            tracker.update(gone); testCase.verifyTrue(tracker.Completed);
        end

        function touchdownIsBoundToTheSelectedBody(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(world));
            for id=string({world.System.Bodies.Id})
                snapshot=TestMissionTracker.around(sim.snapshot(),id,1,0);
                tracker.select('body-land',id,snapshot);
                wrong=snapshot; wrong.State.phase="landed"; wrong.State.contactBodyId="wrong";
                tracker.update(wrong); testCase.verifyFalse(tracker.Completed);
                landed=snapshot; landed.State.phase="landed"; landed.State.contactBodyId=id;
                frame=msp.ReferenceFrame.describe(world,landed.State.t,landed.State.r,landed.State.v,id);
                landed.State.v=frame.AirVelocity;
                tracker.update(landed); testCase.verifyTrue(tracker.Completed);
                testCase.verifyEqual(tracker.describe().TargetId,id);
            end
        end

        function dwellConditionsResetAndDependencyBranchesUnlock(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            condition=struct('Kind','altitude','Op','ge','Value',50000,'HoldSeconds',3);
            first=struct('Id','high','Name','保持高度','Requires',{{}},'Conditions',condition);
            second=struct('Id','coast','Name','滑行','Requires',{{'high'}},'Conditions',struct('Kind','phase','Value','flight'));
            mission=struct('Id','custom','Name','自定义','Target','home','Steps',{{first,second}});
            pack=msp.MissionDefinition.validate(struct('SchemaVersion',1,'Missions',mission),sim.World);
            tracker=msp.MissionTracker(pack); tracker.select('custom','home',snapshot);
            snapshot.State.t=2; tracker.update(snapshot); testCase.verifyFalse(tracker.Completed);
            snapshot.State.t=2.5; snapshot.State.r=snapshot.State.r/norm(snapshot.State.r)*(sim.World.Radius+1000);
            tracker.update(snapshot);
            snapshot.State.t=3; snapshot.State.r=snapshot.State.r/norm(snapshot.State.r)*(sim.World.Radius+65000);
            tracker.update(snapshot); snapshot.State.t=5; tracker.update(snapshot);
            testCase.verifyFalse(tracker.Completed);
            snapshot.State.t=6; tracker.update(snapshot); testCase.verifyTrue(tracker.Completed);
            vm=tracker.describe(); testCase.verifyEqual([vm.Steps.CompletedAt],[6 6]);
        end

        function crashFailsWithoutAwardingMilestonesAndSelectionIsAtomic(testCase)
            sim=msp.Simulation(); tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            tracker.select('orbit-return','home',sim.snapshot()); before=tracker.exportState();
            testCase.verifyError(@()tracker.select('unknown','home',sim.snapshot()),'msp:InvalidMissionSelection');
            testCase.verifyEqual(tracker.exportState(),before);
            snapshot=sim.snapshot(); snapshot.State.phase="crashed"; snapshot.State.t=1;
            tracker.update(snapshot); vm=tracker.describe();
            testCase.verifyTrue(vm.Failed); testCase.verifyFalse(vm.Completed); testCase.verifyEqual(vm.Progress,0);
        end

        function checkpointRestoresProgressExactlyAndRejectsForgedDependencies(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            tracker.select('orbit-return','home',snapshot); saved=tracker.exportState();
            restored=msp.MissionTracker(tracker.Pack); restored.importState(saved,snapshot);
            testCase.verifyEqual(restored.exportState(),saved);
            testCase.verifyEqual(restored.describe(snapshot),tracker.describe(snapshot));
            forged=saved; forged.CompletedAt(1)=NaN;
            testCase.verifyError(@()restored.importState(forged,snapshot),'msp:InvalidMissionState');
            testCase.verifyEqual(restored.exportState(),saved);
            forged=saved; forged.LastTime=10;
            testCase.verifyError(@()restored.importState(forged,snapshot),'msp:InvalidMissionState');
            empty=msp.MissionTracker(tracker.Pack); emptyState=empty.exportState();
            restored.importState(emptyState,snapshot);
            testCase.verifyEqual(restored.describe().Status,"idle");
        end

        function backwardsTimeRequiresExplicitCheckpointRestore(testCase)
            sim=msp.Simulation(); tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            snapshot=sim.snapshot(); tracker.select('orbit-return','home',snapshot);
            saved=tracker.exportState(); snapshot.State.t=10; tracker.update(snapshot);
            testCase.verifyError(@()tracker.update(sim.snapshot()),'msp:MissionTimeReversed');
            tracker.importState(saved,sim.snapshot());
            testCase.verifyEqual(tracker.LastTime,0);
        end

        function selectingDuringDescentUsesObservedFlightAndKeepsEveryBodyLandable(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(world));
            for id=string({world.System.Bodies.Id})
                snapshot=TestMissionTracker.around(sim.snapshot(),id,800,0);
                frame=msp.ReferenceFrame.describe(world,0,snapshot.State.r,snapshot.State.v,id);
                snapshot.State.v=frame.AirVelocity+[-30;50;0]; original=snapshot;
                tracker.select('body-land',id,snapshot);
                vm=tracker.describe();
                testCase.verifyEqual(vm.ActiveStep.Id,"horizontal");
                testCase.verifyNotEmpty(vm.ActiveStep.Description);
                testCase.verifyEqual(snapshot,original);
                snapshot.State.t=1;
                frame=msp.ReferenceFrame.describe(world,1,snapshot.State.r,snapshot.State.v,id);
                snapshot.State.r=frame.Center+[frame.World.Radius+80;0;0];
                frame=msp.ReferenceFrame.describe(world,1,snapshot.State.r,snapshot.State.v,id);
                snapshot.State.v=frame.AirVelocity+[-8;3;0];
                if isfield(snapshot,'Celestial'), snapshot.Celestial=msp.CelestialEphemeris.stateAt(world.System,1); end
                tracker.update(snapshot); testCase.verifyEqual(tracker.describe().ActiveStep.Id,"land");
                snapshot.State.phase="landed"; snapshot.State.contactBodyId=id;
                snapshot.State.r=frame.Center+[frame.World.Radius;0;0];
                frame=msp.ReferenceFrame.describe(world,1,snapshot.State.r,snapshot.State.v,id);
                snapshot.State.v=frame.AirVelocity;
                tracker.update(snapshot); testCase.verifyTrue(tracker.Completed);
            end
        end

        function captureCheckpointsDistinguishBoundUnsafeAndSafeOrbits(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(world));
            for id=["home","lith"]
                snapshot=TestMissionTracker.around(sim.snapshot(),id,65000,.6);
                tracker.select('body-orbit',id,snapshot);
                testCase.verifyEqual(tracker.describe().ActiveStep.Id,"periapsis");
                safe=TestMissionTracker.around(sim.snapshot(),id,65000,1);
                tracker.update(safe); testCase.verifyTrue(tracker.Completed);
            end
        end

        function enteringFlybyDuringOutboundLegDoesNotRequireMissingInboundHistory(testCase)
            world=TestMissionTracker.world(); sim=msp.Simulation(world);
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(world));
            snapshot=TestMissionTracker.around(sim.snapshot(),'lith',20000,1.6);
            snapshot.State.v=snapshot.State.v+[20;0;0]; original=snapshot;
            tracker.select('body-flyby','lith',snapshot);
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"departure");
            testCase.verifyEqual(snapshot,original);
            gone=sim.snapshot(); gone.State.t=1; gone.State.phase="flight"; gone.State.launched=true;
            gone.Celestial=msp.CelestialEphemeris.stateAt(world.System,1);
            tracker.update(gone); testCase.verifyTrue(tracker.Completed);
            tracker.select('body-flyby','lith',gone);
            testCase.verifyEqual(tracker.describe().Progress,0);
        end

        function recordedHomeOrbitSupportsLateSelectionButNeverInventsAnOrbit(testCase)
            sim=msp.Simulation(); sim.loadScenario('return'); snapshot=sim.snapshot();
            tracker=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            tracker.select('orbit-return','home',snapshot);
            vm=tracker.describe();
            testCase.verifyNotEqual(vm.Steps(string({vm.Steps.Id})=="orbit").State,"complete");
            snapshot.State.maxAltitude=65000; snapshot.State.orbitAchieved=true;
            tracker.select('orbit-return','home',snapshot);
            testCase.verifyEqual(tracker.describe().ActiveStep.Id,"slowdown");
            world=TestMissionTracker.world(); foreign=msp.Simulation(world);
            moon=TestMissionTracker.around(foreign.snapshot(),'lith',20000,1.6);
            moon.State.orbitAchieved=true;
            custom=struct('Id','foreign','Name','异星历史检查','Target','selected', ...
                'Steps',struct('Id','orbit','Name','已入轨','Conditions',struct('Kind','orbit_recorded')));
            pack=msp.MissionDefinition.validate(struct('SchemaVersion',1,'Missions',custom),world);
            tracker=msp.MissionTracker(pack); tracker.select('foreign','lith',moon);
            testCase.verifyFalse(tracker.Completed);
        end

        function alternativesAreConjoinedWithRequiredConditionsAndKeepSeparateDwellTimers(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            frame=msp.ReferenceFrame.describe(sim.World,0,snapshot.State.r,snapshot.State.v,'home');
            snapshot.State.v=frame.AirVelocity+[-10;100;0];
            first=struct('Kind','vertical_speed','Op','lt','Value',-1,'HoldSeconds',3);
            second=struct('Kind','horizontal_speed','Op','le','Value',10,'HoldSeconds',3);
            step=struct('Id','condition','Name','组合条件','Description','满足高度且保持下降或低水平速度。', ...
                'Conditions',struct('Kind','altitude','Op','ge','Value',50000), ...
                'AnyConditions',[first second]);
            mission=struct('Id','conditions','Name','逻辑检查','Target','home','Steps',step);
            pack=msp.MissionDefinition.validate(struct('SchemaVersion',1,'Missions',mission),sim.World);
            tracker=msp.MissionTracker(pack); tracker.select('conditions','home',snapshot);
            snapshot.State.t=2; snapshot.State.v=frame.AirVelocity; tracker.update(snapshot);
            saved=tracker.exportState(); restored=msp.MissionTracker(pack); restored.importState(saved,snapshot);
            testCase.verifyEqual(restored.exportState(),saved);
            snapshot.State.t=4.9; restored.update(snapshot); testCase.verifyFalse(restored.Completed);
            snapshot.State.t=5; snapshot.State.r=[sim.World.Radius+1000;0;0];
            frame=msp.ReferenceFrame.describe(sim.World,5,snapshot.State.r,snapshot.State.v,'home');
            snapshot.State.v=frame.AirVelocity;
            restored.update(snapshot); testCase.verifyFalse(restored.Completed);
            snapshot.State.t=5.1; snapshot.State.r=[sim.World.Radius+65000;0;0];
            frame=msp.ReferenceFrame.describe(sim.World,5.1,snapshot.State.r,snapshot.State.v,'home');
            snapshot.State.v=frame.AirVelocity;
            restored.update(snapshot); testCase.verifyTrue(restored.Completed);
            testCase.verifyEqual(restored.describe().Steps.Description,string(step.Description));
        end

        function oldEmbeddedMissionPackRestoresItsOriginalStepsWithoutMigratingProgress(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            pack=msp.MissionDefinition.loadStartup(sim.World); pack.Missions=pack.Missions(1);
            steps=pack.Missions.Steps;
            ids=string({steps.Id}); [~,indices]=ismember(["launch","orbit","return","land"],ids);
            steps=steps(indices);
            for k=1:4
                steps(k).Requires=strings(1,0);
                if k>1, steps(k).Requires=steps(k-1).Id; end
            end
            steps(2).Conditions.Kind="orbit";
            steps(3).Conditions=steps(3).AnyConditions(1);
            steps=rmfield(steps,{'Description','AnyConditions'});
            pack.Missions.Steps=steps;
            tracker=msp.MissionTracker(pack); tracker.select('orbit-return','home',snapshot);
            saved=tracker.exportState(); restored=msp.MissionTracker(msp.MissionDefinition.loadStartup(sim.World));
            restored.importState(saved,snapshot); vm=restored.describe();
            testCase.verifyEqual(string({vm.Steps.Id}),["launch","orbit","return","land"]);
            testCase.verifyEqual(string({vm.Steps.State}),["complete","complete","active","locked"]);
            testCase.verifyTrue(all(string({vm.Steps.Description})==""));
            testCase.verifyEqual(restored.exportState().CompletedAt,saved.CompletedAt);
            testCase.verifyEqual(restored.exportState().ConditionSince,saved.ConditionSince);
        end
    end
    methods (Static,Access=private)
        function world=world()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
        end
        function snapshot=around(snapshot,id,altitude,speedFactor)
            ref=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t,snapshot.State.r,snapshot.State.v,id);
            radius=ref.World.Radius+altitude;
            snapshot.State.r=ref.Center+[radius;0;0];
            snapshot.State.v=ref.CenterVelocity+[0;speedFactor*sqrt(ref.World.Mu/radius);0];
            snapshot.State.phase="flight"; snapshot.State.launched=true;
            snapshot.State.referenceBodyId=id;
        end
    end
end
