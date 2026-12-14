classdef TestMissionPanel < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function missionSelectionFiltersFlybyAndLocksFixedTargets(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world); physical=sim.exportState();
            pack=msp.MissionDefinition.loadStartup(world);
            [panel,~]=testCase.panel(pack,world); tracker=msp.MissionTracker(pack);
            pilot=msp.MissionAutopilot();
            panel.update(tracker.describe(),pilot.describe(),false,false);
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"off");
            panel.Selector.Value='body-flyby'; choice=panel.values();
            regions=msp.ReferenceFrame.regions(world,0);
            expected=string({regions(isfinite([regions.Radius])).Id});
            testCase.verifyEqual(string(panel.TargetSelector.ItemsData),expected);
            testCase.verifyNotEqual(choice.TargetId,msp.ReferenceFrame.homeId(world));
            tracker.select(choice.Id,choice.TargetId,sim.snapshot());
            panel.update(tracker.describe(),pilot.describe(),false,false);
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"on");
            panel.Selector.Value='orbit-return'; choice=panel.values();
            testCase.verifyEqual(choice.TargetId,msp.ReferenceFrame.homeId(world));
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"off");
            panel.Selector.Value='body-land'; panel.values();
            testCase.verifyEqual(string(panel.TargetSelector.ItemsData),pack.BodyIds);
            testCase.verifyEqual(sim.exportState(),physical);
        end

        function explicitlyBoundTargetAndManualMissionDoNotOfferInapplicableControls(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world); pack=msp.MissionDefinition.loadStartup(world);
            pack.Missions(4).Target="lith"; pack.Missions(4).Strategy="manual";
            pack=msp.MissionDefinition.validate(pack,world);
            [panel,~]=testCase.panel(pack,world); panel.Selector.Value='body-land';
            choice=panel.values(); testCase.verifyEqual(choice.TargetId,"lith");
            tracker=msp.MissionTracker(pack); tracker.select(choice.Id,choice.TargetId,sim.snapshot());
            pilot=msp.MissionAutopilot();
            panel.update(tracker.describe(),pilot.describe(),true,true);
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"off");
            testCase.verifyEqual(string(panel.AutoButton.Enable),"off");
            testCase.verifyEqual(string(panel.QuickLoadButton.Enable),"on");
            testCase.verifyClass(panel.Steps,'matlab.ui.control.Label');
            testCase.verifyTrue(contains(string(panel.Steps.Text),'接近目标'));
        end

        function singleBodyWorldCannotOfferAnImpossibleFlyby(testCase)
            world=msp.defaultWorld(); pack=msp.MissionDefinition.loadStartup(world);
            [panel,~]=testCase.panel(pack,world); panel.Selector.Value='body-flyby';
            testCase.verifyError(@()panel.values(),'msp:InvalidMissionSelection');
            tracker=msp.MissionTracker(pack); sim=msp.Simulation(world);
            tracker.select('body-flyby','home',sim.snapshot()); pilot=msp.MissionAutopilot();
            panel.update(tracker.describe(),pilot.describe(),false,false);
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"off");
            testCase.verifyEqual(string(panel.AutoButton.Enable),"off");
        end

        function oldInvalidTargetIsNotSilentlyDisplayedAsAnotherBody(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            pack=msp.MissionDefinition.loadStartup(world); sim=msp.Simulation(world);
            [panel,~]=testCase.panel(pack,world); tracker=msp.MissionTracker(pack);
            tracker.select('body-flyby',msp.ReferenceFrame.homeId(world),sim.snapshot());
            pilot=msp.MissionAutopilot(); panel.update(tracker.describe(),pilot.describe(),false,false);
            testCase.verifyEqual(string(panel.TargetSelector.Value),"");
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"on");
            testCase.verifyEqual(string(panel.AutoButton.Enable),"off");
            testCase.verifyFalse(ismember('home',panel.TargetSelector.ItemsData));
            panel.TargetSelector.Value='lith'; choice=panel.values();
            testCase.verifyEqual(choice.TargetId,"lith");
            testCase.verifyEqual(tracker.TargetId,msp.ReferenceFrame.homeId(world));
        end

        function activeStepShowsItsConditionsWithoutExpandingTheWholeChecklist(testCase)
            [panel,~,vm,auto]=testCase.selectedPanel();
            vm.Steps=struct('Name',{"点火起飞","建立停泊轨道","规划转移"}, ...
                'State',{"complete","active","locked"}, ...
                'Description',{"离开发射台。","近地点越过大气层，并连续保持稳定轨道。","计算目标交会窗口。"});
            panel.update(vm,auto,false,false);
            testCase.verifyEqual(string(panel.Description.Visible),"off");
            testCase.verifyEqual(string(panel.Selector.Tooltip),string(panel.Description.Text));
            testCase.verifyEqual(string(panel.StepDetail.Text), ...
                "当前阶段 · 建立停泊轨道"+newline+"近地点越过大气层，并连续保持稳定轨道。");
            testCase.verifyTrue(contains(string(panel.Steps.Text),"✓ 01  点火起飞"));
            testCase.verifyTrue(contains(string(panel.Steps.Text),"▶ 02  建立停泊轨道"));
            testCase.verifyFalse(contains(string(panel.Steps.Text),"连续保持"));
            detail=panel.StepDetail; checklist=panel.Steps;
            vm.Steps(2).State="complete"; vm.Steps(3).State="active";
            panel.update(vm,auto,false,false);
            testCase.verifyTrue(contains(string(panel.StepDetail.Text),"计算目标交会窗口。"));
            testCase.verifyEqual(panel.StepDetail,detail); testCase.verifyEqual(panel.Steps,checklist);
            vm.Steps=rmfield(vm.Steps,'Description');
            panel.update(vm,auto,false,false);
            testCase.verifyEqual(string(panel.StepDetail.Text),"当前阶段 · 规划转移");
            vm.Steps(3).State="locked";
            panel.update(vm,auto,false,false);
            testCase.verifyEqual(string(panel.StepDetail.Text),"下一阶段 · 规划转移");
            vm.Steps(3).State="complete";
            panel.update(vm,auto,false,false);
            testCase.verifyEqual(string(panel.StepDetail.Text),"全部阶段已完成");
        end

        function executionLogFormatsSimulationTimeAndKeepsTheNewestRecordFirst(testCase)
            [panel,~,vm,auto]=testCase.selectedPanel();
            auto.Log=struct('Time',{0,59.96,3723.4}, ...
                'Kind',{"control","planning","burn"}, ...
                'Message',{"自动驾驶接管。","交会求解完成。","主发动机点火，开始执行制动。"});
            before=auto;
            panel.update(vm,auto,true,true);
            lines=string(panel.ExecutionLog.Value);
            testCase.verifyNumElements(lines,3);
            testCase.verifyEqual(lines(1),"T+01:02:03.4  [推进]  主发动机点火，开始执行制动。");
            testCase.verifyEqual(lines(2),"T+00:01:00.0  [规划]  交会求解完成。");
            testCase.verifyEqual(lines(3),"T+00:00:00.0  [控制]  自动驾驶接管。");
            testCase.verifyEqual(string(panel.LogTitle.Text),"执行日志 · 3");
            testCase.verifyEqual(string(panel.ExecutionLog.Editable),"off");
            testCase.verifyEqual(string(panel.ExecutionLog.Enable),"on");
            testCase.verifyEqual(auto,before);
        end

        function refreshPreservesTheLogControlAndSupportsLegacyViewsAndNewRuns(testCase)
            [panel,~,vm,auto]=testCase.selectedPanel();
            auto.Log=struct('Time',12,'Kind',"navigation",'Message',"进入目标影响范围。");
            panel.update(vm,auto,true,true);
            log=panel.ExecutionLog; children=panel.Tab.Children; text=log.Value;
            for k=1:3, panel.update(vm,auto,true,true); end
            testCase.verifyEqual(panel.ExecutionLog,log);
            testCase.verifyEqual(panel.Tab.Children,children);
            testCase.verifyEqual(log.Value,text);
            auto.Active=true; panel.update(vm,auto,true,true);
            auto.Active=false; panel.update(vm,auto,true,true);
            testCase.verifyEqual(log.Value,text,'Manual takeover must retain the flight record.');
            auto.Log(end+1)=struct('Time',20,'Kind',"hardware",'Message',"整流罩已分离。");
            panel.update(vm,auto,true,true);
            testCase.verifyTrue(contains(string(log.Value(1)),"整流罩已分离"));
            testCase.verifyNumElements(log.Value,2);
            auto.Log=[]; panel.update(vm,auto,true,true);
            testCase.verifyEqual(string(log.Value),"等待自动执行记录");
            testCase.verifyEqual(string(panel.LogTitle.Text),"执行日志");
            legacy=rmfield(auto,'Log');
            if isfield(vm.Steps,'Description'), vm.Steps=rmfield(vm.Steps,'Description'); end
            panel.update(vm,legacy,false,false);
            testCase.verifyEqual(string(log.Value),"等待自动执行记录");
        end

        function newLogAreaPreservesTakeoverSaveAndWarpActions(testCase)
            [panel,fig,vm,auto]=testCase.selectedPanel();
            auto.Active=true; auto.Status="自动交会：接近目标天体。";
            panel.update(vm,auto,true,true);
            testCase.verifyEqual(string(panel.TakeoverButton.Enable),"on");
            testCase.verifyEqual(string(panel.AutoButton.Enable),"off");
            testCase.verifyEqual(string(panel.WarpButton.Enable),"off");
            buttons={panel.TakeoverButton,panel.QuickSaveButton,panel.QuickLoadButton};
            actions=["mission-takeover","quicksave","quickload"];
            for k=1:numel(buttons)
                callback=buttons{k}.ButtonPushedFcn; callback(buttons{k},[]);
                testCase.verifyEqual(string(getappdata(fig,'lastAction')),actions(k));
            end
            auto.Active=false; panel.update(vm,auto,true,true);
            testCase.verifyEqual(string(panel.WarpButton.Enable),"on");
            callback=panel.WarpButton.ButtonPushedFcn; callback(panel.WarpButton,[]);
            testCase.verifyEqual(string(getappdata(fig,'lastAction')),"warp-node");
        end
    end
    methods (Access=private)
        function [panel,fig,vm,auto]=selectedPanel(testCase)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            pack=msp.MissionDefinition.loadStartup(world); sim=msp.Simulation(world);
            [panel,fig]=testCase.panel(pack,world); tracker=msp.MissionTracker(pack);
            tracker.select('body-land','lith',sim.snapshot());
            vm=tracker.describe(); pilot=msp.MissionAutopilot(); auto=pilot.describe();
        end

        function [panel,fig]=panel(testCase,pack,world)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            tabs=uitabgroup(fig);
            panel=msp.MissionPanel(tabs,pack,world,@(action)setappdata(fig,'lastAction',action));
            testCase.addTeardown(@()delete(panel));
        end
    end
end
