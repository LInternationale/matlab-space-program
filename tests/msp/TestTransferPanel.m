classdef TestTransferPanel < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function targetSurvivesReferenceSwitchAndAltitudeUsesMetres(testCase)
            [panel,~,snapshot]=testCase.scene();
            panel.setTargets(snapshot);
            testCase.verifyEqual(panel.values().TargetId,"lith");
            panel.PeriapsisField.Value=35;
            draft=panel.values();
            testCase.verifyEqual(draft.PeriapsisAltitude,35000);
            % The selected destination stays selected after entering it.
            snapshot.State.referenceBodyId="lith";
            panel.setTargets(snapshot);
            testCase.verifyEqual(panel.values(),draft);
            testCase.verifyTrue(any(string(panel.TargetSelector.ItemsData)=="home"));
        end

        function changingTargetOrAltitudeInvalidatesApplyImmediately(testCase)
            [panel,fig,snapshot]=testCase.scene(); panel.setTargets(snapshot);
            original=snapshot;
            vm=struct('CanSearch',true,'CanAnalyze',true,'CanDepart',true,'CanCapture',true);
            panel.update(vm);
            testCase.verifyEqual(string(panel.DepartButton.Enable),"on");
            panel.PeriapsisField.Value=30;
            panel.PeriapsisField.ValueChangedFcn(panel.PeriapsisField,[]);
            testCase.verifyEqual(getappdata(fig,'lastAction'),"transfer-draft");
            testCase.verifyEqual(string(panel.DepartButton.Enable),"off");
            testCase.verifyEqual(string(panel.CaptureButton.Enable),"off");
            panel.update(vm); panel.TargetSelector.Value='vela';
            panel.TargetSelector.ValueChangedFcn(panel.TargetSelector,[]);
            testCase.verifyEqual(getappdata(fig,'lastAction'),"transfer-target");
            testCase.verifyEqual(string(panel.DepartButton.Enable),"off");
            testCase.verifyEqual(string(panel.CaptureButton.Enable),"off");
            testCase.verifyEqual(snapshot,original);
        end

        function busyAndStaleResultsCannotBeApplied(testCase)
            [panel,~,snapshot]=testCase.scene(); panel.setTargets(snapshot);
            vm=struct('CanSearch',true,'CanAnalyze',true,'CanDepart',true, ...
                'CanCapture',true,'Busy',true,'HasNode',true);
            panel.update(vm);
            for control=[panel.SearchButton panel.AnalyzeButton panel.DepartButton panel.CaptureButton]
                testCase.verifyEqual(string(control.Enable),"off");
            end
            testCase.verifyEqual(string(panel.TargetSelector.Enable),"off");
            testCase.verifyEqual(string(panel.PeriapsisField.Enable),"off");
            testCase.verifyEqual(string(panel.DepartButton.Text),"替换为出发节点");
            testCase.verifyEqual(string(panel.CaptureButton.Text),"替换为捕获节点");
            vm.Busy=false; vm.Stale=true; panel.update(vm);
            testCase.verifyEqual(string(panel.SearchButton.Enable),"on");
            testCase.verifyEqual(string(panel.AnalyzeButton.Enable),"on");
            testCase.verifyEqual(string(panel.DepartButton.Enable),"off");
            testCase.verifyEqual(string(panel.CaptureButton.Enable),"off");
        end

        function buttonsDispatchSeparatePlanningAndNodeActions(testCase)
            [panel,fig,snapshot]=testCase.scene(); panel.setTargets(snapshot);
            panel.update(struct('CanSearch',true,'CanAnalyze',true,'CanDepart',true,'CanCapture',true));
            buttons=[panel.SearchButton panel.AnalyzeButton panel.DepartButton panel.CaptureButton];
            expected=["transfer-search","transfer-analyze","transfer-depart","transfer-capture"];
            for k=1:numel(buttons)
                buttons(k).ButtonPushedFcn(buttons(k),[]);
                testCase.verifyEqual(getappdata(fig,'lastAction'),expected(k));
            end
            panel.update(struct('EncounterStatus',"飞越",'ClosestAltitude',20000, ...
                'RelativeSpeed',300,'CaptureDV',NaN,'CircularizationDV',120));
            text=join(string(panel.EncounterDetails.Value),newline);
            testCase.verifyTrue(contains(text,"飞越"));
            testCase.verifyTrue(contains(text,"20.0 km"));
            testCase.verifyTrue(contains(text,"最近接近高度"));
            testCase.verifyFalse(contains(text,"NaN"));
            panel.update(struct('HohmannDepartureDV',400,'HohmannArrivalDV',150, ...
                'CaptureDV',30,'CircularizationDV',100,'ClosestLabel',"近点高度"));
            transferText=join(string(panel.TransferDetails.Value),newline);
            encounterText=join(string(panel.EncounterDetails.Value),newline);
            testCase.verifyTrue(contains(transferText,'绕父天体圆化基准 Δv  150.0 m/s'));
            testCase.verifyTrue(contains(transferText,'距出发节点'));
            testCase.verifyFalse(any(contains(transferText,["建议点火","点火倒计时"])));
            testCase.verifyTrue(contains(encounterText,'捕获估算 Δv  30.0 m/s'));
            testCase.verifyTrue(contains(encounterText,'近点高度'));
        end
    end

    methods (Access=private)
        function [panel,fig,snapshot]=scene(testCase)
            model=msp.Simulation(msp.WorldDefinition.flightWorld(loadTestSystem()));
            snapshot=model.snapshot();
            fig=uifigure('Visible','off');
            testCase.addTeardown(@()delete(fig));
            tabs=uitabgroup(fig);
            panel=msp.TransferPanel(tabs,@(action)setappdata(fig,'lastAction',action));
            testCase.addTeardown(@()delete(panel));
        end
    end
end
