classdef TestManeuverPanel < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function remainingBurnDurationUpdatesIndependentlyOfNodeTime(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            tabs=uitabgroup(fig);
            panel=msp.ManeuverPanel(tabs,@(~)[]);
            testCase.addTeardown(@()delete(panel));
            vm=struct('Available',true,'HasPlan',true,'TimeToNode',120, ...
                'BurnSeconds',12.5,'BurnEstimateMode',"full");
            panel.update(vm);
            testCase.verifyTrue(contains(panel.BurnDurationLabel.Text,'12.5 s'));
            testCase.verifyEqual(string(panel.BurnModeLabel.Text),"满推力预估");
            vm.BurnSeconds=8.2; vm.BurnEstimateMode="current";
            panel.update(vm);
            testCase.verifyTrue(contains(panel.BurnDurationLabel.Text,'8.2 s'));
            testCase.verifyEqual(string(panel.BurnModeLabel.Text),"当前推力");
            testCase.verifyTrue(contains(join(string(panel.DetailsArea.Value),newline),'距节点  120.0 s'));
            testCase.verifyFalse(contains(panel.BurnDurationLabel.Text,'点火'));
            panel.update(struct());
            testCase.verifyTrue(contains(panel.BurnDurationLabel.Text,'—'));
            testCase.verifyEqual(string(panel.BurnModeLabel.Text),"");
        end

        function queueSelectionDoesNotChooseTheExecutionNode(testCase)
            [panel,fig]=testCase.panel();
            queue=struct('Nodes',["01 · T+ 60 s · Δv 20 m/s";"02 · T+ 180 s · Δv 30 m/s";"03 · T+ 300 s · Δv 40 m/s"], ...
                'SelectedIndex',3,'ExecutionIndex',1,'CanAdvance',false, ...
                'CanEditSelected',true,'CanDeleteSelected',true);
            before=queue; panel.setQueue(queue);
            panel.update(struct('Available',true,'HasPlan',true,'CanAlign',true, ...
                'TimeToNode',300,'RemainingDV',40,'DeliveredDV',0,'BurnSeconds',10));
            testCase.verifyEqual(panel.QueueList.Value,3);
            testCase.verifyEqual(sum(contains(string(panel.QueueList.Items),"▶")),1);
            testCase.verifyTrue(startsWith(string(panel.QueueList.Items{1}),"▶"));
            testCase.verifyFalse(any(contains(string(panel.QueueList.Items),"01 · 01")));
            testCase.verifyTrue(contains(panel.QueueStatusLabel.Text,'编辑节点 3 · 执行节点 1'));
            testCase.verifyTrue(contains(panel.QueueHintLabel.Text,'仍跟随执行节点 1'));
            testCase.verifyEqual(string(panel.BuildButton.Text),"更新并暂停");
            testCase.verifyEqual(string(panel.AlignButton.Text),"指向执行节点");
            testCase.verifyEqual(string(panel.NextButton.Enable),"off");
            testCase.verifyTrue(contains(join(string(panel.DetailsArea.Value),newline),'已施加 0.0'));
            panel.QueueList.Value=2;
            panel.QueueList.ValueChangedFcn(panel.QueueList,[]);
            testCase.verifyEqual(getappdata(fig,'lastAction'),"plan-select");
            draft=panel.values();
            testCase.verifyEqual(draft.SelectedIndex,2);
            testCase.verifyEqual(draft.Delay,panel.DelayField.Value);
            testCase.verifyEqual(draft.Components,[20;0;0]);
            testCase.verifyEqual(queue,before);
        end

        function queueActionsRemainSeparateAndCompletedNodesAreReadOnly(testCase)
            [panel,fig]=testCase.panel();
            queue=struct('Nodes',["已完成";"下一次机动"], ...
                'SelectedIndex',1,'ExecutionIndex',2,'CanAdvance',true, ...
                'CanEditSelected',false,'CanDeleteSelected',false);
            panel.setQueue(queue);
            panel.update(struct('Available',true,'HasPlan',true,'CanAlign',true));
            testCase.verifyEqual(string(panel.BuildButton.Enable),"off");
            testCase.verifyEqual(string(panel.DelayField.Enable),"off");
            testCase.verifyEqual(string(panel.TangentialField.Enable),"off");
            testCase.verifyEqual(string(panel.DeleteButton.Enable),"off");
            testCase.verifyEqual(string(panel.ClearButton.Enable),"on");
            testCase.verifyEqual(string(panel.NextButton.Enable),"on");
            testCase.verifyTrue(contains(panel.QueueHintLabel.Text,'已完成'));
            buttons=[panel.DeleteButton panel.NextButton panel.ClearButton];
            expected=["plan-delete","plan-next","plan-clear"];
            for k=1:numel(buttons)
                buttons(k).ButtonPushedFcn(buttons(k),[]);
                testCase.verifyEqual(getappdata(fig,'lastAction'),expected(k));
            end
            panel.setQueue(struct()); panel.update(struct('Available',true));
            testCase.verifyEqual(panel.values().SelectedIndex,0);
            testCase.verifyEqual(string(panel.QueueList.Enable),"off");
            testCase.verifyEqual(string(panel.DeleteButton.Enable),"off");
            testCase.verifyEqual(string(panel.ClearButton.Enable),"off");
            testCase.verifyEqual(string(panel.NextButton.Enable),"off");
            testCase.verifyEqual(string(panel.BuildButton.Enable),"on");
            testCase.verifyEqual(string(panel.BuildButton.Text),"建立并暂停");
        end
    end

    methods (Access=private)
        function [panel,fig]=panel(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            tabs=uitabgroup(fig);
            panel=msp.ManeuverPanel(tabs,@(action)setappdata(fig,'lastAction',action));
            testCase.addTeardown(@()delete(panel));
        end
    end
end
